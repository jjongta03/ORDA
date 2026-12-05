#!/usr/bin/env python3
"""[개발 전용] 차선 주행 단독 시험: 메인·객체인식 없이 차선 결과로 차량을 직접 조종한다.

- 제출 패키지 밖에 있으며 제출물에 포함되지 않는다.
- 차량 명령 발행자는 하나만 허용되므로, 메인 노드(participant.launch.py)와 동시에 실행하지 말 것.
- 신호등·보행자·장애물은 전혀 보지 않는다. 차선 추종 튜닝에만 사용.

필요: ROS 2 Jazzy + 공식 orda_interfaces 가 source 된 터미널, 시뮬레이터 연결 서버(runtime.launch.py) 실행 중.
실행 예:
    python3 dev_tools/lane_drive_test.py --speed 2.0 --show
    python3 dev_tools/lane_drive_test.py --speed 5 --k-e 25 --k-psi 40 --lookahead-base 5
키(--show 창 클릭 후): q 종료(정지 명령 후 종료), space 일시정지/재개
"""
import argparse
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Float32

from orda_interfaces.msg import OrdaDriveCommand

PKG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'ORDA_Qualifier', 'ros2_ws', 'src', 'hanyang_autonomy')
sys.path.insert(0, os.path.abspath(PKG))
from hanyang_autonomy.lane import ControllerConfig, LanePipeline, bev  # noqa: E402
from hanyang_autonomy.lane.avoidance import AvoidConfig, AvoidDecision, AvoidancePlanner  # noqa: E402

RESTART_JUMP_NS = 1_000_000_000   # 센서 시각이 1초 이상 되돌아가면 시뮬레이터 재시작으로 판단
def latest_only(reliable):
    return QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                      reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT)


class LaneDriveTest(Node):
    def __init__(self, args):
        super().__init__('lane_drive_test')
        self.args = args
        self.cfg = ControllerConfig(
            lane_offset_m=args.offset, lookahead_base_m=args.lookahead_base, lookahead_gain_s=args.lookahead_gain,
            k_e=args.k_e, k_psi=args.k_psi, k_ff=args.k_ff, max_lat_accel=args.max_lat_accel)
        self.pipeline = LanePipeline(self.cfg)
        self.avoid = AvoidancePlanner(AvoidConfig(road_min_m=args.road_min, road_max_m=args.road_max), args.offset)
        self.scan = None
        self.last_scan_ns = None
        self.avoid_decision = AvoidDecision(False, 0.0, None)
        self.speed = 0.0
        self.seq = 0
        self.last_ns = None
        self.paused = False
        self.rx_times = []          # 최근 2초 수신 시각 (실제 카메라 수신 주기 측정용)
        self.log = None
        if args.log:
            self.log = open(args.log, 'w', buffering=1)
            self.log.write('wall_s,stamp_s,speed,target,valid,conf,n_dash,a,b,c,lookahead,err,psi,kappa,steer,cam_hz,max_gap\n')
        qos = latest_only(not args.best_effort)
        self.create_subscription(LaserScan, '/orda/scan', self.on_scan, qos)
        self.create_subscription(Image, '/orda/camera/front/image_raw', self.on_image, qos)
        self.create_subscription(Float32, '/orda/vehicle/speed', self.on_speed, qos)
        self.start_time = time.monotonic()
        self.create_timer(1.0, self.watchdog)
        self.pub = self.create_publisher(OrdaDriveCommand, '/orda/vehicle/command', 1)
        self.get_logger().warning(f'DEV lane-only driving. speed={args.speed} m/s, {self.cfg}')

    def watchdog(self):
        """카메라가 안 들어오면 원인 확인 방법을 알려 준다."""
        now = time.monotonic()
        last = self.rx_times[-1] if self.rx_times else None
        if last is None and now - self.start_time > 3.0:
            self.get_logger().warning(
                'no camera image yet. check: simulator shows ROS2 LINK ACTIVE / '
                '`ros2 topic info -v /orda/camera/front/image_raw` lists lane_drive_test as subscriber',
                throttle_duration_sec=5.0)
        elif last is not None and now - last > 1.0:
            self.get_logger().warning(f'camera stopped for {now - last:.1f} s (vehicle stops after 0.5 s without command)',
                                      throttle_duration_sec=2.0)

    def on_scan(self, msg):
        self.scan = msg

    def on_speed(self, msg):
        if np.isfinite(msg.data):
            self.speed = float(msg.data)

    def send(self, stamp, speed, steering):
        cmd = OrdaDriveCommand()
        cmd.header.stamp = stamp
        cmd.header.frame_id = 'base_link'
        self.seq += 1
        cmd.sequence = self.seq
        cmd.target_speed_mps = float(speed)
        cmd.steering_command = float(np.clip(steering, -100, 100))
        self.pub.publish(cmd)

    def on_image(self, msg):
        ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if self.last_ns is not None and ns < self.last_ns - RESTART_JUMP_NS:
            self.get_logger().warning('sensor time jumped back: simulator restart → reset lane state')
            self.pipeline.reset()
            self.avoid.reset()
            self.scan = None
            self.last_scan_ns = None
            self.avoid_decision = AvoidDecision(False, 0.0, None)
            self.last_ns = None
        if self.last_ns is not None and ns <= self.last_ns:
            return
        now = time.monotonic()
        self.rx_times = [t for t in self.rx_times if now - t < 2.0] + [now]
        dt = 0.033 if self.last_ns is None else float(np.clip((ns - self.last_ns) / 1e9, 1e-3, 0.2))
        self.last_ns = ns
        rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step // 3, 3)[:, :msg.width]
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        fit = self.pipeline.fit(bgr, self.speed, dt)
        decision = AvoidDecision(False, 0.0, None)
        if self.args.avoid:
            scan = self.scan
            scan_ns = (scan.header.stamp.sec * 1_000_000_000 + scan.header.stamp.nanosec) if scan else None
            if (scan_ns is None or not -100_000_000 <= ns - scan_ns <= 500_000_000
                    or not fit.valid or fit.confidence < self.avoid.cfg.min_confidence):
                decision = AvoidDecision(self.avoid.state != 'NORMAL', self.avoid.offset, 0.0)
            elif self.last_scan_ns is None or scan_ns > self.last_scan_ns:
                scan_dt = 0.1 if self.last_scan_ns is None else (scan_ns - self.last_scan_ns) / 1e9
                decision = self.avoid.update(scan.ranges, scan.angle_min, scan.angle_increment, fit,
                                             self.speed, scan_dt, scan.range_min, scan.range_max)
                self.last_scan_ns = scan_ns
                self.avoid_decision = decision
            else:
                decision = self.avoid_decision
        ctrl = self.pipeline.controller.compute(fit, self.speed, decision.offset_m) if fit.valid else None
        if ctrl is not None and decision.speed_limit_mps is not None:
            ctrl.speed_limit_mps = min(ctrl.speed_limit_mps, decision.speed_limit_mps) if ctrl.speed_limit_mps is not None else decision.speed_limit_mps

        if self.paused or ctrl is None or fit.confidence < self.args.min_conf:
            target, steer = 0.0, 0.0                       # 차선을 못 믿으면 정지
        else:
            target = self.args.speed
            if ctrl.speed_limit_mps is not None:
                target = min(target, ctrl.speed_limit_mps)
            steer = ctrl.steering_command
        self.send(msg.header.stamp, target, steer)
        if self.log is not None:
            t = self.rx_times
            hz = (len(t) - 1) / (t[-1] - t[0]) if len(t) > 1 and t[-1] > t[0] else 0.0
            c = ctrl
            self.log.write(
                f'{time.time():.3f},{ns / 1e9:.3f},{self.speed:.2f},{target:.2f},{int(fit.valid)},{fit.confidence:.3f},'
                f'{fit.n_dashes},{fit.a:.3f},{fit.b:.4f},{fit.c:.5f},'
                f'{c.lookahead_m if c else float("nan"):.2f},{c.lateral_error_m if c else float("nan"):.3f},'
                f'{c.heading_rad if c else float("nan"):.4f},{c.curvature if c else float("nan"):.5f},'
                f'{steer:.1f},{hz:.1f},{self.rx_stats(gap_only=True):.3f}\n')

        if self.args.verbose:
            e = f'{ctrl.lateral_error_m:+.2f}' if ctrl else '  -  '
            self.get_logger().info(f'conf={fit.confidence:.2f} e={e} cmd={steer:+5.1f} v={self.speed:.1f} '
                                   f'avoid={self.avoid.state} offset={self.avoid.offset:+.2f} {self.rx_stats()}', throttle_duration_sec=0.2)
        elif len(self.rx_times) > 3 and self.rx_stats(gap_only=True) > 0.5:
            self.get_logger().warning(f'camera gap > 0.5 s: {self.rx_stats()}', throttle_duration_sec=1.0)
        if self.args.show:
            self.draw(bgr, fit, ctrl, target, steer)

    def rx_stats(self, gap_only=False):
        t = self.rx_times
        gap = max((b - a for a, b in zip(t, t[1:])), default=0.0)
        if gap_only:
            return gap
        rate = (len(t) - 1) / (t[-1] - t[0]) if len(t) > 1 and t[-1] > t[0] else 0.0
        return f'cam={rate:4.1f}Hz maxgap={gap:.2f}s'

    def draw(self, bgr, fit, ctrl, target, steer):
        vis = bgr
        for pts, color in ((fit.accepted, (0, 255, 255)), (fit.rejected, (0, 0, 255))):
            for item in pts:
                u, v = bev.ground_to_image(item[0], item[1])
                for x, y in zip(u, v):
                    cv2.circle(vis, (int(x), int(y)), 3, color, -1)
        if fit.valid:
            z = np.linspace(2.5, 15.0, 40)
            u, v = bev.ground_to_image(fit.x_at(z), z)
            cv2.polylines(vis, [np.stack([u, v], 1).astype(np.int32)], False,
                          (0, 255, 0) if fit.confidence >= self.args.min_conf else (0, 165, 255), 2)
        if ctrl is not None:
            u, v = bev.ground_to_image(fit.x_at(ctrl.lookahead_m) + self.cfg.lane_offset_m + (self.avoid.offset if self.args.avoid else 0.0), ctrl.lookahead_m)
            cv2.circle(vis, (int(u), int(v)), 7, (255, 0, 255), 2)
        state = 'PAUSED' if self.paused else f'target={target:.1f} m/s'
        cv2.putText(vis, self.rx_stats(), (8, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
        cv2.putText(vis, f'conf={fit.confidence:.2f} steer={steer:+.0f} v={self.speed:.1f} {state}',
                    (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
        cv2.imshow('lane_drive_test', vis)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            raise KeyboardInterrupt
        if key == ord(' '):
            self.paused = not self.paused


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--avoid', action='store_true', help='실험용 LiDAR 회피 활성화')
    p.add_argument('--road-min', type=float, default=-2.5, help='중앙선 기준 왼쪽 도로 경계 [m]')
    p.add_argument('--road-max', type=float, default=2.5, help='중앙선 기준 오른쪽 도로 경계 [m]')
    p.add_argument('--speed', type=float, default=2.0, help='목표 속도 [m/s] (처음엔 낮게)')
    p.add_argument('--offset', type=float, default=-2.0, help='중앙선 기준 주행 라인 [m], +는 오른쪽 (기본 -2.0 = 1차선)')
    p.add_argument('--k-e', type=float, default=ControllerConfig.k_e)
    p.add_argument('--k-psi', type=float, default=ControllerConfig.k_psi)
    p.add_argument('--k-ff', type=float, default=ControllerConfig.k_ff)
    p.add_argument('--lookahead-base', type=float, default=ControllerConfig.lookahead_base_m)
    p.add_argument('--lookahead-gain', type=float, default=ControllerConfig.lookahead_gain_s)
    p.add_argument('--max-lat-accel', type=float, default=0.0, help='>0 이면 커브 속도 상한 적용')
    p.add_argument('--min-conf', type=float, default=0.5, help='이 신뢰도 미만이면 정지')
    p.add_argument('--show', action='store_true', help='디버그 창 표시 (WSLg 필요)')
    p.add_argument('--verbose', action='store_true', help='터미널에 조향 로그 출력')
    p.add_argument('--best-effort', action='store_true', help='카메라를 best-effort 로 구독 (기본은 reliable)')
    p.add_argument('--log', default='', help='프레임별 기록 CSV 경로 (예: ~/runs/v15.csv)')
    args = p.parse_args()
    if args.log:
        args.log = os.path.expanduser(args.log)
        os.makedirs(os.path.dirname(args.log) or '.', exist_ok=True)

    rclpy.init()
    node = LaneDriveTest(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.send(node.get_clock().now().to_msg() if node.last_ns is None else
                      Time(nanoseconds=node.last_ns).to_msg(), 0.0, 0.0)   # 종료 전 정지 명령
        except Exception:
            pass
        cv2.destroyAllWindows()
        if node.log is not None:
            node.log.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
