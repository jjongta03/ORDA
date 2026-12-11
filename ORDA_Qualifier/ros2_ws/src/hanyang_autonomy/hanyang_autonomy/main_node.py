from dataclasses import asdict, fields
import json
import math
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Float32, String
from std_srvs.srv import SetBool
from orda_interfaces.msg import OrdaDriveCommand

from .decision import CommandLimiter, DecisionEngine, MainConfig, Decision, Mode
from .cone_detection import OBSERVATION_TOPIC
from .cone_control import MainConeController, front_clearance
from .cone_transition import ConeTransition
from .road_detection import ROAD_TOPIC
from .protocol import (
    CONE_TOPIC, LANE_TOPIC, PERCEPTION_TOPIC, STATUS_TOPIC, DrivingResult,
    decode_driving_result, decode_perception_result,
    next_command_sequence,
    SIM_FORWARD_SPEED_MPS,
)
from .traffic import TrafficConfig, TrafficController, TrafficDecision, decode_signal_frame


class HanyangAutonomy(Node):
    def __init__(self):
        super().__init__('hanyang_autonomy')
        if self.get_parameter('use_sim_time').value:
            raise ValueError('ORDA requires use_sim_time=false')
        self.set_descriptor('use_sim_time', ParameterDescriptor(
            type=ParameterType.PARAMETER_BOOL, read_only=True,
        ))
        defaults = MainConfig()
        values = {
            field.name: self.declare_parameter(
                field.name, getattr(defaults, field.name),
                descriptor=ParameterDescriptor(read_only=True),
            ).value
            for field in fields(MainConfig)
        }
        self.config = MainConfig(**values)
        self.engine = DecisionEngine(self.config)
        self.cone_controller = MainConeController(self.config)
        self.cone_transition = ConeTransition(self.config)
        self.lane_handoff_streak = 0
        self.lane_handoff_stamp_ns = None
        self.route_result_at = None
        self.cone_driving = None
        self.cone_test_armed = False
        self.cone_lost_since = None
        self.setup_command = None
        self.scan = None
        self.limiter = CommandLimiter(self.config)
        traffic_defaults = TrafficConfig()
        traffic_values = {
            field.name: self.declare_parameter(
                field.name, getattr(traffic_defaults, field.name),
                descriptor=ParameterDescriptor(read_only=True),
            ).value
            for field in fields(TrafficConfig) if field.name != 'frame_timeout_sec'
        }
        self.traffic_config = TrafficConfig(frame_timeout_sec=self.config.result_timeout_sec, **traffic_values)
        self.traffic = TrafficController(self.traffic_config)
        self.traffic_stamp_ns = self.traffic_received = None
        self.traffic_valid = False
        self.sensor_stamp = None
        self.sensor_stamp_ns = None
        self.sensor_received = {'camera': None, 'scan': None, 'speed': None}
        self.source_stamps = {'camera': None, 'scan': None}
        self.speed_mps = 0.0
        self.sequence = 0
        self.last_state = None
        self.last_warning = {}
        # Large camera frames are lost under best-effort in WSL; the bridge publishes them reliable.
        camera_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, '/orda/camera/front/image_raw', self.on_image, camera_qos)
        self.create_subscription(LaserScan, '/orda/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Float32, '/orda/vehicle/speed', self.on_speed, qos_profile_sensor_data)

        self.create_subscription(String, LANE_TOPIC,
                                 lambda msg: self.on_result('lane', msg), qos_profile_sensor_data)
        self.create_subscription(String,ROAD_TOPIC,self.on_road,qos_profile_sensor_data)
        if self.config.cone_input_mode=='observations':
            self.create_subscription(String,OBSERVATION_TOPIC,self.on_cone_observation,qos_profile_sensor_data)
        else:
            self.create_subscription(String, CONE_TOPIC,
                                     lambda msg: self.on_result('cone', msg), qos_profile_sensor_data)
        if self.config.cone_test_mode:
            self.create_service(SetBool,'/autonomy/main/enable_cone_test',self.on_enable_cone_test)
            self.create_subscription(String,'/autonomy/main/test_setup',self.on_test_setup,1)
            self.get_logger().warning('LOCAL CONE TEST: external object perception not required; explicit arming required')
        self.create_subscription(String, PERCEPTION_TOPIC,
                                 lambda msg: self.on_result('perception', msg), qos_profile_sensor_data)
        self.create_subscription(String, '/autonomy/perception/detections',
                                 self.on_detections, qos_profile_sensor_data)
        self.publisher = self.create_publisher(OrdaDriveCommand, '/orda/vehicle/command', 1)
        self.status_publisher = self.create_publisher(String, STATUS_TOPIC, 1)
        # Wall/ROS time can step backwards during WSL clock synchronization.
        # Keep command cadence monotonic; message headers still copy sensors.
        self.control_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.control_timer = self.create_timer(
            1.0 / self.config.control_rate_hz, self.tick, clock=self.control_clock)
        self.get_logger().info(f'Main ready; initial route={self.engine.route_mode.value}')

    def remember_stamp(self, source, stamp):
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        previous = self.source_stamps[source]
        if previous is not None and stamp_ns <= previous:
            return
        self.source_stamps[source] = stamp_ns
        self.sensor_received[source] = time.monotonic()
        if self.sensor_stamp_ns is None or stamp_ns > self.sensor_stamp_ns:
            self.sensor_stamp, self.sensor_stamp_ns = stamp, stamp_ns

    def on_image(self, msg):
        self.remember_stamp('camera', msg.header.stamp)

    def on_scan(self, msg):
        if self.source_stamps['scan'] is None or msg.header.stamp.sec*10**9+msg.header.stamp.nanosec>self.source_stamps['scan']:
            self.scan = msg
        self.remember_stamp('scan', msg.header.stamp)

    def on_cone_observation(self,msg):
        now=time.monotonic()
        try:
            if self.cone_controller.update(msg.data,now,self.sensor_stamp_ns,self.speed_mps,self.limiter.steering):
                self.cone_transition.observe(self.cone_controller.measurement,now,self.speed_mps,self.limiter.steering)
                result=self.cone_controller.driving_result(now,self.sensor_stamp_ns,self.speed_mps,self.scan)
                # MERGE/HANDOFF results carry camera road stamps; a newer scan-stamped result
                # here would make the engine discard them every tick. In TAIL the exit route
                # drives and this corridor result is invalid (no gates left): pushing it made
                # the TAIL -> MERGE switch read cone_invalid and restart from 0 (run 025531).
                # observe() above already returned to TRACK if the corridor came back.
                if not (self.cone_transition.active and self.cone_transition.phase in ('TAIL','MERGE','HANDOFF')):
                    self.engine.update('cone',result,now,self.sensor_stamp_ns)
        except (ValueError,TypeError,OverflowError) as error:
            self.cone_controller.invalidate()
            self.cone_transition.measurement=None
            self.cone_transition.current_pair=False
            self.engine.invalidate('cone')
            if now-self.last_warning.get('cone_observation',-math.inf)>=1:
                self.get_logger().warning(f'Invalid cone observation: {error}')
                self.last_warning['cone_observation']=now

    def on_road(self,msg):
        try:
            self.cone_transition.observe_road(msg.data,time.monotonic(),self.sensor_stamp_ns)
        except (ValueError,TypeError,KeyError,OverflowError):
            self.cone_transition.road=None
            self.cone_transition.road_streak=self.cone_transition.aligned_streak=0

    def update_cone_control(self,now):
        self.cone_driving=self.cone_controller.driving_result(now,self.sensor_stamp_ns,self.speed_mps,self.scan)
        if not self.config.cone_exit_enabled:return
        route=self.cone_transition
        enabled=self.cone_test_armed if self.config.cone_test_mode else self.engine.route_mode==Mode.CONE
        if enabled and not route.active:
            route.activate(now)
            self.lane_handoff_streak=0
        if not enabled:
            route.disarm()
            return
        if self.sensor_problem(now):
            route.last_tick=now
            return
        if self.lane_handoff(now,route):
            return
        if (self.config.cone_virtual_lane_enabled and self.cone_driving
                and self.cone_driving.valid and route.phase=='TAIL'):
            # Fresh two-sided curve support takes precedence over a temporary
            # loss of the observer's discrete gate chain. Exit still requires
            # the existing measured final pair and camera asphalt evidence.
            route.phase='TRACK';route.tail_distance=0.
        result=route.step(now,self.sensor_stamp_ns,self.speed_mps,self.scan)
        # Native-mode results carry the official target or an obstacle stop;
        # preserve both instead of applying the legacy fast-exit override.
        if (not self.config.cone_use_simulator_dynamics
                and self.config.cone_merge_fast_enabled and result is not None and result.active
                and (route.phase=='MERGE'
                     or route.phase=='TAIL' and route.distance>=20.
                     and route.road_fresh(now,self.sensor_stamp_ns))):
            # Road in view: keep the cone steering onto the road, at speed, until the centre line
            # is found. In TAIL the last cone pair otherwise brakes the car to ~0 (run 230159);
            # only late in the corridor, since the main road is still in view just after entry.
            result=DrivingResult(result.stamp_ns,True,result.steering_command,result.confidence,
                                 speed_limit_mps=self.config.cone_merge_fast_speed_mps,active=True)
        if result is not None:
            self.cone_driving=result
            self.route_result_at=now
        elif (route.phase in ('TAIL','MERGE') and not route.failed
                and self.route_result_at is not None and now-self.route_result_at<=0.3):
            # One missing exit tick (e.g. on the TAIL -> MERGE switch) must not drop the command to
            # zero and restart the acceleration ramp (run 024610 lost ~1.5 s). The last genuine
            # result stays in the engine, which still expires it by its own age checks.
            return
        elif route.phase in ('TAIL','MERGE') or route.failed:
            self.cone_driving=None
            self.engine.invalidate('cone')
        if self.cone_driving is not None:
            self.engine.update('cone',self.cone_driving,now,self.sensor_stamp_ns)

    def lane_handoff(self,now,route):
        """At the corridor end (TAIL/MERGE), hand over to lane driving once the lane node has
        found the centre line with good confidence for a few consecutive frames."""
        if not self.config.cone_lane_handoff_enabled or route.phase not in ('TAIL','MERGE'):
            self.lane_handoff_streak=0
            return False
        sample=self.engine.samples['lane']
        if sample is None or sample.value.stamp_ns==self.lane_handoff_stamp_ns:
            return False
        self.lane_handoff_stamp_ns=sample.value.stamp_ns
        good=(not self.engine._problem('lane',now,self.sensor_stamp_ns)
              and sample.value.confidence>=self.config.cone_lane_handoff_confidence)
        self.lane_handoff_streak=self.lane_handoff_streak+1 if good else 0
        if self.lane_handoff_streak<self.config.cone_lane_handoff_frames:
            return False
        self.get_logger().info(f'cone exit: centre line found in {route.phase}, lane driving')
        route.phase='HANDOFF';route.completed=True;route.reason='cone_lane_centre_line_found'
        self.cone_driving=DrivingResult(sample.value.stamp_ns,True,0.,sample.value.confidence,
                                        active=False,completed=True)
        self.engine.update('cone',self.cone_driving,now,self.sensor_stamp_ns)
        return True

    def on_test_setup(self,msg):
        # Operator positioning only, available exclusively in the local test profile.
        if self.cone_test_armed:
            return
        try:
            data=json.loads(msg.data)
            speed,steer=data['speed_mps'],data['steering_command']
            if any(type(v) not in (int,float) or not math.isfinite(v) for v in (speed,steer)):
                raise ValueError('Nonfinite operator command')
            if not 0<=speed<=3.0 or not -100<=steer<=100:
                raise ValueError('Operator setup command out of bounds')
            self.setup_command=(time.monotonic(),float(speed),float(steer))
        except (ValueError,KeyError,TypeError):
            self.setup_command=None

    def on_enable_cone_test(self,request,response):
        if not request.data:
            self.cone_test_armed=False
            self.cone_transition.disarm()
            self.setup_command=None
            response.success=True
            response.message='Cone test disarmed'
            return response
        now=time.monotonic()
        problem=(self.sensor_problem(now) or self.cone_controller.problem(now,self.sensor_stamp_ns))
        if abs(self.speed_mps)>.15:
            problem='Stop vehicle before arming'
        elif self.cone_controller.consecutive_valid<3:
            problem=problem or 'Need three fresh corridor observations'
        elif front_clearance(self.scan)<self.config.cone_test_stop_distance_m:
            problem='Front obstacle too close'
        response.success=not problem
        response.message=problem or 'Cone test armed'
        if not problem:
            self.cone_test_armed=True
            self.engine.route_mode=Mode.CONE
            self.engine.cone_completed=False
            self.cone_transition.activate(now)
            self.cone_lost_since=None
            self.setup_command=None
        return response

    def cone_test_decision(self,now):
        problem=self.sensor_problem(now)
        if problem:
            return Decision(Mode.SAFE_STOP,reason=problem)
        clearance=front_clearance(self.scan)
        if clearance<self.config.cone_test_stop_distance_m:
            self.cone_test_armed=False
            return Decision(Mode.SAFE_STOP,reason='cone_test_front_obstacle')
        if not self.cone_test_armed:
            if self.setup_command and now-self.setup_command[0]<.25:
                return Decision(Mode.CONE,self.setup_command[1],self.setup_command[2],'test_setup_operator')
            return Decision(Mode.SAFE_STOP,reason='cone_test_disarmed')
        driving=self.cone_driving
        if driving and driving.valid and driving.completed:
            self.engine.route_mode=Mode.LANE
            self.engine.cone_completed=True
            problem=self.engine._problem('lane',now,self.sensor_stamp_ns)
            if problem:return Decision(Mode.SAFE_STOP,reason=problem)
            lane=self.engine.samples['lane'].value
            speed=min(self.config.lane_speed_mps,self.config.cone_speed_mps)
            speed*=1-self.config.curve_speed_reduction*abs(lane.steering_command)/100
            return Decision(Mode.LANE,speed,lane.steering_command,'external_lane_selected_after_cones')
        problem=self.cone_controller.problem(now,self.sensor_stamp_ns)
        if driving and driving.valid:problem=''
        elif self.cone_transition.phase in ('TAIL','MERGE'):
            problem=self.cone_transition.reason
        if problem:
            if self.cone_lost_since is None:
                self.cone_lost_since=now
            if now-self.cone_lost_since>1.0:
                self.cone_test_armed=False
                self.cone_transition.disarm()
            return Decision(Mode.SAFE_STOP,reason=problem)
        self.cone_lost_since=None
        driving=driving or self.cone_controller.driving_result(now,self.sensor_stamp_ns,self.speed_mps,self.scan)
        speed=min(self.config.cone_speed_mps,self.config.max_speed_mps)
        if self.config.cone_use_simulator_dynamics:
            speed=SIM_FORWARD_SPEED_MPS
        else:
            speed*=1-self.config.curve_speed_reduction*abs(driving.steering_command)/100
        if driving.speed_limit_mps is not None:speed=min(speed,driving.speed_limit_mps)
        ceiling=(SIM_FORWARD_SPEED_MPS if self.config.cone_use_simulator_dynamics
                 else min(self.config.cone_speed_mps,self.config.max_speed_mps))
        if abs(self.speed_mps)>max(1.5,ceiling+0.5):
            self.cone_test_armed=False
            return Decision(Mode.SAFE_STOP,reason='cone_test_overspeed')
        reason=(self.cone_transition.reason if self.cone_transition.phase in ('TAIL','MERGE')
                else 'cone_virtual_lane' if self.config.cone_virtual_lane_enabled else 'cone_observation_pursuit')
        return Decision(Mode.CONE,speed,driving.steering_command,reason)

    def on_speed(self, msg):
        if not math.isfinite(msg.data):
            self.sensor_received['speed'] = None
            return
        self.speed_mps = float(msg.data)
        self.sensor_received['speed'] = time.monotonic()

    def on_result(self, source, msg):
        if self.sensor_stamp_ns is None:
            return
        now = time.monotonic()
        decoder = decode_perception_result if source == 'perception' else decode_driving_result
        try:
            self.engine.update(source, decoder(msg.data), now, self.sensor_stamp_ns)
        except (ValueError, TypeError, OverflowError) as error:
            self.engine.invalidate(source)
            if now - self.last_warning.get(source, -math.inf) >= 1.0:
                self.get_logger().warning(f'Invalid {source} result: {error}')
                self.last_warning[source] = now

    def on_detections(self, msg):
        if self.sensor_stamp_ns is None:
            return
        now = time.monotonic()
        try:
            frame = decode_signal_frame(msg.data)
            if (frame.stamp_ns - self.sensor_stamp_ns) / 1e9 > self.config.future_stamp_tolerance_sec:
                raise ValueError('Detection stamp is ahead of the latest sensor')
            if self.traffic_stamp_ns is not None and frame.stamp_ns <= self.traffic_stamp_ns:
                return
            self.traffic_stamp_ns, self.traffic_received = frame.stamp_ns, now
            self.traffic_valid = frame.valid
            self.traffic.update(frame)
        except (ValueError, TypeError, OverflowError) as error:
            self.traffic_valid = False
            self.traffic.interrupt()
            if now - self.last_warning.get('traffic', -math.inf) >= 1.0:
                self.get_logger().warning(f'Invalid traffic boxes: {error}')
                self.last_warning['traffic'] = now

    def traffic_override(self, now):
        if self.traffic_stamp_ns is None or self.traffic.decision.phase == 'CLEAR':
            return None
        age = (self.sensor_stamp_ns - self.traffic_stamp_ns) / 1e9
        if (not self.traffic_valid or now - self.traffic_received > self.config.result_timeout_sec
                or not -self.config.future_stamp_tolerance_sec <= age <= self.config.result_max_sensor_age_sec):
            return self.traffic.stale_decision()
        return self.traffic.decision

    def sensor_problem(self, now):
        for source, received in self.sensor_received.items():
            if received is None:
                return f'{source}_missing'
            if now - received > self.config.sensor_timeout_sec:
                return f'{source}_timeout'
        return ''

    def tick(self):
        now = time.monotonic()
        if self.config.cone_input_mode=='observations':self.update_cone_control(now)
        traffic = self.traffic_override(now)
        decision = (self.cone_test_decision(now) if self.config.cone_test_mode else
                    self.engine.decide(now, self.sensor_stamp_ns, self.sensor_problem(now), traffic=traffic))
        speed, steering = self.limiter.apply(decision, now)

        if self.sensor_stamp is not None:
            msg = OrdaDriveCommand()
            msg.header.stamp = self.sensor_stamp
            msg.header.frame_id = 'base_link'
            self.sequence = next_command_sequence(self.sequence,self.sensor_stamp_ns)
            msg.sequence = self.sequence
            msg.target_speed_mps = float(speed)
            msg.steering_command = float(steering)
            self.publisher.publish(msg)

        status = {
            'schema_version': 1,
            'mode': decision.mode.value,
            'route_mode': self.engine.route_mode.value,
            'reason': decision.reason,
            'started': self.engine.started,
            'cone_completed': self.engine.cone_completed,
            'cone_input_mode': self.config.cone_input_mode,
            'cone_use_simulator_dynamics': self.config.cone_use_simulator_dynamics,
            'cone_virtual_lane': (asdict(self.cone_controller.virtual_lane.fit)
                                  if self.cone_controller.virtual_lane is not None else None),
            'cone_test_mode': self.config.cone_test_mode,
            'cone_test_armed': self.cone_test_armed,
            'cone_valid_streak': self.cone_controller.consecutive_valid,
            'cone_phase': self.cone_transition.phase,
            'cone_distance_m': self.cone_transition.distance,
            'cone_speed_plan': (asdict(self.cone_controller.speed_plan)
                                if self.cone_controller.speed_plan else None),
            'cone_lidar': ({'command': self.cone_controller.lidar_command,
                            'clearance_m': (self.cone_controller.clear_margin
                                            if math.isfinite(self.cone_controller.clear_margin) else None),
                            'free_m': self.cone_controller.clear_free}
                           if self.cone_controller.lidar_command is not None else None),
            'cone_transition_reason': self.cone_transition.reason,
            'road_valid_streak': self.cone_transition.road_streak,
            'lane_aligned_streak': self.cone_transition.aligned_streak,
            'front_clearance_m': (front_clearance(self.scan) if math.isfinite(front_clearance(self.scan)) else None),
            'sensor_stamp_ns': self.sensor_stamp_ns,
            'command_sequence': self.sequence,
            'current_speed_mps': self.speed_mps,
            'target_speed_mps': speed,
            'steering_command': steering,
            'traffic': asdict(traffic) if traffic is not None else None,
            'traffic_target_height_ratio': self.traffic_config.traffic_target_height_ratio,
            'traffic_stop_command_ratio': (self.traffic_config.traffic_target_height_ratio
                                           - self.traffic_config.traffic_brake_lead_ratio),
            'result_ages_sec': {
                source: None if sample is None else now - sample.received_at
                for source, sample in self.engine.samples.items()
            },
        }
        self.status_publisher.publish(String(data=json.dumps(status, allow_nan=False)))
        state = (decision.mode, decision.reason)
        if state != self.last_state:
            self.get_logger().info(f'{decision.mode.value}: {decision.reason}')
            self.last_state = state


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = HanyangAutonomy()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
