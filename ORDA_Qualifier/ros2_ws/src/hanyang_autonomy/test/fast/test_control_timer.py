"""Production command timer must survive ROS-clock jumps without retiming sensors."""
import time
import unittest

try:
    import rclpy
    from rclpy.clock import ClockType
    from rclpy.time import Time
    from sensor_msgs.msg import Image, LaserScan
    from std_msgs.msg import Float32
    from hanyang_autonomy.main_node import HanyangAutonomy
    from hanyang_autonomy.fast.fast_main import FastAutonomy
except ImportError:
    rclpy = None

from hanyang_autonomy.protocol import DrivingResult, PerceptionResult


@unittest.skipIf(rclpy is None, 'Requires sourced ROS build')
class ControlTimerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init(args=[])

    @classmethod
    def tearDownClass(cls):
        rclpy.try_shutdown()

    def test_both_main_classes_use_the_configured_rate_on_a_separate_steady_clock(self):
        for node_type in (HanyangAutonomy, FastAutonomy):
            with self.subTest(node_type=node_type.__name__):
                node = node_type()
                try:
                    self.assertEqual(node.control_timer.clock.clock_type, ClockType.STEADY_TIME)
                    self.assertEqual(node.control_timer.timer_period_ns,
                                     round(1e9 / node.config.control_rate_hz))
                    self.assertIsNot(node.control_clock, node.get_clock())
                    self.assertFalse(node.get_parameter('use_sim_time').value)
                finally:
                    node.destroy_node()

    def test_clock_jumps_keep_commands_fresh_and_sensor_loss_still_stops(self):
        node = HanyangAutonomy()
        clock = node.get_clock()
        self.addCleanup(node.destroy_node)
        self.addCleanup(clock._set_ros_time_is_active, False)
        captured = []
        class Capture:
            def publish(self, msg):
                captured.append((time.monotonic(), msg, node.sensor_stamp_ns))
        node.publisher = Capture()
        origin = time.monotonic()

        def spin_for(seconds, feed=True):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                if feed:
                    ns = 30 * 10**9 + round((time.monotonic() - origin) * 1e9)
                    image, scan = Image(), LaserScan()
                    for msg in (image, scan):
                        msg.header.stamp.sec = ns // 10**9
                        msg.header.stamp.nanosec = ns % 10**9
                    node.on_image(image)
                    node.on_scan(scan)
                    node.on_speed(Float32(data=0.0))
                    now = time.monotonic()
                    node.engine.update('lane', DrivingResult(ns, True, -5., .9), now, ns)
                    node.engine.update('perception', PerceptionResult(ns, True, True, False, 'green'), now, ns)
                rclpy.spin_once(node, timeout_sec=.005)

        spin_for(.3)
        for seconds in (1000, 500):
            # Override this node's ROS clock only; never change the OS clock.
            clock.set_ros_time_override(Time(seconds=seconds, clock_type=ClockType.ROS_TIME))
            clock._set_ros_time_is_active(True)
            before = len(captured)
            spin_for(.3)
            self.assertGreaterEqual(len(captured) - before, 3)
        self.assertTrue(captured)
        # The unchanged acceleration limiter starts its first command at zero.
        self.assertTrue(all(msg.target_speed_mps > 0 for _, msg, _ in captured[1:]))
        self.assertLess(max(b[0] - a[0] for a, b in zip(captured, captured[1:])), .2)
        for _, msg, sensor_ns in captured:
            self.assertEqual(msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec, sensor_ns)
        self.assertTrue(all(b[1].sequence > a[1].sequence for a, b in zip(captured, captured[1:])))
        final_sensor_stamp = node.sensor_stamp_ns
        spin_for(.75, feed=False)
        self.assertTrue(all(msg.target_speed_mps == 0 for _, msg, _ in captured[-3:]))
        self.assertEqual(node.sensor_stamp_ns, final_sensor_stamp)
        self.assertEqual(captured[-1][1].header.stamp.sec * 10**9 +
                         captured[-1][1].header.stamp.nanosec, final_sensor_stamp)
