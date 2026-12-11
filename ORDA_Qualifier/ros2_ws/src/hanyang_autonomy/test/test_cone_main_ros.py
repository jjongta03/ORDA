import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import unittest

try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image,LaserScan
    from std_msgs.msg import Float32,String
    from std_srvs.srv import SetBool
    from orda_interfaces.msg import OrdaDriveCommand
except ImportError:
    rclpy=None

from hanyang_autonomy.cone_preview import demo_scan


@unittest.skipIf(rclpy is None,'Requires sourced ROS build')
class MainConeRosTests(unittest.TestCase):
    def test_observations_main_arming_motion_and_stop(self):
        self.exercise_profile(False)

    def test_simulator_dynamics_sends_full_target_and_keeps_stop_guards(self):
        self.exercise_profile(True)

    def test_virtual_lane_main_full_target_single_publisher_and_stop_guards(self):
        self.exercise_profile(True,True)

    def exercise_profile(self,simulator_dynamics,virtual_lane=False):
        self.assertNotEqual(os.environ.get('ROS_DOMAIN_ID','0'),'42')
        rclpy.init()
        node=Node('main_cone_probe')
        statuses,commands=[],[]
        node.create_subscription(String,'/autonomy/main/status',lambda m:statuses.append(json.loads(m.data)),100)
        node.create_subscription(OrdaDriveCommand,'/orda/vehicle/command',commands.append,100)
        image_pub=node.create_publisher(Image,'/orda/camera/front/image_raw',1)
        scan_pub=node.create_publisher(LaserScan,'/orda/scan',1)
        speed_pub=node.create_publisher(Float32,'/orda/vehicle/speed',1)
        client=node.create_client(SetBool,'/autonomy/main/enable_cone_test')
        with tempfile.TemporaryDirectory(prefix='orda-cone-main-test-') as folder:
            params=Path(folder)/'test.yaml'
            extra=('    cone_use_simulator_dynamics: true\n    max_speed_mps: 0.1\n'
                   '    max_acceleration_mps2: 0.01\n    curve_speed_reduction: 1.0\n'
                   if simulator_dynamics else '')
            if virtual_lane:extra+='    cone_virtual_lane_enabled: true\n'
            params.write_text('hanyang_autonomy:\n  ros__parameters:\n    cone_input_mode: observations\n    cone_test_mode: true\n'+extra)
            with (Path(folder)/'ros.log').open('w+') as log:
                child=subprocess.Popen(['ros2','launch','hanyang_autonomy','participant.launch.py',f'params_file:={params}',
                                        'enable_lane:=false','enable_object_detection:=false','enable_perception_judge:=false'],
                                       stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                origin=time.monotonic()
                def pump(seconds,obstacle=False,send=True):
                    deadline=time.monotonic()+seconds
                    while time.monotonic()<deadline:
                        self.assertIsNone(child.poll())
                        if send:
                            stamp=20*10**9+round((time.monotonic()-origin)*10**9)
                            image,scan=Image(),LaserScan()
                            for msg in (image,scan):
                                msg.header.stamp.sec=stamp//10**9
                                msg.header.stamp.nanosec=stamp%10**9
                            data=demo_scan('straight')
                            scan.angle_min=data['angle_min']
                            scan.angle_increment=data['angle_increment']
                            scan.range_min,scan.range_max=.15,35.
                            scan.ranges=data['ranges']
                            if obstacle:
                                scan.ranges[60]=.7
                            image_pub.publish(image)
                            scan_pub.publish(scan)
                            speed_pub.publish(Float32(data=0.))
                        until=time.monotonic()+.05
                        while time.monotonic()<until:
                            rclpy.spin_once(node,timeout_sec=.005)
                try:
                    deadline=time.monotonic()+12
                    while not client.service_is_ready() or not statuses:
                        self.assertLess(time.monotonic(),deadline)
                        pump(.1)
                    pump(.8)
                    self.assertEqual(commands[-1].target_speed_mps,0.)
                    self.assertFalse(statuses[-1]['cone_test_armed'])
                    future=client.call_async(SetBool.Request(data=True))
                    rclpy.spin_until_future_complete(node,future,timeout_sec=2)
                    self.assertTrue(future.result().success,future.result().message)
                    pump(.8)
                    self.assertTrue(statuses[-1]['cone_test_armed'])
                    self.assertGreater(commands[-1].target_speed_mps,0.)
                    if simulator_dynamics:
                        self.assertAlmostEqual(commands[-1].target_speed_mps,80/3.6,places=4)
                        self.assertTrue(statuses[-1]['cone_use_simulator_dynamics'])
                        if virtual_lane:
                            self.assertTrue(statuses[-1]['cone_virtual_lane']['valid'])
                    else:
                        self.assertLessEqual(commands[-1].target_speed_mps,.6)
                    self.assertEqual(node.count_publishers('/orda/vehicle/command'),1)
                    pump(.3,obstacle=True)
                    self.assertEqual(commands[-1].target_speed_mps,0.)
                    self.assertEqual(statuses[-1]['reason'],'cone_test_front_obstacle')
                    self.assertFalse(statuses[-1]['cone_test_armed'])
                    pump(.7,send=False)
                    self.assertEqual(commands[-1].target_speed_mps,0.)
                finally:
                    if child.poll() is None:
                        os.killpg(child.pid,signal.SIGINT)
                        try:
                            child.wait(timeout=5)
                        except subprocess.TimeoutExpired:
                            os.killpg(child.pid,signal.SIGKILL)
                            child.wait()
                    node.destroy_node()
                    rclpy.shutdown()


if __name__=='__main__':
    unittest.main()
