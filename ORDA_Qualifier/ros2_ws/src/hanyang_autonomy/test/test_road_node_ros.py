"""The cone road-entry observer must not own the next team's steering topic."""
import json,os,signal,subprocess,tempfile,time,unittest
from pathlib import Path
try:
    import cv2,rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
except ImportError:rclpy=None
from hanyang_autonomy.road_detection import ROAD_TOPIC

@unittest.skipIf(rclpy is None,'Requires ROS build')
class RoadNodeRosTests(unittest.TestCase):
    def test_entry_observer_emits_measurements_and_no_driving_topics(self):
        self.assertNotEqual(os.environ.get('ROS_DOMAIN_ID','0'),'42')
        rclpy.init();node=Node('road_entry_topic_probe');received=[]
        pub=node.create_publisher(Image,'/orda/camera/front/image_raw',1)
        node.create_subscription(String,ROAD_TOPIC,lambda m:received.append(json.loads(m.data)),100)
        rgb=cv2.cvtColor(cv2.imread(str(Path(__file__).parent/'data/merge_width_0.png')),cv2.COLOR_BGR2RGB)
        with tempfile.TemporaryDirectory() as folder:
            with (Path(folder)/'ros.log').open('w') as log:
                child=subprocess.Popen(['ros2','run','hanyang_autonomy','road_observer'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                try:
                    deadline=time.monotonic()+10
                    while not received:
                        self.assertIsNone(child.poll());self.assertLess(time.monotonic(),deadline)
                        msg=Image();stamp=10**10+round(time.monotonic()*10**9)
                        msg.header.stamp.sec=stamp//10**9;msg.header.stamp.nanosec=stamp%10**9
                        msg.height=360;msg.width=640;msg.step=1920;msg.encoding='rgb8';msg.data=rgb.tobytes()
                        pub.publish(msg)
                        until=time.monotonic()+.1
                        while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.01)
                    self.assertTrue(received[-1]['valid'])
                    self.assertEqual(node.count_publishers('/autonomy/lane/result'),0)
                    self.assertEqual(node.count_publishers('/orda/vehicle/command'),0)
                finally:
                    if child.poll() is None:
                        os.killpg(child.pid,signal.SIGINT)
                        try:child.wait(timeout=5)
                        except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
                    node.destroy_node();rclpy.shutdown()
