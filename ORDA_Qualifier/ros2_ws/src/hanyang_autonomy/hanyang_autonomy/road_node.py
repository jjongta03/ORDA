"""Measure the road-entry scene; never publish lane steering or vehicle commands."""
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from .road_detection import ROAD_TOPIC,RoadDetector,road_payload

class RoadObserver(Node):
    def __init__(self):
        super().__init__('road_observer')
        self.publisher=self.create_publisher(String,ROAD_TOPIC,1)
        self.last_stamp=-1;self.last_processed=-1.
        self.detector=RoadDetector()
        self.create_subscription(Image,'/orda/camera/front/image_raw',self.on_image,qos_profile_sensor_data)

    def on_image(self,msg):
        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        now=time.monotonic()
        if stamp<=self.last_stamp or now-self.last_processed<.08:return
        self.last_stamp=stamp;self.last_processed=now
        if msg.encoding!='rgb8' or (msg.height,msg.width)!=(360,640) or msg.step<1920:return
        try:
            rgb=np.frombuffer(bytes(msg.data),np.uint8).reshape(msg.height,msg.step)[:,:1920].reshape(360,640,3)
            self.publisher.publish(String(data=road_payload(self.detector.detect(rgb,stamp))))
        except (ValueError,TypeError,OverflowError):
            return  # No renewed timestamp for an image that was not processed.

def main(args=None):
    rclpy.init(args=args);node=RoadObserver()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
