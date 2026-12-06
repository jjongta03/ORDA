"""Measure the road-entry scene; never publish lane steering or vehicle commands."""
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from .road_detection import ROAD_TOPIC,RoadDetector,road_payload
from .processing_gate import ProcessingGate
from .protocol import STATUS_TOPIC

class RoadObserver(Node):
    def __init__(self):
        super().__init__('road_observer')
        self.publisher=self.create_publisher(String,ROAD_TOPIC,1)
        self.last_stamp=-1;self.last_processed=-1.
        self.detector=RoadDetector()
        self.processing=ProcessingGate('road',
            bool(self.declare_parameter('stage_aware_processing',False).value),
            float(self.declare_parameter('standby_processing_hz',1.0).value))
        if self.processing.enabled:
            self.create_subscription(String,STATUS_TOPIC,
                lambda msg:self.processing.observe(msg.data,time.monotonic()),1)
        # The official endpoint offers reliable images. Retain only the latest
        # complete frame instead of losing large fragmented best-effort frames.
        self.create_subscription(Image,'/orda/camera/front/image_raw',self.on_image,
                                 QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE))

    def on_image(self,msg):
        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        now=time.monotonic()
        if stamp < self.last_stamp-10**9:
            self.last_stamp=-1;self.processing.reset()
        if stamp<=self.last_stamp or not self.processing.allow(now):return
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
