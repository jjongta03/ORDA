"""ONNX CPU tuning must not change the legacy YOLO thread parameter."""
import unittest

try:
    import cv2
    import rclpy
    from hanyang_autonomy.fast.onnx_detection import OnnxObjectDetection
except ImportError:
    rclpy = None


@unittest.skipIf(rclpy is None, 'Requires sourced ROS build')
class OnnxThreadsTest(unittest.TestCase):
    def check_budget(self, args, expected):
        rclpy.init(args=['--ros-args', *args])
        node = None
        try:
            node = OnnxObjectDetection()
            self.assertEqual(node.threads, expected)
            self.assertEqual(node.get_parameter('torch_threads').value, 1)
            self.assertEqual(cv2.getNumThreads(), expected)
            self.assertEqual(node.max_frame_age, .4)
            self.assertEqual((node.detector.height, node.detector.width), (384, 640))
        finally:
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()

    def test_legacy_budget_remains_the_fallback(self):
        self.check_budget(['-p', 'torch_threads:=1'], 1)

    def test_onnx_budget_can_change_independently(self):
        self.check_budget(['-p', 'torch_threads:=1', '-p', 'onnx_threads:=3'], 3)
