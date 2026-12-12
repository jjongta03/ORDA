import math
import unittest

from hanyang_autonomy.fast.steer_yaw import steering_yaw


class SteeringYawTest(unittest.TestCase):
    def test_straight_is_zero(self):
        self.assertEqual(steering_yaw(0.0, 1.0), 0.0)

    def test_sign_follows_steering(self):
        self.assertGreater(steering_yaw(50.0, 1.0), 0.0)     # right
        self.assertLess(steering_yaw(-50.0, 1.0), 0.0)       # left

    def test_full_lock_value(self):
        # 1 m at full right lock: tan(0.55) / 2.5 * 0.5
        self.assertAlmostEqual(steering_yaw(100.0, 1.0), math.tan(0.55) / 2.5 * 0.5)

    def test_clamped_and_no_reverse_distance(self):
        self.assertEqual(steering_yaw(300.0, 1.0), steering_yaw(100.0, 1.0))
        self.assertEqual(steering_yaw(50.0, -1.0), 0.0)


if __name__ == '__main__':
    unittest.main()
