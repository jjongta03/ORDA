import math
import unittest

from hanyang_autonomy.fast.steer_yaw import steering_yaw, yaw_guard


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


class YawGuardTest(unittest.TestCase):
    def test_off_and_inside_limit(self):
        self.assertEqual(yaw_guard(-0.6, 0.0, 300.0), 0.0)
        self.assertEqual(yaw_guard(-0.3, 0.38, 300.0), 0.0)
        self.assertEqual(yaw_guard(0.3, 0.38, 300.0), 0.0)

    def test_yawed_right_steers_left(self):
        # failed bypass: slope -0.53 (car heading right) -> steer left by 300 * 0.15
        self.assertAlmostEqual(yaw_guard(-0.53, 0.38, 300.0), -45.0)

    def test_yawed_left_steers_right(self):
        self.assertAlmostEqual(yaw_guard(0.48, 0.38, 300.0), 30.0)


if __name__ == '__main__':
    unittest.main()
