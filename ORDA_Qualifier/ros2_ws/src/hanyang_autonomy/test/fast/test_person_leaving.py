"""fast_lane.people_leaving: release a close LiDAR hold only for people crossing out of the path."""
import unittest
from types import SimpleNamespace

try:
    from hanyang_autonomy.fast.fast_lane import FastLaneNode as Node
except Exception:  # rclpy missing outside ROS
    Node = None


def stub(people, speed=12.0):
    return SimpleNamespace(people=people, person_match_m=4.0, speed_mps=speed, person_release_band_m=2.0)


@unittest.skipIf(Node is None, 'needs rclpy')
class PeopleLeaving(unittest.TestCase):
    def leaving(self, people, z=7.0, speed=12.0):
        return Node.people_leaving(stub(people, speed), z)

    def test_runner_crossing_out(self):
        self.assertTrue(self.leaving([(7.0, 0.2, -5.9, 8)]))

    def test_runner_coming_in(self):
        self.assertFalse(self.leaving([(7.0, 3.0, -5.9, 8)]))

    def test_standing_person(self):
        self.assertFalse(self.leaving([(7.0, -2.5, 0.3, 8)]))

    def test_short_track(self):
        self.assertFalse(self.leaving([(7.0, 0.2, -5.9, 2)]))

    def test_no_match(self):
        self.assertFalse(self.leaving([(15.0, 0.2, -5.9, 8)]))


if __name__ == '__main__':
    unittest.main()
