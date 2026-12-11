import math
import unittest
from hanyang_autonomy.fast.zone_speed import ZoneCruise


class ZoneSpeedTest(unittest.TestCase):
    def setUp(self):
        self.p=ZoneCruise(15.,18.)
        self.good=dict(active=True,state='PASSING',offset=.7,target=.7,correction=0.,
            lateral_m=.7,heading_rad=.02,steering=10.,confidence=1.,limit_reason=None)

    def step(self, t, **kw):
        return self.p.update(round(t*1e9),**(self.good|kw))

    def test_distinct_steady_observations_enable_cruise(self):
        self.assertEqual(self.step(1.),15.)
        self.assertEqual(self.step(1.1),15.)
        self.assertEqual(self.step(1.2),18.)

    def test_large_swing_return_heading_and_obstacle_retain_base(self):
        for kw in (dict(target=3.3),dict(state='RETURN'),dict(state='AVOID_OUT'),
                   dict(heading_rad=.4),dict(steering=80.),dict(confidence=.2),
                   dict(limit_reason='obstacle_immediately_ahead'),dict(active=False),
                   dict(lateral_m=-2.),dict(heading_rad=math.nan)):
            with self.subTest(kw=kw):
                self.p.reset()
                for t in (1.,1.1,1.2): self.assertEqual(self.step(t,**kw),15.)

    def test_guard_resets_immediately_and_must_reconfirm(self):
        self.step(1.);self.step(1.1)
        self.assertEqual(self.step(1.2),18.)
        self.assertEqual(self.step(1.3,steering=80.),15.)
        self.assertEqual(self.step(1.4),15.)

    def test_duplicate_backward_or_stale_frames_do_not_enable_cruise(self):
        self.step(1.)
        for t in (1.,.9,2.,2.1): self.assertEqual(self.step(t),15.)

    def test_disabled_setting_preserves_original_cap(self):
        self.p=ZoneCruise(15.,0.)
        for t in (1.,1.1,1.2): self.assertEqual(self.step(t),15.)

    def test_settled_large_offset_can_use_intermediate_speed(self):
        for t in (1.,1.1,1.2):
            cap=self.step(t,offset=3.,target=3.,lateral_m=3.,heading_rad=.2,steering=50.)
        self.assertEqual(cap,16.)
