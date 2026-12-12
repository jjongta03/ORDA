import unittest

from hanyang_autonomy.fast.entry_tune import SightMemory


class SightMemoryTest(unittest.TestCase):
    def test_off_returns_current_view(self):
        m = SightMemory(0.0)
        self.assertEqual(m.update(((17.0, 0.0),), 0.0, 0.0), 17.0)
        self.assertEqual(m.update(((10.0, 0.0),), 1.6, 0.1), 10.0)
        self.assertIsNone(m.update((), 1.6, 0.2))

    def test_hidden_gate_is_remembered_minus_travel(self):
        m = SightMemory(0.5)
        m.update(((17.0, 0.0),), 0.0, 0.0)
        self.assertAlmostEqual(m.update(((10.0, 0.0),), 1.6, 0.1), 15.4)
        self.assertAlmostEqual(m.update((), 1.6, 0.2), 13.8)

    def test_memory_expires(self):
        m = SightMemory(0.3)
        m.update(((17.0, 0.0),), 0.0, 0.0)
        self.assertEqual(m.update(((6.0, 0.0),), 1.6, 0.4), 6.0)

    def test_farther_view_replaces(self):
        m = SightMemory(0.5)
        m.update(((10.0, 0.0),), 0.0, 0.0)
        self.assertEqual(m.update(((18.0, 0.0),), 1.0, 0.1), 18.0)


if __name__ == '__main__':
    unittest.main()
