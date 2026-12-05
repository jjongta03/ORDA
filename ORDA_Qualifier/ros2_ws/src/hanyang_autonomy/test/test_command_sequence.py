import unittest
from hanyang_autonomy.protocol import next_command_sequence

class CommandSequenceTests(unittest.TestCase):
    def test_repeated_sensor_acquisition_has_strictly_increasing_commands(self):
        previous=0;values=[]
        for _ in range(20):
            previous=next_command_sequence(previous,100*10**9);values.append(previous)
        self.assertEqual(values,sorted(set(values)))
    def test_new_sensor_after_process_restart_exceeds_old_process_sequence(self):
        previous=100*10**9+20
        restarted=next_command_sequence(0,100*10**9+50_000_000)
        self.assertGreater(restarted,previous)
        self.assertLess(restarted,2**64)
    def test_invalid_sequence_cannot_wrap(self):
        for previous,stamp in ((-1,0),(True,0),(0,-1),(2**64-1,0)):
            with self.assertRaises(ValueError):next_command_sequence(previous,stamp)
