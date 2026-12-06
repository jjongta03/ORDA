import threading
import unittest

from hanyang_autonomy.latest_frame import LatestFrame


class LatestFrameTests(unittest.TestCase):
    def test_busy_inference_keeps_only_newest_pending_frame(self):
        queue = LatestFrame()
        queue.put('first', 10**9, 1.)
        first = queue.take()
        for i in range(1, 31):
            queue.put(i, 10**9 + i * 10**7, 1. + i * .01)
        newest = queue.take()
        self.assertEqual(newest.message, 30)
        self.assertEqual(queue.replaced, 29)
        self.assertTrue(queue.fresh(first, 1.3, .4))
        self.assertFalse(queue.put('duplicate', newest.stamp_ns, 2.))

    def test_old_result_expires_by_either_wall_time_or_sensor_time(self):
        queue = LatestFrame()
        queue.put('frame', 10**9, 1.)
        frame = queue.take()
        self.assertFalse(queue.fresh(frame, 1.401, .4))
        queue.put('new sensor time', 15 * 10**8, 1.1)
        self.assertFalse(queue.fresh(frame, 1.1, .4))
        self.assertEqual(frame.stamp_ns, 10**9)

    def test_shutdown_wakes_blocked_worker_and_rejects_publish(self):
        queue = LatestFrame()
        queue.put('frame', 10**9, 1.)
        frame = queue.take()
        received = []
        worker = threading.Thread(target=lambda: received.append(queue.take()))
        worker.start()
        queue.close()
        worker.join(1.)
        self.assertFalse(worker.is_alive())
        self.assertEqual(received, [None])
        self.assertFalse(queue.fresh(frame, 1.1, .4))
        self.assertFalse(queue.put('late', 2 * 10**9, 1.1))
