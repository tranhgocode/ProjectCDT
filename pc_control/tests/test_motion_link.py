import sys
import unittest
from pathlib import Path

import numpy as np


PC_CONTROL_PATH = str(Path(__file__).resolve().parents[1])
if PC_CONTROL_PATH not in sys.path:
    sys.path.insert(0, PC_CONTROL_PATH)

from ui.motion_link import MIN_INTERVAL_SECONDS, MotionLink  # noqa: E402


class ManualClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


class RecordingLink:
    def __init__(self):
        self.sent = []

    def send_angles(self, angles):
        self.sent.append(np.array(angles, dtype=float).copy())


TARGET_A = [0.1, -0.2, 0.3]
TARGET_B = [0.2, -0.1, 0.25]
TARGET_C = [0.3, 0.0, 0.2]


class MotionLinkTests(unittest.TestCase):
    def setUp(self):
        self.clock = ManualClock()
        self.link = RecordingLink()

    def test_submit_without_a_link_is_a_no_op(self):
        motion_link = MotionLink(clock=self.clock)

        self.assertFalse(motion_link.submit(TARGET_A))
        self.assertFalse(motion_link.connected)
        self.assertEqual(self.link.sent, [])

    def test_the_first_submit_sends_immediately(self):
        motion_link = MotionLink(clock=self.clock)
        motion_link.attach(self.link)

        self.assertTrue(motion_link.submit(TARGET_A))

        self.assertEqual(len(self.link.sent), 1)
        np.testing.assert_allclose(self.link.sent[0], TARGET_A)

    def test_rapid_submits_are_throttled_and_flush_releases_the_last_target(self):
        motion_link = MotionLink(clock=self.clock)
        motion_link.attach(self.link)

        self.assertTrue(motion_link.submit(TARGET_A))  # t=0
        self.clock.advance(0.01)
        self.assertFalse(motion_link.submit(TARGET_B))  # staged, not sent
        self.clock.advance(0.04)  # t=0.05, inside the interval
        self.assertFalse(motion_link.flush())
        self.assertEqual(len(self.link.sent), 1)

        self.clock.advance(0.05)  # t=0.10, interval elapsed
        self.assertTrue(motion_link.flush())

        self.assertEqual(len(self.link.sent), 2)
        np.testing.assert_allclose(self.link.sent[-1], TARGET_B)

    def test_pending_keeps_only_the_newest_target(self):
        motion_link = MotionLink(clock=self.clock)
        motion_link.attach(self.link)

        self.assertTrue(motion_link.submit(TARGET_A))
        self.clock.advance(0.01)
        motion_link.submit(TARGET_B)
        motion_link.submit(TARGET_C)

        self.clock.advance(MIN_INTERVAL_SECONDS)
        self.assertTrue(motion_link.flush())

        self.assertEqual(len(self.link.sent), 2)
        np.testing.assert_allclose(self.link.sent[-1], TARGET_C)

    def test_identical_consecutive_targets_are_deduplicated(self):
        motion_link = MotionLink(clock=self.clock)
        motion_link.attach(self.link)

        self.assertTrue(motion_link.submit(TARGET_A))
        self.clock.advance(MIN_INTERVAL_SECONDS)
        self.assertFalse(motion_link.submit(TARGET_A))

        self.assertEqual(len(self.link.sent), 1)

    def test_detach_drops_the_link_and_the_pending_target(self):
        motion_link = MotionLink(clock=self.clock)
        motion_link.attach(self.link)
        self.assertTrue(motion_link.submit(TARGET_A))
        self.clock.advance(0.01)
        motion_link.submit(TARGET_B)

        motion_link.detach()

        self.clock.advance(MIN_INTERVAL_SECONDS)
        self.assertFalse(motion_link.flush())
        self.assertFalse(motion_link.submit(TARGET_C))
        self.assertEqual(len(self.link.sent), 1)

    def test_reattaching_the_same_link_preserves_throttle_state(self):
        motion_link = MotionLink(clock=self.clock)
        motion_link.attach(self.link)
        self.assertTrue(motion_link.submit(TARGET_A))

        motion_link.attach(self.link)  # same object: state must survive
        self.clock.advance(MIN_INTERVAL_SECONDS)
        self.assertFalse(motion_link.submit(TARGET_A))

        self.assertEqual(len(self.link.sent), 1)

    def test_sixty_events_per_second_produce_at_most_ten_frames(self):
        motion_link = MotionLink(clock=self.clock)
        motion_link.attach(self.link)
        dt = 1 / 60

        for index in range(60):  # one slider-like event per frame for 1 s
            motion_link.submit([index * 0.001, 0.0, 0.0])
            motion_link.flush()
            self.clock.advance(dt)

        self.assertLessEqual(
            len(self.link.sent), 11, "10 Hz ceiling plus the initial frame"
        )

        self.clock.advance(MIN_INTERVAL_SECONDS)
        self.assertTrue(motion_link.flush())
        self.assertLessEqual(len(self.link.sent), 11)
        np.testing.assert_allclose(
            self.link.sent[-1], [59 * 0.001, 0.0, 0.0],
            err_msg="the trailing flush must deliver the newest target",
        )


if __name__ == "__main__":
    unittest.main()
