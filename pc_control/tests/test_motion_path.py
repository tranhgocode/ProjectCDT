import math
import sys
import unittest
from pathlib import Path

import numpy as np


PC_CONTROL_PATH = str(Path(__file__).resolve().parents[1])
if PC_CONTROL_PATH not in sys.path:
    sys.path.insert(0, PC_CONTROL_PATH)

from control_state import SIMULATION_CONFIG, validate_simulation_pose  # noqa: E402
from robot.motion_controller import (  # noqa: E402
    interpolate_joint_pose,
    sample_joint_path,
    shortest_motor1_delta,
    validate_motion_path,
)


class MotionPathTests(unittest.TestCase):
    def test_valid_endpoints_are_rejected_when_intermediate_path_crosses_floor(self):
        start = np.radians([0.0, -88.75, -115.53, -120.63])
        end = np.radians([0.0, -6.85, 24.12, -17.31])
        self.assertTrue(validate_simulation_pose(start).valid)
        self.assertTrue(validate_simulation_pose(end).valid)

        result = validate_motion_path(start, end)

        self.assertFalse(result.valid)
        self.assertIn("ground", result.error.lower())
        self.assertIsNotNone(result.failing_sample_index)

    def test_motor1_crosses_zero_on_the_shortest_path_with_one_degree_samples(self):
        start = np.radians([359.0, 0.0, 0.0, 0.0])
        end = np.radians([1.0, 0.0, 0.0, 0.0])

        samples = sample_joint_path(start, end)
        motor1_steps = [
            abs(math.degrees(shortest_motor1_delta(a[0], b[0])))
            for a, b in zip(samples, samples[1:])
        ]

        self.assertEqual(len(samples), 3)
        self.assertTrue(all(step <= SIMULATION_CONFIG.sample_step_degrees for step in motor1_steps))
        self.assertAlmostEqual(math.degrees(samples[1][0]), 0.0, places=6)
        self.assertTrue(validate_motion_path(start, end).valid)

    def test_invalid_endpoint_is_reported_before_sampling(self):
        start = np.radians([0.0, 0.0, 0.0, 0.0])
        end = np.radians([0.0, 91.0, 0.0, 0.0])

        result = validate_motion_path(start, end)

        self.assertFalse(result.valid)
        self.assertIn("end pose", result.error.lower())
        self.assertEqual(result.sample_count, 0)

    def test_elevated_path_and_motor1_then_arm_phase_order(self):
        elevated_start = np.radians([0.0, 0.0, 0.0, 0.0])
        elevated_end = np.radians([45.0, 30.0, -30.0, 0.0])
        elevated = validate_motion_path(
            elevated_start, elevated_end, motor1_then_arm=True
        )
        self.assertTrue(elevated.valid, elevated.error)
        elevated_samples = sample_joint_path(
            elevated_start, elevated_end, motor1_then_arm=True
        )
        for start, end in zip(elevated_samples, elevated_samples[1:]):
            delta = end - start
            delta[0] = shortest_motor1_delta(start[0], end[0])
            self.assertLessEqual(
                max(abs(np.degrees(delta))),
                SIMULATION_CONFIG.sample_step_degrees + 1e-9,
            )

        home = np.radians([0.0, 0.86, -14.76, 0.0])
        ground = np.radians([45.0, 42.329, -106.275, -26.054])
        samples = sample_joint_path(home, ground, motor1_then_arm=True)
        base_sample_count = 46
        self.assertTrue(
            all(np.allclose(sample[1:], home[1:]) for sample in samples[:base_sample_count])
        )
        self.assertAlmostEqual(samples[base_sample_count - 1][0], ground[0])
        self.assertNotAlmostEqual(samples[base_sample_count][1], home[1])

        ground_path = validate_motion_path(home, ground, motor1_then_arm=True)
        self.assertFalse(ground_path.valid)
        self.assertIn("ground", ground_path.error.lower())

    def test_shared_interpolation_uses_one_fraction_for_every_joint(self):
        start = np.radians([350.0, 0.0, 0.0, 0.0])
        end = np.radians([10.0, 20.0, -40.0, 60.0])

        middle = interpolate_joint_pose(start, end, 0.5)

        self.assertAlmostEqual(math.degrees(middle[0]), 0.0, places=6)
        self.assertAlmostEqual(math.degrees(middle[1]), 10.0, places=6)
        self.assertAlmostEqual(math.degrees(middle[2]), -20.0, places=6)
        self.assertAlmostEqual(math.degrees(middle[3]), 30.0, places=6)

    def test_exact_segment_endpoints_do_not_round_past_joint_limit(self):
        start = np.radians([0.0, -80.0, -180.0, 0.0])
        end = np.radians([0.0, 90.0, -180.0, 0.0])
        self.assertTrue(validate_simulation_pose(start).valid)
        self.assertTrue(validate_simulation_pose(end).valid)

        path = validate_motion_path(start, end)
        first = interpolate_joint_pose(start, end, 0.0)
        last = interpolate_joint_pose(start, end, 1.0)

        self.assertTrue(path.valid, path.error)
        np.testing.assert_array_equal(first, start)
        np.testing.assert_array_equal(last, end)


if __name__ == "__main__":
    unittest.main()
