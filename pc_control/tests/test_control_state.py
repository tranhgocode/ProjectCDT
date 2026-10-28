import math
import sys
import unittest
from pathlib import Path

import numpy as np


PC_CONTROL_PATH = str(Path(__file__).resolve().parents[1])
if PC_CONTROL_PATH not in sys.path:
    sys.path.insert(0, PC_CONTROL_PATH)

from control_state import SIMULATION_CONFIG, validate_simulation_pose  # noqa: E402


class SimulationPoseValidationTests(unittest.TestCase):
    def test_pose_with_tcp_above_ground_is_valid(self):
        result = validate_simulation_pose([0.0, 0.0, 0.0, 0.0])

        self.assertTrue(result.valid)
        self.assertIsNone(result.error)
        self.assertAlmostEqual(result.joint_positions[-1][1], 1.27)

    def test_pose_that_pushes_an_arm_link_below_ground_is_rejected(self):
        result = validate_simulation_pose(np.radians([0.0, -90.0, 0.0, 0.0]))

        self.assertFalse(result.valid)
        self.assertIn("ground", result.error.lower())

    def test_non_finite_and_wrong_shape_inputs_are_rejected_without_raising(self):
        for angles in (
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0],
            [math.nan, 0.0, 0.0, 0.0],
            [0.0, math.inf, 0.0, 0.0],
        ):
            with self.subTest(angles=angles):
                self.assertFalse(validate_simulation_pose(angles).valid)

    def test_motors234_obey_documented_simulation_limits(self):
        result = validate_simulation_pose(np.radians([0.0, 91.0, 0.0, 0.0]))

        self.assertFalse(result.valid)
        self.assertIn("Motor 2", result.error)
        self.assertEqual(SIMULATION_CONFIG.joint_limits_degrees[1], (-90.0, 90.0))
        self.assertEqual(SIMULATION_CONFIG.joint_limits_degrees[2], (-180.0, 180.0))
        self.assertEqual(SIMULATION_CONFIG.joint_limits_degrees[3], (-180.0, 180.0))

    def test_motor1_is_cyclic_and_configuration_is_simulation_only(self):
        result = validate_simulation_pose(np.radians([-90.0, 0.0, 0.0, 0.0]))

        self.assertTrue(result.valid)
        self.assertAlmostEqual(result.angles_radians[0], 3 * math.pi / 2)
        self.assertEqual(SIMULATION_CONFIG.sample_step_degrees, 1.0)
        self.assertEqual(SIMULATION_CONFIG.floor_tolerance, 1e-3)
        self.assertIn("not mechanical", SIMULATION_CONFIG.scope.lower())


if __name__ == "__main__":
    unittest.main()
