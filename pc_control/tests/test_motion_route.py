import sys
import unittest
from pathlib import Path

import numpy as np


PC_CONTROL_PATH = str(Path(__file__).resolve().parents[1])
if PC_CONTROL_PATH not in sys.path:
    sys.path.insert(0, PC_CONTROL_PATH)

from robot.kinematics import inverse_kinematics_optimized  # noqa: E402
from robot.motion_controller import validate_motion_path  # noqa: E402
from robot.motion_route import plan_automatic_route  # noqa: E402
from control_state import validate_simulation_pose  # noqa: E402


HOME = np.radians([0.0, 0.86, -14.76, 0.0])
GROUND_TARGETS = (
    (1.0, 0.0, 1.0),
    (-1.0, 0.0, 1.0),
    (-1.0, 0.0, -1.0),
    (1.0, 0.0, -1.0),
    (0.0, 0.0, 0.0),
)


class AutomaticMotionRouteTests(unittest.TestCase):
    def test_home_to_fixed_ground_targets_uses_sample_safe_legs(self):
        for target in GROUND_TARGETS:
            with self.subTest(target=target):
                destination = np.array(inverse_kinematics_optimized(target, HOME))
                route = plan_automatic_route(HOME, destination)
                expected_end = validate_simulation_pose(destination).angles_radians

                self.assertTrue(route.valid, route.error)
                self.assertEqual(route.kind, "raised-clearance")
                previous = HOME.copy()
                for leg in route.legs:
                    result = validate_motion_path(
                        previous,
                        leg.target_radians,
                        motor1_then_arm=leg.motor1_then_arm,
                    )
                    self.assertTrue(result.valid, result.error)
                    previous = np.array(leg.target_radians)
                np.testing.assert_allclose(previous, expected_end, atol=1e-10)

    def test_already_safe_direct_path_uses_one_leg(self):
        start = np.radians([0.0, 0.0, 0.0, 0.0])
        destination = np.radians([30.0, 30.0, -30.0, 0.0])

        route = plan_automatic_route(start, destination)

        self.assertTrue(route.valid, route.error)
        self.assertEqual(route.kind, "direct")
        self.assertEqual(len(route.legs), 1)
        self.assertTrue(route.legs[0].motor1_then_arm)
        np.testing.assert_allclose(route.legs[0].target_radians, destination)

    def test_fallback_rotates_motor1_then_lifts_sets_high_pose_and_lowers(self):
        destination = np.array(inverse_kinematics_optimized((1.0, 0.0, 1.0), HOME))

        route = plan_automatic_route(HOME, destination)

        self.assertTrue(route.valid, route.error)
        self.assertEqual(route.kind, "raised-clearance")
        self.assertEqual(len(route.legs), 4)
        motor1_leg, raised, high, lowered = route.legs
        np.testing.assert_allclose(motor1_leg.target_radians[1:], HOME[1:])
        self.assertAlmostEqual(motor1_leg.target_radians[0], destination[0])
        self.assertAlmostEqual(np.degrees(raised.target_radians[1]), 90.0)
        np.testing.assert_allclose(high.target_radians[2:], destination[2:])
        np.testing.assert_allclose(lowered.target_radians, destination)

    def test_invalid_target_pose_is_rejected_without_waypoints(self):
        invalid = np.radians([0.0, 91.0, 0.0, 0.0])

        route = plan_automatic_route(HOME, invalid)

        self.assertFalse(route.valid)
        self.assertEqual(route.legs, ())
        self.assertIn("end pose", route.error.lower())


if __name__ == "__main__":
    unittest.main()
