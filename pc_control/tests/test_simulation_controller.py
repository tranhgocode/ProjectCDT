import math
import sys
import unittest
from pathlib import Path

import numpy as np


PC_CONTROL_PATH = str(Path(__file__).resolve().parents[1])
if PC_CONTROL_PATH not in sys.path:
    sys.path.insert(0, PC_CONTROL_PATH)

from control_state import validate_simulation_pose  # noqa: E402
from robot.kinematics import inverse_kinematics_optimized  # noqa: E402
from robot.motion_controller import sample_joint_path  # noqa: E402
from simulation_controller import SimulationController  # noqa: E402


HOME = np.radians([0.0, 0.86, -14.76, 0.0])


class SimulationControllerTests(unittest.TestCase):
    def test_equal_elapsed_time_matches_at_30_and_60_frames_per_second(self):
        start = np.zeros(4)
        target = np.radians([90.0, 30.0, -30.0, 0.0])
        at_30 = SimulationController(start)
        at_60 = SimulationController(start)
        self.assertTrue(at_30.set_manual_target(target).accepted)
        self.assertTrue(at_60.set_manual_target(target).accepted)

        for _ in range(30):
            at_30.update(1 / 30)
        for _ in range(60):
            at_60.update(1 / 60)

        np.testing.assert_allclose(at_30.q_current, target, atol=1e-10)
        np.testing.assert_allclose(at_60.q_current, target, atol=1e-10)
        np.testing.assert_allclose(at_30.q_current, at_60.q_current, atol=1e-10)

    def test_manual_updates_replace_the_pending_target_without_a_queue(self):
        start = np.radians([0.0, 0.0, -30.0, 0.0])
        controller = SimulationController(start)
        self.assertTrue(controller.set_manual_joint(1, math.radians(30)).accepted)
        controller.update(0.2)
        self.assertTrue(controller.set_manual_joint(1, 0.0).accepted)

        controller.update(0.1)

        self.assertAlmostEqual(math.degrees(controller.q_current[1]), 9.0, places=6)
        self.assertAlmostEqual(math.degrees(controller.q_target[1]), 0.0, places=6)

    def test_auto_manual_arbitration_requires_stop_before_source_change(self):
        controller = SimulationController(HOME)
        target = np.array(inverse_kinematics_optimized((1.0, 0.0, 1.0), HOME))
        self.assertTrue(controller.move_automatic(target, source="target").accepted)
        current = controller.q_current

        manual = controller.set_manual_joint(1, math.radians(10.0))
        another_auto = controller.move_automatic(HOME, source="home")

        self.assertFalse(manual.accepted)
        self.assertFalse(another_auto.accepted)
        self.assertEqual(controller.source, "target")
        np.testing.assert_array_equal(controller.q_current, current)

        controller.stop()
        self.assertTrue(controller.set_manual_joint(1, math.radians(10.0)).accepted)
        self.assertEqual(controller.source, "manual")

    def test_stop_and_focus_loss_hold_current_pose_without_resuming(self):
        start = np.radians([0.0, 0.0, -60.0, 60.0])
        controller = SimulationController(start)
        self.assertTrue(controller.set_manual_joint(1, math.radians(60.0)).accepted)
        controller.update(0.2)
        held_stop = controller.q_current

        controller.stop()
        controller.update(2.0)
        np.testing.assert_array_equal(controller.q_current, held_stop)

        self.assertTrue(controller.set_manual_joint(1, math.radians(30.0)).accepted)
        controller.update(0.05)
        held_focus = controller.q_current
        controller.on_focus_lost()
        controller.update(2.0)

        np.testing.assert_array_equal(controller.q_current, held_focus)
        np.testing.assert_array_equal(controller.q_target, held_focus)
        self.assertFalse(controller.is_moving)
        self.assertIsNone(controller.source)

    def test_manual_motion_matches_the_prevalidated_shared_interpolation(self):
        start = np.zeros(4)
        target = np.radians([30.0, 30.0, -30.0, 0.0])
        expected = sample_joint_path(start, target)
        controller = SimulationController(start)
        self.assertTrue(controller.set_manual_target(target).accepted)

        actual = [controller.q_current]
        for _ in range(len(expected) - 1):
            actual.append(controller.update(1 / 90.0))

        self.assertEqual(len(actual), len(expected))
        for got, wanted in zip(actual, expected):
            np.testing.assert_allclose(got, wanted, atol=1e-10)

    def test_safe_route_ground_target_reaches_exact_ik_endpoint(self):
        controller = SimulationController(HOME)
        target = np.array(inverse_kinematics_optimized((1.0, 0.0, 1.0), HOME))

        result = controller.move_automatic(target, source="target")
        self.assertTrue(result.accepted, result.error)
        controller.update(20.0)

        expected = validate_simulation_pose(target).angles_radians
        np.testing.assert_allclose(controller.q_current, expected, atol=1e-10)
        self.assertFalse(controller.is_moving)
        self.assertIsNone(controller.source)

    def test_invalid_manual_pose_cancels_current_manual_goal_and_invalid_dt_is_rejected(self):
        controller = SimulationController(np.zeros(4))
        self.assertTrue(controller.set_manual_joint(1, math.radians(30.0)).accepted)
        controller.update(0.1)
        held = controller.q_current

        invalid = controller.set_manual_joint(1, math.radians(91.0))

        self.assertFalse(invalid.accepted)
        self.assertFalse(controller.is_moving)
        np.testing.assert_array_equal(controller.q_current, held)
        with self.assertRaises(ValueError):
            controller.update(float("nan"))
        with self.assertRaises(ValueError):
            controller.update(-0.01)

    def test_non_finite_and_wrong_shape_manual_targets_are_rejected_without_mutation(self):
        controller = SimulationController(np.zeros(4))
        initial = controller.q_current

        for target in (
            [0.0, 0.0, 0.0],
            [math.nan, 0.0, 0.0, 0.0],
            [0.0, math.inf, 0.0, 0.0],
        ):
            with self.subTest(target=target):
                result = controller.set_manual_target(target)
                self.assertFalse(result.accepted)
                np.testing.assert_array_equal(controller.q_current, initial)
                np.testing.assert_array_equal(controller.q_target, initial)
                self.assertFalse(controller.is_moving)

    def test_speed_change_rejects_non_finite_and_out_of_range_values(self):
        controller = SimulationController(np.zeros(4))

        self.assertFalse(controller.set_speed_degrees_per_second(float("nan")).accepted)
        self.assertFalse(controller.set_speed_degrees_per_second(0.0).accepted)
        self.assertFalse(controller.set_speed_degrees_per_second(91.0).accepted)
        self.assertTrue(controller.set_speed_degrees_per_second(45.0).accepted)


if __name__ == "__main__":
    unittest.main()
