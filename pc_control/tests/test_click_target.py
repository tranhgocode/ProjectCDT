import math
import sys
import unittest
from pathlib import Path

import numpy as np


PC_CONTROL_PATH = str(Path(__file__).resolve().parents[1])
if PC_CONTROL_PATH not in sys.path:
    sys.path.insert(0, PC_CONTROL_PATH)

from main import (  # noqa: E402
    SAFE_TARGET_RADIUS,
    SIM_HOME_MOTOR_ANGLES_DEG,
    _target_from_click,
    motor_angles_to_sim_radians,
)
from robot.kinematics import (  # noqa: E402
    check_ground_collision,
    forward_kinematics_direct,
)
from ui.layout import (  # noqa: E402
    calculate_layout,
    map_canvas,
    map_pixels_per_unit,
    world_to_map,
)


class ClickTargetTests(unittest.TestCase):
    def setUp(self):
        self.layout = calculate_layout(1280, 720)
        self.canvas = map_canvas(
            self.layout.map, padding=10, header_height=44, footer_height=20
        )
        self.pixels_per_unit = map_pixels_per_unit(self.canvas, SAFE_TARGET_RADIUS)
        self.home = motor_angles_to_sim_radians(SIM_HOME_MOTOR_ANGLES_DEG)

    def test_fixed_targets_in_all_four_xz_quadrants_match_the_baseline_ik(self):
        expected_motor1_angles = {
            (1.0, 1.0): 45.0,
            (-1.0, 1.0): 315.0,
            (-1.0, -1.0): 225.0,
            (1.0, -1.0): 135.0,
        }

        for (x, z), expected_motor1_angle in expected_motor1_angles.items():
            with self.subTest(x=x, z=z):
                screen = world_to_map((x, z), self.canvas, self.pixels_per_unit)
                result, error, clamped = _target_from_click(screen, self.layout, self.home)

                self.assertIsNone(error)
                self.assertFalse(clamped)
                self.assertIsNotNone(result)
                target, destination = result
                self.assertAlmostEqual(np.degrees(destination[0]), expected_motor1_angle, delta=0.1)
                self.assertTrue(check_ground_collision(destination)[0])
                end_effector, _ = forward_kinematics_direct(destination, degrees=False)
                np.testing.assert_allclose(end_effector, target, atol=0.01)

    def test_click_outside_the_map_canvas_does_not_create_a_target(self):
        result, error, clamped = _target_from_click((0, 0), self.layout, self.home)

        self.assertIsNone(result)
        self.assertIsNone(error)
        self.assertFalse(clamped)

    def test_click_beyond_the_safe_ring_is_clamped_before_ik(self):
        screen = (self.canvas.right - 1, self.canvas.y)

        result, error, clamped = _target_from_click(screen, self.layout, self.home)

        self.assertIsNone(error)
        self.assertTrue(clamped)
        self.assertIsNotNone(result)
        target, destination = result
        self.assertAlmostEqual(math.hypot(target[0], target[2]), SAFE_TARGET_RADIUS, places=6)
        self.assertTrue(check_ground_collision(destination)[0])


if __name__ == "__main__":
    unittest.main()
