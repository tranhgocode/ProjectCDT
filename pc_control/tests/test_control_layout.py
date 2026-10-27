import os
import sys
import unittest
from pathlib import Path

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")

import pygame


PC_CONTROL_PATH = str(Path(__file__).resolve().parents[1])
if PC_CONTROL_PATH not in sys.path:
    sys.path.insert(0, PC_CONTROL_PATH)

from ui.layout import calculate_layout  # noqa: E402
from ui.control_layout import calculate_control_geometry  # noqa: E402


class ControlLayoutTests(unittest.TestCase):
    def test_control_geometry_fits_both_target_sizes_and_stop_is_always_present(self):
        for width, height in ((1280, 720), (1440, 900)):
            with self.subTest(width=width, height=height):
                layout = calculate_layout(width, height)
                geometry = calculate_control_geometry(layout.controls)

                self.assertTrue(
                    geometry.panel.collidepoint(geometry.stop_button.center)
                )
                self.assertFalse(
                    geometry.stop_button.colliderect(geometry.home_button)
                )
                for rect in geometry.all_rects():
                    self.assertGreater(rect.width, 0)
                    self.assertGreater(rect.height, 0)
                    self.assertGreaterEqual(rect.left, geometry.panel.left)
                    self.assertGreaterEqual(rect.top, geometry.panel.top)
                    self.assertLessEqual(rect.right, geometry.panel.right)
                    self.assertLessEqual(rect.bottom, geometry.panel.bottom)


if __name__ == "__main__":
    unittest.main()
