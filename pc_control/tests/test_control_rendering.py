import os
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
import pygame


os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
PC_CONTROL_PATH = str(Path(__file__).resolve().parents[1])
if PC_CONTROL_PATH not in sys.path:
    sys.path.insert(0, PC_CONTROL_PATH)

from graphics.ui_renderer import UIRenderer  # noqa: E402
from ui.control_panel import ControlPanel  # noqa: E402
from ui.layout import calculate_layout  # noqa: E402


# Colors mirror graphics/ui_renderer.py so raster checks fail loudly if the
# renderer changes a treatment without the test meaning to track it.
PANEL_BACKGROUND = (244, 247, 247)
HEADING_COLOR = (92, 111, 119)
CURRENT_VALUE_COLOR = (57, 81, 91)
DESIRED_VALUE_COLOR = (31, 91, 113)
FOCUS_BORDER_COLOR = (37, 126, 151)
FIELD_BORDER_COLOR = (177, 191, 193)


class RecordingFont:
    def __init__(self, font):
        self.font = font
        self.rendered = []

    def render(self, text, *args, **kwargs):
        self.rendered.append(str(text))
        return self.font.render(text, *args, **kwargs)


class ControlRenderingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        pygame.init()
        pygame.display.set_mode((1280, 720))

    @classmethod
    def tearDownClass(cls):
        pygame.quit()

    def setUp(self):
        self.layout = calculate_layout(1280, 720)
        self.renderer = object.__new__(UIRenderer)
        self.renderer.font_title = pygame.font.SysFont(None, 22)
        self.renderer.font_body = pygame.font.SysFont(None, 18)
        self.renderer.font_small = RecordingFont(pygame.font.SysFont(None, 15))
        self.renderer.surface = pygame.Surface((1280, 720), pygame.SRCALPHA, 32)
        self.panel = ControlPanel(self.layout.controls)

    def draw_workspace(self, **optional_args):
        with patch.object(self.renderer, "_upload_and_draw"):
            return self.renderer.draw(
                self.layout,
                (1280, 720),
                (1280, 720),
                2.36,
                np.radians([45.0, 0.0, 0.0, 0.0]),
                "target",
                (0.0, 0.0, 0.0),
                None,
                (0.0, 1.0, 0.0),
                "Ready",
                **optional_args,
            )

    def test_existing_draw_signature_renders_stop_without_gl_upload(self):
        self.draw_workspace()
        geometry = self.panel.geometry
        point = (geometry.stop_button.left + 4, geometry.stop_button.centery)
        self.assertEqual(self.renderer.surface.get_at(point)[:3], (183, 63, 56))

    def test_draw_displays_actual_desired_and_input_error(self):
        self.panel.error = "Stop automatic motion before manual control."
        self.renderer.font_small = RecordingFont(pygame.font.SysFont(None, 15))
        self.draw_workspace(
            control_panel=self.panel,
            desired_angles_degrees=(90.0, 10.0, -20.0, 30.0),
            motion_source="target",
        )

        rendered = self.renderer.font_small.rendered
        self.assertIn("ACTUAL", rendered)
        self.assertIn("DESIRED", rendered)
        self.assertIn("45.0°", rendered)
        self.assertIn("90.0°", rendered)
        self.assertIn("Stop automatic motion before manual control.", rendered)

    def _text_pixel_size(self, rect):
        """Width and height of non-background pixels inside a panel rect."""
        pixels = pygame.surfarray.array3d(self.renderer.surface)
        region = pixels[rect.left:rect.right, rect.top:rect.bottom]
        mask = np.any(region != np.array(PANEL_BACKGROUND), axis=2)
        columns = np.flatnonzero(mask.any(axis=0))
        rows = np.flatnonzero(mask.any(axis=1))
        if columns.size == 0 or rows.size == 0:
            return (0, 0)
        return (int(columns[-1] - columns[0] + 1), int(rows[-1] - rows[0] + 1))

    def _reference_text_size(self, text, color):
        """Size the same string paints when drawn alone on the panel background."""
        surface = pygame.Surface((400, 40), pygame.SRCALPHA, 32)
        surface.fill(PANEL_BACKGROUND)
        rendered = self.renderer.font_small.render(text, True, color)
        surface.blit(rendered, rendered.get_rect(center=(200, 20)))
        pixels = pygame.surfarray.array3d(surface)
        mask = np.any(pixels != np.array(PANEL_BACKGROUND), axis=2)
        columns = np.flatnonzero(mask.any(axis=0))
        rows = np.flatnonzero(mask.any(axis=1))
        return (int(columns[-1] - columns[0] + 1), int(rows[-1] - rows[0] + 1))

    def test_column_headings_do_not_overlap_joint_value_rects(self):
        geometry = self.panel.geometry
        for index in range(4):
            self.assertFalse(
                geometry.header.colliderect(geometry.current_values[index]),
                f"header band overlaps the Q{index + 1} current value rect",
            )
            self.assertFalse(
                geometry.header.colliderect(geometry.desired_values[index]),
                f"header band overlaps the Q{index + 1} desired value rect",
            )
        self.assertGreaterEqual(
            geometry.joint_rows[0].top,
            geometry.header.bottom + 4,
            "joint rows must start below the column heading band",
        )

    def test_q1_value_rects_raster_without_column_heading_pixels(self):
        self.draw_workspace(
            control_panel=self.panel,
            desired_angles_degrees=(90.0, 10.0, -20.0, 30.0),
            motion_source="manual",
        )
        geometry = self.panel.geometry
        pixels = pygame.surfarray.array3d(self.renderer.surface)
        heading = np.array(HEADING_COLOR)

        for rect, value_text, value_color in (
            (geometry.current_values[0], "45.0°", CURRENT_VALUE_COLOR),
            (geometry.desired_values[0], "90.0°", DESIRED_VALUE_COLOR),
        ):
            region = pixels[rect.left:rect.right, rect.top:rect.bottom]
            self.assertFalse(
                np.any(np.all(region == heading, axis=2)),
                "column heading pixels leak into the Q1 value rectangle",
            )
            self.assertTrue(
                np.any(np.all(region == np.array(value_color), axis=2)),
                "the Q1 value text is missing from its own rectangle",
            )
            self.assertEqual(
                self._text_pixel_size(rect),
                self._reference_text_size(value_text, value_color),
                "the Q1 value rectangle paints more glyphs than its own value",
            )

        header_pixels = pixels[
            geometry.header.left:geometry.header.right,
            geometry.header.top:geometry.header.bottom,
        ]
        self.assertTrue(
            np.any(np.all(header_pixels == heading, axis=2)),
            "the ACTUAL/DESIRED headings are not drawn in the header band",
        )

    def test_focused_numeric_field_draws_focus_border(self):
        geometry = self.panel.geometry
        self.panel.focused_joint = 0
        self.panel.numeric_buffer = "12.5"
        self.renderer._draw_controls(
            self.layout.controls,
            np.radians([0.0, 0.0, 0.0, 0.0]),
            control_panel=self.panel,
        )

        focused = geometry.numeric_fields[0]
        for point in (
            (focused.centerx, focused.top),
            (focused.centerx, focused.bottom - 1),
            (focused.left, focused.centery),
            (focused.right - 1, focused.centery),
        ):
            self.assertEqual(
                self.renderer.surface.get_at(point)[:3],
                FOCUS_BORDER_COLOR,
                f"focused field edge {point} lacks the focus border color",
            )

        idle = geometry.numeric_fields[1]
        for point in ((idle.centerx, idle.top), (idle.centerx, idle.bottom - 1)):
            self.assertEqual(
                self.renderer.surface.get_at(point)[:3],
                FIELD_BORDER_COLOR,
                f"unfocused field edge {point} lacks the neutral border color",
            )

    def test_long_numeric_buffer_does_not_paint_outside_its_field(self):
        geometry = self.panel.geometry
        field = geometry.numeric_fields[0]
        self.panel.focused_joint = 0
        self.panel.numeric_buffer = "0"
        self.renderer._draw_controls(
            self.layout.controls,
            np.radians([0.0, 0.0, 0.0, 0.0]),
            control_panel=self.panel,
        )
        baseline = pygame.surfarray.array3d(self.renderer.surface)

        self.panel.numeric_buffer = "8" * 32
        self.renderer._draw_controls(
            self.layout.controls,
            np.radians([0.0, 0.0, 0.0, 0.0]),
            control_panel=self.panel,
        )
        long_text = pygame.surfarray.array3d(self.renderer.surface)

        outside_field = np.ones((1280, 720), dtype=bool)
        outside_field[field.left:field.right, field.top:field.bottom] = False
        np.testing.assert_array_equal(
            long_text[outside_field], baseline[outside_field]
        )


if __name__ == "__main__":
    unittest.main()
