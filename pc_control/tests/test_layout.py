import unittest

from pc_control.ui.layout import (
    Rect,
    calculate_layout,
    map_canvas,
    map_pixels_per_unit,
    map_tool_buttons,
    map_to_world,
    world_to_map,
)


class WorkspaceLayoutTests(unittest.TestCase):
    def test_workspace_has_one_large_view_and_stacked_right_panels(self):
        layout = calculate_layout(1280, 720)

        self.assertAlmostEqual(layout.view.width / (1280 - layout.gap), 0.64, delta=0.01)
        self.assertEqual(layout.map.x, layout.controls.x)
        self.assertEqual(layout.map.width, layout.controls.width)
        self.assertEqual(layout.map.bottom + layout.gap, layout.controls.y)
        self.assertEqual(layout.controls.bottom, layout.status.y)
        self.assertGreater(layout.view.width, layout.map.width)

    def test_layout_stays_inside_window_at_compact_size(self):
        layout = calculate_layout(960, 600)

        for rect in (layout.appbar, layout.view, layout.map, layout.controls, layout.status):
            self.assertGreaterEqual(rect.x, 0)
            self.assertGreaterEqual(rect.y, 0)
            self.assertGreater(rect.width, 0)
            self.assertGreater(rect.height, 0)
            self.assertLessEqual(rect.right, 960)
            self.assertLessEqual(rect.bottom, 600)

    def test_map_coordinates_round_trip_with_x_right_and_z_up(self):
        canvas = Rect(100, 80, 300, 200)
        world = (0.75, -0.5)

        screen = world_to_map(world, canvas, pixels_per_unit=40)

        self.assertEqual(screen, (280, 200))
        self.assertEqual(map_to_world(screen, canvas, pixels_per_unit=40), world)

    def test_map_coordinates_clamp_to_the_safe_radius(self):
        canvas = Rect(0, 0, 200, 200)

        target = map_to_world((200, 100), canvas, pixels_per_unit=50, max_radius=1.5)

        self.assertAlmostEqual(target[0], 1.5)
        self.assertAlmostEqual(target[1], 0.0)

    def test_map_canvas_excludes_header_and_uses_same_scale_for_input_and_render(self):
        layout = calculate_layout(1280, 720)
        canvas = map_canvas(layout.map, footer_height=20)

        self.assertGreater(canvas.y, layout.map.y)
        self.assertLessEqual(canvas.bottom, layout.map.bottom)
        self.assertLessEqual(canvas.bottom, layout.map.bottom - 30)
        self.assertLessEqual(canvas.right, layout.map.right)
        self.assertAlmostEqual(
            map_pixels_per_unit(canvas, safe_radius=2.0, margin=0.5),
            min(canvas.width, canvas.height) / 5.0,
        )

    def test_map_tool_buttons_are_in_header_and_do_not_overlap_the_map_canvas(self):
        layout = calculate_layout(1280, 720)
        buttons = map_tool_buttons(layout.map)
        canvas = map_canvas(layout.map)

        self.assertTrue(buttons["target"].contains((buttons["target"].x, buttons["target"].y)))
        self.assertFalse(buttons["target"].contains((buttons["target"].right, buttons["target"].y)))
        self.assertFalse(buttons["object"].contains((canvas.x, canvas.y)))
        self.assertLessEqual(buttons["object"].right, layout.map.right)


if __name__ == "__main__":
    unittest.main()
