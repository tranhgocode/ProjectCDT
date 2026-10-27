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
from ui.control_panel import ControlPanel  # noqa: E402


class ControlPanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        pygame.init()
        pygame.display.set_mode((1280, 720))

    @classmethod
    def tearDownClass(cls):
        pygame.quit()

    def setUp(self):
        layout = calculate_layout(1280, 720)
        self.panel = ControlPanel(layout.controls)
        self.desired = [0.0, 0.0, 0.0, 0.0]
        self.geometry = self.panel.geometry

    @staticmethod
    def mouse_down(rect):
        return pygame.event.Event(pygame.MOUSEBUTTONDOWN, button=1, pos=rect.center)

    def test_slider_capture_tracks_outside_its_bounds_until_mouse_release(self):
        slider = self.geometry.joint_sliders[1]
        down = self.panel.handle_event(self.mouse_down(slider), self.desired)
        motion = pygame.event.Event(
            pygame.MOUSEMOTION,
            pos=(self.geometry.panel.left - 80, slider.centery),
            rel=(-80, 0),
            buttons=(1, 0, 0),
        )
        moved = self.panel.handle_event(motion, self.desired)
        released = self.panel.handle_event(
            pygame.event.Event(
                pygame.MOUSEBUTTONUP,
                button=1,
                pos=(self.geometry.panel.left - 80, slider.centery),
            ),
            self.desired,
        )

        self.assertEqual(down.actions[0].kind, "manual_joint")
        self.assertEqual(moved.actions[0].joint_index, 1)
        self.assertAlmostEqual(moved.actions[0].value, -90.0)
        self.assertEqual(released.actions, ())
        self.assertIsNone(self.panel.capture)

    def test_busy_auto_blocks_manual_and_home_but_stop_remains_available(self):
        slider_result = self.panel.handle_event(
            self.mouse_down(self.geometry.joint_sliders[0]),
            self.desired,
            source="target",
        )
        home_result = self.panel.handle_event(
            self.mouse_down(self.geometry.home_button),
            self.desired,
            source="target",
        )
        stop_result = self.panel.handle_event(
            self.mouse_down(self.geometry.stop_button),
            self.desired,
            source="target",
        )

        self.assertEqual(slider_result.actions, ())
        self.assertIsNotNone(slider_result.error)
        self.assertEqual(home_result.actions, ())
        self.assertIsNotNone(home_result.error)
        self.assertEqual(stop_result.actions[0].kind, "stop")

    def test_home_emits_simulation_action_and_stop_clears_capture_and_text_focus(self):
        home = self.panel.handle_event(
            self.mouse_down(self.geometry.home_button), self.desired
        )
        self.assertEqual(home.actions[0].kind, "home")

        self.panel.handle_event(
            self.mouse_down(self.geometry.joint_sliders[0]), self.desired
        )
        stopped = self.panel.handle_event(
            self.mouse_down(self.geometry.stop_button), self.desired
        )
        self.assertEqual(stopped.actions[0].kind, "stop")
        self.assertIsNone(self.panel.capture)

        self.panel.handle_event(
            self.mouse_down(self.geometry.numeric_fields[0]), self.desired
        )
        self.panel.handle_event(
            self.mouse_down(self.geometry.stop_button), self.desired
        )
        self.assertIsNone(self.panel.focused_joint)

    def test_numeric_field_commits_only_on_enter_and_invalid_values_do_not_emit(self):
        field = self.geometry.numeric_fields[1]
        self.panel.handle_event(self.mouse_down(field), self.desired)
        self.panel.handle_event(
            pygame.event.Event(pygame.TEXTINPUT, text="91"), self.desired
        )
        rejected = self.panel.handle_event(
            pygame.event.Event(pygame.KEYDOWN, key=pygame.K_RETURN, mod=0),
            self.desired,
        )

        self.assertEqual(rejected.actions, ())
        self.assertIn("range", rejected.error.lower())
        self.assertEqual(self.panel.focused_joint, 1)

        self.panel.handle_event(
            pygame.event.Event(pygame.KEYDOWN, key=pygame.K_ESCAPE, mod=0),
            self.desired,
        )
        self.assertIsNone(self.panel.focused_joint)

        self.panel.handle_event(self.mouse_down(self.geometry.numeric_fields[0]), self.desired)
        self.panel.handle_event(
            pygame.event.Event(pygame.TEXTINPUT, text="-10"), self.desired
        )
        accepted = self.panel.handle_event(
            pygame.event.Event(pygame.KEYDOWN, key=pygame.K_RETURN, mod=0),
            self.desired,
        )
        self.assertEqual(accepted.actions[0].kind, "manual_joint")
        self.assertEqual(accepted.actions[0].joint_index, 0)
        self.assertAlmostEqual(accepted.actions[0].value, 350.0)

    def test_nan_inf_and_out_of_range_entries_return_errors_without_actions(self):
        for text in ("nan", "inf", "91"):
            with self.subTest(text=text):
                self.panel.handle_event(
                    self.mouse_down(self.geometry.numeric_fields[1]), self.desired
                )
                self.panel.handle_event(
                    pygame.event.Event(pygame.TEXTINPUT, text=text), self.desired
                )
                result = self.panel.handle_event(
                    pygame.event.Event(pygame.KEYDOWN, key=pygame.K_RETURN, mod=0),
                    self.desired,
                )
                self.assertEqual(result.actions, ())
                self.assertIsNotNone(result.error)
                self.panel.cancel_interaction()

    def test_numeric_commit_is_blocked_if_motion_becomes_automatic_during_edit(self):
        self.panel.handle_event(
            self.mouse_down(self.geometry.numeric_fields[0]), self.desired
        )
        self.panel.handle_event(
            pygame.event.Event(pygame.TEXTINPUT, text="45"), self.desired
        )
        for source in ("target", "home", "unknown"):
            with self.subTest(source=source):
                result = self.panel.handle_event(
                    pygame.event.Event(pygame.KEYDOWN, key=pygame.K_RETURN, mod=0),
                    self.desired,
                    source=source,
                )
                self.assertEqual(result.actions, ())
                self.assertIn("stop", result.error.lower())
                self.assertEqual(self.panel.focused_joint, 0)

    def test_oversized_numeric_paste_is_rejected_without_truncating_buffer(self):
        self.panel.handle_event(
            self.mouse_down(self.geometry.numeric_fields[0]), self.desired
        )
        long_text = "1" * 33
        rejected = self.panel.handle_event(
            pygame.event.Event(pygame.TEXTINPUT, text=long_text), self.desired
        )
        self.assertEqual(self.panel.numeric_buffer, "0")
        self.assertEqual(rejected.actions, ())
        self.assertIn("32", rejected.error)

        self.panel.handle_event(
            pygame.event.Event(pygame.TEXTINPUT, text="12"), self.desired
        )
        committed = self.panel.handle_event(
            pygame.event.Event(pygame.KEYDOWN, key=pygame.K_RETURN, mod=0),
            self.desired,
        )
        self.assertEqual(committed.actions[0].value, 12.0)

    def test_step_buttons_update_increment_and_plus_minus_stays_in_range(self):
        plus = self.geometry.plus_buttons[1]
        one_degree = self.panel.handle_event(self.mouse_down(plus), self.desired)
        self.assertAlmostEqual(one_degree.actions[0].value, 1.0)

        step_result = self.panel.handle_event(
            self.mouse_down(self.geometry.step_five_button), self.desired
        )
        self.assertEqual(step_result.actions[0].kind, "step")
        self.assertEqual(self.panel.step_degrees, 5.0)
        self.desired[1] = 89.0
        five_degrees = self.panel.handle_event(self.mouse_down(plus), self.desired)
        self.assertAlmostEqual(five_degrees.actions[0].value, 90.0)

    def test_speed_slider_emits_speed_action_and_disabled_object_buttons_do_nothing(self):
        speed = self.panel.handle_event(
            self.mouse_down(self.geometry.speed_slider), self.desired
        )
        disabled = self.panel.handle_event(
            self.mouse_down(self.geometry.disabled_actions["grab"]), self.desired
        )

        self.assertEqual(speed.actions[0].kind, "speed")
        self.assertGreater(speed.actions[0].value, 0.0)
        self.assertEqual(disabled.actions, ())

    def test_focus_loss_clears_slider_capture_and_numeric_focus(self):
        self.panel.handle_event(
            self.mouse_down(self.geometry.joint_sliders[0]), self.desired
        )
        self.panel.handle_event(
            pygame.event.Event(pygame.WINDOWFOCUSLOST), self.desired
        )
        self.assertIsNone(self.panel.capture)

        self.panel.handle_event(self.mouse_down(self.geometry.numeric_fields[2]), self.desired)
        self.panel.handle_event(
            pygame.event.Event(pygame.WINDOWFOCUSLOST), self.desired
        )
        self.assertIsNone(self.panel.focused_joint)


if __name__ == "__main__":
    unittest.main()
