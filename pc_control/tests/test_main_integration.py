import os
import sys
import unittest
from pathlib import Path

import numpy as np
import pygame


os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
PC_CONTROL_PATH = str(Path(__file__).resolve().parents[1])
if PC_CONTROL_PATH not in sys.path:
    sys.path.insert(0, PC_CONTROL_PATH)

import main as main_module  # noqa: E402
from main import (  # noqa: E402
    IDLE_STATUS_TEXT,
    SAFE_TARGET_RADIUS,
    SIM_HOME_MOTOR_ANGLES_DEG,
    SimulationSession,
    _target_from_click,
    motor_angles_to_sim_radians,
    sim_radians_to_motor_angles,
)
from robot.kinematics import forward_kinematics_positions  # noqa: E402
from ui.layout import (  # noqa: E402
    calculate_layout,
    map_canvas,
    map_pixels_per_unit,
    world_to_map,
)


def click_event(position):
    return pygame.event.Event(pygame.MOUSEBUTTONDOWN, pos=position, button=1)


class RecordingLink:
    """Stands in for RobotSerial.send_angles when counting serial frames."""

    def __init__(self):
        self.sent = []
        self.closed = False

    def send_angles(self, angles):
        self.sent.append(np.array(angles, dtype=float).copy())

    def close(self):
        self.closed = True


class ManualClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


class MainIntegrationTests(unittest.TestCase):
    def setUp(self):
        self.layout = calculate_layout(1280, 720)
        self.canvas = map_canvas(
            self.layout.map, padding=10, header_height=44, footer_height=20
        )
        self.pixels_per_unit = map_pixels_per_unit(self.canvas, SAFE_TARGET_RADIUS)
        self.home = motor_angles_to_sim_radians(SIM_HOME_MOTOR_ANGLES_DEG)

    def screen_for_world(self, x, z):
        return world_to_map((x, z), self.canvas, self.pixels_per_unit)

    def new_session(self):
        return SimulationSession(self.layout.controls)

    def new_connected_session(self):
        session = SimulationSession(self.layout.controls, self.layout.comm)
        session.comm_bar.link = RecordingLink()
        session.comm_bar.connected = True
        return session

    def drive_to_completion(self, session, dt=1 / 60, max_steps=2000):
        for _ in range(max_steps):
            if not session.controller.is_moving:
                return
            session.step(dt)
        self.fail("controller did not finish its route within the step budget")

    def test_map_click_event_chain_reaches_the_ik_destination(self):
        session = self.new_session()
        screen = self.screen_for_world(1.0, 1.0)

        session.handle_event(click_event(screen), self.layout)

        result, error, _clamped = _target_from_click(screen, self.layout, self.home)
        self.assertIsNone(error)
        target_position, destination = result
        np.testing.assert_allclose(session.target_position, target_position)
        np.testing.assert_allclose(session.controller.q_target, destination, atol=1e-9)
        self.assertEqual(session.controller.source, "target")
        self.assertTrue(session.controller.is_moving)

        session.step(1 / 60)
        self.assertFalse(
            np.allclose(session.controller.q_current, destination, atol=1e-4),
            "the pose must move gradually instead of snapping to the target",
        )

        self.drive_to_completion(session)
        np.testing.assert_allclose(session.controller.q_current, destination, atol=1e-9)
        self.assertIsNone(session.controller.source)
        self.assertIn("At target", session.status_text)
        np.testing.assert_allclose(
            session.tcp_position,
            forward_kinematics_positions(destination)[-1],
            atol=1e-9,
        )

    def test_tcp_uses_the_standard_fk_source_without_a_private_duplicate(self):
        self.assertFalse(
            hasattr(main_module, "compute_joint_positions"),
            "main must not keep its own FK formula; robot/kinematics.py is the source",
        )
        session = self.new_session()
        np.testing.assert_allclose(
            session.tcp_position, forward_kinematics_positions(self.home)[-1]
        )

    def test_motion_is_the_same_at_30_and_60_fps(self):
        screen = self.screen_for_world(1.0, 1.0)
        session_30 = self.new_session()
        session_60 = self.new_session()
        session_30.handle_event(click_event(screen), self.layout)
        session_60.handle_event(click_event(screen), self.layout)

        for _ in range(12):  # 0.4 simulated seconds at 30 FPS
            session_30.step(1 / 30)
        for _ in range(24):  # the same 0.4 seconds at 60 FPS
            session_60.step(1 / 60)
        np.testing.assert_allclose(
            session_30.controller.q_current,
            session_60.controller.q_current,
            atol=1e-9,
            err_msg="equal elapsed time must produce the same pose at 30 and 60 FPS",
        )

        for _ in range(240):  # 8 simulated seconds at 30 FPS
            session_30.step(1 / 30)
        for _ in range(480):  # the same 8 seconds at 60 FPS
            session_60.step(1 / 60)
        self.assertFalse(session_30.controller.is_moving)
        self.assertFalse(session_60.controller.is_moving)
        np.testing.assert_allclose(
            session_30.controller.q_current,
            session_60.controller.q_current,
            atol=1e-9,
        )

    def test_automatic_and_manual_sources_require_stop_before_switching(self):
        session = self.new_session()
        session.handle_event(
            click_event(self.screen_for_world(1.0, 1.0)), self.layout
        )
        self.assertTrue(session.controller.is_moving)

        slider = session.control_panel.geometry.joint_sliders[1]
        session.handle_event(click_event(slider.center), self.layout)
        self.assertEqual(
            session.status_text, "Stop automatic motion before manual control."
        )
        self.assertEqual(session.controller.source, "target")

        home_button = session.control_panel.geometry.home_button
        session.handle_event(click_event(home_button.center), self.layout)
        self.assertEqual(session.status_text, "Stop the current motion before Home.")
        self.assertEqual(session.controller.source, "target")

        pose_before_stop = session.controller.q_current
        stop_button = session.control_panel.geometry.stop_button
        session.handle_event(click_event(stop_button.center), self.layout)
        self.assertIsNone(session.controller.source)
        self.assertFalse(session.controller.is_moving)
        np.testing.assert_array_equal(session.controller.q_current, pose_before_stop)

        session.handle_event(click_event(slider.center), self.layout)
        self.assertEqual(session.controller.source, "manual")
        self.assertTrue(session.controller.is_moving)

    def test_window_focus_loss_stops_motion_and_keeps_the_pose(self):
        session = self.new_session()
        session.handle_event(
            click_event(self.screen_for_world(1.0, 1.0)), self.layout
        )
        self.assertTrue(session.controller.is_moving)
        pose = session.controller.q_current

        session.handle_event(pygame.event.Event(pygame.WINDOWFOCUSLOST), self.layout)

        self.assertFalse(session.controller.is_moving)
        np.testing.assert_array_equal(session.controller.q_current, pose)

    def test_slider_drag_moves_now_and_keeps_only_the_latest_target(self):
        session = self.new_session()
        slider = session.control_panel.geometry.joint_sliders[1]

        session.handle_event(click_event(slider.center), self.layout)
        self.assertEqual(session.controller.source, "manual")
        self.assertTrue(session.controller.is_moving)
        session.step(1 / 60)
        self.assertFalse(
            np.allclose(session.controller.q_current, self.home, atol=1e-4),
            "the robot must start moving while the slider is dragged",
        )

        far_outside = (slider.right + 80, slider.centery)
        session.handle_event(
            pygame.event.Event(pygame.MOUSEMOTION, pos=far_outside), self.layout
        )
        latest = session.controller.q_target
        self.assertAlmostEqual(np.degrees(latest[1]), 90.0, places=6)
        route = session.controller.route
        self.assertEqual(len(route.legs), 1, "a new drag must not queue targets")
        np.testing.assert_allclose(route.legs[0].target_radians, latest, atol=1e-9)

        session.handle_event(
            pygame.event.Event(pygame.MOUSEBUTTONUP, pos=far_outside, button=1),
            self.layout,
        )
        self.assertIsNone(session.control_panel.capture)
        self.drive_to_completion(session)
        np.testing.assert_allclose(session.controller.q_current, latest, atol=1e-9)

    def test_stop_cancels_capture_and_destination_keeping_the_pose(self):
        session = self.new_session()
        slider = session.control_panel.geometry.joint_sliders[1]
        stop_button = session.control_panel.geometry.stop_button

        session.handle_event(click_event(slider.center), self.layout)
        self.assertTrue(session.controller.is_moving)
        session.handle_event(click_event(stop_button.center), self.layout)

        self.assertIsNone(session.controller.source)
        self.assertFalse(session.controller.is_moving)
        self.assertIsNone(session.control_panel.capture)
        held_pose = session.controller.q_current.copy()

        session.step(1 / 60)
        session.handle_event(
            pygame.event.Event(
                pygame.MOUSEMOTION, pos=(slider.right + 80, slider.centery)
            ),
            self.layout,
        )
        np.testing.assert_array_equal(session.controller.q_current, held_pose)
        self.assertFalse(session.controller.is_moving)

    def test_numeric_entry_applies_on_enter_only(self):
        session = self.new_session()
        field = session.control_panel.geometry.numeric_fields[1]

        session.handle_event(click_event(field.center), self.layout)
        self.assertEqual(session.control_panel.focused_joint, 1)
        pose_after_focus = session.controller.q_target.copy()

        session.handle_event(
            pygame.event.Event(pygame.TEXTINPUT, text="30"), self.layout
        )
        np.testing.assert_array_equal(session.controller.q_target, pose_after_focus)
        self.assertFalse(session.controller.is_moving)

        session.handle_event(
            pygame.event.Event(pygame.KEYDOWN, key=pygame.K_RETURN), self.layout
        )
        self.assertEqual(session.controller.source, "manual")
        self.assertTrue(session.controller.is_moving)
        self.assertAlmostEqual(np.degrees(session.controller.q_target[1]), 30.0, places=6)
        self.drive_to_completion(session)
        self.assertAlmostEqual(
            np.degrees(session.controller.q_current[1]), 30.0, places=6
        )

    def test_invalid_numeric_input_rejects_without_changing_the_pose(self):
        session = self.new_session()
        field = session.control_panel.geometry.numeric_fields[1]

        session.handle_event(click_event(field.center), self.layout)
        session.handle_event(
            pygame.event.Event(pygame.TEXTINPUT, text="abc"), self.layout
        )
        session.handle_event(
            pygame.event.Event(pygame.KEYDOWN, key=pygame.K_RETURN), self.layout
        )

        self.assertEqual(
            session.status_text, "Enter a numeric joint angle."
        )
        self.assertIsNone(session.controller.source)
        self.assertFalse(session.controller.is_moving)
        np.testing.assert_array_equal(session.controller.q_target, self.home)
        np.testing.assert_array_equal(session.controller.q_current, self.home)

    def test_the_next_event_dismisses_a_stale_numeric_error(self):
        """A reported numeric error must not mask later session statuses.

        The hidden-window smoke run showed the status bar stuck on
        "Enter a numeric joint angle." while the robot arrived at a map
        target, because ControlPanel.error was never cleared after the
        failed entry and the renderer prefers it over the session status.
        """
        session = self.new_session()
        field = session.control_panel.geometry.numeric_fields[1]

        session.handle_event(click_event(field.center), self.layout)
        session.handle_event(
            pygame.event.Event(pygame.TEXTINPUT, text="abc"), self.layout
        )
        session.handle_event(
            pygame.event.Event(pygame.KEYDOWN, key=pygame.K_RETURN), self.layout
        )
        self.assertEqual(session.status_text, "Enter a numeric joint angle.")
        self.assertEqual(
            session.control_panel.error, "Enter a numeric joint angle."
        )

        stop_button = session.control_panel.geometry.stop_button
        session.handle_event(click_event(stop_button.center), self.layout)

        self.assertIsNone(session.control_panel.error)
        self.assertEqual(
            session.status_text, "Motion stopped; the current pose was kept."
        )

    def test_panel_clicks_never_reach_the_map_handler(self):
        session = self.new_session()
        controls = self.layout.controls
        step_button = session.control_panel.geometry.step_one_button

        session.handle_event(click_event(step_button.center), self.layout)
        session.handle_event(
            click_event((controls.right - 2, controls.y + 2)), self.layout
        )

        self.assertEqual(session.status_text, IDLE_STATUS_TEXT)
        self.assertIsNone(session.target_position)
        self.assertIsNone(session.controller.source)
        np.testing.assert_allclose(session.controller.q_current, self.home)

    def test_accepted_motion_targets_stream_to_the_link_when_connected(self):
        session = self.new_connected_session()
        clock = ManualClock()
        session.motion_link.clock = clock
        link = session.comm_bar.link

        slider = session.control_panel.geometry.joint_sliders[1]
        session.handle_event(click_event(slider.center), self.layout)
        self.assertEqual(len(link.sent), 1, "the first target goes out at once")

        far_outside = (slider.right + 80, slider.centery)
        for _ in range(5):  # drag events well inside the 0.1 s interval
            session.handle_event(
                pygame.event.Event(pygame.MOUSEMOTION, pos=far_outside), self.layout
            )
            session.step(1 / 60)
        self.assertEqual(
            len(link.sent), 1, "continuous slider dragging must throttle to 10 Hz"
        )

        clock.advance(0.1)
        session.step(1 / 60)  # flush releases the trailing newest target
        self.assertEqual(len(link.sent), 2)
        np.testing.assert_allclose(
            link.sent[-1],
            sim_radians_to_motor_angles(session.controller.q_target),
        )

    def test_a_disconnected_session_sends_no_serial_frames(self):
        session = self.new_connected_session()
        link = session.comm_bar.link
        session.comm_bar.disconnect()

        slider = session.control_panel.geometry.joint_sliders[1]
        session.handle_event(click_event(slider.center), self.layout)
        session.handle_event(
            pygame.event.Event(pygame.MOUSEMOTION, pos=(slider.right + 80, 0)),
            self.layout,
        )
        session.step(1 / 60)

        self.assertEqual(link.sent, [])
        self.assertTrue(link.closed, "disconnect must close the link")

    def test_window_resize_resizes_the_panel_geometry(self):
        session = self.new_session()
        resized_layout = calculate_layout(1440, 900)

        session.sync_layout(resized_layout)

        panel = session.control_panel.geometry.panel
        self.assertEqual(
            (panel.width, panel.height),
            (resized_layout.controls.width, resized_layout.controls.height),
        )

    def test_framebuffer_size_tracks_the_window_after_a_real_resize(self):
        """The framebuffer size must come from the window, not the surface.

        pygame-ce 2.5.5 keeps the display surface at its set_mode size when
        the OS resizes a RESIZABLE OpenGL window (verified with a hidden
        window moved through Win32 MoveWindow: get_window_size() reported
        1440x900 while get_surface().get_size() stayed 1280x720). Taking the
        framebuffer from the surface rendered the UI into a stale sub-rect
        of the resized drawable.
        """
        stale_surface = pygame.Surface((1280, 720))
        original_get_window_size = pygame.display.get_window_size
        original_get_surface = pygame.display.get_surface
        pygame.display.get_window_size = lambda: (1440, 900)
        pygame.display.get_surface = lambda: stale_surface
        try:
            logical_size, framebuffer_size = main_module._frame_sizes()
        finally:
            pygame.display.get_window_size = original_get_window_size
            pygame.display.get_surface = original_get_surface

        self.assertEqual(logical_size, (1440, 900))
        self.assertEqual(framebuffer_size, (1440, 900))

    def test_frame_size_guard_keeps_the_default_for_degenerate_sizes(self):
        original_get_window_size = pygame.display.get_window_size
        pygame.display.get_window_size = lambda: (0, 0)
        try:
            logical_size, framebuffer_size = main_module._frame_sizes()
        finally:
            pygame.display.get_window_size = original_get_window_size

        self.assertEqual(logical_size, (1280, 720))
        self.assertEqual(framebuffer_size, (1280, 720))


if __name__ == "__main__":
    unittest.main()
