import argparse
import math

import numpy as np
import pygame
from OpenGL.GL import *

from comm.hardware_home import HardwareHome
from comm.motion_limits import HARDWARE_CALIBRATION, HardwareMotionGuard
from core.camera import Camera
from core.scene import Scene
from drawing_state import DrawingConfig, DrawingPhase, DrawingRenderSnapshot, DrawingState
from graphics.drawing_utils import draw_drawing_trace, draw_grid, draw_target_point
from graphics.renderer import Renderer
from graphics.ui_renderer import UIRenderer
from robot.kinematics import (
    GROUND_TARGET_MAX_RADIUS,
    check_ground_collision,
    forward_kinematics_positions,
    inverse_kinematics_optimized,
    _wrap_to_pi,
)
from robot.robot_builder import apply_joint_rotations, build_robot_4dof
from robot.drawing_path import DrawingPlan, DrawingPlanner
from simulation_controller import SimulationController
from ui.comm_bar import INFO, CommBar
from ui.control_panel import ControlPanel
from ui.drawing_canvas import DrawingCanvas, drawing_geometry
from ui.hardware_drawing import HardwareDrawing
from ui.motion_link import MotionLink
from ui.layout import (
    calculate_layout,
    map_canvas,
    map_pixels_per_unit,
    map_to_world,
)


SAFE_TARGET_RADIUS = GROUND_TARGET_MAX_RADIUS - 0.02
TWO_PI = 2 * math.pi
SIM_HOME_MOTOR_ANGLES_DEG = np.array([0.0, 0.86, -14.76], dtype=float)
MOTOR4_HOME_DEG = 0.0
MOTOR_TO_SIM_SIGNS = np.array([-1.0, 1.0, 1.0], dtype=float)

IDLE_STATUS_TEXT = "Drag one stroke in the drawing area, then OK."
DRAWING_CONNECT_BLOCK = 'Clear the stroke before connecting to a different drawing session.'
DRAWING_BUSY_PHASES = (DrawingPhase.SKETCHING, DrawingPhase.CHECKING,
                       DrawingPhase.APPROACHING, DrawingPhase.DRAWING)


def normalize_motor1_angle(angle):
    return angle % TWO_PI


def motor_angles_to_sim_radians(motor_angles_deg):
    motor_angles_deg = np.asarray(motor_angles_deg, dtype=float)
    if motor_angles_deg.shape != (3,):
        raise ValueError("Expected [motor1, motor2, motor3] angles in degrees")

    motor1_deg, motor2_deg, motor3_deg = motor_angles_deg * MOTOR_TO_SIM_SIGNS
    q = np.radians([motor1_deg, motor2_deg, motor3_deg, MOTOR4_HOME_DEG])
    q[0] = normalize_motor1_angle(q[0])
    return q


def sim_radians_to_motor_angles(q_sim):
    """Convert the first three simulated joint angles to motor radians."""
    q = np.asarray(q_sim, dtype=float)[:3]
    motor = q * MOTOR_TO_SIM_SIGNS
    motor[0] = _wrap_to_pi(motor[0])
    return motor


def clamp_ground_target(target):
    target = np.array(target, dtype=float)
    target[1] = 0.0
    radius = math.hypot(target[0], target[2])

    if radius > SAFE_TARGET_RADIUS:
        scale = SAFE_TARGET_RADIUS / radius
        target[0] *= scale
        target[2] *= scale

    return target


class SimulationSession:
    """Own the pose, commands, and UI panel state; testable without GL."""

    def __init__(self, controls_rect, comm_rect=None, *, confirm_hardware_zero=False,
                 hardware_test=False):
        self.controller = SimulationController(
            motor_angles_to_sim_radians(SIM_HOME_MOTOR_ANGLES_DEG)
        )
        self.control_panel = ControlPanel(controls_rect)
        self.comm_bar = CommBar(comm_rect) if comm_rect is not None else None
        self.motion_link = MotionLink(guard=HardwareMotionGuard(
            HARDWARE_CALIBRATION, confirm_zero=confirm_hardware_zero,
            test_mode=hardware_test))
        self.hardware_test = hardware_test
        self.hardware_home = HardwareHome()
        if confirm_hardware_zero:
            self.hardware_home._skip_initial = True
        self._confirm_zero = confirm_hardware_zero
        self._confirm_zero_sent = False
        self._reported_motion_error = None
        self.drawing_state = DrawingState()
        self.drawing_canvas = DrawingCanvas(SAFE_TARGET_RADIUS, DrawingConfig())
        self.drawing_planner = None
        self.drawing_plan = None
        self.drawing_check_progress = None
        self.drawing_session_active = False
        self._drawing_connection = None
        self._drawing_start_position = None
        self._hardware_drawing = None
        self.target_position = None
        self.status_text = ('DRAWING TEST: connect COM, draw, then OK. +/-0.50 deg; TCP uncalibrated.'
                            if hardware_test else IDLE_STATUS_TEXT)

    @property
    def tcp_position(self):
        return forward_kinematics_positions(self.controller.q_current)[-1]

    def desired_angles_degrees(self):
        return tuple(float(value) for value in np.degrees(self.controller.q_target))

    def drawing_render_snapshot(self):
        state = self.drawing_state
        plan = self.drawing_plan
        checking = self.drawing_check_progress
        progress = (self.controller.drawing_progress if plan is not None and plan.valid
                    and state.phase not in (DrawingPhase.EMPTY, DrawingPhase.SKETCHING,
                                            DrawingPhase.READY, DrawingPhase.CHECKING) else 0.)
        if self._hardware_drawing is not None:
            progress = self._hardware_drawing.progress
        segment = (plan.error_segment if plan is not None and state.phase == DrawingPhase.ERROR
                   and plan.stroke_revision == state.stroke.revision else None)
        return DrawingRenderSnapshot(
            state.stroke, state.phase, state.error, state.preview, state.trace,
            progress, self.drawing_canvas.config.min_radius,
            state.can_submit and not self.controller.is_moving, state.can_edit,
            segment, checking.checked_points if checking else 0,
            checking.total_points if checking else 0,
            self._drawing_connection is not None
            or (not self.drawing_session_active and self.motion_link.connected),
            state.settling)

    def sync_layout(self, layout):
        # Geometry can change even when no mouse event arrives that frame.
        action = self.drawing_canvas.handle_event(
            pygame.event.Event(pygame.NOEVENT), layout, self.drawing_state)
        self._dispatch_drawing_action(action)
        panel = self.control_panel.geometry.panel
        if (panel.width, panel.height) != (
            layout.controls.width,
            layout.controls.height,
        ):
            self.control_panel.resize(layout.controls)
        if self.comm_bar is None:
            self.comm_bar = CommBar(layout.comm)
        else:
            bar = self.comm_bar.geometry.bar
            if (bar.x, bar.y, bar.width, bar.height) != (
                layout.comm.x,
                layout.comm.y,
                layout.comm.width,
                layout.comm.height,
            ):
                self.comm_bar.resize(layout.comm)
        self._sync_drawing_connection_lock()

    @property
    def _serial_isolated(self):
        return (self.drawing_session_active and self._drawing_connection is None) or bool(
            self.comm_bar is not None and self.comm_bar.disconnect_error)

    def _sync_drawing_connection_lock(self):
        if self.comm_bar is not None:
            self.comm_bar.connection_block_reason = (
                DRAWING_CONNECT_BLOCK if self.drawing_session_active else None)

    def _sync_hardware_link(self):
        link = None
        if self.comm_bar is not None and not self._serial_isolated:
            link = self.comm_bar.link
        self.motion_link.attach(link)

        if self._confirm_zero:
            # Gửi $M,0,0,0,0 một lần duy nhất làm lệnh xác nhận gốc vật lý.
            if (not self._confirm_zero_sent
                    and link is not None
                    and self.motion_link.ready_for_home):
                self.motion_link.submit(np.asarray([0.0, 0.0, 0.0], dtype=float))
                self._report_motion_error()
                self._confirm_zero_sent = True
        self.hardware_home.attach(link)
        self.hardware_home.poll()

        state = self.drawing_state
        if (self._drawing_connection is not None
                and (state.settling or state.phase in (*DRAWING_BUSY_PHASES, DrawingPhase.READY))
                and (link is not self._drawing_connection or not link.is_open())):
            self.drawing_canvas.cancel_capture(state, 'STM32 disconnected.')
            self._drawing_failed('STM32 connection lost. Clear the stroke before reconnecting.')

    def _update_home_controls(self):
        connected = self.motion_link.connected
        ready = self.motion_link.ready_for_home and not self.hardware_home.waiting
        self.control_panel.hardware_connected = connected
        self.control_panel.set_home_enabled = ready
        self.control_panel.go_home_enabled = not connected or (ready and self.hardware_home.pose is not None)

    def _report_home_notice(self):
        notice = self.hardware_home.take_notice()
        if notice is not None:
            if self.hardware_home.position_error is not None:
                self.motion_link.invalidate_position(self.hardware_home.position_error)
            self.status_text = notice
            if self.comm_bar is not None:
                self.comm_bar.add_log(INFO, notice)

    def handle_event(self, event, layout):
        """Route one event; return False when the application should quit."""
        if event.type == pygame.QUIT:
            self._stop_motion()
            return False
        self._sync_drawing_connection_lock()
        # Dropdown/bar consumes its own overlay before a canvas down is admitted.
        if self.comm_bar is not None and self.comm_bar.handle_event(event):
            # Connect/Disconnect can replace the resource during dispatch.
            # Drop pending data before a later frame can flush a closed link.
            self._sync_hardware_link()
            self._report_motion_error()
            self._report_home_notice()
            self._update_home_controls()
            return True
        if (event.type == pygame.MOUSEBUTTONDOWN and event.button == 1
                and self.drawing_state.can_edit
                and drawing_geometry(layout.map).canvas.contains(event.pos)):
            if not self._admit_drawing():
                return True
        self._sync_hardware_link()
        self._report_home_notice()
        action = self.drawing_canvas.handle_event(event, layout, self.drawing_state)
        self._dispatch_drawing_action(action)
        if event.type == pygame.WINDOWFOCUSLOST:
            self._stop_motion()
        source = ('drawing' if (self.drawing_state.phase in DRAWING_BUSY_PHASES
                                or self.drawing_state.settling)
                  else self.controller.source)
        panel_result = self.control_panel.handle_event(
            event, self.desired_angles_degrees(), source)
        self._dispatch_panel_result(panel_result)
        return True

    def _admit_drawing(self):
        if self.controller.is_moving:
            self.status_text = 'Stop the current motion before drawing.'
            return False
        self._sync_hardware_link()
        self._report_home_notice()
        if self.comm_bar is not None and self.comm_bar.disconnect_error:
            self.status_text = self.comm_bar.disconnect_error
            return False
        if self.hardware_home.waiting:
            self.status_text = 'Wait for the STM32 Home response before drawing.'
            return False
        if self.motion_link.motion_pending:
            self.status_text = 'Wait for the last STM32 move to finish before drawing.'
            return False
        link = self.comm_bar.link if self.comm_bar is not None else None
        if self.drawing_session_active:
            if self._drawing_connection is not None and (
                    link is not self._drawing_connection or not link.is_open()):
                self.status_text = 'Clear the stroke before reconnecting the STM32.'
                return False
        elif link is not None:
            if not link.is_open():
                self.status_text = 'Reconnect the STM32 before drawing.'
                return False
            self._drawing_connection = link
        self.drawing_session_active = True
        self._sync_drawing_connection_lock()
        self.control_panel.cancel_interaction()
        return True

    def _dispatch_drawing_action(self, action):
        if action is None:
            return
        state = self.drawing_state
        if action.kind == 'clear':
            self.drawing_check_progress = None
            self.drawing_planner = None
            self.drawing_plan = None
            self.drawing_session_active = False
            self._drawing_connection = None
            self._hardware_drawing = None
            self._sync_drawing_connection_lock()
            self.status_text = IDLE_STATUS_TEXT
        elif action.kind == 'error':
            self.status_text = state.error
        elif action.kind == 'stroke_changed':
            self.drawing_check_progress = None
            self.drawing_plan = None
            self._hardware_drawing = None
            mode = 'STM32 · Motors 1–3' if self._drawing_connection is not None else 'Simulation'
            self.status_text = (f'Stroke ready. Press OK. {mode}.'
                                if state.phase == DrawingPhase.READY else
                                f'Recording stroke. {mode}.')
        elif action.kind == 'submit':
            if not self.drawing_session_active or self.controller.is_moving:
                self.status_text = 'Stop the current motion before OK.'
                return
            start = self.controller.q_current
            self._hardware_drawing = None
            self._drawing_start_position = None
            if self._drawing_connection is not None:
                if self.motion_link.motion_pending or self.hardware_home.waiting:
                    self.status_text = 'Wait for the current STM32 request before OK.'
                    return
                position = self.motion_link.confirmed_position
                if position is None:
                    self._drawing_failed(self.motion_link.error
                                         or 'STM32 drawing needs a calibrated robot at rest.')
                    return
                self._drawing_start_position = position
                start = motor_angles_to_sim_radians(np.asarray(position) / 100.)
            state.phase = DrawingPhase.CHECKING
            state.error = None
            state.preview = ()
            self.drawing_plan = None
            self.drawing_check_progress = None
            self.drawing_planner = DrawingPlanner(
                state.stroke, start, self.drawing_canvas.config,
                self.controller.config, safe_radius=SAFE_TARGET_RADIUS)
            self.control_panel.cancel_interaction()
            self.status_text = 'Checking the complete stroke.'

    def _finish_drawing_preflight(self, plan):
        self.drawing_planner = None
        self.drawing_plan = plan
        state = self.drawing_state
        if plan.stroke_revision != state.stroke.revision:
            self._drawing_failed('Stroke changed; redraw and check the new stroke.')
            return
        if not plan.valid:
            self._drawing_failed(plan.error)
            return
        if self._drawing_connection is not None:
            self.drawing_check_progress = None
            self._hardware_drawing = HardwareDrawing(
                plan, self._drawing_start_position, self.motion_link.guard.calibration,
                sim_radians_to_motor_angles, motor_angles_to_sim_radians,
                test_mode=self.hardware_test)
            self.status_text = 'Checking the STM32 approach and stroke limits.'
            return
        command = self.controller.start_drawing(plan)
        if not command.accepted:
            self._drawing_failed(command.error)
            return
        state.preview = plan.points
        state.trace = ()
        state.phase = self.controller.drawing_phase
        self.status_text = 'Approaching the first drawing point. Simulation only.'

    def _step_hardware_drawing(self):
        runner = self._hardware_drawing
        state = self.drawing_state
        if runner.checking:
            runner.check_batch(self.motion_link)
            if runner.error is not None:
                self._drawing_failed(runner.error)
            elif not runner.checking:
                result = self.controller.sync_confirmed_pose(self.drawing_plan.start_angles)
                if not result.accepted:
                    self._drawing_failed(result.error)
                    return
                state.preview = self.drawing_plan.points
                state.trace = ()
                state.phase = DrawingPhase.APPROACHING
                self.status_text = ('DRAWING TEST: scaled 1/360, +/-0.50 deg; TCP uncalibrated.'
                                    if self.hardware_test else
                                    'STM32 is approaching the first point with Motors 1–3.')
            return

        self.motion_link.flush()
        waypoint = runner.advance(self.motion_link)
        if runner.error is not None:
            self._drawing_failed(runner.error)
        elif waypoint is not None:
            result = self.controller.sync_confirmed_pose(waypoint.pose)
            if not result.accepted:
                self._drawing_failed(result.error)
                return
            if waypoint.stroke_arc is not None:
                tcp = forward_kinematics_positions(self.controller.q_current)[-1]
                state.trace += (tuple(tcp),)
            if state.settling:
                state.settling = False
                self.status_text = 'Stopped. STM32 confirmed its last drawing waypoint.'
                return
            if waypoint.stroke_arc is not None:
                state.phase = DrawingPhase.DRAWING
                self.status_text = ('DRAWING TEST: sending scaled Motors 1–3; waiting for DONE.'
                                    if self.hardware_test else
                                    'STM32 is following the stroke with Motors 1–3.')
            if runner.finished:
                state.phase = DrawingPhase.COMPLETED
                self.status_text = ('Drawing test completed. STM32 confirmed the scaled commands.'
                                    if self.hardware_test else
                                    'STM32 confirmed the final drawing waypoint.')

    def _drawing_failed(self, error):
        if self._drawing_connection is not None:
            self.motion_link.cancel_pending()
            if self.drawing_planner is not None:
                self.drawing_planner.cancel()
                self.drawing_planner = None
            if self.comm_bar is not None:
                self.comm_bar.add_log(INFO, error)
        self.drawing_state.phase = DrawingPhase.ERROR
        self.drawing_state.error = error
        self.drawing_state.settling = False
        self.status_text = error

    def _stop_motion(self):
        state = self.drawing_state
        hardware_moving = self.motion_link.cancel_pending()
        if self._hardware_drawing is not None and hardware_moving:
            state.settling = state.settling or state.phase in (
                DrawingPhase.APPROACHING, DrawingPhase.DRAWING)
        if self.drawing_planner is not None:
            self.drawing_planner.cancel()
            self.drawing_planner = None
        self.controller.stop()
        self._collect_drawing_samples()
        action = self.drawing_canvas.cancel_capture(state, 'Stroke interrupted; redraw.')
        if action is not None:
            self._dispatch_drawing_action(action)
        else:
            if self.drawing_session_active and state.phase in (
                    DrawingPhase.CHECKING, DrawingPhase.APPROACHING, DrawingPhase.DRAWING):
                state.phase = DrawingPhase.STOPPED
            self.status_text = (state.error if state.phase == DrawingPhase.ERROR and state.error
                                else 'Motion stopped; the current pose was kept.')
        if hardware_moving:
            self.status_text = 'PC motion stopped. STM32 may finish the already sent move.'

    def _collect_drawing_samples(self):
        samples = self.controller.drain_drawing_samples()
        if samples:
            self.drawing_state.trace += tuple(sample.tcp for sample in samples)

    def step(self, dt):
        """Advance the controller by dt seconds and report the current pose."""
        self._sync_hardware_link()
        source_at_start = self.controller.source
        if self.drawing_planner is not None:
            plan_or_progress = self.drawing_planner.step()
            if isinstance(plan_or_progress, DrawingPlan):
                self._finish_drawing_preflight(plan_or_progress)
            else:
                self.drawing_check_progress = plan_or_progress
            # A plan accepted this frame starts advancing on the next frame.
            return self.controller.q_current
        if (self._hardware_drawing is not None and (self.drawing_state.settling
                or self.drawing_state.phase in
                (DrawingPhase.CHECKING, DrawingPhase.APPROACHING, DrawingPhase.DRAWING))):
            self._step_hardware_drawing()
            self._update_home_controls()
            return self.controller.q_current
        q_current = self.controller.update(dt)
        self._collect_drawing_samples()
        if not self._serial_isolated and not self.hardware_home.waiting:
            self.motion_link.flush()
        if source_at_start == 'drawing':
            if self.controller.drawing_error:
                self._drawing_failed(self.controller.drawing_error)
            elif self.controller.drawing_phase is not None:
                self.drawing_state.phase = self.controller.drawing_phase
                if self.drawing_state.phase == DrawingPhase.DRAWING:
                    self.status_text = 'Drawing the stroke. Simulation only.'
            else:
                self.drawing_state.phase = DrawingPhase.COMPLETED
                self.status_text = 'Drawing completed. Simulation only; COM disconnected.'
        if source_at_start is not None and self.controller.source is None:
            if source_at_start == "target" and self.target_position is not None:
                self.status_text = (
                    f"At target X={self.target_position[0]:.2f}, "
                    f"Z={self.target_position[2]:.2f}. Simulation only."
                )
            elif source_at_start == "home" and not self.motion_link.connected:
                self.status_text = "At the simulation home pose."
        self._report_motion_error()
        self._report_home_notice()
        self._update_home_controls()
        return q_current

    def _dispatch_panel_result(self, panel_result):
        if panel_result.error:
            self.status_text = panel_result.error
        for action in panel_result.actions:
            self._dispatch_panel_action(action)

    def _submit_target_to_link(self, motor_angles=None):
        """Forward an accepted target as motor angles; Motor 4 stays reserved."""
        if self._serial_isolated or self.hardware_home.waiting:
            return
        if motor_angles is None:
            motor_angles = sim_radians_to_motor_angles(self.controller.q_target)
        self.motion_link.submit(motor_angles)
        self._report_motion_error()

    def _report_motion_error(self):
        error = self.motion_link.error
        if error and not self._serial_isolated:
            self.status_text = error
            if self.comm_bar is not None and error != self._reported_motion_error:
                self.comm_bar.add_log(INFO, error)
        self._reported_motion_error = error

    def _dispatch_panel_action(self, action):
        if action.kind == "stop":
            self._stop_motion()
        elif (action.kind in ('home', 'set_home', 'manual_joint')
              and (self.drawing_state.phase in DRAWING_BUSY_PHASES or self.drawing_state.settling)):
            self.status_text = 'Stop drawing before changing motion source.'
        elif action.kind in ('home', 'set_home', 'manual_joint') and self.hardware_home.waiting:
            self.status_text = 'Wait for the STM32 Home response.'
        elif action.kind == "set_home":
            self._set_hardware_home()
        elif action.kind == "home":
            self._go_home()
        elif action.kind == "manual_joint":
            command = self.controller.set_manual_joint(
                action.joint_index, math.radians(action.value)
            )
            if not command.accepted:
                self.status_text = command.error
            else:
                self._submit_target_to_link()
        elif action.kind == "speed":
            command = self.controller.set_speed_degrees_per_second(action.value)
            if not command.accepted:
                self.status_text = command.error
        # "step" only changes panel-local state; nothing to route.

    def _set_hardware_home(self):
        if self._serial_isolated or not self.motion_link.connected:
            self.status_text = 'Connect the STM32 before using Set Home.'
        elif self.controller.is_moving or not self.motion_link.ready_for_home:
            self.status_text = 'Set Home requires a calibrated robot at rest.'
        elif self.hardware_home.request(save=True):
            self.status_text = 'Saving Home in STM32 Flash…'
        self._report_home_notice()

    def _go_home(self):
        hardware = self.motion_link.connected
        home_angles = SIM_HOME_MOTOR_ANGLES_DEG
        motor_angles = None
        if hardware:
            if not self.motion_link.ready_for_home:
                self.status_text = 'Go Home requires a calibrated robot at rest.'
                return
            if self.hardware_home.pose is None:
                self.status_text = 'No confirmed hardware Home. Use Set Home first.'
                return
            home_angles = np.asarray(self.hardware_home.pose) / 100.0
            motor_angles = np.radians(home_angles)
            error = self.motion_link.home_move_error(motor_angles)
            if error is not None:
                self.status_text = f'Go Home blocked: {error}'
                return

        command = self.controller.move_home(motor_angles_to_sim_radians(home_angles))
        if not command.accepted:
            self.status_text = command.error
            return
        if hardware:
            self.status_text = 'Returning to the saved hardware Home.'
            self._submit_target_to_link(motor_angles)
        else:
            self.status_text = 'Returning to the simulation home pose.'

def _draw_target_marker(camera, target_position):
    glMatrixMode(GL_MODELVIEW)
    glLoadMatrixf(camera.viewMatrix.T)
    draw_target_point(
        [target_position[0], 0.025, target_position[2]], size=12
    )


def _create_workspace_camera():
    camera = Camera(angleOfView=50, aspectRatio=1, near=0.1, far=100.0)
    camera.setPosition([6.0, 4.5, 8.0])
    camera.lookAt(np.array([0.0, 1.0, 0.0]), up=np.array([0.0, 1.0, 0.0]))
    return camera


def _frame_sizes():
    logical_size = pygame.display.get_window_size()
    # pygame-ce keeps the display surface at its set_mode size when the OS
    # resizes a RESIZABLE OpenGL window, so the framebuffer size must come
    # from the window itself. Without SCALED and without DPI scaling the
    # client size equals the GL drawable size.
    framebuffer_size = logical_size
    if min(*logical_size) <= 0:
        return (1280, 720), (1280, 720)
    return logical_size, framebuffer_size


def _target_from_click(position, layout, current_angles):
    target, clamped = _ground_position_from_click(position, layout)
    if target is None:
        return None, None, False

    solution = inverse_kinematics_optimized(target, current_angles)
    if solution is None:
        return None, "No IK solution; the current pose was kept.", clamped

    destination = np.array(solution, dtype=float)
    destination[0] = normalize_motor1_angle(destination[0])
    safe, _heights = check_ground_collision(destination)
    if not safe:
        return None, "Ground-contact check rejected the target; pose was kept.", clamped
    return (target, destination), None, clamped


def _ground_position_from_click(position, layout):
    canvas = map_canvas(layout.map, padding=10, header_height=44, footer_height=20)
    if not canvas.contains(position):
        return None, False

    pixels_per_unit = map_pixels_per_unit(canvas, SAFE_TARGET_RADIUS)
    raw_x, raw_z = map_to_world(position, canvas, pixels_per_unit)
    x, z = map_to_world(
        position, canvas, pixels_per_unit, max_radius=SAFE_TARGET_RADIUS
    )
    clamped = not math.isclose(math.hypot(raw_x, raw_z), math.hypot(x, z), abs_tol=1e-9)
    target = clamp_ground_target([x, 0.0, z])
    return target, clamped


def run_simulation(*, confirm_hardware_zero=False, hardware_test=False):
    pygame.init()
    initial_size = (1280, 720)
    display_flags = pygame.DOUBLEBUF | pygame.OPENGL | pygame.RESIZABLE
    pygame.display.set_mode(initial_size, display_flags)
    pygame.display.set_caption(
        "ProjectCDT - Robot Workspace (DRAWING TEST +/-0.50 deg)"
        if hardware_test else "ProjectCDT - Robot Workspace (Simulation)")

    scene = Scene()
    renderer = Renderer()
    ui_renderer = UIRenderer()
    camera = _create_workspace_camera()

    joints = build_robot_4dof(scene)
    initial_layout = calculate_layout(*initial_size)
    session = SimulationSession(initial_layout.controls, initial_layout.comm,
                                confirm_hardware_zero=confirm_hardware_zero,
                                hardware_test=hardware_test)
    clock = pygame.time.Clock()
    running = True

    try:
        while running:
            logical_size, framebuffer_size = _frame_sizes()
            layout = calculate_layout(*logical_size)
            session.sync_layout(layout)

            # pygame-ce uses one active display; events are drained every frame.
            # https://pyga.me/docs/ref/display.html
            # https://pyga.me/docs/ref/event.html
            for event in pygame.event.get():
                if not session.handle_event(event, layout):
                    running = False

            q_current = session.step(clock.tick(60) / 1000.0)
            apply_joint_rotations(joints, q_current.tolist())
            logical_width, logical_height = logical_size
            framebuffer_width, framebuffer_height = framebuffer_size
            scale_x = framebuffer_width / logical_width
            scale_y = framebuffer_height / logical_height
            view_x = round(layout.view.x * scale_x)
            view_y = round(
                framebuffer_height - (layout.view.y + layout.view.height) * scale_y
            )
            view_width = max(1, round(layout.view.width * scale_x))
            view_height = max(1, round(layout.view.height * scale_y))

            glDisable(GL_SCISSOR_TEST)
            glViewport(0, 0, framebuffer_width, framebuffer_height)
            glClearColor(0.055, 0.075, 0.085, 1.0)
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
            glEnable(GL_SCISSOR_TEST)
            glScissor(view_x, view_y, view_width, view_height)
            glClear(GL_DEPTH_BUFFER_BIT)
            glViewport(view_x, view_y, view_width, view_height)
            glDisable(GL_SCISSOR_TEST)

            camera.updateProjectionMatrix(view_width / view_height)
            glMatrixMode(GL_PROJECTION)
            glLoadMatrixf(camera.projectionMatrix.T)
            glMatrixMode(GL_MODELVIEW)
            camera.updateViewMatrix()
            glLoadMatrixf(camera.viewMatrix.T)

            glBegin(GL_QUADS)
            glColor3f(0.2, 0.2, 0.2)
            glVertex3f(-5, 0, -5)
            glVertex3f(5, 0, -5)
            glVertex3f(5, 0, 5)
            glVertex3f(-5, 0, 5)
            glEnd()
            draw_grid(size=10, divisions=20)
            renderer.render(scene, camera)

            drawing_snapshot = session.drawing_render_snapshot()
            draw_drawing_trace(camera, drawing_snapshot.trace)

            if session.target_position is not None:
                _draw_target_marker(camera, session.target_position)

            tcp_position = forward_kinematics_positions(q_current)[-1]
            ui_renderer.draw(
                layout,
                logical_size,
                framebuffer_size,
                SAFE_TARGET_RADIUS,
                q_current,
                session.target_position,
                tcp_position,
                session.status_text,
                control_panel=session.control_panel,
                desired_angles_degrees=session.desired_angles_degrees(),
                motion_source=session.controller.source,
                comm_bar=session.comm_bar,
                drawing_snapshot=drawing_snapshot,
            )
            pygame.display.flip()
    finally:
        if session.comm_bar is not None:
            session.comm_bar.disconnect()
        ui_renderer.close()
        pygame.quit()


def main(argv=None):
    parser = argparse.ArgumentParser(description="Robot simulation and serial controls.")
    parser.add_argument('--confirm-hardware-zero', action='store_true',
                        help='Confirm the first connection is to a calibrated robot at startup zero.')
    parser.add_argument('--hardware-test', action='store_true',
                        help='Send drawing angles scaled 1/360, bounded to +/-0.50 degrees.')
    args = parser.parse_args(argv)
    if args.hardware_test and not args.confirm_hardware_zero:
        parser.error('--hardware-test requires --confirm-hardware-zero')
    run_simulation(confirm_hardware_zero=args.confirm_hardware_zero,
                   hardware_test=args.hardware_test)


if __name__ == "__main__":
    main()
