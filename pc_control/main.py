import math

import numpy as np
import pygame
from OpenGL.GL import *

from core.camera import Camera
from core.scene import Scene
from graphics.drawing_utils import draw_grid, draw_target_point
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
from simulation_controller import SimulationController
from ui.comm_bar import CommBar
from ui.control_panel import ControlPanel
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

IDLE_STATUS_TEXT = "Click inside the map to choose a ground target."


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

    def __init__(self, controls_rect, comm_rect=None):
        self.controller = SimulationController(
            motor_angles_to_sim_radians(SIM_HOME_MOTOR_ANGLES_DEG)
        )
        self.control_panel = ControlPanel(controls_rect)
        self.comm_bar = CommBar(comm_rect) if comm_rect is not None else None
        self.motion_link = MotionLink()
        # A map click only moves the ground target marker.
        self.target_position = None
        self.status_text = IDLE_STATUS_TEXT

    @property
    def tcp_position(self):
        return forward_kinematics_positions(self.controller.q_current)[-1]

    def desired_angles_degrees(self):
        return tuple(float(value) for value in np.degrees(self.controller.q_target))

    def sync_layout(self, layout):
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

    def handle_event(self, event, layout):
        """Route one event; return False when the application should quit."""
        if event.type == pygame.QUIT:
            return False
        if self.comm_bar is not None:
            # Idempotent: rebinding the same link keeps throttle state, and
            # it must precede dispatch so submits see the current link.
            self.motion_link.attach(self.comm_bar.link)
        if self.comm_bar is not None and self.comm_bar.handle_event(event):
            return True
        if event.type == pygame.WINDOWFOCUSLOST:
            self.controller.on_focus_lost()
        panel_result = self.control_panel.handle_event(
            event, self.desired_angles_degrees(), self.controller.source
        )
        self._dispatch_panel_result(panel_result)
        if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            self._handle_map_click(event.pos, layout)
        return True

    def step(self, dt):
        """Advance the controller by dt seconds and report the current pose."""
        source_at_start = self.controller.source
        q_current = self.controller.update(dt)
        self.motion_link.flush()
        if source_at_start is not None and self.controller.source is None:
            if source_at_start == "target" and self.target_position is not None:
                self.status_text = (
                    f"At target X={self.target_position[0]:.2f}, "
                    f"Z={self.target_position[2]:.2f}. Simulation only."
                )
            elif source_at_start == "home":
                self.status_text = "At the simulation home pose."
        return q_current

    def _dispatch_panel_result(self, panel_result):
        if panel_result.error:
            self.status_text = panel_result.error
        for action in panel_result.actions:
            self._dispatch_panel_action(action)

    def _submit_target_to_link(self):
        """Forward an accepted target as motor angles; Motor 4 stays reserved."""
        self.motion_link.submit(
            sim_radians_to_motor_angles(self.controller.q_target)
        )

    def _dispatch_panel_action(self, action):
        if action.kind == "stop":
            self.controller.stop()
            self.status_text = "Motion stopped; the current pose was kept."
        elif action.kind == "home":
            command = self.controller.move_home(
                motor_angles_to_sim_radians(SIM_HOME_MOTOR_ANGLES_DEG)
            )
            if command.accepted:
                self.status_text = "Returning to the simulation home pose."
                self._submit_target_to_link()
            else:
                self.status_text = command.error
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

    def _handle_map_click(self, position, layout):
        if not layout.map.contains(position):
            return
        self._move_to_map_target(position, layout)

    def _move_to_map_target(self, position, layout):
        result, error, clamped = _target_from_click(
            position, layout, self.controller.q_current
        )
        if error is not None:
            self.status_text = error
            return
        if result is None:
            return

        target_position, destination = result
        command = self.controller.move_ground_target(destination)
        if not command.accepted:
            self.status_text = command.error
            return
        self.target_position = target_position
        self._submit_target_to_link()
        clamp_note = " (clamped to the safe model radius)" if clamped else ""
        self.status_text = (
            f"Target accepted: X={target_position[0]:.2f}, "
            f"Z={target_position[2]:.2f}{clamp_note}; Motor 1 then Motors 2-4 with speed limit."
        )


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


def run_simulation():
    pygame.init()
    initial_size = (1280, 720)
    display_flags = pygame.DOUBLEBUF | pygame.OPENGL | pygame.RESIZABLE
    pygame.display.set_mode(initial_size, display_flags)
    pygame.display.set_caption("ProjectCDT - Robot Workspace (Simulation)")

    scene = Scene()
    renderer = Renderer()
    ui_renderer = UIRenderer()
    camera = _create_workspace_camera()

    joints = build_robot_4dof(scene)
    initial_layout = calculate_layout(*initial_size)
    session = SimulationSession(initial_layout.controls, initial_layout.comm)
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
            )
            pygame.display.flip()
    finally:
        if session.comm_bar is not None:
            session.comm_bar.disconnect()
        ui_renderer.close()
        pygame.quit()


def main():
    run_simulation()


if __name__ == "__main__":
    main()
