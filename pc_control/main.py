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
    inverse_kinematics_optimized,
    _wrap_to_pi,
)
from robot.robot_builder import apply_joint_rotations, build_robot_4dof
from robot.target_object import create_target_cube
from ui.layout import (
    calculate_layout,
    map_canvas,
    map_pixels_per_unit,
    map_to_world,
    map_tool_buttons,
)


SAFE_TARGET_RADIUS = GROUND_TARGET_MAX_RADIUS - 0.02
TWO_PI = 2 * math.pi
SIM_HOME_MOTOR_ANGLES_DEG = np.array([0.0, 0.86, -14.76], dtype=float)
WRIST_HOME_DEG = 0.0
MOTOR_TO_SIM_SIGNS = np.array([-1.0, 1.0, 1.0], dtype=float)

STATE_IDLE = 0
STATE_ROTATING_BASE = 1
STATE_MOVING_ARM = 2


def normalize_yaw(angle):
    return angle % TWO_PI


def shortest_yaw_delta(current, target):
    return (target - current + math.pi) % TWO_PI - math.pi


def motor_angles_to_sim_radians(motor_angles_deg):
    motor_angles_deg = np.asarray(motor_angles_deg, dtype=float)
    if motor_angles_deg.shape != (3,):
        raise ValueError("Expected [motor1, motor2, motor3] angles in degrees")

    yaw_deg, shoulder_deg, elbow_deg = motor_angles_deg * MOTOR_TO_SIM_SIGNS
    q = np.radians([yaw_deg, shoulder_deg, elbow_deg, WRIST_HOME_DEG])
    q[0] = normalize_yaw(q[0])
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


def compute_joint_positions(angles):
    q1, q2, q3, q4 = angles
    base_pos = np.array([0.0, 1.27, 0.0])
    link_lengths = (1.2, 1.2, 1.0)

    positions = [base_pos]
    position = base_pos.copy()
    total_pitch = 0.0
    for length, joint_angle in zip(link_lengths, (q2, q3, q4)):
        total_pitch += joint_angle
        horizontal = length * math.cos(total_pitch)
        position = position + np.array(
            [horizontal * math.sin(q1), length * math.sin(total_pitch),
             horizontal * math.cos(q1)]
        )
        positions.append(position)
    return positions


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
    surface = pygame.display.get_surface()
    framebuffer_size = surface.get_size() if surface is not None else logical_size
    if min(*logical_size, *framebuffer_size) <= 0:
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
    destination[0] = normalize_yaw(destination[0])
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
    curr_q = motor_angles_to_sim_radians(SIM_HOME_MOTOR_ANGLES_DEG)
    apply_joint_rotations(joints, curr_q.tolist())

    # The green block is a placed object. A map click changes only the target marker.
    object_position = np.array([0.9, 0.0, 0.9], dtype=float)
    object_cube = create_target_cube(scene, object_position, size=0.2)
    target_position = None
    dest_q = curr_q.copy()
    state = STATE_IDLE
    movement_step = 0.05
    status_text = "Click inside the map to choose a ground target."
    active_tool = "target"
    clock = pygame.time.Clock()
    running = True

    try:
        while running:
            logical_size, framebuffer_size = _frame_sizes()
            layout = calculate_layout(*logical_size)

            # pygame-ce uses one active display; events are drained every frame.
            # https://pyga.me/docs/ref/display.html
            # https://pyga.me/docs/ref/event.html
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                    if layout.map.contains(event.pos):
                        tool_buttons = map_tool_buttons(layout.map)
                        if tool_buttons["target"].contains(event.pos):
                            active_tool = "target"
                            status_text = "Target tool selected. Click the map to move the robot."
                        elif tool_buttons["object"].contains(event.pos):
                            active_tool = "object"
                            status_text = "Object placement selected. Placement does not move the robot."
                        elif active_tool == "object":
                            placed_object, clamped = _ground_position_from_click(event.pos, layout)
                            if placed_object is not None:
                                object_position = placed_object
                                object_cube.update_position(object_position)
                                clamp_note = " (clamped to the safe model radius)" if clamped else ""
                                status_text = (
                                    f"Object placed: X={object_position[0]:.2f}, "
                                    f"Z={object_position[2]:.2f}{clamp_note}; robot unchanged."
                                )
                        else:
                            result, error, clamped = _target_from_click(
                                event.pos, layout, curr_q
                            )
                            if error is not None:
                                status_text = error
                            elif result is not None:
                                target_position, dest_q = result
                                state = STATE_ROTATING_BASE
                                clamp_note = " (clamped to the safe model radius)" if clamped else ""
                                status_text = (
                                    f"Target accepted: X={target_position[0]:.2f}, "
                                    f"Z={target_position[2]:.2f}{clamp_note}; base then arm."
                                )

            if state == STATE_ROTATING_BASE:
                delta = shortest_yaw_delta(curr_q[0], dest_q[0])
                if abs(delta) > 0.01:
                    curr_q[0] = normalize_yaw(
                        curr_q[0] + np.sign(delta) * min(movement_step, abs(delta))
                    )
                    apply_joint_rotations(joints, curr_q.tolist())
                else:
                    curr_q[0] = normalize_yaw(dest_q[0])
                    state = STATE_MOVING_ARM

            elif state == STATE_MOVING_ARM:
                reached = True
                for index in (1, 2, 3):
                    delta = dest_q[index] - curr_q[index]
                    if abs(delta) > 0.01:
                        curr_q[index] += np.sign(delta) * min(movement_step, abs(delta))
                        reached = False
                    else:
                        curr_q[index] = dest_q[index]

                apply_joint_rotations(joints, curr_q.tolist())
                if reached:
                    state = STATE_IDLE
                    status_text = (
                        f"At target X={target_position[0]:.2f}, "
                        f"Z={target_position[2]:.2f}. Simulation only."
                    )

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

            if target_position is not None:
                _draw_target_marker(camera, target_position)

            tcp_position = compute_joint_positions(curr_q)[-1]
            ui_renderer.draw(
                layout,
                logical_size,
                framebuffer_size,
                SAFE_TARGET_RADIUS,
                curr_q,
                active_tool,
                object_cube.getPosition(),
                target_position,
                tcp_position,
                status_text,
            )
            pygame.display.flip()
            clock.tick(60)
    finally:
        ui_renderer.close()
        pygame.quit()


def main():
    run_simulation()


if __name__ == "__main__":
    main()
