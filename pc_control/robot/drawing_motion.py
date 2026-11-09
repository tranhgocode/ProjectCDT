"""Pure Cartesian playback evaluation; robot pose ownership stays in controller."""

from bisect import bisect_right
from dataclasses import dataclass
import math

import numpy as np

from control_state import validate_simulation_pose
from robot.drawing_path import BRANCH_EPSILON, DrawingPlan, GEOMETRY_EPSILON
from robot.kinematics import forward_kinematics_positions, inverse_kinematics_optimized


@dataclass(frozen=True)
class DrawingMotionSample:
    """An accepted step, including first/vertex/final TCP samples from real FK."""

    angles_radians: tuple[float, ...]
    tcp: tuple[float, float, float]
    arc_length: float


@dataclass(frozen=True)
class DrawingPoseResult:
    valid: bool
    angles_radians: tuple[float, ...] = ()
    requested_point: tuple[float, ...] = ()
    tcp: tuple[float, ...] = ()
    error: str | None = None


def evaluate_drawing_pose(plan, arc_length, previous_angles):
    """Resolve exact polyline position with continuous-seed IK, or return an error.

    No joint interpolation, route fallback, mutation, or radius/arc clamping.
    The controller separately limits angular and Cartesian speed for each step.
    """
    if not isinstance(plan, DrawingPlan) or not plan.valid or len(plan.points) < 2:
        return DrawingPoseResult(False, error='A valid completed drawing plan is required.')
    try:
        arc = float(arc_length)
    except (TypeError, ValueError):
        return DrawingPoseResult(False, error='Arc length must be finite and within the path.')
    if not math.isfinite(arc) or not 0. <= arc <= plan.total_length:
        return DrawingPoseResult(False, error='Arc length must be finite and within the path.')
    previous = validate_simulation_pose(previous_angles, plan.simulation_config)
    if not previous.valid:
        return DrawingPoseResult(False, error=f'Previous pose invalid: {previous.error}')

    index = min(bisect_right(plan.arc_lengths, arc) - 1, len(plan.points) - 2)
    start, end = plan.arc_lengths[index:index + 2]
    fraction = (arc - start) / (end - start)
    a, b = plan.points[index:index + 2]
    x, z = b if arc == end else tuple(u + fraction * (v - u) for u, v in zip(a, b))
    target = (x, 0., z)
    radius = math.hypot(x, z)
    config = plan.drawing_config
    if not config.min_radius - GEOMETRY_EPSILON <= radius <= plan.safe_radius + GEOMETRY_EPSILON:
        return DrawingPoseResult(False, error='Drawing point outside allowed workspace radius.')
    solution = inverse_kinematics_optimized(target, previous.angles_radians.copy())
    if solution is None:
        return DrawingPoseResult(False, error='No IK solution during drawing.')
    pose = validate_simulation_pose(solution, plan.simulation_config)
    if not pose.valid:
        return DrawingPoseResult(False, error=f'Drawing pose invalid: {pose.error}')
    angles = pose.angles_radians
    tcp = forward_kinematics_positions(angles)[-1]
    if (np.linalg.norm(tcp - target) > config.tcp_tolerance
            or abs(tcp[1]) > config.plane_tolerance):
        return DrawingPoseResult(False, error='Drawing TCP does not match path/ground plane.')
    if math.sin(previous.angles_radians[2]) * math.sin(angles[2]) < -BRANCH_EPSILON:
        return DrawingPoseResult(False, error='IK elbow branch changed during drawing.')
    return DrawingPoseResult(True, tuple(float(q) for q in angles), target,
                             tuple(float(value) for value in tcp))
