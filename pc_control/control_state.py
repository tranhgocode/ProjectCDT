"""Shared simulation limits and pose validation; bounds are not mechanical limits."""

from dataclasses import dataclass
import math

import numpy as np

from robot.kinematics import GROUND_LEVEL, forward_kinematics_positions


@dataclass(frozen=True)
class SimulationConfig:
    # Motor 1 is cyclic. Motors 2-4 use model ranges, not hardware limits.
    joint_limits_degrees: tuple[tuple[float, float] | None, ...]
    max_speed_degrees_per_second: float = 90.0
    manual_step_degrees: tuple[float, ...] = (1.0, 5.0)
    sample_step_degrees: float = 1.0
    floor_tolerance: float = 1e-3
    scope: str = "Model-space joint bounds; not mechanical limits."


SIMULATION_CONFIG = SimulationConfig(
    joint_limits_degrees=(None, (-90.0, 90.0), (-180.0, 180.0), (-180.0, 180.0))
)


@dataclass(frozen=True)
class PoseValidation:
    valid: bool
    error: str | None = None
    angles_radians: np.ndarray | None = None
    joint_positions: tuple[np.ndarray, ...] | None = None


def normalize_motor1_angle(angle):
    return angle % (2.0 * math.pi)


def validate_simulation_pose(angles, config=SIMULATION_CONFIG):
    """Check shape, finite angles, model bounds, and general floor clearance."""
    try:
        q = np.array(angles, dtype=float, copy=True)
    except (TypeError, ValueError):
        return PoseValidation(False, "Angles must be numeric.")

    if q.shape != (4,):
        return PoseValidation(False, "Expected exactly four joint angles.")
    if not np.isfinite(q).all():
        return PoseValidation(False, "Joint angles must be finite.")

    q[0] = normalize_motor1_angle(q[0])
    for index, limits in enumerate(config.joint_limits_degrees):
        if limits is None:
            continue
        angle_degrees = math.degrees(q[index])
        minimum, maximum = limits
        if not minimum <= angle_degrees <= maximum:
            return PoseValidation(
                False,
                f"Motor {index + 1} outside model range [{minimum:g}, {maximum:g}] degrees.",
                q,
            )

    positions = tuple(forward_kinematics_positions(q))
    for index, position in enumerate(positions[1:], start=1):
        if position[1] < GROUND_LEVEL - config.floor_tolerance:
            return PoseValidation(
                False,
                f"Arm link {index} crosses the ground plane.",
                q,
                positions,
            )

    return PoseValidation(True, None, q, positions)
