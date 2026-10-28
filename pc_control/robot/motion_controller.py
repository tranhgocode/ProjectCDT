"""Shared interpolation and sampled path checks for simulation motion."""

from dataclasses import dataclass
import math

import numpy as np

from control_state import SIMULATION_CONFIG, normalize_motor1_angle, validate_simulation_pose


@dataclass(frozen=True)
class MotionPathValidation:
    valid: bool
    error: str | None = None
    sample_count: int = 0
    failing_sample_index: int | None = None


def shortest_motor1_delta(current, target):
    """Return Motor 1's signed shortest angular difference in radians."""
    return (target - current + math.pi) % (2.0 * math.pi) - math.pi


def _pose_array(angles):
    pose = np.asarray(angles, dtype=float)
    if pose.shape != (4,) or not np.isfinite(pose).all():
        raise ValueError("Expected four finite joint angles in radians")
    return pose.copy()


def interpolate_joint_pose(start, end, fraction):
    """Interpolate Motors 1-4 with shortest-path rotation for Motor 1."""
    start_pose = _pose_array(start)
    end_pose = _pose_array(end)
    if not math.isfinite(fraction) or not 0.0 <= fraction <= 1.0:
        raise ValueError("Interpolation fraction must be between zero and one")

    if fraction == 0.0:
        pose = start_pose.copy()
    elif fraction == 1.0:
        pose = end_pose.copy()
    else:
        pose = start_pose + (end_pose - start_pose) * fraction
    motor1_delta = shortest_motor1_delta(start_pose[0], end_pose[0])
    pose[0] = normalize_motor1_angle(start_pose[0] + motor1_delta * fraction)
    return pose


def _sample_segment(start, end, step_degrees):
    delta = end - start
    delta[0] = shortest_motor1_delta(start[0], end[0])
    largest_step = max(abs(np.degrees(delta)))
    count = max(1, math.ceil(largest_step / step_degrees))
    return tuple(
        interpolate_joint_pose(start, end, index / count)
        for index in range(count + 1)
    )


def sample_joint_path(start, end, config=SIMULATION_CONFIG, motor1_then_arm=False):
    """Sample a path at no more than the configured degrees per joint."""
    start_pose = _pose_array(start)
    end_pose = _pose_array(end)
    step_degrees = config.sample_step_degrees
    if not math.isfinite(step_degrees) or step_degrees <= 0:
        raise ValueError("sample_step_degrees must be positive and finite")

    if not motor1_then_arm:
        return _sample_segment(start_pose, end_pose, step_degrees)

    motor1_end = start_pose.copy()
    motor1_end[0] = normalize_motor1_angle(end_pose[0])
    base_samples = _sample_segment(start_pose, motor1_end, step_degrees)
    arm_samples = _sample_segment(motor1_end, end_pose, step_degrees)
    return base_samples + arm_samples[1:]


def validate_motion_path(
    start,
    end,
    config=SIMULATION_CONFIG,
    motor1_then_arm=False,
):
    """Validate endpoints and every interpolated sample for model bounds/floor."""
    start_check = validate_simulation_pose(start, config)
    if not start_check.valid:
        return MotionPathValidation(False, f"Start pose invalid: {start_check.error}")

    end_check = validate_simulation_pose(end, config)
    if not end_check.valid:
        return MotionPathValidation(False, f"End pose invalid: {end_check.error}")

    samples = sample_joint_path(
        start_check.angles_radians,
        end_check.angles_radians,
        config,
        motor1_then_arm,
    )
    for index, pose in enumerate(samples):
        sample_check = validate_simulation_pose(pose, config)
        if not sample_check.valid:
            return MotionPathValidation(
                False,
                f"Path sample {index}: {sample_check.error}",
                len(samples),
                index,
            )

    return MotionPathValidation(True, None, len(samples), None)
