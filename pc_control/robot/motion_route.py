"""Validated waypoint routes for automatic ground-target and Home moves."""

from dataclasses import dataclass
import math

import numpy as np

from control_state import SIMULATION_CONFIG, validate_simulation_pose
from robot.motion_controller import validate_motion_path


@dataclass(frozen=True)
class MotionLeg:
    target_radians: tuple[float, float, float, float]
    motor1_then_arm: bool = False


@dataclass(frozen=True)
class MotionRoute:
    valid: bool
    kind: str
    legs: tuple[MotionLeg, ...] = ()
    error: str | None = None


def _leg(target, motor1_then_arm=False):
    return MotionLeg(tuple(float(angle) for angle in target), motor1_then_arm)


def _invalid_route(message):
    return MotionRoute(False, "invalid", (), message)


def plan_automatic_route(start, destination, config=SIMULATION_CONFIG):
    """Plan and validate one automatic move; manual control must stay direct."""
    start_check = validate_simulation_pose(start, config)
    if not start_check.valid:
        return _invalid_route(f"Start pose invalid: {start_check.error}")
    end_check = validate_simulation_pose(destination, config)
    if not end_check.valid:
        return _invalid_route(f"End pose invalid: {end_check.error}")

    current = start_check.angles_radians
    target = end_check.angles_radians
    direct = validate_motion_path(current, target, config, motor1_then_arm=True)
    if direct.valid:
        return MotionRoute(True, "direct", (_leg(target, motor1_then_arm=True),))

    motor1_pose = current.copy()
    motor1_pose[0] = target[0]
    raised_pose = motor1_pose.copy()
    raised_pose[1] = math.radians(90.0)
    high_pose = raised_pose.copy()
    high_pose[2:4] = target[2:4]
    fallback_legs = (
        ("Motor 1 rotation", motor1_pose, True),
        ("Motor 2 lift", raised_pose, False),
        ("high arm reposition", high_pose, False),
        ("Motor 2 lower", target, False),
    )

    previous = current
    legs = []
    for label, waypoint, motor1_then_arm in fallback_legs:
        result = validate_motion_path(
            previous, waypoint, config, motor1_then_arm=motor1_then_arm
        )
        if not result.valid:
            return _invalid_route(
                f"Direct path rejected ({direct.error}); fallback {label} failed: "
                f"{result.error}"
            )
        legs.append(_leg(waypoint, motor1_then_arm))
        previous = np.asarray(waypoint, dtype=float)

    return MotionRoute(True, "raised-clearance", tuple(legs))
