"""Own and advance one validated simulation motion source at a time."""

from dataclasses import dataclass
import math

import numpy as np

from control_state import SIMULATION_CONFIG, validate_simulation_pose
from robot.motion_controller import (
    interpolate_joint_pose,
    shortest_motor1_delta,
    validate_motion_path,
)
from robot.motion_route import MotionLeg, MotionRoute, plan_automatic_route


@dataclass(frozen=True)
class CommandResult:
    accepted: bool
    error: str | None = None


@dataclass(frozen=True)
class _MotionSegment:
    start: np.ndarray
    end: np.ndarray
    max_delta_radians: float


class SimulationController:
    def __init__(self, initial_angles, config=SIMULATION_CONFIG):
        initial = validate_simulation_pose(initial_angles, config)
        if not initial.valid:
            raise ValueError(f"Initial pose invalid: {initial.error}")
        maximum_speed = config.max_speed_degrees_per_second
        if not math.isfinite(maximum_speed) or maximum_speed <= 0:
            raise ValueError("Configured maximum speed must be positive and finite")

        self.config = config
        self.speed_degrees_per_second = maximum_speed
        self._q_current = initial.angles_radians.copy()
        self._q_target = self._q_current.copy()
        self.source = None
        self.route = None
        self._segments = ()
        self._segment_index = 0
        self._segment_fraction = 0.0

    @property
    def q_current(self):
        return self._q_current.copy()

    @property
    def q_target(self):
        return self._q_target.copy()

    @property
    def is_moving(self):
        return self.source is not None

    def set_speed_degrees_per_second(self, speed):
        try:
            speed = float(speed)
        except (TypeError, ValueError):
            return CommandResult(False, "Speed must be numeric.")
        if not math.isfinite(speed) or not 0.0 < speed <= self.config.max_speed_degrees_per_second:
            return CommandResult(
                False,
                f"Speed must be finite and in (0, {self.config.max_speed_degrees_per_second:g}].",
            )
        self.speed_degrees_per_second = speed
        return CommandResult(True)

    def move_automatic(self, destination, source="target"):
        if source not in ("target", "home"):
            return CommandResult(False, "Automatic source must be target or home.")
        if self.source is not None:
            return CommandResult(False, "Stop the current motion before changing source.")

        route = plan_automatic_route(self._q_current, destination, self.config)
        if not route.valid:
            return CommandResult(False, route.error)
        self._start_route(route, source)
        return CommandResult(True)

    def move_ground_target(self, destination):
        return self.move_automatic(destination, source="target")

    def move_home(self, home_angles):
        return self.move_automatic(home_angles, source="home")

    def set_manual_joint(self, joint_index, angle_radians):
        if self.source not in (None, "manual"):
            return CommandResult(False, "Stop automatic motion before manual control.")
        if not isinstance(joint_index, (int, np.integer)) or not 0 <= joint_index < 4:
            return self._reject_manual("Joint index must be between zero and three.")
        try:
            angle_radians = float(angle_radians)
        except (TypeError, ValueError):
            return self._reject_manual("Joint angle must be numeric.")
        if not math.isfinite(angle_radians):
            return self._reject_manual("Joint angle must be finite.")

        base = self._q_target if self.source == "manual" else self._q_current
        target = base.copy()
        target[joint_index] = angle_radians
        return self.set_manual_target(target)

    def set_manual_target(self, target):
        if self.source not in (None, "manual"):
            return CommandResult(False, "Stop automatic motion before manual control.")

        pose = validate_simulation_pose(target, self.config)
        if not pose.valid:
            return self._reject_manual(pose.error)
        path = validate_motion_path(
            self._q_current, pose.angles_radians, self.config, motor1_then_arm=False
        )
        if not path.valid:
            return self._reject_manual(path.error)

        route = MotionRoute(
            True,
            "manual",
            (MotionLeg(tuple(float(value) for value in pose.angles_radians), False),),
        )
        self._start_route(route, "manual")
        return CommandResult(True)

    def _reject_manual(self, error):
        if self.source == "manual":
            self.stop()
        return CommandResult(False, error)

    def _start_route(self, route, source):
        self.route = route
        self.source = source
        self._segments = self._make_segments(route.legs)
        self._segment_index = 0
        self._segment_fraction = 0.0
        self._q_target = np.asarray(route.legs[-1].target_radians, dtype=float).copy()

    def _make_segments(self, legs):
        segments = []
        current = self._q_current.copy()
        for leg in legs:
            target = np.asarray(leg.target_radians, dtype=float).copy()
            if leg.motor1_then_arm:
                motor1_target = current.copy()
                motor1_target[0] = target[0]
                segments.append(self._make_segment(current, motor1_target))
                current = motor1_target
            segments.append(self._make_segment(current, target))
            current = target
        return tuple(segments)

    @staticmethod
    def _make_segment(start, end):
        delta = end - start
        delta[0] = shortest_motor1_delta(start[0], end[0])
        return _MotionSegment(start.copy(), end.copy(), float(np.max(np.abs(delta))))

    def update(self, dt):
        try:
            dt = float(dt)
        except (TypeError, ValueError):
            raise ValueError("dt must be numeric, finite, and nonnegative") from None
        if not math.isfinite(dt) or dt < 0:
            raise ValueError("dt must be numeric, finite, and nonnegative")
        speed = self.speed_degrees_per_second
        if not math.isfinite(speed) or not 0.0 < speed <= self.config.max_speed_degrees_per_second:
            raise ValueError("speed must be positive, finite, and within the configured maximum")

        remaining_time = dt
        speed_radians_per_second = math.radians(speed)
        while self._segment_index < len(self._segments):
            segment = self._segments[self._segment_index]
            if segment.max_delta_radians <= 1e-15:
                self._q_current = segment.end.copy()
                self._advance_segment()
                continue
            if remaining_time <= 0.0:
                break

            remaining_fraction = 1.0 - self._segment_fraction
            time_to_end = (
                segment.max_delta_radians * remaining_fraction
                / speed_radians_per_second
            )
            if remaining_time >= time_to_end:
                remaining_time -= time_to_end
                self._q_current = segment.end.copy()
                self._advance_segment()
                continue

            self._segment_fraction += (
                remaining_time * speed_radians_per_second / segment.max_delta_radians
            )
            self._q_current = interpolate_joint_pose(
                segment.start, segment.end, self._segment_fraction
            )
            remaining_time = 0.0

        if self._segment_index >= len(self._segments) and self.source is not None:
            self._q_current = self._q_target.copy()
            self._q_target = self._q_current.copy()
            self.source = None
            self.route = None
            self._segments = ()
            self._segment_index = 0
            self._segment_fraction = 0.0
        return self._q_current.copy()

    def _advance_segment(self):
        self._segment_index += 1
        self._segment_fraction = 0.0

    def stop(self):
        self._q_target = self._q_current.copy()
        self.source = None
        self.route = None
        self._segments = ()
        self._segment_index = 0
        self._segment_fraction = 0.0
        return self._q_current.copy()

    def on_focus_lost(self):
        return self.stop()
