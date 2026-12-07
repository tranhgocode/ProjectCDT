"""Own and advance one validated simulation motion source at a time."""

from dataclasses import dataclass
from bisect import bisect_right
import math

import numpy as np

from control_state import SIMULATION_CONFIG, validate_simulation_pose
from drawing_state import DrawingPhase
from robot.drawing_motion import DrawingMotionSample, evaluate_drawing_pose
from robot.drawing_path import DrawingPlan
from robot.motion_controller import (
    interpolate_joint_pose,
    shortest_motor1_delta,
    validate_motion_path,
)
from robot.motion_route import MotionLeg, MotionRoute, plan_automatic_route


MAX_DRAWING_JOINT_SPEED = 90.0
MAX_ARC_REFINEMENTS = 40
TIME_EPSILON = 1e-15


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
        self._drawing_plan = None
        self._drawing_phase = None
        self._drawing_arc = 0.0
        self._drawing_accumulator = 0.0
        self._drawing_samples = []
        self._drawing_error = None

    @property
    def q_current(self):
        return self._q_current.copy()

    @property
    def q_target(self):
        return self._q_target.copy()

    @property
    def is_moving(self):
        return self.source is not None

    @property
    def drawing_phase(self):
        return self._drawing_phase

    @property
    def drawing_progress(self):
        return (self._drawing_arc / self._drawing_plan.total_length
                if self._drawing_plan is not None else 0.0)

    @property
    def drawing_error(self):
        """Last runtime failure, retained until a new drawing starts."""
        return self._drawing_error

    def drain_drawing_samples(self):
        """Consume every accepted drawing step, including after Stop/completion."""
        samples = tuple(self._drawing_samples)
        self._drawing_samples.clear()
        return samples

    def sync_confirmed_pose(self, angles):
        """Set the display pose after the serial drawing runner confirms a point."""
        if self.is_moving:
            return CommandResult(False, 'Stop simulation motion before synchronizing the pose.')
        pose = validate_simulation_pose(angles, self.config)
        if not pose.valid:
            return CommandResult(False, pose.error)
        self._q_current = pose.angles_radians.copy()
        self._q_target = self._q_current.copy()
        return CommandResult(True)

    def start_drawing(self, plan):
        if self.is_moving:
            return CommandResult(False, 'Stop the current motion before drawing.')
        if (not isinstance(plan, DrawingPlan) or not plan.valid
                or len(plan.points) < 2 or plan.total_length <= 0
                or len(plan.arc_lengths) != len(plan.points)
                or len(plan.joint_angles) != len(plan.points)
                or plan.approach_route is None or not plan.approach_route.valid
                or not plan.approach_route.legs):
            return CommandResult(False, 'A valid completed drawing plan is required.')
        if plan.simulation_config != self.config:
            return CommandResult(False, 'Simulation config changed; replan drawing.')
        start = validate_simulation_pose(plan.start_angles, self.config)
        if not start.valid or self._max_joint_delta(start.angles_radians, self._q_current) > 1e-10:
            return CommandResult(False, 'Start pose changed; replan drawing.')
        self._start_route(plan.approach_route, 'drawing')
        self._q_target = np.asarray(plan.joint_angles[-1], dtype=float).copy()
        self._drawing_plan = plan
        self._drawing_phase = DrawingPhase.APPROACHING
        self._drawing_arc = 0.0
        self._drawing_accumulator = 0.0
        self._drawing_samples.clear()
        self._drawing_error = None
        return CommandResult(True)

    @staticmethod
    def _max_joint_delta(start, end):
        delta = np.asarray(end) - start
        delta[0] = shortest_motor1_delta(start[0], end[0])
        return float(np.max(np.abs(delta)))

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

        if self.source == 'drawing':
            self._update_drawing(dt)
            return self.q_current

        self._advance_route(dt, math.radians(speed))
        if self._segment_index >= len(self._segments) and self.source is not None:
            self._q_current = self._q_target.copy()
            self.stop()
        return self._q_current.copy()

    def _advance_route(self, dt, speed_radians_per_second, *, check_pose=False):
        """Advance prevalidated joint legs; drawing approach also checks each pose."""
        remaining_time = dt
        while self._segment_index < len(self._segments):
            segment = self._segments[self._segment_index]
            if segment.max_delta_radians <= 1e-15:
                if not self._accept_route_pose(segment.end, check_pose):
                    return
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
                if not self._accept_route_pose(segment.end, check_pose):
                    return
                self._advance_segment()
                continue

            fraction = self._segment_fraction + (
                remaining_time * speed_radians_per_second / segment.max_delta_radians
            )
            candidate = interpolate_joint_pose(segment.start, segment.end, fraction)
            if not self._accept_route_pose(candidate, check_pose):
                return
            self._segment_fraction = fraction
            remaining_time = 0.0

    def _accept_route_pose(self, angles, check_pose):
        if check_pose:
            pose = validate_simulation_pose(angles, self.config)
            if not pose.valid:
                self._fail_drawing(f'Approach pose invalid: {pose.error}')
                return False
        self._q_current = np.array(angles, dtype=float, copy=True)
        return True

    def _update_drawing(self, dt):
        tick = self._drawing_plan.drawing_config.tick_seconds
        self._drawing_accumulator += dt
        while self.source == 'drawing' and self._drawing_accumulator + TIME_EPSILON >= tick:
            self._drawing_accumulator = max(0., self._drawing_accumulator - tick)
            speed = math.radians(min(self.speed_degrees_per_second, MAX_DRAWING_JOINT_SPEED))
            if self._drawing_phase == DrawingPhase.APPROACHING:
                self._advance_route(tick, speed, check_pose=True)
                if self.source == 'drawing' and self._segment_index >= len(self._segments):
                    self._begin_stroke()
            else:
                self._advance_drawing_tick(tick, speed)

    def _begin_stroke(self):
        result = evaluate_drawing_pose(self._drawing_plan, 0., self._q_current)
        if not result.valid:
            self._fail_drawing(result.error)
            return
        # Verify the route actually ended at the first planned pose; do not teleport.
        if self._max_joint_delta(self._q_current, result.angles_radians) > 1e-10:
            self._fail_drawing('Approach did not end at the first drawing pose.')
            return
        self.route = None
        self._segments = ()
        self._drawing_phase = DrawingPhase.DRAWING
        self._record_drawing_pose(result, 0.)

    def _advance_drawing_tick(self, seconds, angular_speed):
        plan = self._drawing_plan
        remaining_time = seconds
        while self.source == 'drawing' and remaining_time > TIME_EPSILON:
            # Stop at every preflight boundary, including exact original corners.
            next_index = bisect_right(plan.arc_lengths, self._drawing_arc)
            boundary = plan.arc_lengths[next_index]
            desired = min(boundary, self._drawing_arc
                          + plan.drawing_config.max_tcp_speed * remaining_time)
            arc = desired
            for _ in range(MAX_ARC_REFINEMENTS):
                result = evaluate_drawing_pose(plan, arc, self._q_current)
                if not result.valid:
                    self._fail_drawing(result.error)
                    return
                delta = self._max_joint_delta(self._q_current, result.angles_radians)
                if delta <= angular_speed * remaining_time + 1e-14:
                    break
                arc = (self._drawing_arc + arc) / 2
            else:
                self._fail_drawing('Cannot advance drawing within angular speed limit.')
                return
            if arc <= self._drawing_arc:
                self._fail_drawing('Drawing step is below numeric precision.')
                return
            distance = arc - self._drawing_arc
            self._record_drawing_pose(result, arc)
            if arc == plan.total_length:
                self.stop()
                return
            # Only carry time through a boundary. Reduced steps never catch up.
            if arc == boundary:
                consumed = max(distance / plan.drawing_config.max_tcp_speed,
                               delta / angular_speed)
                remaining_time = max(0., remaining_time - consumed)
            else:
                return

    def _record_drawing_pose(self, result, arc):
        self._q_current = np.array(result.angles_radians, dtype=float)
        self._drawing_arc = arc
        self._drawing_samples.append(DrawingMotionSample(
            result.angles_radians, result.tcp, arc))

    def _fail_drawing(self, error):
        self._drawing_error = error
        self.stop()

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
        self._drawing_phase = None
        self._drawing_accumulator = 0.0
        return self._q_current.copy()

    def on_focus_lost(self):
        return self.stop()
