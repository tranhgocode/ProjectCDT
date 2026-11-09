"""Incremental whole-stroke Cartesian preflight; never drives a robot or UI.

No executable prefix is published. Success requires all samples and the
approach route to pass. X-Z positions use model units and angles use radians.
"""

from dataclasses import dataclass, replace
import math

import numpy as np

from control_state import SIMULATION_CONFIG, SimulationConfig, validate_simulation_pose
from drawing_state import DrawingConfig, DrawingStroke
from robot.kinematics import (
    GROUND_TARGET_MAX_RADIUS, forward_kinematics_positions,
    inverse_kinematics_optimized,
)
from robot.motion_controller import shortest_motor1_delta
from robot.motion_route import MotionRoute, plan_automatic_route


SAFE_TARGET_RADIUS = GROUND_TARGET_MAX_RADIUS - 0.02  # Matches main's map radius.
MAX_RAW_POINTS = 2000
MAX_PLAN_POINTS = 20000
MAX_PREFLIGHT_POINTS_PER_STEP = 128
GEOMETRY_EPSILON = 1e-12
BRANCH_EPSILON = 1e-9


@dataclass(frozen=True)
class DrawingPlan:
    valid: bool
    stroke_revision: int
    start_angles: tuple[float, ...]
    drawing_config: DrawingConfig
    simulation_config: SimulationConfig
    safe_radius: float
    points: tuple[tuple[float, float], ...] = ()
    arc_lengths: tuple[float, ...] = ()
    joint_angles: tuple[tuple[float, ...], ...] = ()
    vertex_indices: tuple[int, ...] = ()
    approach_route: MotionRoute | None = None
    error: str | None = None
    error_segment: int | None = None  # Zero-based original segment, not resampled index.

    @property
    def total_length(self):
        return self.arc_lengths[-1] if self.arc_lengths else 0.0


@dataclass(frozen=True)
class DrawingProgress:
    checked_points: int
    total_points: int  # Work estimate, including retries introduced by refinement.
    accepted_points: int
    cancelled: bool = False


@dataclass(frozen=True)
class _Candidate:
    point: tuple[float, float]
    segment: int
    vertex: bool = False


class DrawingPlanner:
    """Call step() once per frame; only a valid final DrawingPlan may execute.

    The budget counts every attempted point/IK check, including subdivision
    attempts. Returned progress cannot be used as a partial motion plan.
    cancel() discards unfinished work; a completed immutable result is stable.
    """

    def __init__(self, stroke, start_angles, drawing_config=DrawingConfig(),
                 simulation_config=SIMULATION_CONFIG, *, safe_radius=SAFE_TARGET_RADIUS):
        self.stroke = DrawingStroke(stroke.points, stroke.revision)
        # Callers may tighten resource limits, not raise the spec's ceilings.
        # Publish effective limits in the final plan for downstream consumers.
        self.drawing_config = replace(
            drawing_config,
            max_raw_points=min(drawing_config.max_raw_points, MAX_RAW_POINTS),
            max_plan_points=min(drawing_config.max_plan_points, MAX_PLAN_POINTS),
            preflight_batch_size=min(drawing_config.preflight_batch_size,
                                     MAX_PREFLIGHT_POINTS_PER_STEP))
        self.simulation_config = simulation_config
        self.safe_radius = safe_radius
        self.start_angles = ()
        self._result = None
        self._cancelled = False
        self._checked = 0
        self._total = 0
        self._points = []
        self._arc_lengths = []
        self._angles = []
        self._vertices = []
        self._pending = []
        self._counts = []
        self._candidates = iter(())
        self._prepare(start_angles)

    @property
    def result(self):
        return self._result

    @property
    def cancelled(self):
        return self._cancelled

    def _prepare(self, start_angles):
        start = validate_simulation_pose(start_angles, self.simulation_config)
        if not start.valid:
            self._fail(f'Start pose invalid: {start.error}')
            return
        self.start_angles = tuple(float(q) for q in start.angles_radians)
        if not math.isfinite(self.safe_radius) or self.safe_radius <= 0:
            self._fail('Workspace radius must be positive and finite')
            return
        angular_step = self.simulation_config.sample_step_degrees
        if not math.isfinite(angular_step) or angular_step <= 0:
            self._fail('Angular sample step must be positive and finite')
            return
        if len(self.stroke.points) > self.drawing_config.max_raw_points:
            self._fail(f'Stroke exceeds {self.drawing_config.max_raw_points} raw points')
            return
        if not self.stroke.has_length:
            self._fail('Draw at least two distinct points')
            return
        self._total = 1
        spacing = self.drawing_config.sample_spacing
        limit = self.drawing_config.max_plan_points
        for segment, (a, b) in enumerate(zip(self.stroke.points, self.stroke.points[1:])):
            distance = math.dist(a, b)
            # Bound the count before ceil(), allocating, or visiting dense samples.
            ratio = distance / spacing
            if not math.isfinite(ratio) or ratio > limit:
                self._fail(f'Path exceeds {limit} planned points', segment)
                return
            count = math.ceil(ratio)
            self._counts.append(count)
            self._total += count
            if self._total > limit:
                self._fail(f'Path exceeds {limit} planned points', segment)
                return
        self._candidates = self._resampled_candidates()

    def _resampled_candidates(self):
        yield _Candidate(self.stroke.points[0], 0, True)
        for segment, count in enumerate(self._counts):
            a, b = self.stroke.points[segment:segment + 2]
            for index in range(1, count + 1):
                # Preserve each original endpoint exactly, including loop closure.
                point = b if index == count else tuple(
                    x + (y - x) * index / count for x, y in zip(a, b))
                yield _Candidate(point, segment, index == count)

    def step(self, max_points=128):
        if type(max_points) is not int or max_points <= 0:
            raise ValueError('max_points must be a positive integer')
        if self._result is not None:
            return self._result
        if self._cancelled:
            return self._progress()
        budget = min(max_points, self.drawing_config.preflight_batch_size)
        for _ in range(budget):
            if self._pending:
                candidate = self._pending.pop()
            else:
                candidate = next(self._candidates, None)
            if candidate is None:
                return self._finish()
            self._checked += 1
            self._check_candidate(candidate)
            if self._result is not None:
                return self._result
        return self._progress()

    def _check_candidate(self, candidate):
        x, z = candidate.point
        radius = math.hypot(x, z)
        if (radius > self.safe_radius + GEOMETRY_EPSILON
                or radius < self.drawing_config.min_radius - GEOMETRY_EPSILON):
            self._fail('Point outside allowed workspace radius', candidate.segment)
            return
        if self._points and self._segment_near_origin(self._points[-1], candidate.point):
            self._fail('Segment crosses excluded central radius', candidate.segment)
            return
        seed = self._angles[-1] if self._angles else self.start_angles
        solution = inverse_kinematics_optimized((x, 0.0, z), np.array(seed, copy=True))
        if solution is None:
            self._fail('No IK solution', candidate.segment)
            return
        pose = validate_simulation_pose(solution, self.simulation_config)
        if not pose.valid:
            self._fail(f'IK pose invalid: {pose.error}', candidate.segment)
            return
        q = pose.angles_radians
        tcp = forward_kinematics_positions(q)[-1]
        if (np.linalg.norm(tcp - (x, 0.0, z)) > self.drawing_config.tcp_tolerance
                or abs(tcp[1]) > self.drawing_config.plane_tolerance):
            self._fail('TCP does not match the requested point/ground plane', candidate.segment)
            return
        if self._angles:
            previous = self._angles[-1]
            if math.sin(previous[2]) * math.sin(q[2]) < -BRANCH_EPSILON:
                self._fail('IK elbow branch changed along the stroke', candidate.segment)
                return
            delta = q - previous
            delta[0] = shortest_motor1_delta(previous[0], q[0])
            if max(abs(np.degrees(delta))) > self.simulation_config.sample_step_degrees + 1e-9:
                self._refine(candidate)
                return
        if len(self._points) >= self.drawing_config.max_plan_points:
            self._fail(f'Path exceeds {self.drawing_config.max_plan_points} planned points',
                       candidate.segment)
            return
        length = (self._arc_lengths[-1] + math.dist(self._points[-1], candidate.point)
                  if self._points else 0.0)
        if candidate.vertex:
            self._vertices.append(len(self._points))
        self._points.append(candidate.point)
        self._arc_lengths.append(length)
        self._angles.append(tuple(float(angle) for angle in q))

    def _segment_near_origin(self, a, b):
        dx, dz = b[0] - a[0], b[1] - a[1]
        denominator = dx * dx + dz * dz
        fraction = (max(0.0, min(1.0, -(a[0] * dx + a[1] * dz) / denominator))
                    if denominator else 0.0)
        nearest = math.hypot(a[0] + fraction * dx, a[1] + fraction * dz)
        return nearest < self.drawing_config.min_radius - GEOMETRY_EPSILON

    def _refine(self, candidate):
        previous = self._points[-1]
        midpoint = tuple((a + b) / 2 for a, b in zip(previous, candidate.point))
        # Avoid unbounded refinement near an IK discontinuity or singularity.
        if (midpoint in (previous, candidate.point)
                or len(self._points) + len(self._pending) + 2
                > self.drawing_config.max_plan_points):
            self._fail('Cannot maintain continuous IK within planned points limit',
                       candidate.segment)
            return
        self._total += 2
        self._pending.append(candidate)
        self._pending.append(_Candidate(midpoint, candidate.segment))

    def _finish(self):
        approach = plan_automatic_route(self.start_angles, self._angles[0],
                                        self.simulation_config)
        if not approach.valid:
            self._fail(f'Approach route invalid: {approach.error}')
        else:
            self._result = DrawingPlan(
                True, self.stroke.revision, self.start_angles,
                self.drawing_config, self.simulation_config, self.safe_radius,
                tuple(self._points), tuple(self._arc_lengths), tuple(self._angles),
                tuple(self._vertices), approach)
        return self._result

    def _fail(self, message, segment=None):
        error = f'Segment {segment + 1}: {message}' if segment is not None else message
        self._result = DrawingPlan(
            False, self.stroke.revision, self.start_angles,
            self.drawing_config, self.simulation_config, self.safe_radius,
            error=error, error_segment=segment)
        self._discard_work()

    def _discard_work(self):
        self._points.clear()
        self._angles.clear()
        self._arc_lengths.clear()
        self._vertices.clear()
        self._pending.clear()
        self._candidates = iter(())

    def cancel(self):
        if self._result is None:
            self._cancelled = True
            self._discard_work()

    def _progress(self):
        return DrawingProgress(self._checked, self._total, len(self._points), self._cancelled)
