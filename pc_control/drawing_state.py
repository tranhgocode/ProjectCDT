"""Model-space drawing data; no renderer, robot controller, or serial ownership."""

from dataclasses import dataclass, field
from enum import Enum
import math


@dataclass(frozen=True)
class DrawingConfig:
    min_point_distance_pixels: float = 2.0
    sample_spacing: float = 0.01
    max_raw_points: int = 2000
    max_plan_points: int = 20000
    min_radius: float = 0.05
    tcp_tolerance: float = 0.001
    plane_tolerance: float = 0.001
    max_tcp_speed: float = 0.25
    tick_seconds: float = 1.0 / 240.0
    preflight_batch_size: int = 128

    def __post_init__(self):
        for name in ('min_point_distance_pixels', 'sample_spacing', 'min_radius',
                     'tcp_tolerance', 'plane_tolerance', 'max_tcp_speed',
                     'tick_seconds'):
            value = getattr(self, name)
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be positive and finite')
        for name, minimum in (('max_raw_points', 2), ('max_plan_points', 2),
                              ('preflight_batch_size', 1)):
            value = getattr(self, name)
            if type(value) is not int or value < minimum:
                raise ValueError(f'{name} must be an integer >= {minimum}')


class DrawingPhase(str, Enum):
    EMPTY = 'EMPTY'
    SKETCHING = 'SKETCHING'
    READY = 'READY'
    CHECKING = 'CHECKING'
    APPROACHING = 'APPROACHING'
    DRAWING = 'DRAWING'
    COMPLETED = 'COMPLETED'
    STOPPED = 'STOPPED'
    ERROR = 'ERROR'


@dataclass(frozen=True)
class DrawingStroke:
    points: tuple[tuple[float, float], ...] = ()
    revision: int = 0

    def __post_init__(self):
        if type(self.revision) is not int or self.revision < 0:
            raise ValueError('Stroke revision must be a nonnegative integer')
        try:
            points = tuple(tuple(float(value) for value in point)
                           for point in self.points)
        except (TypeError, ValueError, OverflowError) as error:
            raise ValueError('Stroke points must be finite X-Z pairs') from error
        if any(len(point) != 2 or not all(map(math.isfinite, point))
               for point in points):
            raise ValueError('Stroke points must be finite X-Z pairs')
        object.__setattr__(self, 'points', points)

    @property
    def has_length(self):
        return bool(self.points) and any(point != self.points[0]
                                         for point in self.points[1:])


@dataclass
class DrawingState:
    """Session-owned state; published stroke/preview/trace values are tuples.

    READY means input is complete, not that geometric/IK preflight passed.
    Preview contains X-Z points; trace contains actual TCP X-Y-Z positions.
    The robot pose belongs exclusively to SimulationController, not here.
    """

    stroke: DrawingStroke = field(default_factory=DrawingStroke)
    phase: DrawingPhase = DrawingPhase.EMPTY
    error: str | None = None
    preview: tuple[tuple[float, float], ...] = ()
    trace: tuple[tuple[float, float, float], ...] = ()
    settling: bool = False

    @property
    def can_edit(self):
        return not self.settling and self.phase in (
            DrawingPhase.EMPTY, DrawingPhase.READY, DrawingPhase.COMPLETED,
            DrawingPhase.STOPPED, DrawingPhase.ERROR)

    @property
    def can_submit(self):
        return (self.phase in (DrawingPhase.READY, DrawingPhase.COMPLETED,
                               DrawingPhase.STOPPED)
                and not self.settling and self.error is None and self.stroke.has_length)

    def replace_stroke(self, points):
        """Publish a fresh revision and invalidate all derived drawing data."""
        self.stroke = DrawingStroke(points, self.stroke.revision + 1)
        self.preview = ()
        self.trace = ()
        self.error = None

    def clear(self):
        self.replace_stroke(())
        self.phase = DrawingPhase.EMPTY


@dataclass(frozen=True)
class DrawingRenderSnapshot:
    """Read-only view for rendering; tuples are shared until state publishes anew."""

    stroke: DrawingStroke
    phase: DrawingPhase
    error: str | None
    preview: tuple[tuple[float, float], ...]
    trace: tuple[tuple[float, float, float], ...]
    progress: float
    min_radius: float
    can_submit: bool
    can_clear: bool
    error_segment: int | None = None
    checked_points: int = 0
    total_points: int = 0
    hardware: bool = False
    settling: bool = False
