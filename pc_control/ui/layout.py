"""Pure layout and coordinate helpers for the simulator workspace."""

from dataclasses import dataclass
import math


APPBAR_HEIGHT = 38
STATUS_HEIGHT = 24
COMM_BAR_HEIGHT = 96
WORKSPACE_GAP = 6
DEFAULT_VIEW_RATIO = 0.64
DEFAULT_MAP_HEIGHT_RATIO = 0.38


@dataclass(frozen=True)
class Rect:
    x: int
    y: int
    width: int
    height: int

    @property
    def right(self):
        return self.x + self.width

    @property
    def bottom(self):
        return self.y + self.height

    def contains(self, point):
        px, py = point
        return self.x <= px < self.right and self.y <= py < self.bottom


@dataclass(frozen=True)
class WorkspaceLayout:
    appbar: Rect
    view: Rect
    map: Rect
    controls: Rect
    status: Rect
    comm: Rect
    gap: int


def calculate_layout(
    width,
    height,
    view_ratio=DEFAULT_VIEW_RATIO,
    map_height_ratio=DEFAULT_MAP_HEIGHT_RATIO,
):
    """Return non-overlapping rectangles for the three-pane application.

    The serial connection and log bar spans the full window width at the
    bottom; the status strip sits directly above it.
    """
    width = max(1, int(width))
    height = max(1, int(height))
    gap = min(WORKSPACE_GAP, max(1, min(width, height) // 40))
    appbar_height = min(APPBAR_HEIGHT, max(1, height // 10))
    comm_height = min(COMM_BAR_HEIGHT, max(1, height // 6))
    status_height = min(STATUS_HEIGHT, max(1, height // 20))
    comm_y = height - comm_height
    status_y = comm_y - status_height
    workspace_y = appbar_height
    workspace_height = max(1, status_y - workspace_y)

    usable_width = max(1, width - gap)
    view_width = min(usable_width, max(1, round(usable_width * view_ratio)))
    side_x = min(width - 1, view_width + gap)
    side_width = max(1, width - side_x)

    content_height = max(1, workspace_height - gap)
    map_height = min(content_height, max(1, round(content_height * map_height_ratio)))
    controls_y = min(status_y, workspace_y + map_height + gap)
    controls_height = max(1, status_y - controls_y)

    return WorkspaceLayout(
        appbar=Rect(0, 0, width, appbar_height),
        view=Rect(0, workspace_y, view_width, workspace_height),
        map=Rect(side_x, workspace_y, side_width, map_height),
        controls=Rect(side_x, controls_y, side_width, controls_height),
        status=Rect(0, status_y, width, status_height),
        comm=Rect(0, comm_y, width, comm_height),
        gap=gap,
    )


def map_canvas(map_rect, padding=10, header_height=30, footer_height=0):
    """Return the drawable part of a map pane after its title and padding."""
    x = map_rect.x + padding
    y = map_rect.y + header_height
    return Rect(
        x,
        y,
        max(1, map_rect.width - padding * 2),
        max(1, map_rect.bottom - padding - footer_height - y),
    )


def map_pixels_per_unit(canvas, safe_radius, margin=0.35):
    """Scale the safe model radius to fit inside the drawable map area."""
    span = 2 * (safe_radius + margin)
    if span <= 0:
        raise ValueError("safe_radius plus margin must be positive")
    return min(canvas.width, canvas.height) / span


def world_to_map(point, canvas, pixels_per_unit):
    """Convert (x, z) in model units to top-down screen coordinates."""
    if pixels_per_unit <= 0:
        raise ValueError("pixels_per_unit must be positive")

    x, z = point
    center_x = canvas.x + canvas.width / 2
    center_y = canvas.y + canvas.height / 2
    return (
        round(center_x + x * pixels_per_unit),
        round(center_y - z * pixels_per_unit),
    )


def map_to_world(point, canvas, pixels_per_unit, max_radius=None):
    """Convert a map click to clamped (x, z) model coordinates."""
    if pixels_per_unit <= 0:
        raise ValueError("pixels_per_unit must be positive")

    px, py = point
    center_x = canvas.x + canvas.width / 2
    center_y = canvas.y + canvas.height / 2
    x = (px - center_x) / pixels_per_unit
    z = (center_y - py) / pixels_per_unit

    if max_radius is not None:
        radius = math.hypot(x, z)
        if radius > max_radius:
            scale = max_radius / radius
            x *= scale
            z *= scale

    return (x, z)
