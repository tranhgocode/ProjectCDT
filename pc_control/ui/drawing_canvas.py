"""Shared drawing hitboxes and mouse capture, independent of robot motion.

    handle_event accepts a WorkspaceLayout or its map Rect. It updates drawing
    data and emits intents only; callers own session/serial admission and must
    perform those checks before dispatching the first accepted mouse-down.
"""

from dataclasses import dataclass
import math

import pygame

from drawing_state import DrawingConfig, DrawingPhase, DrawingState
from ui.layout import Rect, map_canvas, map_pixels_per_unit, map_to_world


PADDING = 10
HEADER_HEIGHT = 44
FOOTER_HEIGHT = 40
BUTTON_WIDTH = 72
BUTTON_HEIGHT = 26
BUTTON_GAP = 8


@dataclass(frozen=True)
class DrawingGeometry:
    canvas: Rect
    ok_button: Rect
    clear_button: Rect


def drawing_geometry(map_rect):
    """Use this geometry for both event hit-testing and future rendering."""
    canvas = map_canvas(map_rect, padding=PADDING, header_height=HEADER_HEIGHT,
                        footer_height=FOOTER_HEIGHT)
    width = min(BUTTON_WIDTH, max(1, (map_rect.width - 2 * PADDING - BUTTON_GAP) // 2))
    y = map_rect.bottom - PADDING - BUTTON_HEIGHT
    clear_button = Rect(map_rect.right - PADDING - width, y, width, BUTTON_HEIGHT)
    ok_button = Rect(clear_button.x - BUTTON_GAP - width, y, width, BUTTON_HEIGHT)
    return DrawingGeometry(canvas, ok_button, clear_button)


@dataclass(frozen=True)
class DrawingAction:
    kind: str  # stroke_changed, submit, clear, or error.
    revision: int


class DrawingCanvas:
    def __init__(self, safe_radius, config=DrawingConfig()):
        if not math.isfinite(safe_radius) or safe_radius <= 0:
            raise ValueError('safe_radius must be positive and finite')
        self.safe_radius = safe_radius
        self.config = config
        self._capturing = False
        self._capture_canvas = None
        self._last_position = None

    @property
    def capturing(self):
        return self._capturing

    def cancel_capture(self, state, message):
        """Session Stop invalidates a partial stroke and releases mouse ownership."""
        if self._capturing:
            return self._abort(state, message)
        return None

    def handle_event(self, event, layout, state: DrawingState):
        geometry = drawing_geometry(getattr(layout, 'map', layout))
        if self._capturing and state.phase != DrawingPhase.SKETCHING:
            self._capturing = False
        if self._capturing and (
                event.type in (pygame.WINDOWFOCUSLOST, pygame.VIDEORESIZE,
                               pygame.WINDOWRESIZED, pygame.WINDOWSIZECHANGED)
                or geometry.canvas != self._capture_canvas):
            return self._abort(state, 'Drawing cancelled after focus or size change; redraw.',
                               discard=True)
        if state.phase in (DrawingPhase.CHECKING, DrawingPhase.APPROACHING,
                           DrawingPhase.DRAWING):
            self._capturing = False
            return None
        if self._capturing and event.type in (pygame.MOUSEMOTION,
                                              pygame.MOUSEBUTTONUP):
            return self._capture_event(event, geometry.canvas, state)
        if event.type != pygame.MOUSEBUTTONDOWN or event.button != 1:
            return None
        if not state.can_edit:
            return None
        if geometry.ok_button.contains(event.pos):
            return self._action('submit', state) if state.can_submit else None
        if geometry.clear_button.contains(event.pos):
            self._capturing = False
            state.clear()
            return self._action('clear', state)
        if not geometry.canvas.contains(event.pos):
            return None
        self._capturing = True
        self._capture_canvas = geometry.canvas
        self._last_position = event.pos
        state.replace_stroke((self._world_point(event.pos, geometry.canvas),))
        state.phase = DrawingPhase.SKETCHING
        return self._action('stroke_changed', state)

    def _capture_event(self, event, canvas, state):
        if event.type == pygame.MOUSEBUTTONUP and event.button != 1:
            return None
        if event.type == pygame.MOUSEMOTION and not event.buttons[0]:
            return self._abort(state, 'Mouse capture lost; redraw the complete stroke.')
        if not canvas.contains(event.pos):
            return self._abort(state, 'Stroke left the canvas; redraw the complete stroke.')
        released = event.type == pygame.MOUSEBUTTONUP
        point = self._world_point(event.pos, canvas)
        changed = point != state.stroke.points[-1] and (
            released or math.dist(event.pos, self._last_position)
            >= self.config.min_point_distance_pixels)
        if changed:
            if len(state.stroke.points) >= self.config.max_raw_points:
                return self._abort(
                    state, f'Stroke exceeds {self.config.max_raw_points} points; redraw.')
            state.replace_stroke(state.stroke.points + (point,))
            self._last_position = event.pos
        if released:
            self._capturing = False
            if not state.stroke.has_length:
                return self._abort(state, 'Draw at least two distinct points before OK.')
            state.phase = DrawingPhase.READY
        return self._action('stroke_changed', state) if changed or released else None

    def _world_point(self, position, canvas):
        scale = map_pixels_per_unit(canvas, self.safe_radius)
        # No clamp: geometric/IK preflight must see the original drawn shape.
        return map_to_world(position, canvas, scale)

    def _abort(self, state, message, discard=False):
        self._capturing = False
        if discard:
            state.replace_stroke(())
        state.phase = DrawingPhase.ERROR
        state.error = message
        return self._action('error', state)

    @staticmethod
    def _action(kind, state):
        return DrawingAction(kind, state.stroke.revision)
