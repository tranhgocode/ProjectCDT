"""Headless-friendly geometry and input routing for manual simulation controls."""

from dataclasses import dataclass
import math

import pygame

from control_state import SIMULATION_CONFIG
from ui.control_layout import calculate_control_geometry


MAX_NUMERIC_CHARS = 32


@dataclass(frozen=True)
class PanelAction:
    kind: str
    joint_index: int | None = None
    value: float | None = None


@dataclass(frozen=True)
class PanelEventResult:
    actions: tuple[PanelAction, ...] = ()
    error: str | None = None


class ControlPanel:
    def __init__(self, panel_rect, config=SIMULATION_CONFIG):
        self.config = config
        self.geometry = calculate_control_geometry(panel_rect)
        self.capture = None
        self.focused_joint = None
        self.numeric_buffer = ""
        self._select_numeric_text = False
        self.step_degrees = config.manual_step_degrees[0]
        self.speed_degrees_per_second = config.max_speed_degrees_per_second
        self.error = None
        self.hardware_connected = False
        self.go_home_enabled = True
        self.set_home_enabled = False

    def resize(self, panel_rect):
        self.cancel_interaction()
        self.geometry = calculate_control_geometry(panel_rect)

    def handle_event(self, event, desired_angles_degrees, source=None):
        # Any new interaction supersedes a previously reported error; the
        # failing paths below set it again for this event, so the status bar
        # never stays stuck on an older numeric error.
        self.error = None
        if event.type == pygame.WINDOWFOCUSLOST:
            self.cancel_interaction()
            return PanelEventResult()

        if event.type == pygame.TEXTINPUT and self.focused_joint is not None:
            next_text = event.text
            if self._select_numeric_text:
                next_buffer = next_text
            else:
                next_buffer = self.numeric_buffer + next_text
            if len(next_buffer) > MAX_NUMERIC_CHARS:
                return self._error(
                    f"Joint angle entry is too long (maximum {MAX_NUMERIC_CHARS} characters)."
                )
            self.numeric_buffer = next_buffer
            self._select_numeric_text = False
            self.error = None
            return PanelEventResult()

        if event.type == pygame.KEYDOWN and self.focused_joint is not None:
            return self._handle_numeric_key(event, source)

        if event.type == pygame.MOUSEBUTTONUP and event.button == 1:
            self.capture = None
            return PanelEventResult()

        if event.type == pygame.MOUSEMOTION and self.capture is not None:
            return self._handle_capture_motion(event.pos, source)

        if event.type != pygame.MOUSEBUTTONDOWN or event.button != 1:
            return PanelEventResult()

        geometry = self.geometry
        point = event.pos
        if geometry.stop_button.collidepoint(point):
            self.cancel_interaction()
            return PanelEventResult((PanelAction("stop"),))
        if geometry.home_button.collidepoint(point):
            self.cancel_interaction()
            if source is not None:
                return self._error("Stop the current motion before Home.")
            return PanelEventResult((PanelAction("home"),))
        if geometry.set_home_button.collidepoint(point):
            self.cancel_interaction()
            return PanelEventResult((PanelAction("set_home"),))

        for index, rect in enumerate(geometry.numeric_fields):
            if rect.collidepoint(point):
                if not self._manual_allowed(source):
                    return self._error("Stop automatic motion before manual control.")
                self.capture = None
                self._focus_numeric(index, desired_angles_degrees[index])
                return PanelEventResult()

        for index, rect in enumerate(geometry.joint_sliders):
            if rect.collidepoint(point):
                if not self._manual_allowed(source):
                    return self._error("Stop automatic motion before manual control.")
                self._clear_numeric_focus()
                self.capture = ("joint", index)
                return self._joint_slider_action(index, point[0])

        for index, rect in enumerate(geometry.minus_buttons):
            if rect.collidepoint(point):
                return self._step_action(index, -1, desired_angles_degrees, source)
        for index, rect in enumerate(geometry.plus_buttons):
            if rect.collidepoint(point):
                return self._step_action(index, 1, desired_angles_degrees, source)

        if geometry.speed_slider.collidepoint(point):
            self._clear_numeric_focus()
            self.capture = ("speed", None)
            return self._speed_slider_action(point[0])
        if geometry.step_one_button.collidepoint(point):
            if not self._manual_allowed(source):
                return self._error("Stop automatic motion before changing manual step.")
            self.step_degrees = self.config.manual_step_degrees[0]
            return PanelEventResult((PanelAction("step", value=self.step_degrees),))
        if geometry.step_five_button.collidepoint(point):
            if not self._manual_allowed(source):
                return self._error("Stop automatic motion before changing manual step.")
            self.step_degrees = self.config.manual_step_degrees[1]
            return PanelEventResult((PanelAction("step", value=self.step_degrees),))
        return PanelEventResult()

    def _handle_capture_motion(self, position, source):
        kind, index = self.capture
        x = position[0]
        if kind == "joint":
            if not self._manual_allowed(source):
                self.cancel_interaction()
                return self._error("Stop automatic motion before manual control.")
            return self._joint_slider_action(index, x)
        return self._speed_slider_action(x)

    def _joint_slider_action(self, index, x):
        minimum, maximum = self._joint_slider_range(index)
        value = self._slider_value(self.geometry.joint_sliders[index], x, minimum, maximum)
        return PanelEventResult((PanelAction("manual_joint", index, value),))

    def _speed_slider_action(self, x):
        value = self._slider_value(
            self.geometry.speed_slider,
            x,
            1.0,
            self.config.max_speed_degrees_per_second,
        )
        self.speed_degrees_per_second = value
        return PanelEventResult((PanelAction("speed", value=value),))

    def _step_action(self, index, direction, desired, source):
        if not self._manual_allowed(source):
            return self._error("Stop automatic motion before manual control.")
        value = float(desired[index])
        if index == 0:
            value = (value + direction * self.step_degrees) % 360.0
        else:
            minimum, maximum = self.config.joint_limits_degrees[index]
            value = min(maximum, max(minimum, value + direction * self.step_degrees))
        return PanelEventResult((PanelAction("manual_joint", index, value),))

    def _focus_numeric(self, index, value):
        self.focused_joint = index
        self.numeric_buffer = f"{float(value):g}"
        self._select_numeric_text = True
        self.error = None
        if pygame.display.get_init():
            pygame.key.start_text_input()

    def _handle_numeric_key(self, event, source):
        if event.key == pygame.K_ESCAPE:
            self._clear_numeric_focus()
            return PanelEventResult()
        if event.key == pygame.K_BACKSPACE:
            if self._select_numeric_text:
                self.numeric_buffer = ""
                self._select_numeric_text = False
            else:
                self.numeric_buffer = self.numeric_buffer[:-1]
            return PanelEventResult()
        if event.key not in (pygame.K_RETURN, pygame.K_KP_ENTER):
            return PanelEventResult()

        if not self._manual_allowed(source):
            return self._error("Stop automatic motion before manual control.")

        index = self.focused_joint
        try:
            value = float(self.numeric_buffer.strip())
        except ValueError:
            return self._error("Enter a numeric joint angle.")
        if not math.isfinite(value):
            return self._error("Joint angle must be finite.")
        if index == 0:
            if not -360.0 <= value <= 360.0:
                return self._error("Motor 1 is outside model range [-360, 360] degrees.")
            value %= 360.0
        else:
            minimum, maximum = self.config.joint_limits_degrees[index]
            if not minimum <= value <= maximum:
                return self._error(
                    f"Motor {index + 1} is outside model range "
                    f"[{minimum:g}, {maximum:g}] degrees."
                )

        action = PanelAction("manual_joint", index, value)
        self._clear_numeric_focus()
        self.error = None
        return PanelEventResult((action,))

    def _joint_slider_range(self, index):
        if index == 0:
            return (0.0, 360.0)
        return self.config.joint_limits_degrees[index]

    @staticmethod
    def _slider_value(rect, x, minimum, maximum):
        if rect.width <= 1:
            return float(minimum)
        bounded_x = min(rect.right - 1, max(rect.left, x))
        fraction = (bounded_x - rect.left) / (rect.width - 1)
        return minimum + fraction * (maximum - minimum)

    @staticmethod
    def _manual_allowed(source):
        return source in (None, "manual")

    def _error(self, message):
        self.error = message
        return PanelEventResult((), message)

    def _clear_numeric_focus(self):
        if self.focused_joint is not None and pygame.display.get_init():
            pygame.key.stop_text_input()
        self.focused_joint = None
        self.numeric_buffer = ""
        self._select_numeric_text = False

    def cancel_interaction(self):
        self.capture = None
        self._clear_numeric_focus()
