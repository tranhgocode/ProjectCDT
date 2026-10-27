"""Geometry for the simulation control panel hit targets and value labels."""

from dataclasses import dataclass

import pygame


@dataclass(frozen=True)
class ControlPanelGeometry:
    panel: pygame.Rect
    header: pygame.Rect
    joint_rows: tuple[pygame.Rect, ...]
    joint_labels: tuple[pygame.Rect, ...]
    current_values: tuple[pygame.Rect, ...]
    desired_values: tuple[pygame.Rect, ...]
    joint_sliders: tuple[pygame.Rect, ...]
    numeric_fields: tuple[pygame.Rect, ...]
    minus_buttons: tuple[pygame.Rect, ...]
    plus_buttons: tuple[pygame.Rect, ...]
    speed_label: pygame.Rect
    speed_slider: pygame.Rect
    speed_value: pygame.Rect
    step_label: pygame.Rect
    step_one_button: pygame.Rect
    step_five_button: pygame.Rect
    tcp_row: pygame.Rect
    stop_button: pygame.Rect
    home_button: pygame.Rect
    disabled_actions: dict[str, pygame.Rect]

    def all_rects(self):
        return (
            self.header,
            *self.joint_rows,
            *self.joint_labels,
            *self.current_values,
            *self.desired_values,
            *self.joint_sliders,
            *self.numeric_fields,
            *self.minus_buttons,
            *self.plus_buttons,
            self.speed_label,
            self.speed_slider,
            self.speed_value,
            self.step_label,
            self.step_one_button,
            self.step_five_button,
            self.tcp_row,
            self.stop_button,
            self.home_button,
            *self.disabled_actions.values(),
        )


def calculate_control_geometry(panel_rect):
    """Lay out compact joint rows and keep Stop/Home inside the panel bounds."""
    panel = pygame.Rect(
        panel_rect.x, panel_rect.y, panel_rect.width, panel_rect.height
    )
    x = panel.x + 12
    width = max(1, panel.width - 24)
    cursor = panel.y + 8
    header = pygame.Rect(x, cursor, width, 20)
    cursor = header.bottom + 4

    rows = []
    labels = []
    current_values = []
    desired_values = []
    sliders = []
    numeric_fields = []
    minus_buttons = []
    plus_buttons = []
    for _index in range(4):
        row = pygame.Rect(x, cursor, width, 40)
        label = pygame.Rect(row.x, row.y, 82, 17)
        desired_width = 66
        desired = pygame.Rect(row.right - desired_width, row.y, desired_width, 17)
        current = pygame.Rect(
            desired.left - desired_width - 4, row.y, desired_width, 17
        )

        button_width = 22
        numeric_width = 54
        gap = 4
        controls_y = row.y + 19
        plus = pygame.Rect(row.right - button_width, controls_y, button_width, 19)
        minus = pygame.Rect(
            plus.left - gap - button_width, controls_y, button_width, 19
        )
        numeric = pygame.Rect(
            minus.left - gap - numeric_width, controls_y, numeric_width, 19
        )
        slider = pygame.Rect(
            row.x, controls_y + 3, numeric.left - gap - row.x, 13
        )

        rows.append(row)
        labels.append(label)
        current_values.append(current)
        desired_values.append(desired)
        sliders.append(slider)
        numeric_fields.append(numeric)
        minus_buttons.append(minus)
        plus_buttons.append(plus)
        cursor = row.bottom

    cursor += 5
    speed_area = pygame.Rect(x, cursor, width, 32)
    speed_label = pygame.Rect(x, cursor, min(60, width), 14)
    speed_value = pygame.Rect(speed_area.right - 54, cursor, 54, 14)
    speed_slider = pygame.Rect(x, cursor + 17, max(1, width - 60), 12)
    cursor = speed_area.bottom + 5

    step_label = pygame.Rect(x, cursor, max(1, width - 106), 22)
    step_one = pygame.Rect(step_label.right + 4, cursor, 48, 22)
    step_five = pygame.Rect(step_one.right + 4, cursor, 48, 22)
    cursor = step_one.bottom + 5

    tcp_row = pygame.Rect(x, cursor, width, 24)
    cursor = tcp_row.bottom + 5
    action_gap = 6
    action_width = max(1, (width - action_gap) // 2)
    stop_button = pygame.Rect(x, cursor, action_width, 32)
    home_button = pygame.Rect(
        stop_button.right + action_gap,
        cursor,
        width - action_width - action_gap,
        32,
    )
    cursor = stop_button.bottom + 5

    disabled_gap = 5
    disabled_width = max(1, (width - disabled_gap * 2) // 3)
    disabled_actions = {}
    for index, name in enumerate(("to_object", "grab", "release")):
        button_x = x + index * (disabled_width + disabled_gap)
        button_width = width - button_x + x if index == 2 else disabled_width
        disabled_actions[name] = pygame.Rect(button_x, cursor, button_width, 22)

    return ControlPanelGeometry(
        panel,
        header,
        tuple(rows),
        tuple(labels),
        tuple(current_values),
        tuple(desired_values),
        tuple(sliders),
        tuple(numeric_fields),
        tuple(minus_buttons),
        tuple(plus_buttons),
        speed_label,
        speed_slider,
        speed_value,
        step_label,
        step_one,
        step_five,
        tcp_row,
        stop_button,
        home_button,
        disabled_actions,
    )
