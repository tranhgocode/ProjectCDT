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
    set_home_button: pygame.Rect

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
            self.set_home_button,
        )


def calculate_control_geometry(panel_rect):
    """Lay out compact joint rows and keep Stop/Home inside the panel bounds."""
    panel = pygame.Rect(
        panel_rect.x, panel_rect.y, panel_rect.width, panel_rect.height
    )
    x = panel.x + 12
    width = max(1, panel.width - 24)
    # At 960x600 the panel is 270 px high: keep Stop above the status/COM bar.
    compact = panel.height < 330
    row_height = 30 if compact else 40
    label_height = 14 if compact else 17
    input_offset = 15 if compact else 19
    input_height = 15 if compact else 19
    section_gap = 3 if compact else 5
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
        row = pygame.Rect(x, cursor, width, row_height)
        label = pygame.Rect(row.x, row.y, 82, label_height)
        desired_width = 66
        desired = pygame.Rect(row.right - desired_width, row.y, desired_width, label_height)
        current = pygame.Rect(
            desired.left - desired_width - 4, row.y, desired_width, label_height
        )

        button_width = 22
        numeric_width = 54
        gap = 4
        controls_y = row.y + input_offset
        plus = pygame.Rect(row.right - button_width, controls_y, button_width, input_height)
        minus = pygame.Rect(
            plus.left - gap - button_width, controls_y, button_width, input_height
        )
        numeric = pygame.Rect(
            minus.left - gap - numeric_width, controls_y, numeric_width, input_height
        )
        slider = pygame.Rect(
            row.x, controls_y + (2 if compact else 3), numeric.left - gap - row.x,
            11 if compact else 13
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

    cursor += section_gap
    speed_area = pygame.Rect(x, cursor, width, 26 if compact else 32)
    speed_label = pygame.Rect(x, cursor, min(60, width), 14)
    speed_value = pygame.Rect(speed_area.right - 54, cursor, 54, 14)
    speed_slider = pygame.Rect(x, cursor + 17, max(1, width - 60), 9 if compact else 12)
    cursor = speed_area.bottom + section_gap

    step_label = pygame.Rect(x, cursor, max(1, width - 106), 22)
    step_one = pygame.Rect(step_label.right + 4, cursor, 48, 22)
    step_five = pygame.Rect(step_one.right + 4, cursor, 48, 22)
    cursor = step_one.bottom + section_gap

    tcp_row = pygame.Rect(x, cursor, width, 18 if compact else 24)
    cursor = tcp_row.bottom + section_gap
    action_gap = 6
    action_width = max(1, (width - 2 * action_gap) // 3)
    stop_button = pygame.Rect(x, cursor, action_width, 28 if compact else 32)
    home_button = stop_button.move(action_width + action_gap, 0)
    set_home_button = home_button.move(action_width + action_gap, 0)
    set_home_button.width = max(1, x + width - set_home_button.left)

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
        set_home_button,
    )
