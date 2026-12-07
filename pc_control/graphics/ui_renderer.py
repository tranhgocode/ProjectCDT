"""Draw the simulator's map and controls over its OpenGL viewport."""

import math

import pygame
from OpenGL.GL import *

from control_state import SIMULATION_CONFIG
from drawing_state import DrawingPhase
from ui.comm_bar import DEFAULT_BAUD
from ui.comm_layout import (
    DROPDOWN_ITEM_HEIGHT, DROPDOWN_MAX_ITEMS, LOG_LINE_HEIGHT, LOG_PADDING,
    dropdown_list_rect,
)
from ui.control_layout import calculate_control_geometry
from ui.drawing_canvas import drawing_geometry
from ui.layout import map_canvas, map_pixels_per_unit, world_to_map


LOG_LINE_COLORS = {
    "TX": (31, 91, 113),
    "RX": (18, 94, 78),
    "INFO": (92, 111, 119),
}

SKETCH_COLOR = (222, 119, 48)
TRACE_COLOR = (18, 148, 108)
DRAWING_ERROR_COLOR = (183, 63, 56)
DRAWING_BUSY_PHASES = (DrawingPhase.SKETCHING, DrawingPhase.CHECKING,
                       DrawingPhase.APPROACHING, DrawingPhase.DRAWING)


class UIRenderer:
    def __init__(self):
        self.font_title = pygame.font.SysFont(None, 22)
        self.font_body = pygame.font.SysFont(None, 18)
        self.font_small = pygame.font.SysFont(None, 15)
        self.surface = None
        self.texture = glGenTextures(1)
        self.texture_size = None

        glBindTexture(GL_TEXTURE_2D, self.texture)
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR)
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR)
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP)
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP)
        glBindTexture(GL_TEXTURE_2D, 0)

    def draw(
        self,
        layout,
        logical_size,
        framebuffer_size,
        safe_radius,
        joint_angles,
        target_position,
        tcp_position,
        status_text,
        control_panel=None,
        desired_angles_degrees=None,
        motion_source=None,
        comm_bar=None,
        drawing_snapshot=None,
    ):
        width, height = logical_size
        framebuffer_width, framebuffer_height = framebuffer_size
        if self.surface is None or self.surface.get_size() != logical_size:
            self.surface = pygame.Surface(logical_size, pygame.SRCALPHA, 32)

        self.surface.fill((0, 0, 0, 0))
        self._draw_appbar(layout, comm_bar)
        pixels_per_unit = self._draw_map(
            layout.map,
            safe_radius,
            target_position,
            tcp_position,
            drawing_snapshot,
        )
        self._draw_controls(
            layout.controls,
            joint_angles,
            control_panel,
            desired_angles_degrees,
            tcp_position,
            'drawing' if drawing_snapshot is not None
            and (drawing_snapshot.phase in DRAWING_BUSY_PHASES
                 or drawing_snapshot.settling) else motion_source,
        )
        panel_error = getattr(control_panel, "error", None)
        drawing_error = getattr(drawing_snapshot, 'error', None)
        self._draw_status(layout, drawing_error or panel_error or status_text,
                          bool(drawing_error or panel_error))
        self._draw_comm_bar(layout.comm, comm_bar)
        self._upload_and_draw(width, height, framebuffer_width, framebuffer_height)
        return pixels_per_unit

    def _draw_appbar(self, layout, comm_bar=None):
        pygame.draw.rect(self.surface, (249, 251, 251), self._pygame_rect(layout.appbar))
        pygame.draw.line(self.surface, (207, 219, 220), (0, layout.appbar.bottom - 1),
                         (layout.appbar.width, layout.appbar.bottom - 1))
        self._text("ProjectCDT  ·  ROBOT WORKSPACE", (18, 11), self.font_title, (26, 49, 59))
        if comm_bar is not None and comm_bar.connected:
            mode = f"USB CONNECTED  ·  {comm_bar.selected_port} @ {DEFAULT_BAUD}"
        else:
            mode = "SIMULATION ONLY  ·  NOT CONNECTED"
        mode_surface = self.font_small.render(mode, True, (22, 96, 75))
        self.surface.blit(mode_surface, (layout.appbar.right - mode_surface.get_width() - 16, 13))

    def _draw_map(
        self, rect, safe_radius, target_position, tcp_position, drawing_snapshot=None
    ):
        pygame.draw.rect(self.surface, (255, 255, 255), self._pygame_rect(rect))
        pygame.draw.rect(self.surface, (208, 220, 221), self._pygame_rect(rect), 1)
        if drawing_snapshot is None:
            self._text("TOP VIEW  ·  X–Z", (rect.x + 12, rect.y + 8), self.font_body, (25, 52, 62))
            self._text("X to right   Z up   ·   model units", (rect.x + 12, rect.y + 25),
                       self.font_small, (92, 111, 119))
        else:
            self._draw_drawing_heading(rect, drawing_snapshot)

        canvas = (drawing_geometry(rect).canvas if drawing_snapshot is not None else
                  map_canvas(rect, padding=10, header_height=44, footer_height=20))
        canvas_rect = self._pygame_rect(canvas)
        old_clip = self.surface.get_clip()
        self.surface.set_clip(old_clip.clip(canvas_rect))
        pygame.draw.rect(self.surface, (255, 255, 255), canvas_rect)

        pixels_per_unit = map_pixels_per_unit(canvas, safe_radius)
        center = world_to_map((0.0, 0.0), canvas, pixels_per_unit)
        half_x = canvas.width / (2 * pixels_per_unit)
        half_z = canvas.height / (2 * pixels_per_unit)
        grid_step = 0.5

        first_x = math.floor(-half_x / grid_step)
        last_x = math.ceil(half_x / grid_step)
        for index in range(first_x, last_x + 1):
            x = round(center[0] + index * grid_step * pixels_per_unit)
            pygame.draw.line(self.surface, (231, 236, 237), (x, canvas.y), (x, canvas.bottom))

        first_z = math.floor(-half_z / grid_step)
        last_z = math.ceil(half_z / grid_step)
        for index in range(first_z, last_z + 1):
            y = round(center[1] + index * grid_step * pixels_per_unit)
            pygame.draw.line(self.surface, (231, 236, 237), (canvas.x, y), (canvas.right, y))

        pygame.draw.circle(self.surface, (180, 198, 202), center,
                           round(safe_radius * pixels_per_unit), 1)
        pygame.draw.line(self.surface, (198, 136, 111), (canvas.x, center[1]),
                         (canvas.right, center[1]), 2)
        pygame.draw.line(self.surface, (111, 145, 178), (center[0], canvas.y),
                         (center[0], canvas.bottom), 2)
        if drawing_snapshot is not None:
            radius = max(2, round(drawing_snapshot.min_radius * pixels_per_unit))
            pygame.draw.circle(self.surface, (250, 224, 222), center, radius)
            pygame.draw.circle(self.surface, DRAWING_ERROR_COLOR, center, radius, 1)
            self._draw_drawing_paths(canvas, pixels_per_unit, drawing_snapshot)
        else:
            pygame.draw.circle(self.surface, (31, 63, 76), center, 6)

        if tcp_position is not None:
            tcp_point = world_to_map((tcp_position[0], tcp_position[2]), canvas, pixels_per_unit)
            pygame.draw.circle(self.surface, (61, 94, 137), tcp_point, 4)
            if drawing_snapshot is None:
                pygame.draw.line(self.surface, (61, 94, 137), center, tcp_point, 1)
        if target_position is not None and drawing_snapshot is None:
            target_point = world_to_map(
                (target_position[0], target_position[2]), canvas, pixels_per_unit
            )
            pygame.draw.circle(self.surface, (222, 119, 48), target_point, 8, 2)
            pygame.draw.circle(self.surface, (222, 119, 48), target_point, 2)

        self.surface.set_clip(old_clip)
        if drawing_snapshot is not None:
            self._draw_drawing_toolbar(rect, drawing_snapshot)
            return pixels_per_unit
        self._text("Base", (rect.x + 12, rect.bottom - 17), self.font_small, (60, 81, 90))
        self._text("TCP", (rect.x + 66, rect.bottom - 17), self.font_small, (61, 94, 137))
        self._text("Target", (rect.x + 105, rect.bottom - 17), self.font_small, (183, 91, 35))
        return pixels_per_unit

    def _draw_drawing_heading(self, rect, snapshot):
        self._text('DRAWING · X–Z', (rect.x + 12, rect.y + 8), self.font_body, (25, 52, 62))
        phase_rect = pygame.Rect(rect.x + rect.width // 2, rect.y + 5,
                                 rect.width // 2 - 12, 22)
        color = DRAWING_ERROR_COLOR if snapshot.error else (69, 88, 96)
        self._draw_clipped_text(snapshot.phase.value, phase_rect, self.font_small, color, 'right')
        self._text('Sketch', (rect.x + 12, rect.y + 26), self.font_small, SKETCH_COLOR)
        trace_label = 'Confirmed' if snapshot.hardware else 'Executed'
        self._text(trace_label, (rect.x + 65, rect.y + 26), self.font_small, TRACE_COLOR)
        self._text('TCP', (rect.x + 130, rect.y + 26), self.font_small, (61, 94, 137))
        self._text('X right · Z up · model units', (rect.x + 165, rect.y + 26),
                   self.font_small, (92, 111, 119))

    def _draw_drawing_paths(self, canvas, scale, snapshot):
        def paint(points, color, width):
            pixels = [world_to_map(point, canvas, scale) for point in points]
            if len(pixels) > 1:
                pygame.draw.lines(self.surface, color, False, pixels, width)
            elif pixels:
                pygame.draw.circle(self.surface, color, pixels[0], 3)

        paint(snapshot.preview, (246, 213, 185), 4)
        paint(snapshot.stroke.points, SKETCH_COLOR, 2)
        paint(tuple((x, z) for x, _, z in snapshot.trace), TRACE_COLOR, 3)
        segment = snapshot.error_segment
        if segment is not None and 0 <= segment < len(snapshot.stroke.points) - 1:
            paint(snapshot.stroke.points[segment:segment + 2], DRAWING_ERROR_COLOR, 4)

    def _draw_drawing_toolbar(self, rect, snapshot):
        geometry = drawing_geometry(rect)
        self._draw_button(self._pygame_rect(geometry.ok_button), 'OK', enabled=snapshot.can_submit)
        self._draw_button(self._pygame_rect(geometry.clear_button), 'Xóa', enabled=snapshot.can_clear)
        text_rect = pygame.Rect(rect.x + 10, geometry.ok_button.y,
                                max(1, geometry.ok_button.x - rect.x - 18), 18)
        mode = 'STM32 M1–M3' if snapshot.hardware else 'SIM'
        if snapshot.phase == DrawingPhase.CHECKING:
            label = (f'Checking {snapshot.checked_points}/{snapshot.total_points}'
                     if snapshot.total_points else f'Checking route · {mode}')
            fraction = snapshot.checked_points / snapshot.total_points if snapshot.total_points else 0.
        else:
            label = (f'Drag one stroke · {mode}' if snapshot.phase in (DrawingPhase.EMPTY,
                     DrawingPhase.SKETCHING, DrawingPhase.READY) else
                     f'{snapshot.progress:.0%} · {mode}')
            fraction = snapshot.progress
        self._draw_clipped_text(label, text_rect, self.font_small, (69, 88, 96), 'left')
        bar = pygame.Rect(text_rect.x + 3, text_rect.bottom + 3, max(1, text_rect.width - 6), 4)
        pygame.draw.rect(self.surface, (218, 226, 227), bar, border_radius=2)
        fill = round(bar.width * max(0., min(1., fraction)))
        if fill:
            pygame.draw.rect(self.surface, TRACE_COLOR, (bar.x, bar.y, fill, bar.height), border_radius=2)

    def _draw_controls(
        self,
        rect,
        joint_angles,
        control_panel=None,
        desired_angles_degrees=None,
        tcp_position=None,
        motion_source=None,
    ):
        geometry = getattr(control_panel, "geometry", None)
        if geometry is None:
            geometry = calculate_control_geometry(rect)

        actual = self._angles_degrees(joint_angles)
        desired = actual if desired_angles_degrees is None else tuple(
            float(value) for value in desired_angles_degrees
        )
        if len(desired) != 4:
            desired = actual
        speed = getattr(
            control_panel,
            "speed_degrees_per_second",
            SIMULATION_CONFIG.max_speed_degrees_per_second,
        )
        step = getattr(
            control_panel, "step_degrees", SIMULATION_CONFIG.manual_step_degrees[0]
        )
        capture = getattr(control_panel, "capture", None)
        focused_joint = getattr(control_panel, "focused_joint", None)
        numeric_buffer = getattr(control_panel, "numeric_buffer", "")
        manual_enabled = motion_source in (None, "manual")
        home_enabled = motion_source is None and getattr(control_panel, "go_home_enabled", True)
        set_home_enabled = motion_source is None and getattr(control_panel, "set_home_enabled", False)

        pygame.draw.rect(self.surface, (244, 247, 247), self._pygame_rect(rect))
        pygame.draw.rect(self.surface, (208, 220, 221), self._pygame_rect(rect), 1)
        self._text(
            "MANUAL CONTROL",
            geometry.header.topleft,
            self.font_title,
            (25, 52, 62),
        )
        actual_heading = pygame.Rect(
            geometry.current_values[0].left,
            geometry.header.top,
            geometry.current_values[0].width,
            geometry.header.height,
        )
        desired_heading = pygame.Rect(
            geometry.desired_values[0].left,
            geometry.header.top,
            geometry.desired_values[0].width,
            geometry.header.height,
        )
        self._centered_text(
            "ACTUAL", actual_heading, self.font_small, (92, 111, 119)
        )
        self._centered_text(
            "DESIRED", desired_heading, self.font_small, (92, 111, 119)
        )

        names = ("Motor 1", "Motor 2", "Motor 3", "Motor 4")
        for index, name in enumerate(names):
            self._draw_clipped_text(
                name,
                geometry.joint_labels[index],
                self.font_small,
                (42, 64, 73),
                "left",
            )
            self._centered_text(
                f"{actual[index]:.1f}°",
                geometry.current_values[index],
                self.font_small,
                (57, 81, 91),
            )
            self._centered_text(
                f"{desired[index]:.1f}°",
                geometry.desired_values[index],
                self.font_small,
                (31, 91, 113),
            )
            minimum, maximum = self._joint_display_range(index)
            slider_value = desired[index] % 360.0 if index == 0 else desired[index]
            self._draw_slider(
                geometry.joint_sliders[index],
                slider_value,
                minimum,
                maximum,
                capture == ("joint", index),
                manual_enabled,
            )
            focused = focused_joint == index
            self._draw_numeric_field(
                geometry.numeric_fields[index],
                numeric_buffer if focused else f"{desired[index]:.1f}",
                focused,
                manual_enabled,
            )
            self._draw_button(
                geometry.minus_buttons[index], "−", enabled=manual_enabled, small=True
            )
            self._draw_button(
                geometry.plus_buttons[index], "+", enabled=manual_enabled, small=True
            )
            row = geometry.joint_rows[index]
            pygame.draw.line(
                self.surface,
                (218, 226, 227),
                (row.left, row.bottom - 1),
                (row.right, row.bottom - 1),
                1,
            )

        self._draw_clipped_text(
            "SPEED", geometry.speed_label, self.font_small, (42, 64, 73), "left"
        )
        self._draw_clipped_text(
            f"{float(speed):.0f}°/s",
            geometry.speed_value,
            self.font_small,
            (57, 81, 91),
            "right",
        )
        self._draw_slider(
            geometry.speed_slider,
            float(speed),
            1.0,
            SIMULATION_CONFIG.max_speed_degrees_per_second,
            capture == ("speed", None),
            True,
        )
        self._draw_clipped_text(
            "STEP (degrees)", geometry.step_label, self.font_small, (42, 64, 73), "left"
        )
        self._draw_button(
            geometry.step_one_button,
            "1°",
            enabled=manual_enabled,
            selected=step == SIMULATION_CONFIG.manual_step_degrees[0],
            small=True,
        )
        self._draw_button(
            geometry.step_five_button,
            "5°",
            enabled=manual_enabled,
            selected=step == SIMULATION_CONFIG.manual_step_degrees[1],
            small=True,
        )
        self._draw_clipped_text(
            self._tcp_text(tcp_position),
            geometry.tcp_row,
            self.font_small,
            (61, 94, 137),
            "left",
        )
        self._draw_button(geometry.stop_button, "STOP", kind="stop")
        self._draw_button(
            geometry.home_button,
            "GO HOME" if getattr(control_panel, "hardware_connected", False) else "HOME · SIM",
            enabled=home_enabled, small=True,
        )
        self._draw_button(
            geometry.set_home_button, "SET HOME", enabled=set_home_enabled, small=True,
        )

    def _draw_slider(self, rect, value, minimum, maximum, active, enabled):
        if maximum <= minimum:
            fraction = 0.0
        else:
            fraction = min(1.0, max(0.0, (value - minimum) / (maximum - minimum)))
        track_height = max(4, min(6, rect.height - 4))
        track = pygame.Rect(
            rect.left, rect.centery - track_height // 2, max(1, rect.width), track_height
        )
        track_color = (197, 209, 211) if enabled else (218, 224, 225)
        fill_color = (31, 117, 132) if enabled else (164, 177, 179)
        pygame.draw.rect(self.surface, track_color, track, border_radius=3)
        knob_x = round(track.left + fraction * max(0, track.width - 1))
        fill = pygame.Rect(
            track.left, track.top, max(1, knob_x - track.left + 1), track.height
        )
        pygame.draw.rect(self.surface, fill_color, fill, border_radius=3)
        knob_color = (19, 91, 111) if active and enabled else fill_color
        pygame.draw.circle(
            self.surface,
            knob_color,
            (knob_x, rect.centery),
            max(4, track_height // 2 + 1),
        )

    def _draw_numeric_field(self, rect, text, focused, enabled):
        background = (255, 255, 255) if enabled else (235, 239, 239)
        border = (37, 126, 151) if focused else (177, 191, 193)
        pygame.draw.rect(self.surface, background, rect, border_radius=3)
        pygame.draw.rect(self.surface, border, rect, 1, border_radius=3)
        color = (35, 56, 64) if enabled else (132, 145, 149)
        self._draw_clipped_text(
            text, rect.inflate(-8, -2), self.font_small, color, "left"
        )

    def _draw_button(
        self, rect, label, kind="neutral", enabled=True, selected=False, small=False
    ):
        if kind == "stop":
            background, border, color = (183, 63, 56), (151, 48, 42), (255, 255, 255)
        elif not enabled:
            background, border, color = (229, 235, 236), (205, 216, 218), (132, 145, 149)
        elif selected:
            background, border, color = (222, 240, 235), (105, 163, 149), (18, 94, 78)
        else:
            background, border, color = (250, 252, 252), (188, 202, 204), (42, 64, 73)
        pygame.draw.rect(self.surface, background, rect, border_radius=4)
        pygame.draw.rect(self.surface, border, rect, 1, border_radius=4)
        font = self.font_small if small else self.font_body
        self._centered_text(label, rect, font, color)

    def _draw_clipped_text(self, text, rect, font, color, align="center"):
        previous_clip = self.surface.get_clip()
        self.surface.set_clip(previous_clip.clip(rect))
        rendered = font.render(str(text), True, color)
        if align == "left":
            position = (rect.left + 3, rect.centery - rendered.get_height() // 2)
        elif align == "right":
            position = (
                rect.right - rendered.get_width() - 3,
                rect.centery - rendered.get_height() // 2,
            )
        else:
            position = rendered.get_rect(center=rect.center).topleft
        self.surface.blit(rendered, position)
        self.surface.set_clip(previous_clip)

    def _centered_text(self, text, rect, font, color):
        previous_clip = self.surface.get_clip()
        self.surface.set_clip(previous_clip.clip(rect))
        rendered = font.render(str(text), True, color)
        self.surface.blit(rendered, rendered.get_rect(center=rect.center))
        self.surface.set_clip(previous_clip)

    @staticmethod
    def _angles_degrees(joint_angles):
        values = [math.degrees(float(angle)) for angle in joint_angles]
        values[0] %= 360.0
        return tuple(values)

    @staticmethod
    def _joint_display_range(index):
        limits = SIMULATION_CONFIG.joint_limits_degrees[index]
        return (0.0, 360.0) if limits is None else limits

    @staticmethod
    def _tcp_text(tcp_position):
        if tcp_position is None:
            return "TCP  X:--  Y:--  Z:--  (sim units)"
        x, y, z = (float(value) for value in tcp_position)
        return f"TCP  X:{x:.2f}  Y:{y:.2f}  Z:{z:.2f}  (sim units)"

    def _draw_status(self, layout, status_text, is_error=False):
        pygame.draw.rect(self.surface, (249, 251, 251), self._pygame_rect(layout.status))
        pygame.draw.line(self.surface, (207, 219, 220), (0, layout.status.y),
                         (layout.status.width, layout.status.y))
        color = (171, 56, 49) if is_error else (69, 88, 96)
        self._text(status_text, (14, layout.status.y + 5), self.font_small, color)

    def _draw_comm_bar(self, rect, comm_bar):
        pygame.draw.rect(self.surface, (238, 242, 242), self._pygame_rect(rect))
        pygame.draw.line(self.surface, (207, 219, 220), (0, rect.y),
                         (rect.width, rect.y))
        if comm_bar is None:
            return

        geometry = comm_bar.geometry
        self._text(
            "CONNECTION", geometry.caption.topleft, self.font_small, (92, 111, 119)
        )
        dropdown = self._pygame_rect(geometry.port_dropdown)
        pygame.draw.rect(self.surface, (255, 255, 255), dropdown, border_radius=3)
        pygame.draw.rect(self.surface, (177, 191, 193), dropdown, 1, border_radius=3)
        self._draw_clipped_text(
            comm_bar.selected_port or "Select port…",
            dropdown.inflate(-12, -2),
            self.font_small,
            (35, 56, 64),
            "left",
        )
        arrow_x = dropdown.right - 14
        arrow_y = dropdown.centery - 2
        pygame.draw.polygon(
            self.surface,
            (81, 100, 107),
            [
                (arrow_x, arrow_y),
                (arrow_x + 8, arrow_y),
                (arrow_x + 4, arrow_y + 4),
            ],
        )
        self._text(
            f"{DEFAULT_BAUD} baud",
            geometry.baud_label.topleft,
            self.font_small,
            (57, 81, 91),
        )
        connected = comm_bar.connected
        pygame.draw.circle(
            self.surface,
            (38, 148, 105) if connected else (120, 132, 138),
            (geometry.status_led.centerx, geometry.status_led.centery),
            5,
        )
        status_text = (
            f"CONNECTED  ·  {comm_bar.selected_port} @ {DEFAULT_BAUD}"
            if connected
            else "NOT CONNECTED"
        )
        self._text(
            status_text,
            (geometry.status_text.x, geometry.status_text.y),
            self.font_small,
            (92, 111, 119),
        )
        self._draw_button(
            geometry.connect_button,
            "DISCONNECT" if connected else "CONNECT",
            enabled=connected or (comm_bar.selected_port is not None
                                  and not comm_bar.connection_block_reason
                                  and not comm_bar.disconnect_error),
            selected=connected,
            small=True,
        )
        if comm_bar.dropdown_open and comm_bar.ports:
            self._draw_dropdown_list(comm_bar)
        self._text(
            "SERIAL LOG  ·  TX/RX",
            geometry.log_title.topleft,
            self.font_small,
            (92, 111, 119),
        )
        self._draw_button(geometry.clear_button, "CLEAR", small=True)

        log_rect = self._pygame_rect(geometry.log_area)
        pygame.draw.rect(self.surface, (255, 255, 255), log_rect, border_radius=3)
        pygame.draw.rect(self.surface, (208, 220, 221), log_rect, 1, border_radius=3)
        entries, scrollbar = comm_bar.log_view()
        previous_clip = self.surface.get_clip()
        content = log_rect.inflate(-4, -4)
        if scrollbar is not None:
            track, thumb = scrollbar
            content.width = max(0, track.left - content.left - 2)
            pygame.draw.rect(self.surface, (230, 235, 237), track, border_radius=4)
            pygame.draw.rect(self.surface, (100, 126, 136), thumb, border_radius=4)
        self.surface.set_clip(previous_clip.clip(content))
        y = log_rect.y + LOG_PADDING
        for entry in entries:
            color = LOG_LINE_COLORS.get(entry.direction, (92, 111, 119))
            self._text(
                f"{entry.timestamp}  {entry.direction:<4} {entry.text}",
                (log_rect.x + 6, y),
                self.font_small,
                color,
            )
            y += LOG_LINE_HEIGHT
        self.surface.set_clip(previous_clip)

    def _draw_dropdown_list(self, comm_bar):
        dropdown = comm_bar.geometry.port_dropdown
        list_rect = self._pygame_rect(
            dropdown_list_rect(dropdown, len(comm_bar.ports))
        )
        pygame.draw.rect(self.surface, (255, 255, 255), list_rect)
        pygame.draw.rect(self.surface, (37, 126, 151), list_rect, 1)
        previous_clip = self.surface.get_clip()
        self.surface.set_clip(list_rect)
        for index, port in enumerate(comm_bar.ports):
            if index >= DROPDOWN_MAX_ITEMS:
                break
            item = pygame.Rect(
                list_rect.left,
                list_rect.top + index * DROPDOWN_ITEM_HEIGHT,
                list_rect.width,
                DROPDOWN_ITEM_HEIGHT,
            )
            if index == comm_bar.selected_index:
                pygame.draw.rect(self.surface, (222, 240, 235), item)
            self._text(port, (item.x + 6, item.y + 3), self.font_small, (35, 56, 64))
        self.surface.set_clip(previous_clip)

    def _upload_and_draw(self, width, height, framebuffer_width, framebuffer_height):
        pixels = pygame.image.tostring(self.surface, "RGBA", True)
        glPushAttrib(GL_ALL_ATTRIB_BITS)
        previous_matrix_mode = glGetIntegerv(GL_MATRIX_MODE)
        glMatrixMode(GL_PROJECTION)
        glPushMatrix()
        glLoadIdentity()
        glOrtho(0, framebuffer_width, 0, framebuffer_height, -1, 1)
        glMatrixMode(GL_MODELVIEW)
        glPushMatrix()
        glLoadIdentity()

        try:
            glViewport(0, 0, framebuffer_width, framebuffer_height)
            glDisable(GL_DEPTH_TEST)
            glDisable(GL_LIGHTING)
            glDisable(GL_CULL_FACE)
            glEnable(GL_TEXTURE_2D)
            glEnable(GL_BLEND)
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA)
            glBindTexture(GL_TEXTURE_2D, self.texture)
            glPixelStorei(GL_UNPACK_ALIGNMENT, 1)

            if self.texture_size != (width, height):
                glTexImage2D(
                    GL_TEXTURE_2D,
                    0,
                    GL_RGBA,
                    width,
                    height,
                    0,
                    GL_RGBA,
                    GL_UNSIGNED_BYTE,
                    pixels,
                )
                self.texture_size = (width, height)
            else:
                glTexSubImage2D(
                    GL_TEXTURE_2D, 0, 0, 0, width, height, GL_RGBA, GL_UNSIGNED_BYTE, pixels
                )

            glColor4f(1.0, 1.0, 1.0, 1.0)
            glBegin(GL_QUADS)
            glTexCoord2f(0.0, 0.0)
            glVertex2f(0, 0)
            glTexCoord2f(1.0, 0.0)
            glVertex2f(framebuffer_width, 0)
            glTexCoord2f(1.0, 1.0)
            glVertex2f(framebuffer_width, framebuffer_height)
            glTexCoord2f(0.0, 1.0)
            glVertex2f(0, framebuffer_height)
            glEnd()
        finally:
            glBindTexture(GL_TEXTURE_2D, 0)
            glMatrixMode(GL_MODELVIEW)
            glPopMatrix()
            glMatrixMode(GL_PROJECTION)
            glPopMatrix()
            glPopAttrib()
            glMatrixMode(previous_matrix_mode)

    def _text(self, text, position, font, color):
        self.surface.blit(font.render(text, True, color), position)

    def close(self):
        if self.texture:
            glDeleteTextures([self.texture])
            self.texture = 0

    @staticmethod
    def _pygame_rect(rect):
        return pygame.Rect(rect.x, rect.y, rect.width, rect.height)
