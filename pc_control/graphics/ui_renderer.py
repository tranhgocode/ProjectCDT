"""Draw the simulator's map and controls over its OpenGL viewport."""

import math

import pygame
from OpenGL.GL import *

from control_state import SIMULATION_CONFIG
from ui.control_layout import calculate_control_geometry
from ui.layout import map_canvas, map_pixels_per_unit, map_tool_buttons, world_to_map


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
        active_tool,
        object_position,
        target_position,
        tcp_position,
        status_text,
        control_panel=None,
        desired_angles_degrees=None,
        motion_source=None,
    ):
        width, height = logical_size
        framebuffer_width, framebuffer_height = framebuffer_size
        if self.surface is None or self.surface.get_size() != logical_size:
            self.surface = pygame.Surface(logical_size, pygame.SRCALPHA, 32)

        self.surface.fill((0, 0, 0, 0))
        self._draw_appbar(layout)
        pixels_per_unit = self._draw_map(
            layout.map,
            safe_radius,
            active_tool,
            object_position,
            target_position,
            tcp_position,
        )
        self._draw_controls(
            layout.controls,
            joint_angles,
            control_panel,
            desired_angles_degrees,
            tcp_position,
            motion_source,
        )
        panel_error = getattr(control_panel, "error", None)
        self._draw_status(layout, panel_error or status_text, bool(panel_error))
        self._upload_and_draw(width, height, framebuffer_width, framebuffer_height)
        return pixels_per_unit

    def _draw_appbar(self, layout):
        pygame.draw.rect(self.surface, (249, 251, 251), self._pygame_rect(layout.appbar))
        pygame.draw.line(self.surface, (207, 219, 220), (0, layout.appbar.bottom - 1),
                         (layout.appbar.width, layout.appbar.bottom - 1))
        self._text("ProjectCDT  ·  ROBOT WORKSPACE", (18, 11), self.font_title, (26, 49, 59))
        mode = "SIMULATION ONLY  ·  USB MODE SEPARATE"
        mode_surface = self.font_small.render(mode, True, (22, 96, 75))
        self.surface.blit(mode_surface, (layout.appbar.right - mode_surface.get_width() - 16, 13))

    def _draw_map(
        self, rect, safe_radius, active_tool, object_position, target_position, tcp_position
    ):
        pygame.draw.rect(self.surface, (255, 255, 255), self._pygame_rect(rect))
        pygame.draw.rect(self.surface, (208, 220, 221), self._pygame_rect(rect), 1)
        self._text("TOP VIEW  ·  X–Z", (rect.x + 12, rect.y + 8), self.font_body, (25, 52, 62))
        self._text("X to right   Z up   ·   model units", (rect.x + 12, rect.y + 25),
                   self.font_small, (92, 111, 119))
        self._draw_map_tools(rect, active_tool)

        canvas = map_canvas(rect, padding=10, header_height=44, footer_height=20)
        canvas_rect = self._pygame_rect(canvas)
        old_clip = self.surface.get_clip()
        self.surface.set_clip(canvas_rect)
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
        pygame.draw.circle(self.surface, (31, 63, 76), center, 6)

        object_point = world_to_map(
            (object_position[0], object_position[2]), canvas, pixels_per_unit
        )
        pygame.draw.rect(
            self.surface,
            (38, 148, 105),
            pygame.Rect(object_point[0] - 6, object_point[1] - 6, 12, 12),
            border_radius=2,
        )
        if tcp_position is not None:
            tcp_point = world_to_map((tcp_position[0], tcp_position[2]), canvas, pixels_per_unit)
            pygame.draw.circle(self.surface, (61, 94, 137), tcp_point, 4)
            pygame.draw.line(self.surface, (61, 94, 137), center, tcp_point, 1)
        if target_position is not None:
            target_point = world_to_map(
                (target_position[0], target_position[2]), canvas, pixels_per_unit
            )
            pygame.draw.circle(self.surface, (222, 119, 48), target_point, 8, 2)
            pygame.draw.circle(self.surface, (222, 119, 48), target_point, 2)

        self.surface.set_clip(old_clip)
        self._text("Base", (rect.x + 12, rect.bottom - 17), self.font_small, (60, 81, 90))
        self._text("Object", (rect.x + 66, rect.bottom - 17), self.font_small, (38, 126, 91))
        self._text("TCP", (rect.x + 124, rect.bottom - 17), self.font_small, (61, 94, 137))
        self._text("Target", (rect.x + 163, rect.bottom - 17), self.font_small, (183, 91, 35))
        return pixels_per_unit

    def _draw_map_tools(self, rect, active_tool):
        buttons = map_tool_buttons(rect)
        for tool, label in (("target", "TARGET"), ("object", "PLACE OBJECT")):
            button = self._pygame_rect(buttons[tool])
            selected = tool == active_tool
            background = (222, 240, 235) if selected else (248, 250, 250)
            border = (105, 163, 149) if selected else (207, 218, 220)
            color = (18, 94, 78) if selected else (81, 100, 107)
            pygame.draw.rect(self.surface, background, button, border_radius=4)
            pygame.draw.rect(self.surface, border, button, 1, border_radius=4)
            text = self.font_small.render(label, True, color)
            self.surface.blit(text, text.get_rect(center=button.center))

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
        home_enabled = motion_source is None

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

        names = ("Q1 Base yaw", "Q2 Shoulder", "Q3 Elbow", "Q4 Wrist")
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
            geometry.home_button, "HOME · SIM", enabled=home_enabled
        )
        actions = {"to_object": "TO OBJECT", "grab": "GRAB", "release": "RELEASE"}
        for name, button_rect in geometry.disabled_actions.items():
            self._draw_button(button_rect, actions[name], enabled=False)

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
        self.surface.set_clip(rect)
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
        self.surface.set_clip(rect)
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
