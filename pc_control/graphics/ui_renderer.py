"""Draw the simulator's map and controls over its OpenGL viewport."""

import math

import pygame
from OpenGL.GL import *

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
        self._draw_controls(layout.controls, joint_angles)
        self._draw_status(layout, status_text)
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

    def _draw_controls(self, rect, joint_angles):
        pygame.draw.rect(self.surface, (244, 247, 247), self._pygame_rect(rect))
        pygame.draw.rect(self.surface, (208, 220, 221), self._pygame_rect(rect), 1)
        self._text("MANUAL CONTROL", (rect.x + 14, rect.y + 13), self.font_title, (25, 52, 62))
        self._text("Joint sliders arrive in the next slice", (rect.x + 14, rect.y + 36),
                   self.font_small, (92, 111, 119))

        row_y = rect.y + 72
        row_height = 36
        names = ("Q1  Base yaw", "Q2  Shoulder", "Q3  Elbow", "Q4  Wrist")
        for index, name in enumerate(names):
            y = row_y + index * row_height
            value = math.degrees(joint_angles[index])
            if index == 0:
                value %= 360.0
            self._text(name, (rect.x + 14, y), self.font_small, (42, 64, 73))
            value_text = f"{value:6.1f}°"
            value_surface = self.font_small.render(value_text, True, (57, 81, 91))
            self.surface.blit(value_surface, (rect.right - value_surface.get_width() - 14, y))
            pygame.draw.line(self.surface, (218, 226, 227), (rect.x + 14, y + 20),
                             (rect.right - 14, y + 20), 1)

        button_y = min(rect.bottom - 76, row_y + row_height * 4 + 5)
        button_width = max(1, (rect.width - 42) // 3)
        buttons = (("TO OBJECT", False), ("GRAB", False), ("RELEASE", False))
        for index, (label, _enabled) in enumerate(buttons):
            button_rect = pygame.Rect(
                rect.x + 14 + index * (button_width + 7), button_y, button_width, 30
            )
            pygame.draw.rect(self.surface, (229, 235, 236), button_rect, border_radius=4)
            pygame.draw.rect(self.surface, (205, 216, 218), button_rect, 1, border_radius=4)
            text = self.font_small.render(label, True, (132, 145, 149))
            self.surface.blit(text, text.get_rect(center=button_rect.center))
        self._text("SIMULATION", (rect.x + 14, rect.bottom - 28), self.font_small,
                   (22, 96, 75))

    def _draw_status(self, layout, status_text):
        pygame.draw.rect(self.surface, (249, 251, 251), self._pygame_rect(layout.status))
        pygame.draw.line(self.surface, (207, 219, 220), (0, layout.status.y),
                         (layout.status.width, layout.status.y))
        self._text(status_text, (14, layout.status.y + 5), self.font_small, (69, 88, 96))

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
