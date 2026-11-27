"""Pure geometry for the bottom serial connection and log bar."""

from dataclasses import dataclass

import pygame


CONNECTION_WIDTH = 264
DROPDOWN_ITEM_HEIGHT = 20
DROPDOWN_MAX_ITEMS = 6
LOG_LINE_HEIGHT = 15
LOG_PADDING = 3


def log_visible_rows(area):
    return max(1, (area.height - 2 * LOG_PADDING) // LOG_LINE_HEIGHT)


def log_scrollbar(area, entry_count, scroll_offset):
    """Return the track and thumb when the log has more than one page."""
    rows = log_visible_rows(area)
    max_offset = entry_count - rows
    height = area.height - 2 * LOG_PADDING
    if max_offset <= 0 or height < 2 or area.width < 14:
        return None

    track = pygame.Rect(area.right - 11, area.top + LOG_PADDING, 8, height)
    thumb_height = min(height - 1, max(12, round(height * rows / entry_count)))
    travel = height - thumb_height
    thumb_y = track.top + round(travel * (max_offset - scroll_offset) / max_offset)
    return track, pygame.Rect(track.left, thumb_y, track.width, thumb_height)


@dataclass(frozen=True)
class CommBarGeometry:
    bar: pygame.Rect
    caption: pygame.Rect
    port_dropdown: pygame.Rect
    connect_button: pygame.Rect
    baud_label: pygame.Rect
    status_led: pygame.Rect
    status_text: pygame.Rect
    log_title: pygame.Rect
    log_area: pygame.Rect
    clear_button: pygame.Rect


def calculate_comm_geometry(bar_rect):
    """Split the bar into a left connection zone and a log area with Clear."""
    bar = pygame.Rect(bar_rect.x, bar_rect.y, bar_rect.width, bar_rect.height)
    padding = 12
    x = bar.x + padding
    top = bar.y + 6
    bottom = bar.bottom - 8

    caption = pygame.Rect(x, top, 120, 14)
    dropdown = pygame.Rect(x, caption.bottom + 4, 132, 22)
    connect_button = pygame.Rect(
        dropdown.right + 6,
        dropdown.y,
        max(1, x + CONNECTION_WIDTH - 6 - dropdown.right - 6),
        22,
    )
    baud = pygame.Rect(x, dropdown.bottom + 4, 120, 14)
    led = pygame.Rect(x, bottom - 10, 10, 10)
    status_text = pygame.Rect(
        led.right + 6, bottom - 12, x + CONNECTION_WIDTH - led.right - 6, 14
    )

    log_x = x + CONNECTION_WIDTH
    clear_width = 64
    clear_button = pygame.Rect(bar.right - padding - clear_width, top, clear_width, 22)
    log_title = pygame.Rect(
        log_x, top, max(1, clear_button.left - 6 - log_x), 14
    )
    log_area = pygame.Rect(
        log_x,
        log_title.bottom + 4,
        max(1, bar.right - padding - log_x),
        max(1, bar.bottom - 6 - (log_title.bottom + 4)),
    )

    return CommBarGeometry(
        bar,
        caption,
        dropdown,
        connect_button,
        baud,
        led,
        status_text,
        log_title,
        log_area,
        clear_button,
    )


def dropdown_list_rect(
    dropdown_rect, item_count, item_height=DROPDOWN_ITEM_HEIGHT,
    max_items=DROPDOWN_MAX_ITEMS,
):
    """The dropdown opens upward because the bar sits at the window bottom."""
    count = max(0, min(int(item_count), max_items))
    height = max(1, count * item_height)
    return pygame.Rect(
        dropdown_rect.left,
        dropdown_rect.top - height,
        max(1, dropdown_rect.width),
        height,
    )
