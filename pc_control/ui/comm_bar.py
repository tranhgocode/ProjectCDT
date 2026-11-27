"""Headless-friendly state for the bottom serial connection and log bar.

This bar owns port selection, the traffic log, scrolling and RobotSerial's
connection lifecycle. A session can block Connect while drawing. Failed
disconnects retain the resource so its state is not silently treated as closed.
"""

from collections import deque
from dataclasses import dataclass
from threading import Lock
import time

import pygame
import serial
from serial.tools import list_ports

from comm import RobotSerial
from ui.comm_layout import (
    DROPDOWN_ITEM_HEIGHT,
    calculate_comm_geometry,
    dropdown_list_rect,
    log_scrollbar,
    log_visible_rows,
)


DEFAULT_BAUD = 115200
LOG_CAPACITY = 200

INFO = "INFO"
TX = "TX"
RX = "RX"


@dataclass(frozen=True)
class LogEntry:
    timestamp: str
    direction: str
    text: str


def _default_port_lister():
    return [port.device for port in list_ports.comports()]


def _default_serial_factory(port, baud, on_tx=None, on_rx=None):
    return RobotSerial(port, baud=baud, on_tx=on_tx, on_rx=on_rx)


def _timestamp(epoch_seconds):
    return time.strftime("%H:%M:%S", time.localtime(epoch_seconds))


class CommBar:
    def __init__(
        self,
        bar_rect,
        port_lister=_default_port_lister,
        clock=time.time,
        serial_factory=_default_serial_factory,
    ):
        self.geometry = calculate_comm_geometry(bar_rect)
        self.port_lister = port_lister
        self.clock = clock
        self.serial_factory = serial_factory
        self.ports: tuple[str, ...] = ()
        self.selected_index = None
        self.dropdown_open = False
        self.connected = False
        self.link = None
        self.connection_block_reason = None
        self.disconnect_error = None
        self.scroll_offset = 0
        self.log: deque[LogEntry] = deque(maxlen=LOG_CAPACITY)
        self._log_lock = Lock()
        self._scroll_grab = None

    @property
    def selected_port(self):
        if self.selected_index is None or not (
            0 <= self.selected_index < len(self.ports)
        ):
            return None
        return self.ports[self.selected_index]

    def resize(self, bar_rect):
        with self._log_lock:
            self.geometry = calculate_comm_geometry(bar_rect)
            self.scroll_offset = min(self.scroll_offset, self._max_scroll())
            self._scroll_grab = None
        self.dropdown_open = False

    def refresh_ports(self):
        ports = tuple(self.port_lister())
        self.ports = ports
        if self.selected_index is not None and not (
            0 <= self.selected_index < len(ports)
        ):
            self.selected_index = None

    def add_log(self, direction, text):
        with self._log_lock:
            self.log.append(LogEntry(_timestamp(self.clock()), direction, str(text)))
            if self.scroll_offset > 0:
                self.scroll_offset = min(self.scroll_offset + 1, self._max_scroll())

    def clear(self):
        with self._log_lock:
            self.log.clear()
            self.scroll_offset = 0
            self._scroll_grab = None

    def scroll(self, lines):
        """Positive lines reveal older entries. Zero pins the newest line."""
        with self._log_lock:
            self.scroll_offset = min(max(0, self.scroll_offset + int(lines)), self._max_scroll())

    def log_view(self):
        """Snapshot the visible entries and matching scrollbar for the renderer."""
        with self._log_lock:
            area = self.geometry.log_area
            end = len(self.log) - self.scroll_offset
            start = max(0, end - log_visible_rows(area))
            scrollbar = log_scrollbar(area, len(self.log), self.scroll_offset)
            return tuple(self.log)[start:end], scrollbar

    def _max_scroll(self):
        return max(0, len(self.log) - log_visible_rows(self.geometry.log_area))

    def _move_log_thumb(self, y, track, thumb):
        travel = track.height - thumb.height
        position = min(travel, max(0, y - self._scroll_grab - track.top))
        self.scroll_offset = round(self._max_scroll() * (travel - position) / travel)

    def _handle_log_drag(self, position, *, start=False):
        with self._log_lock:
            scrollbar = log_scrollbar(self.geometry.log_area, len(self.log), self.scroll_offset)
            if scrollbar is None:
                return
            track, thumb = scrollbar
            if start:
                if not track.collidepoint(position):
                    return
                if thumb.collidepoint(position):
                    self._scroll_grab = position[1] - thumb.top
                    return
                self._scroll_grab = thumb.height // 2
            self._move_log_thumb(position[1], track, thumb)

    def connect(self):
        """Open the selected port through RobotSerial. Stay offline on error."""
        if self.connection_block_reason or self.disconnect_error:
            self.add_log(INFO, self.connection_block_reason or self.disconnect_error)
            return False
        if self.connected:
            return False
        if self.selected_port is None:
            self.add_log(INFO, "Select a serial port before connecting.")
            return False
        try:
            link = self.serial_factory(
                self.selected_port,
                DEFAULT_BAUD,
                on_tx=self._log_tx,
                on_rx=self._log_rx,
            )
            link.open()
        except serial.SerialException as error:
            self.add_log(INFO, f"Connect failed: {error}")
            self.connected = False
            self.link = None
            return False
        self.link = link
        self.connected = True
        self.add_log(
            INFO, f"Connected to {self.selected_port} @ {DEFAULT_BAUD} baud"
        )
        return True

    def disconnect(self):
        """Return success. On close failure retain the link for an explicit retry."""
        if self.link is None:
            self.connected = False
            self.disconnect_error = None
            return True
        try:
            self.link.close()
        except Exception as error:
            # External resource cleanup failed: do not claim the port is closed.
            self.disconnect_error = f'Disconnect failed: {error}'
            self.add_log(INFO, self.disconnect_error)
            return False
        self.link = None
        self.connected = False
        self.disconnect_error = None
        self.add_log(INFO, "Disconnected")
        return True

    def _log_tx(self, text):
        """RobotSerial on_tx hook, called on the sender's thread."""
        self.add_log(TX, text.rstrip("\n"))

    def _log_rx(self, text):
        """RobotSerial on_rx hook, called from the reader thread."""
        self.add_log(RX, text)

    def handle_event(self, event):
        """Consume one event. Return True when the comm bar handled it.

        Every MOUSEWHEEL event scrolls the log. The wheel has no other
        consumer in the window. Clicks inside the bar never fall through
        to the map.
        """
        if event.type == pygame.MOUSEWHEEL:
            self.scroll(int(event.y))
            return True
        if event.type == pygame.WINDOWFOCUSLOST:
            self._scroll_grab = None
            return False
        if self._scroll_grab is not None:
            if event.type == pygame.MOUSEMOTION:
                self._handle_log_drag(event.pos)
                return True
            if event.type == pygame.MOUSEBUTTONUP and event.button == 1:
                self._scroll_grab = None
                return True
        if event.type != pygame.MOUSEBUTTONDOWN or event.button != 1:
            return False

        # The open dropdown list reaches above the bar, so it must be
        # handled before the bar containment check rejects the click.
        if self.dropdown_open:
            list_rect = dropdown_list_rect(
                self.geometry.port_dropdown, len(self.ports)
            )
            self.dropdown_open = False
            if list_rect.collidepoint(event.pos):
                index = (event.pos[1] - list_rect.top) // DROPDOWN_ITEM_HEIGHT
                self.selected_index = min(max(0, int(index)), len(self.ports) - 1)
                return True

        if not self.geometry.bar.collidepoint(event.pos):
            return False

        if self.geometry.port_dropdown.collidepoint(event.pos):
            self.dropdown_open = not self.dropdown_open
            if self.dropdown_open:
                self.refresh_ports()
            return True

        if self.geometry.connect_button.collidepoint(event.pos):
            if self.connected:
                self.disconnect()
            else:
                self.connect()
            return True

        if self.geometry.clear_button.collidepoint(event.pos):
            self.clear()
            return True

        self._handle_log_drag(event.pos, start=True)
        return True
