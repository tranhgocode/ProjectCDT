"""Headless-friendly state for the bottom serial connection and log bar.

This bar owns port selection, the traffic log, scrolling and RobotSerial's
connection lifecycle. A session can block Connect while drawing; failed
disconnects retain the resource so its state is not silently treated as closed.
"""

from collections import deque
from dataclasses import dataclass
import time

import pygame
import serial
from serial.tools import list_ports

from comm import RobotSerial
from ui.comm_layout import (
    DROPDOWN_ITEM_HEIGHT,
    calculate_comm_geometry,
    dropdown_list_rect,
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

    @property
    def selected_port(self):
        if self.selected_index is None or not (
            0 <= self.selected_index < len(self.ports)
        ):
            return None
        return self.ports[self.selected_index]

    def resize(self, bar_rect):
        self.geometry = calculate_comm_geometry(bar_rect)
        self.dropdown_open = False

    def refresh_ports(self):
        ports = tuple(self.port_lister())
        self.ports = ports
        if self.selected_index is not None and not (
            0 <= self.selected_index < len(ports)
        ):
            self.selected_index = None

    def add_log(self, direction, text):
        self.log.append(LogEntry(_timestamp(self.clock()), direction, str(text)))
        self.scroll_offset = 0  # keep the newest line visible

    def clear(self):
        self.log.clear()
        self.scroll_offset = 0

    def scroll(self, lines):
        """Positive lines reveal older entries; zero pins the newest line."""
        newest_pinned = 0
        oldest_visible = len(self.log)
        self.scroll_offset = min(
            max(newest_pinned, self.scroll_offset + int(lines)), oldest_visible
        )

    def connect(self):
        """Open the selected port through RobotSerial; stay offline on error."""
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
        """Return success; on close failure retain the link for an explicit retry."""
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
        """RobotSerial on_tx hook; called on the sender's thread."""
        self.add_log(TX, text.rstrip("\n"))

    def _log_rx(self, text):
        """RobotSerial on_rx hook; called from the reader thread.

        deque.append and the scroll_offset int store are atomic under the
        GIL, so no extra lock is needed; the UI snapshot-reads per frame.
        """
        self.add_log(RX, text)

    def handle_event(self, event):
        """Consume one event; return True when the comm bar handled it.

        Every MOUSEWHEEL event scrolls the log; the wheel has no other
        consumer in the window. Clicks inside the bar never fall through
        to the map.
        """
        if event.type == pygame.MOUSEWHEEL:
            self.scroll(int(event.y))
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

        return True
