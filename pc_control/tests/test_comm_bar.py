import os
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")

import pygame
import serial as pyserial


PC_CONTROL_PATH = str(Path(__file__).resolve().parents[1])
if PC_CONTROL_PATH not in sys.path:
    sys.path.insert(0, PC_CONTROL_PATH)

from graphics.ui_renderer import UIRenderer  # noqa: E402
from ui.comm_bar import RX, TX, CommBar  # noqa: E402
from ui.layout import calculate_layout  # noqa: E402


FAKE_PORTS = ["COM3", "COM7", "/dev/ttyUSB0"]


class FakePort:
    """Stand-in for pyserial's Serial, patched into the real RobotSerial."""

    instances = []

    def __init__(self, port=None, baudrate=9600, timeout=None, **kwargs):
        if port == "COM7":
            raise pyserial.SerialException("could not open port 'COM7'")
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.is_open = True
        self.written = []
        self.buffer = b""
        FakePort.instances.append(self)

    def write(self, data):
        self.written.append(bytes(data))
        return len(data)

    def read(self, size=1):
        data = self.buffer[:size]
        self.buffer = self.buffer[size:]
        return data

    def flush(self):
        pass

    def close(self):
        self.is_open = False


class RecordingFont:
    def __init__(self, font):
        self.font = font
        self.rendered = []

    def render(self, text, *args, **kwargs):
        self.rendered.append(str(text))
        return self.font.render(text, *args, **kwargs)


class FakeClock:
    """One second advances per read so log timestamps stay deterministic."""

    def __init__(self):
        self.seconds = 1_000_000.0

    def __call__(self):
        self.seconds += 1.0
        return self.seconds


def click(position):
    return pygame.event.Event(pygame.MOUSEBUTTONDOWN, button=1, pos=position)


class CommBarTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        pygame.init()
        pygame.display.set_mode((1280, 720))

    @classmethod
    def tearDownClass(cls):
        pygame.quit()

    def setUp(self):
        layout = calculate_layout(1280, 720)
        self.list_calls = []
        self.bar = CommBar(
            layout.comm,
            port_lister=lambda: self.list_calls.append("listed") or list(FAKE_PORTS),
            clock=FakeClock(),
        )
        FakePort.instances = []

    def tearDown(self):
        if self.bar.link is not None:
            self.bar.link.close()

    def select_port(self, name):
        """Drive the dropdown clicks to pick one of FAKE_PORTS."""
        dropdown = self.bar.geometry.port_dropdown
        self.bar.handle_event(click(dropdown.center))
        index = FAKE_PORTS.index(name)
        item_y = dropdown.top - len(FAKE_PORTS) * 20 + index * 20 + 10
        self.bar.handle_event(click((dropdown.left + 4, item_y)))

    def test_starts_disconnected_with_empty_log_and_no_port_enumeration(self):
        self.assertFalse(self.bar.connected)
        self.assertIsNone(self.bar.selected_port)
        self.assertEqual(len(self.bar.log), 0)
        self.assertEqual(
            self.list_calls, [], "startup must not list ports or touch any COM"
        )

    def test_dropdown_opens_enumerates_and_selects_a_port(self):
        dropdown = self.bar.geometry.port_dropdown
        self.bar.handle_event(click(dropdown.center))
        self.assertTrue(self.bar.dropdown_open)
        self.assertEqual(self.list_calls, ["listed"])

        # The list opens upward; the first port is its topmost row.
        first_item = (dropdown.left + 4, dropdown.top - 50)
        self.bar.handle_event(click(first_item))
        self.assertFalse(self.bar.dropdown_open)
        self.assertEqual(self.bar.selected_port, "COM3")

        second_item = (dropdown.left + 4, dropdown.top - 30)
        self.bar.handle_event(click(dropdown.center))
        self.bar.handle_event(click(second_item))
        self.assertEqual(self.bar.selected_port, "COM7")

    def test_clear_button_empties_the_log(self):
        self.bar.add_log(TX, "$M,0,0,0,0")
        self.bar.add_log(RX, "$A,0")
        self.bar.handle_event(click(self.bar.geometry.clear_button.center))
        self.assertEqual(len(self.bar.log), 0)

    def test_wheel_scrolls_the_log_and_clamps_at_both_ends(self):
        for index in range(10):
            self.bar.add_log(TX, f"line {index}")

        self.bar.handle_event(pygame.event.Event(pygame.MOUSEWHEEL, y=1))
        self.assertEqual(self.bar.scroll_offset, 1)

        for _ in range(20):
            self.bar.handle_event(pygame.event.Event(pygame.MOUSEWHEEL, y=1))
        self.assertEqual(self.bar.scroll_offset, 10)

        for _ in range(30):
            self.bar.handle_event(pygame.event.Event(pygame.MOUSEWHEEL, y=-1))
        self.assertEqual(self.bar.scroll_offset, 0)

    def test_clicks_inside_the_bar_are_consumed_and_outside_pass_through(self):
        inside_top_left = (
            self.bar.geometry.bar.x + 4,
            self.bar.geometry.bar.y + 4,
        )
        inside = self.bar.handle_event(click(inside_top_left))
        outside = self.bar.handle_event(click((640, 300)))

        self.assertTrue(inside)
        self.assertFalse(outside)

    def test_log_entries_carry_timestamp_direction_and_capacity_cap(self):
        for _ in range(250):
            self.bar.add_log(TX, "frame")

        self.assertEqual(len(self.bar.log), 200)
        entry = self.bar.log[-1]
        self.assertEqual(entry.direction, TX)
        self.assertRegex(entry.timestamp, r"^\d\d:\d\d:\d\d$")

    def test_adding_a_log_entry_pins_the_view_to_the_newest_line(self):
        for index in range(8):
            self.bar.add_log(TX, f"line {index}")
        self.bar.handle_event(pygame.event.Event(pygame.MOUSEWHEEL, y=1))
        self.assertEqual(self.bar.scroll_offset, 1)

        self.bar.add_log(RX, "newest")
        self.assertEqual(self.bar.scroll_offset, 0)

    def test_connect_opens_the_selected_port_through_robot_serial(self):
        with patch("comm.robot_serial.serial.Serial", FakePort):
            self.select_port("COM3")
            opened = self.bar.connect()

        self.assertTrue(opened)
        self.assertTrue(self.bar.connected)
        self.assertEqual(len(FakePort.instances), 1)
        self.assertEqual(FakePort.instances[0].port, "COM3")
        self.assertEqual(FakePort.instances[0].baudrate, 115200)
        self.assertIn("Connected to COM3 @ 115200 baud", self.bar.log[-1].text)

    def test_connect_with_a_bad_port_stays_disconnected_and_logs_the_error(self):
        with patch("comm.robot_serial.serial.Serial", FakePort):
            self.select_port("COM7")
            opened = self.bar.connect()

        self.assertFalse(opened)
        self.assertFalse(self.bar.connected)
        self.assertIsNone(self.bar.link)
        self.assertEqual(FakePort.instances, [], "the failing port must not stay open")
        self.assertTrue(self.bar.log[-1].text.startswith("Connect failed:"))

    def test_disconnect_closes_the_port_and_returns_to_offline(self):
        with patch("comm.robot_serial.serial.Serial", FakePort):
            self.select_port("COM3")
            self.bar.connect()
            port = FakePort.instances[0]
            self.bar.disconnect()

        self.assertFalse(self.bar.connected)
        self.assertIsNone(self.bar.link)
        self.assertFalse(port.is_open)
        self.assertEqual(self.bar.log[-1].text, "Disconnected")

    def test_connect_without_a_selected_port_never_touches_serial(self):
        with patch("comm.robot_serial.serial.Serial", FakePort):
            opened = self.bar.connect()

        self.assertFalse(opened)
        self.assertFalse(self.bar.connected)
        self.assertEqual(FakePort.instances, [], "startup must not open any COM")
        self.assertIn("Select a serial port", self.bar.log[-1].text)

    def test_connect_button_click_connects_then_disconnects(self):
        with patch("comm.robot_serial.serial.Serial", FakePort):
            self.select_port("COM3")
            self.bar.handle_event(click(self.bar.geometry.connect_button.center))
            self.assertTrue(self.bar.connected)

            self.bar.handle_event(click(self.bar.geometry.connect_button.center))

        self.assertFalse(self.bar.connected)
        self.assertFalse(FakePort.instances[0].is_open)

    def test_appbar_shows_the_real_connection_state(self):
        layout = calculate_layout(1280, 720)
        renderer = object.__new__(UIRenderer)
        renderer.font_title = pygame.font.SysFont(None, 22)
        renderer.font_small = RecordingFont(pygame.font.SysFont(None, 15))
        renderer.surface = pygame.Surface((1280, 720), pygame.SRCALPHA, 32)

        renderer._draw_appbar(layout, self.bar)
        self.assertIn(
            "SIMULATION ONLY  ·  NOT CONNECTED", renderer.font_small.rendered
        )

        with patch("comm.robot_serial.serial.Serial", FakePort):
            self.select_port("COM3")
            self.bar.connect()

        renderer.font_small.rendered.clear()
        renderer._draw_appbar(layout, self.bar)
        self.assertIn("USB CONNECTED  ·  COM3 @ 115200", renderer.font_small.rendered)


if __name__ == "__main__":
    unittest.main()
