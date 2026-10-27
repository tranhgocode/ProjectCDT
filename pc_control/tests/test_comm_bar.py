import os
import sys
import unittest
from pathlib import Path

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")

import pygame


PC_CONTROL_PATH = str(Path(__file__).resolve().parents[1])
if PC_CONTROL_PATH not in sys.path:
    sys.path.insert(0, PC_CONTROL_PATH)

from ui.comm_bar import RX, TX, CommBar  # noqa: E402
from ui.layout import calculate_layout  # noqa: E402


FAKE_PORTS = ["COM3", "COM7", "/dev/ttyUSB0"]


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


if __name__ == "__main__":
    unittest.main()
