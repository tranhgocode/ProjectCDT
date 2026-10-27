import os
import sys
import time
import unittest
from pathlib import Path
from unittest.mock import patch

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")

import pygame
import serial as pyserial


PC_CONTROL_PATH = str(Path(__file__).resolve().parents[1])
if PC_CONTROL_PATH not in sys.path:
    sys.path.insert(0, PC_CONTROL_PATH)

from comm.encoder import encode_move  # noqa: E402
from ui.comm_bar import RX, TX, CommBar  # noqa: E402
from ui.layout import calculate_layout  # noqa: E402


FAKE_PORTS = ["COM3"]
TX_FRAME = encode_move(0, [0.1, -0.2, 0.3])


class FakePort:
    """Stand-in for pyserial's Serial, patched into the real RobotSerial."""

    instances = []

    def __init__(self, port=None, baudrate=9600, timeout=None, **kwargs):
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


class FakeClock:
    """One second advances per read so log timestamps stay deterministic."""

    def __init__(self):
        self.seconds = 1_000_000.0

    def __call__(self):
        self.seconds += 1.0
        return self.seconds


def click(position):
    return pygame.event.Event(pygame.MOUSEBUTTONDOWN, button=1, pos=position)


class CommSerialLogTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        pygame.init()
        pygame.display.set_mode((1280, 720))

    @classmethod
    def tearDownClass(cls):
        pygame.quit()

    def setUp(self):
        layout = calculate_layout(1280, 720)
        self.bar = CommBar(
            layout.comm,
            port_lister=lambda: list(FAKE_PORTS),
            clock=FakeClock(),
        )
        FakePort.instances = []
        dropdown = self.bar.geometry.port_dropdown
        self.bar.handle_event(click(dropdown.center))
        self.bar.handle_event(
            click((dropdown.left + 4, dropdown.top - len(FAKE_PORTS) * 20 + 10))
        )
        with patch("comm.robot_serial.serial.Serial", FakePort):
            self.bar.connect()

    def tearDown(self):
        if self.bar.link is not None:
            self.bar.link.close()

    def count_rx(self):
        return sum(1 for entry in self.bar.log if entry.direction == RX)

    def wait_for_rx(self, count, timeout=2.0):
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self.count_rx() >= count:
                return True
            time.sleep(0.01)
        return False

    def test_a_sent_motion_frame_is_logged_as_tx_matching_the_wire_bytes(self):
        # on_tx fires synchronously inside send_angles on the caller thread.
        self.bar.link.send_angles([0.1, -0.2, 0.3])

        entry = self.bar.log[-1]
        self.assertEqual(entry.direction, TX)
        self.assertEqual(entry.text, TX_FRAME.rstrip("\n"))
        self.assertRegex(entry.timestamp, r"^\d\d:\d\d:\d\d$")
        self.assertEqual(
            FakePort.instances[0].written,
            [TX_FRAME.encode("ascii")],
            "the logged TX line must match the bytes written to the port",
        )

    def test_ack_done_and_error_replies_are_logged_as_decoded_rx(self):
        self.bar.link.send_angles([0.1, -0.2, 0.3])  # seq 0
        FakePort.instances[0].buffer = b"$A,0\n$D,0,100,-200,300\n"

        self.assertTrue(self.wait_for_rx(2))

        rx_lines = [
            entry.text for entry in list(self.bar.log) if entry.direction == RX
        ]
        self.assertEqual(rx_lines, ["$A,0", "$D,0,100,-200,300"])

    def test_undecodable_lines_never_become_rx_entries(self):
        self.bar.link.send_angles([0.0, 0.0, 0.0])
        FakePort.instances[0].buffer = b"hello world\n"
        time.sleep(0.15)

        self.assertNotIn(
            RX,
            [entry.direction for entry in self.bar.log],
            "garbage lines must be skipped by decode_response, not logged",
        )

    def test_an_error_reply_is_logged_like_other_replies(self):
        self.bar.link.send_angles([0.0, 0.0, 0.0])  # seq 0
        FakePort.instances[0].buffer = b"$E,0,RANGE\n"

        self.assertTrue(self.wait_for_rx(1))

        self.assertEqual(self.bar.log[-1].direction, RX)
        self.assertEqual(self.bar.log[-1].text, "$E,0,RANGE")

    def test_clear_button_removes_all_tx_and_rx_entries(self):
        self.bar.link.send_angles([0.0, 0.0, 0.0])
        FakePort.instances[0].buffer = b"$A,0\n"
        self.assertTrue(self.wait_for_rx(1))

        self.bar.handle_event(click(self.bar.geometry.clear_button.center))

        self.assertEqual(len(self.bar.log), 0)


if __name__ == "__main__":
    unittest.main()
