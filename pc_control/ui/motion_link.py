"""Rate-limited bridge from accepted simulation targets to the serial link."""

import time

import numpy as np


MIN_INTERVAL_SECONDS = 0.1  # at most one $M frame per 100 ms (10 Hz)


class MotionLink:
    """Forward motor-angle targets to the serial link, throttled to 10 Hz.

    submit() sends immediately when at least MIN_INTERVAL_SECONDS have
    passed since the previous frame; otherwise it stages only the newest
    target (trailing pending). The main loop calls flush() every frame,
    so the final target always reaches the wire and the end position is
    never lost. Identical consecutive targets are deduplicated, and
    without an attached link submit() is a no-op that sends no bytes.
    """

    def __init__(self, clock=time.monotonic, min_interval=MIN_INTERVAL_SECONDS):
        self.clock = clock
        self.min_interval = min_interval
        self._link = None
        self._last_sent = None
        self._last_sent_at = None
        self._pending = None

    @property
    def connected(self):
        return self._link is not None

    def attach(self, link):
        """Bind the current serial link; idempotent for the same object."""
        if link is self._link:
            return
        self._link = link
        self._last_sent = None
        self._last_sent_at = None
        self._pending = None

    def detach(self):
        self.attach(None)

    def submit(self, motor_angles_radians):
        """Send or stage one motor-angle target; False when not sent now."""
        if not self.connected:
            return False
        target = np.asarray(motor_angles_radians, dtype=float)
        if self._last_sent is not None and np.array_equal(target, self._last_sent):
            return False
        now = self.clock()
        if (
            self._last_sent_at is None
            or now - self._last_sent_at >= self.min_interval
        ):
            return self._send(target, now)
        self._pending = target
        return False

    def flush(self):
        """Release the staged target once its interval has elapsed."""
        if not self.connected or self._pending is None:
            return False
        now = self.clock()
        if (
            self._last_sent_at is not None
            and now - self._last_sent_at < self.min_interval
        ):
            return False
        return self._send(self._pending, now)

    def _send(self, target, now):
        self._link.send_angles(target)
        self._last_sent = target
        self._last_sent_at = now
        self._pending = None
        return True
