"""Rate-limited bridge from accepted simulation targets to the serial link."""

import time

import numpy as np


MIN_INTERVAL_SECONDS = 0.1  # at most one $M frame per 100 ms (10 Hz)


class MotionLink:
    """Forward motor-angle targets to the serial link, throttled to 10 Hz.

    submit() sends immediately when at least MIN_INTERVAL_SECONDS have
    passed since the previous frame; otherwise it stages only the newest
    target (trailing pending). The main loop calls flush() every frame,
    so the final target can reach the wire. For hardware, the guard also
    checks the move and waits for the previous command's completion.
    """

    def __init__(self, clock=time.monotonic, min_interval=MIN_INTERVAL_SECONDS, *, guard=None):
        self.clock = clock
        self.min_interval = min_interval
        self.guard = guard
        self._link = None
        self._last_sent = None
        self._last_sent_at = None
        self._pending = None

    @property
    def connected(self):
        return self._link is not None

    @property
    def error(self):
        return self.guard.error if self.guard is not None else None

    @property
    def ready_for_home(self):
        return self.confirmed_position is not None

    @property
    def motion_pending(self):
        return self._pending is not None or (self.guard is not None and self.guard.waiting)

    @property
    def confirmed_position(self):
        if self.connected and self._pending is None and self.guard is not None:
            return self.guard.confirmed_position
        return None

    def queue_drawing_waypoint(self, motor_angles):
        """Stage one ordered waypoint for flush, without replacing any move."""
        if self.confirmed_position is None:
            return False
        self._pending = np.asarray(motor_angles, dtype=float)
        return True

    def home_move_error(self, motor_angles):
        if not self.ready_for_home:
            return "Go Home requires a calibrated robot at rest."
        return self.guard.target_error(motor_angles)

    def invalidate_position(self, reason):
        self.cancel_pending()
        if self.guard is not None:
            self.guard.invalidate_position(reason)

    def cancel_pending(self):
        """Drop the unsent target. Return whether STM32 may still be moving."""
        self._pending = None
        return self.guard is not None and self.guard.waiting

    def attach(self, link):
        """Bind the current serial link; idempotent for the same object."""
        if link is self._link:
            return
        self._link = link
        self._last_sent = None
        self._last_sent_at = None
        self._pending = None
        if self.guard is not None:
            self.guard.reset(self.connected)

    def detach(self):
        self.attach(None)

    def submit(self, motor_angles_radians):
        """Send or stage one motor-angle target; False when not sent now."""
        if not self.connected:
            return False
        target = np.asarray(motor_angles_radians, dtype=float)
        if self._last_sent is not None and np.array_equal(target, self._last_sent):
            self._pending = None
            return False
        now = self.clock()
        if self.guard is not None:
            self.guard.update(self._link, now)
        if (
            self._last_sent_at is None
            or now - self._last_sent_at >= self.min_interval
        ):
            return self._send(target, now)
        self._pending = target
        return False

    def flush(self):
        """Release the staged target once its interval has elapsed."""
        if not self.connected:
            return False
        now = self.clock()
        if self.guard is not None:
            self.guard.update(self._link, now)
        if self._pending is None:
            return False
        if (
            self._last_sent_at is not None
            and now - self._last_sent_at < self.min_interval
        ):
            return False
        return self._send(self._pending, now)

    def _send(self, target, now):
        if self.guard is not None and self.guard.waiting:
            self._pending = target
            return False
        self._pending = None
        if self.guard is None:
            self._link.send_angles(target)
        elif not self.guard.send(self._link, target, now):
            return False
        self._last_sent = target
        self._last_sent_at = now
        return True
