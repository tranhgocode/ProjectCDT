"""Read or save Home on the STM32 without blocking the UI thread."""

import time


HOME_TIMEOUT_SECONDS = 3.0
ANGLE_LIMIT_CDEG = 18000


class HardwareHome:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.pose = None
        self.position_error = None
        self._link = None
        self._request = None
        self._notice = None
        self._skip_initial = False

    @property
    def waiting(self):
        return self._request is not None

    def attach(self, link):
        if link is self._link:
            return
        if self.waiting:
            self._link.discard_result(self._request[0])
        self._link = link
        self._request = None
        self._notice = None
        self.pose = None
        self.position_error = None
        if self._skip_initial:
            self._skip_initial = False
        elif link is not None:
            self.request(save=False)

    def request(self, *, save):
        if self._link is None or self.waiting:
            return False
        try:
            seq = self._link.request_home(save=save)
        except OSError:
            self.pose = None
            self._notice = "Home request could not be sent. Reconnect to check Home."
            return False
        self._request = (seq, save, self.clock() + HOME_TIMEOUT_SECONDS)
        return True

    def poll(self):
        if not self.waiting:
            return
        seq, save, deadline = self._request
        if self.clock() >= deadline:
            self._link.discard_result(seq)
            self._request = None
            self.pose = None
            self._notice = "Home response timed out. Reconnect to check Home."
            return
        response = self._link.take_result(seq)
        if response is None:
            return
        self._request = None

        angles = response.get("angles_centideg", ())
        if (response.get("type") == "DONE" and response.get("seq") == seq
                and len(angles) == 3
                and all(type(value) is int and abs(value) <= ANGLE_LIMIT_CDEG for value in angles)):
            self.pose = tuple(angles)
            self._notice = "Home saved in STM32 Flash." if save else "Saved Home loaded from STM32."
            return

        error = response.get("code", "INVALID_REPLY")
        if save and error in ("SENSOR", "REF_LOST", "POSITION"):
            self.position_error = f"Set Home failed ({error}). Re-establish the physical zero."
        if not save or error in ("FLASH", "INVALID_REPLY"):
            self.pose = None
        if not save and error == "HOME_UNSET":
            self._notice = "No saved hardware Home. Use Set Home after Manual."
        else:
            action = "Set Home" if save else "Read Home"
            self._notice = f"{action} failed ({error})."

    def take_notice(self):
        notice, self._notice = self._notice, None
        return notice
