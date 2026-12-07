"""Measured joint bounds and the extra checks required before sending $M."""

from dataclasses import dataclass
import math

from .encoder import move_angles_centideg


# manual_survey, 2026-11-26 23:00:48 (COM16), 6,362 samples with valid home.
# Degrees at the joint output, relative to the fully extended logger home.
# Bounds are rounded outward to 0.01 degree. They only exclude motion.
MOTOR1_SURVEY_DEG = (-192.15, 181.45)
# Motor 2 lower/upper, followed by observed Motor 3 lower/upper.
MOTOR2_MOTOR3_SURVEY_DEG = (
    (-0.64, 0, -0.11, 4.25),
    (0, 20, -19.04, 66.41),
    (20, 40, -34.66, 74.35),
    (40, 60, -57.55, 63.33),
    (60, 80, -76.27, 44.04),
    (80, 100, -92.99, 1.01),
    (100, 120, -93.19, -13.55),
    (120, 140, -92.76, -43.62),
    (140, 159.06, -91.59, -44.05),
)


@dataclass(frozen=True)
class HardwareCalibration:
    # command angle = home_command_deg + sensor_to_command_sign * logger angle
    home_command_deg: tuple[float, float, float]
    sensor_to_command_sign: tuple[int, int, int]
    # Each box contains three (min, max) pairs in logger degrees. Verify the
    # whole box on the mechanism and include clearance before adding it here.
    verified_boxes_deg: tuple[tuple[tuple[float, float], ...], ...]


# Giai đoạn 1 calibration — dựa trên manual_survey 6362 mẫu (2026-11-26).
#
# Cách xác định home_command_deg:
#   Đặt robot ở tư thế "tay vươn dài nhất" (home vật lý). Gửi $M,0,0,0,0
#   và xác nhận $D,0,0,0,0. Khi đó home_command_deg = (0, 0, 0) là đúng.
#   Nếu STM32 cần gửi góc khác để đạt tư thế đó, điền ba góc đó vào đây.
#
# Cách xác định sensor_to_command_sign:
#   Gửi $M lệnh tăng 10 độ cho từng motor, quan sát logger angle tăng hay
#   giảm.  Nếu logger angle tăng → +1,  giảm → -1.
#   Làm lần lượt từng motor, giữ hai motor còn lại cố định.
#
# Cách xác định verified_boxes_deg:
#   Mỗi box là vùng đã đo tay và kiểm tra không có cấu trúc va chạm.
#   Box dưới đây trích từ logger survey, đánh dấu [NEED_VERIFY] chờ xác
#   nhận cơ khí.  Thêm box mới sau khi đã kiểm tra trên robot thật.
HOME_COMMAND_DEG = (0.0, 0.0, 0.0)
SENSOR_TO_COMMAND_SIGN = (1, 1, 1)

# Box 1 — vùng gần home vật lý, chỉ dùng để xác lập gốc và kiểm tra kết nối.
#   M1: ±5°  |  M2: 0–5°  |  M3: -5–5°
# Box 2 — vùng giữa, đã có dữ liệu logger nhưng chưa verify cơ khí.
#   M1: ±10° |  M2: -5–15° |  M3: -5–10°
# Box 3 — vùng xa hơn, cần verify cơ khí trước khi dùng cho vẽ.
#   M1: ±10° |  M2: 15–30° |  M3: 10–25°

VERIFIED_BOXES_DEG = (
    ((-5, 5), (0, 5), (-5, 5)),          # [NEED_VERIFY] vùng gần home
    ((-10, 10), (-5, 15), (-5, 10)),     # [NEED_VERIFY] vùng giữa
    ((-10, 10), (15, 30), (10, 25)),     # [NEED_VERIFY] vùng xa hơn
)

HARDWARE_CALIBRATION = HardwareCalibration(
    home_command_deg=HOME_COMMAND_DEG,
    sensor_to_command_sign=SENSOR_TO_COMMAND_SIGN,
    verified_boxes_deg=VERIFIED_BOXES_DEG,
)
DONE_TIMEOUT_SECONDS = 30.0
HARDWARE_TEST_LIMIT_CDEG = 50


def hardware_test_limit_error(start, target):
    """Bound test commands to half a degree about the startup origin."""
    if any(abs(value) > HARDWARE_TEST_LIMIT_CDEG for value in (*start, *target)):
        return "Drawing test is limited to +/-0.50 degrees about startup zero."
    return None


def _within(low, high, limits):
    return limits[0] <= low <= high <= limits[1]


def motion_limit_error(start_cdeg, target_cdeg, calibration):
    """Check the entire start-to-target box, including unsynchronized axes."""
    if (calibration is None or not calibration.verified_boxes_deg
            or len(calibration.home_command_deg) != 3
            or len(calibration.sensor_to_command_sign) != 3
            or any(not math.isfinite(angle) for angle in calibration.home_command_deg)
            or any(sign not in (-1, 1) for sign in calibration.sensor_to_command_sign)):
        return "Confirm sensor directions, home, and safe joint regions first."

    if abs(target_cdeg[0] - start_cdeg[0]) >= 18000:
        return "Motor 1 would turn at least 180 degrees in one command."

    # Convert the exact angles sent over USB back into the logger's frame.
    logger_ranges = []
    for start, target, home, sign in zip(
            start_cdeg, target_cdeg, calibration.home_command_deg,
            calibration.sensor_to_command_sign):
        a = sign * (start / 100 - home)
        b = sign * (target / 100 - home)
        logger_ranges.append((min(a, b), max(a, b)))

    motor1, motor2, motor3 = logger_ranges
    if not _within(*motor1, MOTOR1_SURVEY_DEG):
        return "Motor 1 would leave the measured range."

    if not _within(*motor2, (MOTOR2_MOTOR3_SURVEY_DEG[0][0],
                             MOTOR2_MOTOR3_SURVEY_DEG[-1][1])):
        return "Motor 2 would leave the measured range."

    for motor2_min, motor2_max, motor3_min, motor3_max in MOTOR2_MOTOR3_SURVEY_DEG:
        if motor2[0] <= motor2_max and motor2[1] >= motor2_min:
            if not _within(*motor3, (motor3_min, motor3_max)):
                return "Motor 3 is outside the measured range for this Motor 2 move."

    # A sample in a band does not establish clearance for the whole band.
    # Keep every possible intermediate joint combination in one verified box.
    for box in calibration.verified_boxes_deg:
        if (len(box) == 3 and all(len(limits) == 2 for limits in box)
                and all(math.isfinite(v) for limits in box for v in limits)
                and all(_within(*joint, limits) for joint, limits in zip(logger_ranges, box))):
            return None
    return "The complete move must stay inside one verified joint region."


class HardwareMotionGuard:
    """Track the last commanded position on one calibrated serial connection."""

    def __init__(self, calibration, confirm_zero=False, *, test_mode=False):
        self.calibration = calibration
        self.test_mode = test_mode
        self._confirm_zero = confirm_zero
        self._position = None
        self._move = None
        self.error = None

    @property
    def waiting(self):
        return self._move is not None

    @property
    def ready(self):
        return self._position is not None and not self.waiting

    @property
    def confirmed_position(self):
        """Return the settled command pose in centidegrees."""
        return self._position if self.ready else None

    def reset(self, connected):
        self._position = None
        self._move = None
        self.error = None
        if not connected:
            return

        zero = (0, 0, 0)
        error = (hardware_test_limit_error(zero, zero) if self.test_mode else
                 motion_limit_error(zero, zero, self.calibration))
        if error is not None:
            self.invalidate_position(error)
            return

        if self._confirm_zero:
            # --confirm-hardware-zero: cho phép gửi $M,0,0,0,0 ngay
            # để xác nhận robot đang ở gốc vật lý. Cờ chỉ dùng một lần.
            self._confirm_zero = False
            self._position = zero
            return

        # Normal connection hoặc reconnect: cần confirm gốc vật lý lại.
        self.invalidate_position("Confirm the physical startup pose before sending commands.")

    def update(self, link, now):
        if self._position is None:
            return
        if not link.is_open():
            self.invalidate_position("Serial connection lost. Re-establish the physical zero.")
            return
        if not self.waiting:
            return

        seq, target, deadline = self._move
        if now >= deadline:
            self.invalidate_position("STM32 completion timed out. Re-establish the physical zero.")
            return
        result = link.take_result(seq)
        if result is None:
            return
        if (result.get("type") != "DONE" or result.get("seq") != seq
                or tuple(result.get("angles_centideg", ())) != target):
            self.invalidate_position("STM32 did not confirm the target. Re-establish the physical zero.")
            return
        # DONE echoes the command. It advances the commanded position, not an
        # encoder measurement. Step loss or an STM32 reset requires a new zero.
        self._position = target
        self._move = None

    def target_error(self, angles_rad):
        """Check an absolute target from the last confirmed command pose."""
        if not self.ready:
            return "The current robot position is not confirmed."
        if (angles_rad.shape != (3,)
                or any(not math.isfinite(a) or abs(a) > math.pi for a in angles_rad)):
            return "Invalid $M target angles."
        target = move_angles_centideg(angles_rad)
        if self.test_mode:
            return hardware_test_limit_error(self._position, target)
        return motion_limit_error(self._position, target, self.calibration)

    def send(self, link, angles_rad, now):
        if not self.ready:
            return False
        error = self.target_error(angles_rad)
        if error is not None:
            self.error = f"Hardware motion blocked: {error}"
            return False
        target = move_angles_centideg(angles_rad)
        try:
            seq = link.send_angles(angles_rad)
        except OSError as error:
            self.invalidate_position(f"Serial write failed ({error}). Re-establish the physical zero.")
            return False
        self._move = (seq, target, now + DONE_TIMEOUT_SECONDS)
        self.error = None
        return True

    def invalidate_position(self, reason):
        """Block motion until the robot has been referenced again."""
        self._position = None
        self._move = None
        self.error = f"Hardware motion blocked: {reason}"
