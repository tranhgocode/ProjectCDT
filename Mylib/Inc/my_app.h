/**
 * @file    my_app.h
 * @brief   Giao diện tầng ứng dụng xử lý lệnh USB CDC.
 * @author  Lap4all
 * @date    2026-05-16
 */

#ifndef MYLIB_INC_MY_APP_H_
#define MYLIB_INC_MY_APP_H_

/* Bật/tắt tính năng ứng dụng -------------------------------------------- */

/** @brief Tắt một tính năng firmware tùy chọn lúc biên dịch. */
#define MY_APP_MODULE_DISABLED                  0U

/** @brief Bật một tính năng firmware tùy chọn lúc biên dịch. */
#define MY_APP_MODULE_ENABLED                   1U

/** @brief Test motor4 after boot; keep the three steppers disabled. */
#ifndef MY_APP_MOTOR4_TEST_ONLY
#define MY_APP_MOTOR4_TEST_ONLY                  MY_APP_MODULE_ENABLED
#endif

#if ((MY_APP_MOTOR4_TEST_ONLY != 0U) && (MY_APP_MOTOR4_TEST_ONLY != 1U))
#error "MY_APP_MOTOR4_TEST_ONLY must be 0 or 1"
#endif

/** @brief Repeat the up/down test; set to 0 for one cycle after boot. */
#ifndef MY_APP_MOTOR4_TEST_REPEAT
#define MY_APP_MOTOR4_TEST_REPEAT                MY_APP_MODULE_ENABLED
#endif

#if ((MY_APP_MOTOR4_TEST_REPEAT != 0U) && (MY_APP_MOTOR4_TEST_REPEAT != 1U))
#error "MY_APP_MOTOR4_TEST_REPEAT must be 0 or 1"
#endif

/** @brief Pulse limits for the local test, not full-travel calibration. */
#define MY_APP_MOTOR4_MIN_PULSE_US               500U
#define MY_APP_MOTOR4_MAX_PULSE_US               2000U
#define MY_APP_MOTOR4_REFERENCE_PULSE_US         1500U
#define MY_APP_MOTOR4_REFERENCE_DEG              90U

/** @brief Nominal 1900 us / 180 deg slope; calibrate on the actual SG90. */
#ifndef MY_APP_MOTOR4_US_PER_DEG_NUM
#define MY_APP_MOTOR4_US_PER_DEG_NUM             1900U
#endif
#ifndef MY_APP_MOTOR4_US_PER_DEG_DEN
#define MY_APP_MOTOR4_US_PER_DEG_DEN             180U
#endif

#define MY_APP_MOTOR4_TEST_DELTA_DEG             90U

/** @brief +1 sweeps 0 -> 90 -> 0; -1 sweeps 90 -> 0 -> 90. */
#ifndef MY_APP_MOTOR4_UP_DIRECTION
#define MY_APP_MOTOR4_UP_DIRECTION               1
#endif

#if ((MY_APP_MOTOR4_UP_DIRECTION != 1) && (MY_APP_MOTOR4_UP_DIRECTION != -1))
#error "MY_APP_MOTOR4_UP_DIRECTION must be 1 or -1"
#endif

/** @brief Starting command angle; calibration stays anchored at 90 degrees. */
#define MY_APP_MOTOR4_HOME_DEG \
    ((MY_APP_MOTOR4_UP_DIRECTION == 1) ? 0U : 90U)

#define MY_APP_MOTOR4_STEP_PERIOD_MS             20U
#define MY_APP_MOTOR4_SETTLE_MS                  500U

/** @brief Chỉ đo AS5600; giữ driver motor tắt và bỏ qua lệnh chuyển động. */
#ifndef MY_APP_SENSOR_MONITOR_ONLY
#define MY_APP_SENSOR_MONITOR_ONLY              MY_APP_MODULE_DISABLED
#endif

/* Từ chối cấu hình sai thay vì vô tình biên dịch nhánh điều khiển motor. */
#ifdef __cplusplus
static_assert((MY_APP_SENSOR_MONITOR_ONLY == MY_APP_MODULE_DISABLED) ||
              (MY_APP_SENSOR_MONITOR_ONLY == MY_APP_MODULE_ENABLED),
              "MY_APP_SENSOR_MONITOR_ONLY must be 0 or 1");
#else
_Static_assert((MY_APP_SENSOR_MONITOR_ONLY == MY_APP_MODULE_DISABLED) ||
               (MY_APP_SENSOR_MONITOR_ONLY == MY_APP_MODULE_ENABLED),
               "MY_APP_SENSOR_MONITOR_ONLY must be 0 or 1");
#endif

/** @brief Chu kỳ mục tiêu gửi ba góc AS5600 qua USB CDC, mili giây. */
#define MY_APP_SENSOR_MONITOR_PERIOD_MS         50U

/* 0 disables measured Set Home until the AS5600-to-command sign is verified.
 * Increment the revision whenever the fixed command zero, signs, or gearing
 * change so a Home saved in the old coordinate system cannot be recalled. */
#ifndef MY_APP_HOME_SENSOR1_SIGN
#define MY_APP_HOME_SENSOR1_SIGN                1
#endif
#ifndef MY_APP_HOME_SENSOR2_SIGN
#define MY_APP_HOME_SENSOR2_SIGN                1
#endif
#ifndef MY_APP_HOME_SENSOR3_SIGN
#define MY_APP_HOME_SENSOR3_SIGN                1
#endif
#define MY_APP_HOME_CALIBRATION_REVISION        2U

/** @brief Chỉ dùng đơn vị thô của AS5600; bỏ qua chuyển đổi float độ/radian. */
#define MY_APP_AS5600_FLOAT_UNITS               MY_APP_MODULE_DISABLED

/** @brief Cập nhật bộ đệm current_angle (float) của TMC2209 sau mỗi lần di chuyển. */
#define MY_APP_TMC2209_FLOAT_ANGLE_CACHE        MY_APP_MODULE_DISABLED

/** @brief Biên dịch các API hỗ trợ RPM/góc dùng float bên trong TMC2209. */
#define MY_APP_TMC2209_FLOAT_API                MY_APP_MODULE_DISABLED

/** @brief Đọc giá trị cảm biến trực tiếp, không qua bộ lọc Kalman. */
#define MY_APP_SENSOR_FILTER_NONE               0U

/** @brief Bật bộ lọc Kalman cho kênh AS5600 đo góc yaw. */
#define MY_APP_SENSOR_FILTER_KALMAN             1U

/** @brief Chọn chế độ lọc cảm biến yaw. */
#define MY_APP_SENSOR_FILTER_MODE               MY_APP_SENSOR_FILTER_KALMAN

/* Cài đặt chuyển động động cơ -------------------------------------------- */

/** @brief Giá trị chiều ngược chiều kim đồng hồ (CCW), khớp với TMC2209_DIR_CCW. */
#define MY_APP_MOTOR_DIR_CCW                    0U

/** @brief Giá trị chiều thuận chiều kim đồng hồ (CW), khớp với TMC2209_DIR_CW. */
#define MY_APP_MOTOR_DIR_CW                     1U

/** @brief Tần số xung STEP cho lệnh điều khiển một động cơ yaw. */
#define MY_APP_MOTOR_YAW_SPEED_HZ               3200U

/** @brief Tần số xung STEP cho lệnh điều khiển ba động cơ. */
#define MY_APP_THREE_MOTOR_SPEED_HZ             3200U

/** @brief Vận tốc tối đa mặc định cho profile hình thang ba motor (độ/giây). */
#define MY_APP_TRAP_V_MAX_DPS                   200.0f

/** @brief Gia tốc mặc định cho profile hình thang ba motor (độ/giây²). */
#define MY_APP_TRAP_ACC_DPS2                    80.0f

/** @brief Chiều tiến của Motor1 khi góc đích lớn hơn góc hiện tại. */
#define MY_APP_MOTOR1_FORWARD_DIR               MY_APP_MOTOR_DIR_CCW
#define MY_APP_MOTOR1_STEP_SCALE_NUM            90U         // Tử số tỉ lệ bước của Motor1
#define MY_APP_MOTOR1_STEP_SCALE_DEN            20U         // Mẫu số tỉ lệ bước của Motor1

/** @brief Chiều tiến của Motor2 khi góc đích lớn hơn góc hiện tại. */
#define MY_APP_MOTOR2_FORWARD_DIR               MY_APP_MOTOR_DIR_CW
#define MY_APP_MOTOR2_STEP_SCALE_NUM            90U         // Tử số tỉ lệ bước của Motor2
#define MY_APP_MOTOR2_STEP_SCALE_DEN            21U         // Mẫu số tỉ lệ bước của Motor2

/** @brief Chiều tiến của Motor3 khi góc đích lớn hơn góc hiện tại. */
#define MY_APP_MOTOR3_FORWARD_DIR               MY_APP_MOTOR_DIR_CCW
#define MY_APP_MOTOR3_STEP_SCALE_NUM            90U         // Tử số tỉ lệ bước của Motor3  
#define MY_APP_MOTOR3_STEP_SCALE_DEN            21U         // Mẫu số tỉ lệ bước của Motor3

/* Cài đặt chế độ quỹ đạo ------------------------------------------------- */

/** @brief Số frame tối đa lưu trong hàng đợi quỹ đạo. */
#define MY_QUEUE_CAPACITY               200U

/** @brief Tốc độ STEP tối thiểu cho motor trong chế độ quỹ đạo (Hz). */
#define MY_RUNNER_MIN_SPEED_HZ          100U

/** @brief Tốc độ STEP tối đa cho motor trong chế độ quỹ đạo (Hz). */
#define MY_RUNNER_MAX_SPEED_HZ          40000U

/** @brief Chu kỳ thực thi mỗi sample quỹ đạo, tính bằng mili giây. */
#define MY_RUNNER_TICK_MS               20U

/* Cài đặt bộ lọc cảm biến ------------------------------------------------ */

/** @brief Nhiễu quá trình Kalman khi MY_APP_SENSOR_FILTER_MODE là Kalman. */
#define MY_APP_KALMAN_PROCESS_NOISE             4.0f

/** @brief Nhiễu đo lường Kalman khi MY_APP_SENSOR_FILTER_MODE là Kalman. */
#define MY_APP_KALMAN_MEASUREMENT_NOISE         64.0f

/** @brief Hiệp phương sai khởi tạo Kalman khi MY_APP_SENSOR_FILTER_MODE là Kalman. */
#define MY_APP_KALMAN_INITIAL_COVARIANCE        1000.0f

/** @brief Ngưỡng bám nhanh (centi-độ) để xử lý các bước nhảy lớn của cảm biến. */
#define MY_APP_KALMAN_FAST_TRACK_CDEG           1000.0f

/**
 * @brief Khởi tạo chế độ đo, thử motor4 hoặc điều khiển đã chọn.
 */
void my_app_init(void);

/**
 * @brief  Chạy tác vụ ứng dụng chính, cần gọi lặp lại trong vòng lặp main.
 */
void my_app_process(void);

#endif /* MYLIB_INC_MY_APP_H_ */
