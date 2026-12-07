/**
 * @file    my_app.c
 * @brief Đo AS5600, thử motor4 hoặc điều khiển qua USB theo cấu hình build.
 * @author  Lap4all
 * @date    2026-06-10
 */

#include "my_app.h"

#if (MY_APP_SENSOR_MONITOR_ONLY == MY_APP_MODULE_ENABLED)

#include "command.h"
#include "i2c.h"
#include "as5600.h"
#include "tca9548a.h"
#include <stdio.h>

#define MY_APP_SENSOR_I2C_TIMEOUT_MS    10U
#define MY_APP_SENSOR_COUNT             3U

static uint32_t s_sensor_sequence;
static uint32_t s_sensor_last_tick_ms;
/* USB giữ con trỏ đến buffer cho tới khi hoàn tất truyền. */
static char s_sensor_tx_buffer[128];

static void prv_ReadSensor(uint8_t channel, int32_t *raw, int32_t *status)
{
    uint8_t channel_mask = (uint8_t)(1U << channel);
    uint8_t registers[3] = {0U};
    uint8_t disabled_mask = 0U;

    *raw = -1;
    *status = -1;
    if (HAL_I2C_Master_Transmit(&hi2c1, TCA9548A_BASE_ADDR << 1,
                               &channel_mask, 1U,
                               MY_APP_SENSOR_I2C_TIMEOUT_MS) == HAL_OK)
    {
        /* STATUS, RAW_ANGLE_H, RAW_ANGLE_L liên tiếp; không đổi cấu hình. */
        *status = -2;
        if (HAL_I2C_Mem_Read(&hi2c1, AS5600_I2C_ADDR << 1,
                            AS5600_REG_STATUS, I2C_MEMADD_SIZE_8BIT,
                            registers, sizeof(registers),
                            MY_APP_SENSOR_I2C_TIMEOUT_MS) == HAL_OK)
        {
            *raw = (int32_t)(((uint16_t)registers[1] << 8 |
                              registers[2]) & 0x0FFFU);
            *status = (int32_t)registers[0];
        }
    }

    /* Đóng nhánh sau mỗi lần đọc, kể cả khi chọn kênh hoặc đọc bị lỗi. */
    if (HAL_I2C_Master_Transmit(&hi2c1, TCA9548A_BASE_ADDR << 1,
                               &disabled_mask, 1U,
                               MY_APP_SENSOR_I2C_TIMEOUT_MS) != HAL_OK)
    {
        *raw = -1;
        *status = -3;
    }
}

static void prv_SendSensorSample(uint32_t tick_ms)
{
    int32_t raw[MY_APP_SENSOR_COUNT];
    int32_t status[MY_APP_SENSOR_COUNT];
    uint8_t checksum = 0U;
    int length = 0;

    for (uint8_t channel = 0U; channel < MY_APP_SENSOR_COUNT; channel++)
    {
        prv_ReadSensor(channel, &raw[channel], &status[channel]);
    }

    length = snprintf(s_sensor_tx_buffer, sizeof(s_sensor_tx_buffer),
                      "$S,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld",
                      (unsigned long)s_sensor_sequence++,
                      (unsigned long)tick_ms,
                      (long)raw[0], (long)status[0],
                      (long)raw[1], (long)status[1],
                      (long)raw[2], (long)status[2]);
    if ((length <= 0) || (length >= (int)sizeof(s_sensor_tx_buffer) - 5))
    {
        return;
    }
    for (int index = 1; index < length; index++)
    {
        checksum ^= (uint8_t)s_sensor_tx_buffer[index];
    }
    (void)snprintf(&s_sensor_tx_buffer[length],
                   sizeof(s_sensor_tx_buffer) - (size_t)length,
                   "*%02X\r\n", (unsigned int)checksum);
    Command_UsbSendBuffer((uint8_t *)s_sensor_tx_buffer,
                         (uint16_t)(length + 5));
}

void my_app_init(void)
{
    /* EN active-low: không khởi tạo controller, UART driver hay STEP PWM. */
    HAL_GPIO_WritePin(EN_1_GPIO_Port, EN_1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(EN_2_GPIO_Port, EN_2_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(EN_3_GPIO_Port, EN_3_Pin, GPIO_PIN_SET);
    s_sensor_sequence = 0U;
    s_sensor_last_tick_ms = HAL_GetTick();
}

void my_app_process(void)
{
    uint32_t now_ms = HAL_GetTick();
    char ignored_line[128];

    /* Chỉ rút dữ liệu RX, không chuyển bất kỳ lệnh nào sang motion task. */
    for (uint8_t index = 0U; index < 4U; index++)
    {
        if (USB_RX_GetLine(ignored_line, sizeof(ignored_line)) == 0)
        {
            break;
        }
    }
    if (!Command_UsbIsReady())
    {
        return;
    }
    if ((uint32_t)(now_ms - s_sensor_last_tick_ms) <
        MY_APP_SENSOR_MONITOR_PERIOD_MS)
    {
        return;
    }
    s_sensor_last_tick_ms = now_ms;
    prv_SendSensorSample(now_ms);
}

#elif (MY_APP_MOTOR4_TEST_ONLY == MY_APP_MODULE_ENABLED)

#include "command.h"
#include "servo.h"
#include "tim.h"

/** @brief SG90 connected to PB0 through TIM1_CH2N. */
static Servo_t motor4;

/** @brief Motor4 test phases, advanced only from the main loop. */
typedef enum
{
    MOTOR4_TEST_HOME_SETTLE = 0,
    MOTOR4_TEST_UP,
    MOTOR4_TEST_RAISED_SETTLE,
    MOTOR4_TEST_DOWN,
    MOTOR4_TEST_FINAL_SETTLE,
    MOTOR4_TEST_DONE,
    MOTOR4_TEST_ERROR
} Motor4_TestState_t;

static Motor4_TestState_t s_motor4_state;
static uint8_t s_motor4_angle_deg;
static uint32_t s_motor4_last_tick_ms;
static bool s_motor4_reported;
static const char *s_motor4_error_text;
static const uint8_t s_motor4_raised_deg =
    (uint8_t)((int32_t)MY_APP_MOTOR4_HOME_DEG +
              MY_APP_MOTOR4_UP_DIRECTION *
              (int32_t)MY_APP_MOTOR4_TEST_DELTA_DEG);

_Static_assert((MY_APP_MOTOR4_US_PER_DEG_NUM > 0) &&
               (MY_APP_MOTOR4_US_PER_DEG_DEN > 0) &&
               (MY_APP_MOTOR4_US_PER_DEG_DEN <= INT32_MAX) &&
               (MY_APP_MOTOR4_US_PER_DEG_NUM <=
                (INT32_MAX - MY_APP_MOTOR4_REFERENCE_PULSE_US -
                 MY_APP_MOTOR4_US_PER_DEG_DEN / 2U) /
                SERVO_MAX_ANGLE), "motor4 pulse calibration is invalid");

static bool prv_Motor4SetAngle(uint8_t angle_deg)
{
    if (angle_deg > SERVO_MAX_ANGLE)
    {
        return false;
    }
    int32_t delta_deg = (int32_t)angle_deg -
                        (int32_t)MY_APP_MOTOR4_REFERENCE_DEG;
    int32_t offset = delta_deg * (int32_t)MY_APP_MOTOR4_US_PER_DEG_NUM;
    int32_t half_den = (int32_t)MY_APP_MOTOR4_US_PER_DEG_DEN / 2;
    offset += (offset >= 0) ? half_den : -half_den;
    int32_t pulse_us = (int32_t)MY_APP_MOTOR4_REFERENCE_PULSE_US +
                       offset / (int32_t)MY_APP_MOTOR4_US_PER_DEG_DEN;
    if ((pulse_us < (int32_t)MY_APP_MOTOR4_MIN_PULSE_US) ||
        (pulse_us > (int32_t)MY_APP_MOTOR4_MAX_PULSE_US))
    {
        return false;
    }
    return Servo_SetPulseTicks(&motor4, (uint16_t)pulse_us) == HAL_OK;
}

static void prv_Motor4Report(void)
{
    if (s_motor4_reported || !Command_UsbIsReady())
    {
        return;
    }
    if (s_motor4_state == MOTOR4_TEST_DONE)
    {
        Command_UsbSendText("motor4,done\r\n");
        s_motor4_reported = true;
    }
    else if (s_motor4_state == MOTOR4_TEST_ERROR)
    {
        Command_UsbSendText(s_motor4_error_text);
        s_motor4_reported = true;
    }
}

static void prv_Motor4Step(void)
{
    if (s_motor4_state == MOTOR4_TEST_FINAL_SETTLE)
    {
        s_motor4_state = (MY_APP_MOTOR4_TEST_REPEAT == MY_APP_MODULE_ENABLED) ?
                        MOTOR4_TEST_UP : MOTOR4_TEST_DONE;
        return;
    }
    if (s_motor4_state == MOTOR4_TEST_HOME_SETTLE)
    {
        s_motor4_state = MOTOR4_TEST_UP;
        return;
    }
    if (s_motor4_state == MOTOR4_TEST_RAISED_SETTLE)
    {
        s_motor4_state = MOTOR4_TEST_DOWN;
        return;
    }

    int32_t direction = MY_APP_MOTOR4_UP_DIRECTION;
    if (s_motor4_state == MOTOR4_TEST_DOWN)
    {
        direction = -direction;
    }
    uint8_t angle_deg = (uint8_t)((int32_t)s_motor4_angle_deg + direction);
    if (!prv_Motor4SetAngle(angle_deg))
    {
        s_motor4_error_text = "motor4,error=PWM_RANGE\r\n";
        s_motor4_state = MOTOR4_TEST_ERROR;
        return;
    }
    s_motor4_angle_deg = angle_deg;
    if ((s_motor4_state == MOTOR4_TEST_UP) &&
        (s_motor4_angle_deg == s_motor4_raised_deg))
    {
        s_motor4_state = MOTOR4_TEST_RAISED_SETTLE;
    }
    else if ((s_motor4_state == MOTOR4_TEST_DOWN) &&
             (s_motor4_angle_deg == MY_APP_MOTOR4_HOME_DEG))
    {
        s_motor4_state = MOTOR4_TEST_FINAL_SETTLE;
    }
}

void my_app_init(void)
{
    HAL_GPIO_WritePin(EN_1_GPIO_Port, EN_1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(EN_2_GPIO_Port, EN_2_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(EN_3_GPIO_Port, EN_3_Pin, GPIO_PIN_SET);
    Servo_Init(&motor4, &htim1, TIM_CHANNEL_2);
    motor4.min_period = MY_APP_MOTOR4_MIN_PULSE_US;
    motor4.max_period = MY_APP_MOTOR4_MAX_PULSE_US;
    s_motor4_angle_deg = MY_APP_MOTOR4_HOME_DEG;
    s_motor4_reported = false;
    s_motor4_error_text = "motor4,error=PWM_RANGE\r\n";
    s_motor4_state = MOTOR4_TEST_ERROR;
    if (!prv_Motor4SetAngle(s_motor4_angle_deg))
    {
        return;
    }
    s_motor4_error_text = "motor4,error=PWM_START\r\n";
    s_motor4_state = (Servo_StartComplementary(&motor4) == HAL_OK) ?
                    MOTOR4_TEST_HOME_SETTLE : MOTOR4_TEST_ERROR;
    s_motor4_last_tick_ms = HAL_GetTick();
}

void my_app_process(void)
{
    char line[COMMAND_USB_RX_BUFFER_SIZE];

    /* Test mode owns motor4 only; never forward incoming stepper commands. */
    (void)USB_RX_GetLine(line, sizeof(line));
    if ((s_motor4_state == MOTOR4_TEST_DONE) ||
        (s_motor4_state == MOTOR4_TEST_ERROR))
    {
        prv_Motor4Report();
        return;
    }

    uint32_t interval_ms = MY_APP_MOTOR4_STEP_PERIOD_MS;
    if ((s_motor4_state == MOTOR4_TEST_HOME_SETTLE) ||
        (s_motor4_state == MOTOR4_TEST_RAISED_SETTLE) ||
        (s_motor4_state == MOTOR4_TEST_FINAL_SETTLE))
    {
        interval_ms = MY_APP_MOTOR4_SETTLE_MS;
    }
    uint32_t now_ms = HAL_GetTick();
    if ((uint32_t)(now_ms - s_motor4_last_tick_ms) < interval_ms)
    {
        return;
    }
    s_motor4_last_tick_ms = now_ms;
    prv_Motor4Step();
    prv_Motor4Report();
}

#elif (MY_APP_SENSOR_MONITOR_ONLY == MY_APP_MODULE_DISABLED)

#include "my_controller.h"
#include "command.h"
#include "traj_runner.h"
#include "my_queue.h"
#include "protocol.h"
#include "home_reference.h"
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/** @brief Maximum measured error from the last commanded pose to save Home. */
#define MY_APP_HOME_POSITION_TOLERANCE_CDEG 100

/** @brief Lệnh USB đọc trạng thái STEP của Motor 1 khi đứng yên. */
#define MY_APP_STEP1_QUERY "STEP1?"

/* ============================================================================
 * Private typedef
 * ============================================================================ */

typedef enum {
    MY_APP_STATE_IDLE = 0,        /**< Chờ nhận frame hoặc lệnh. */
    MY_APP_STATE_TRAJ_RUNNING,    /**< Đang thực thi quỹ đạo binary frame. */
    MY_APP_STATE_TRAP_RUNNING,    /**< Đang chạy profile hình thang 3 motor. */
} my_app_state_t;

/* ============================================================================
 * Private variables
 * ============================================================================ */

static my_app_state_t                   s_app_state        = MY_APP_STATE_IDLE;
static bool                             s_controller_ready = false;
static bool                             s_error_reported   = false;
static MyController_ThreeMotorMoveContext_t s_trap_context;

/* Bộ đệm dùng chung cho các báo cáo kết quả. */
static char     s_tx_buf[COMMAND_USB_TX_BUFFER_SIZE];
static uint16_t s_tx_len;

static void prv_SetMotionState(my_app_state_t state)
{
    s_app_state = state;
    USB_RX_SetMotionBusy(state != MY_APP_STATE_IDLE);
}

static bool prv_HomeMatchesCommand(const HomeStore_Pose_t *pose)
{
    MyController_ThreeMotorMoveCommand_t command;
    MyController_GetCommandPose(&command);
    const int32_t target[] = {command.motor1_angle_cdeg, command.motor2_angle_cdeg,
                              command.motor3_angle_cdeg};

    for (uint8_t i = 0U; i < HOME_STORE_JOINT_COUNT; i++)
    {
        int32_t measured = pose->angle_cdeg[i];
        if ((measured < -HOME_STORE_ANGLE_LIMIT_CDEG) ||
            (measured > HOME_STORE_ANGLE_LIMIT_CDEG) ||
            (measured < target[i] - MY_APP_HOME_POSITION_TOLERANCE_CDEG) ||
            (measured > target[i] + MY_APP_HOME_POSITION_TOLERANCE_CDEG))
        {
            return false;
        }
    }
    return true;
}

static const char *prv_SaveHome(uint32_t id, HomeStore_Pose_t *pose)
{
    switch (HomeReference_GetPose(pose))
    {
    case HOME_REFERENCE_OK:
        break;
    case HOME_REFERENCE_SENSOR:
        return "SENSOR";
    case HOME_REFERENCE_MOVING:
        return "BUSY";
    default:
        return "REF_LOST";
    }
    if (!prv_HomeMatchesCommand(pose))
    {
        return "POSITION";
    }
    return HomeStore_Save(id, pose) ? NULL : "FLASH";
}

static bool prv_HandleHomeLine(const char *line, bool received_during_motion)
{
    if ((line[0] != '$') || (line[1] != 'H'))
    {
        return false;
    }

    Protocol_HomeRequest_t request;
    if (Protocol_DecodeHomeLine(line, &request) != PROTO_OK)
    {
        Response_SendERR(request.seq, "FORMAT");
        return true;
    }
    if (received_during_motion || (s_app_state != MY_APP_STATE_IDLE) ||
        !MyQueue_IsEmpty())
    {
        Response_SendERR(request.seq, "BUSY");
        return true;
    }

    uint32_t id = HomeReference_CalibrationId();
    HomeStore_Pose_t pose;
    const char *error;
    if (request.read != 0U)
    {
        error = HomeStore_Load(id, &pose) ? NULL : "HOME_UNSET";
    }
    else
    {
        error = prv_SaveHome(id, &pose);
    }
    if (error != NULL)
    {
        Response_SendERR(request.seq, error);
        return true;
    }

    RobotCommand reply = {request.seq, pose.angle_cdeg[0], pose.angle_cdeg[1],
                          pose.angle_cdeg[2]};
    Response_SendDONE(&reply);
    return true;
}

/* ============================================================================
 * Private helpers — string builder wrappers
 * ============================================================================ */

static void s_text(const char *t)
{
    Command_AppendText(s_tx_buf, sizeof(s_tx_buf), &s_tx_len, t);
}
static void s_angle(int32_t cdeg)
{
    Command_AppendAngleDeg(cdeg, s_tx_buf, sizeof(s_tx_buf), &s_tx_len);
}
static void s_uint(uint32_t v)
{
    Command_AppendUnsigned(s_tx_buf, sizeof(s_tx_buf), &s_tx_len, v);
}
static void s_int(int32_t v)
{
    Command_AppendSigned(s_tx_buf, sizeof(s_tx_buf), &s_tx_len, v);
}
static void s_flush(void)
{
    if ((s_tx_len > 0U) && (s_tx_len < (uint16_t)sizeof(s_tx_buf)))
    {
        Command_UsbSendBuffer((uint8_t *)s_tx_buf, s_tx_len);
    }
}
static void s_reset(void)
{
    s_tx_buf[0] = '\0';
    s_tx_len    = 0U;
}

static bool prv_HandleStep1Query(const char *line, bool received_during_motion)
{
    if (strcmp(line, MY_APP_STEP1_QUERY) != 0)
    {
        return false;
    }
    if (received_during_motion || (s_app_state != MY_APP_STATE_IDLE) ||
        !MyQueue_IsEmpty())
    {
        Command_UsbSendText("step1,error=BUSY\r\n");
        return true;
    }
    if (!Command_UsbIsReady())
    {
        return true;
    }

    uint32_t gconf;
    uint32_t chopconf;
    uint32_t mscnt;
    const uint8_t registers[] = {TMC2209_REG_GCONF, TMC2209_REG_CHOPCONF,
                                 TMC2209_REG_MSCNT};
    uint32_t *const values[] = {&gconf, &chopconf, &mscnt};
    s_reset();
    for (uint8_t i = 0U; i < sizeof(registers); i++)
    {
        TMC2209_StatusTypeDef status =
            TMC2209_ReadReg(&motor1, registers[i], values[i]);
        if (status != TMC2209_OK)
        {
            s_text("step1,error=UART,reg="); s_uint(registers[i]);
            s_text(",status="); s_uint((uint32_t)status);
            s_text("\r\n");
            s_flush();
            return true;
        }
    }

    MyController_ThreeSensorReadout_t sensor;
    (void)MyController_ReadThreeSensors(&sensor);
    s_text("step1,select=");
    s_uint((gconf & TMC2209_GCONF_MSTEP_REG_SELECT) != 0U);
    s_text(",mres=");
    s_uint((chopconf >> TMC2209_CHOPCONF_MRES_SHIFT) &
           TMC2209_CHOPCONF_MRES_MASK);
    s_text(",mscnt="); s_uint(mscnt & TMC2209_MSCNT_MASK);
    s_text(",as1="); s_angle(sensor.sensor1_angle_cdeg);
    s_text(",as1_raw="); s_uint(sensor.sensor1_raw_angle);
    s_text(",as1_st="); s_int(sensor.sensor1_status);
    s_text("\r\n");
    s_flush();
    return true;
}

/* ============================================================================
 * Private function prototypes
 * ============================================================================ */

static void my_app_process_idle(void);
static void my_app_process_traj(void);
static void my_app_process_trap(void);

/* ============================================================================
 * Private function definitions
 * ============================================================================ */

/**
 * @brief  Đẩy một dòng "$M,seq,a1,a2,a3" vào queue và trả lời ACK/ERR.
 * @note   Đây là mắt xích nhóm 4/5: decode -> push -> ACK. Motion task
 *         (MotionTask_Run) sẽ pop và chạy ở bước sau.
 */
static void my_app_handle_move_line(const char *line)
{
    RobotCommand   cmd;
    ProtocolStatus st = Protocol_DecodeMoveLine(line, &cmd);

    if (st == PROTO_OK)
    {
        if (MyQueue_Push(&cmd)) { Response_SendACK(cmd.seq); }
        else                    { Response_SendERR(cmd.seq, "QUEUE_FULL"); }
    }
    else if (st == PROTO_ERR_RANGE)
    {
        Response_SendERR(cmd.seq, "RANGE");
    }
    else /* PROTO_ERR_FORMAT, PROTO_ERR_UNKNOWN_TYPE */
    {
        Response_SendERR(cmd.seq, "FORMAT");
    }
}

/**
 * @brief  Xử lý lệnh khi IDLE — rút cạn các dòng đang chờ trong ring buffer.
 *
 *   "$M,…"   → decode → push queue → $A/$E  (protocol nhóm 4)
 *   "STOP"   → dừng + flush queue            (legacy bring-up)
 *   "GO"     → go_ok + chạy trajectory       (legacy bring-up)
 *   "ZERO"   → hiệu chỉnh sensor             (legacy bring-up)
 *   "a b c"  → trap profile 3 motor          (legacy bring-up)
 *   khác     → $E,0,FORMAT
 *
 * Rút cạn nhiều dòng/lần để một burst "$M,6…\n$M,7…\n" được ACK liên tiếp
 * (A6, A7) trước khi motion chạy, đúng thứ tự contract §17.7.
 */
static void my_app_process_idle(void)
{
    char     line[COMMAND_USB_RX_BUFFER_SIZE];
    uint16_t len;
    bool received_during_motion;
    MyController_ThreeMotorMoveCommand_t three_cmd = {0};

    while (USB_RX_GetLineWithMotionState(line, sizeof(line),
                                        &received_during_motion) != 0)
    {
        len = (uint16_t)strlen(line);
        if (len == 0U) { continue; }
        if (prv_HandleHomeLine(line, received_during_motion))
        {
            continue;
        }
        if (prv_HandleStep1Query(line, received_during_motion))
        {
            return;
        }

        /* STOP (legacy) */
        if (Command_IsStopCommand((const uint8_t *)line, len))
        {
            MyRunner_Stop();
            continue;
        }

        /* GO (legacy) — đổi state, thoát IDLE */
        if (Command_IsGoCommand((const uint8_t *)line, len))
        {
            if (MyQueue_IsEmpty())
            {
                Command_UsbSendText("ERR: queue empty\r\n");
                continue;
            }
            Command_UsbSendText("go_ok\r\n");
            prv_SetMotionState(MY_APP_STATE_TRAJ_RUNNING);
            MyRunner_Start();
            return;
        }

        /* ZERO (legacy) */
        if (Command_IsZeroCommand((const uint8_t *)line, len))
        {
            if (MyController_SetZeroFromSensor() == MY_CONTROLLER_OK)
                Command_UsbSendText("zero_ok\r\n");
            else
                Command_UsbSendText("ERR: sensor read failed\r\n");
            continue;
        }

        /* "a b c" — trap profile thủ công (không bắt đầu bằng '$') */
        if ((line[0] != '$') &&
            Command_ParseThreeMotorCommand((const uint8_t *)line, len, &three_cmd))
        {
            prv_SetMotionState(MY_APP_STATE_TRAP_RUNNING);
            if (MyController_StartTrapMove(&three_cmd, &s_trap_context) != MY_CONTROLLER_OK)
            {
                prv_SetMotionState(MY_APP_STATE_IDLE);
                Command_UsbSendText("ERR: trap start failed\r\n");
                continue;
            }
            return;
        }

        /* Còn lại: protocol $M hoặc dòng lỗi → $A/$E */
        my_app_handle_move_line(line);
    }
}

/** @brief Trajectory execution state. */
static void my_app_process_traj(void)
{
    char     line[COMMAND_USB_RX_BUFFER_SIZE];
    uint16_t len;

    if (USB_RX_GetLine(line, sizeof(line)) != 0)
    {
        (void)prv_HandleHomeLine(line, true);
        (void)prv_HandleStep1Query(line, true);
        len = (uint16_t)strlen(line);
        if (Command_IsStopCommand((const uint8_t *)line, len))
        {
            MyRunner_Stop();
            prv_SetMotionState(MY_APP_STATE_IDLE);
            return;
        }
    }

    MyRunner_Process();

    if (!MyRunner_IsActive())
    {
        prv_SetMotionState(MY_APP_STATE_IDLE);
    }
}

/** @brief Trap-profile 3-motor execution state. */
static void my_app_process_trap(void)
{
    MyController_Status_t       status;
    MyController_ThreeSensorReadout_t sr;
    char     line[COMMAND_USB_RX_BUFFER_SIZE];
    uint16_t len;

    /* Cho phép STOP trong khi chạy. */
    if (USB_RX_GetLine(line, sizeof(line)) != 0)
    {
        bool handled_query = prv_HandleHomeLine(line, true) ||
                             prv_HandleStep1Query(line, true);
        len = (uint16_t)strlen(line);
        if (Command_IsStopCommand((const uint8_t *)line, len))
        {
            MyController_AbortTrap();
            Command_UsbSendText("trap_aborted\r\n");
            prv_SetMotionState(MY_APP_STATE_IDLE);
            return;
        }
        if (!handled_query)
        {
            Command_UsbSendText("ERR: busy, trap running\r\n");
        }
    }

    MyController_TrapProcess();

    if (!MyController_IsTrapMoveDone()) { return; }

    /* Hoàn tất — đọc cảm biến và gửi báo cáo. */
    status = MyController_FinishTrapMove(&s_trap_context);
    if (status != MY_CONTROLLER_OK)
    {
        Command_UsbSendText("ERR: trap finish failed\r\n");
        prv_SetMotionState(MY_APP_STATE_IDLE);
        return;
    }

    status = MyController_ReadThreeSensors(&sr);
    if (status != MY_CONTROLLER_OK)
    {
        Command_UsbSendText("ERR: sensor read failed\r\n");
        prv_SetMotionState(MY_APP_STATE_IDLE);
        return;
    }

    s_reset();
    s_text("three_ok");
    s_text(",m1_t="); s_angle(s_trap_context.motor1_angle_cdeg);
    s_text(",m1_d="); s_angle(s_trap_context.motor1_delta_cdeg);
    s_text(",m1_s="); s_uint(s_trap_context.motor1_target_steps);
    s_text(",m2_t="); s_angle(s_trap_context.motor2_angle_cdeg);
    s_text(",m2_d="); s_angle(s_trap_context.motor2_delta_cdeg);
    s_text(",m2_s="); s_uint(s_trap_context.motor2_target_steps);
    s_text(",m3_t="); s_angle(s_trap_context.motor3_angle_cdeg);
    s_text(",m3_d="); s_angle(s_trap_context.motor3_delta_cdeg);
    s_text(",m3_s="); s_uint(s_trap_context.motor3_target_steps);
    s_text(",as1="); s_angle(sr.sensor1_angle_cdeg);
    s_text(",as1_st="); s_int((int32_t)sr.sensor1_status);
    s_text(",as2="); s_angle(sr.sensor2_angle_cdeg);
    s_text(",as2_st="); s_int((int32_t)sr.sensor2_status);
    s_text(",as3="); s_angle(sr.sensor3_angle_cdeg);
    s_text(",as3_st="); s_int((int32_t)sr.sensor3_status);
    s_text("\r\n");
    s_flush();

    (void)MyController_ResetThreeSensorZero();
    prv_SetMotionState(MY_APP_STATE_IDLE);
}

/* ============================================================================
 * Exported functions
 * ============================================================================ */

void my_app_init(void)
{
    MyController_Status_t status;

    prv_SetMotionState(MY_APP_STATE_IDLE);
    s_controller_ready = false;
    s_error_reported   = false;

    MyRunner_Init();

    status = MyController_Init();
    if ((status == MY_CONTROLLER_OK) || (status == MY_CONTROLLER_ERR_SENSOR))
    {
        HomeReference_Init();
    }
    if (status == MY_CONTROLLER_ERR_SENSOR)
    {
        s_controller_ready = true; /* Motor OK, sensor lỗi — vẫn chạy traj. */
        return;
    }
    if (status != MY_CONTROLLER_OK) { return; }

    s_controller_ready = true;
    if (MyController_SetZeroFromSensor() != MY_CONTROLLER_OK)
    {
        Command_UsbSendText("WARN: sensor zero failed at init\r\n");
    }
}

void my_app_process(void)
{
    HomeReference_Poll();
    if (!Command_UsbIsReady()) { return; }

    if (!s_controller_ready)
    {
        if (!s_error_reported)
        {
            Command_UsbSendText("ERR: controller init failed\r\n");
            s_error_reported = true;
        }
        return;
    }

    switch (s_app_state)
    {
    case MY_APP_STATE_TRAJ_RUNNING: my_app_process_traj(); break;
    case MY_APP_STATE_TRAP_RUNNING: my_app_process_trap(); break;
    default:
        my_app_process_idle();
        /* Còn IDLE (không có GO/trap) → motion task pop & chạy 1 lệnh. */
        if (s_app_state == MY_APP_STATE_IDLE)
        {
            MotionTask_Run();
        }
        break;
    }
}

#else
#error "MY_APP_SENSOR_MONITOR_ONLY must be 0 or 1"
#endif /* MY_APP_SENSOR_MONITOR_ONLY */
