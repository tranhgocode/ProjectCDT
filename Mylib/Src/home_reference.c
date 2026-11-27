/** @file home_reference.c
 *  @brief Unwrap the three AS5600 sensors from the confirmed boot pose.
 */

#include "home_reference.h"
#include "as5600.h"
#include "i2c.h"
#include "my_app.h"
#include "tca9548a.h"
#include <stddef.h>
#include <string.h>

#define HOME_REF_SAMPLE_MS       20U
/* At 200 degrees/s and a ratio of 4.5, 100 ms is 90 sensor degrees. */
#define HOME_REF_MAX_GAP_MS      100U
#define HOME_REF_I2C_TIMEOUT_MS  4U
#define HOME_REF_SENSOR_TURN     4096
#define HOME_REF_SENSOR_HALF     2048
#define HOME_REF_STABLE_COUNTS   3
#define HOME_REF_SETTLE_SAMPLES  5U
#define HOME_REF_CDEG_PER_TURN   36000
/* Cap accumulation well outside the command range at ten sensor turns. */
#define HOME_REF_MAX_COUNTS      (10 * HOME_REF_SENSOR_TURN)

typedef struct
{
    int32_t sign;
    int32_t ratio_num;
    int32_t ratio_den;
} home_reference_axis_t;

static const home_reference_axis_t s_axes[HOME_STORE_JOINT_COUNT] =
{
    {MY_APP_HOME_SENSOR1_SIGN, MY_APP_MOTOR1_STEP_SCALE_NUM,
     MY_APP_MOTOR1_STEP_SCALE_DEN},
    {MY_APP_HOME_SENSOR2_SIGN, MY_APP_MOTOR2_STEP_SCALE_NUM,
     MY_APP_MOTOR2_STEP_SCALE_DEN},
    {MY_APP_HOME_SENSOR3_SIGN, MY_APP_MOTOR3_STEP_SCALE_NUM,
     MY_APP_MOTOR3_STEP_SCALE_DEN}
};

static uint16_t s_previous_raw[HOME_STORE_JOINT_COUNT];
static int32_t s_delta_counts[HOME_STORE_JOINT_COUNT];
static int32_t s_settle_start[HOME_STORE_JOINT_COUNT];
static uint32_t s_last_sample;
static uint8_t s_stable_samples;
static bool s_reference_valid;
static bool s_sensor_error;

static bool prv_ReadRaw(uint8_t channel, uint16_t *raw)
{
    uint8_t mask = (uint8_t)(1U << channel);
    uint8_t registers[3];
    bool read_ok = false;

    if (HAL_I2C_Master_Transmit(&hi2c1, TCA9548A_BASE_ADDR << 1, &mask, 1U,
                                HOME_REF_I2C_TIMEOUT_MS) == HAL_OK)
    {
        read_ok = HAL_I2C_Mem_Read(&hi2c1, AS5600_I2C_ADDR << 1,
                                   AS5600_REG_STATUS, I2C_MEMADD_SIZE_8BIT,
                                   registers, sizeof(registers),
                                   HOME_REF_I2C_TIMEOUT_MS) == HAL_OK;
    }
    mask = 0U;
    if ((HAL_I2C_Master_Transmit(&hi2c1, TCA9548A_BASE_ADDR << 1, &mask, 1U,
                                 HOME_REF_I2C_TIMEOUT_MS) != HAL_OK) ||
        !read_ok || ((registers[0] & (AS5600_STATUS_MD | AS5600_STATUS_ML |
                                      AS5600_STATUS_MH)) != AS5600_STATUS_MD))
    {
        return false;
    }
    *raw = (uint16_t)((((uint16_t)registers[1] << 8U) | registers[2]) & 0x0FFFU);
    return true;
}

static bool prv_ReadAll(uint16_t raw[HOME_STORE_JOINT_COUNT])
{
    for (uint8_t i = 0U; i < HOME_STORE_JOINT_COUNT; i++)
    {
        if (!prv_ReadRaw(i, &raw[i]))
        {
            return false;
        }
    }
    return true;
}

uint32_t HomeReference_CalibrationId(void)
{
    uint32_t id = MY_APP_HOME_CALIBRATION_REVISION;
    for (uint8_t i = 0U; i < HOME_STORE_JOINT_COUNT; i++)
    {
        if ((s_axes[i].sign != 1) && (s_axes[i].sign != -1))
        {
            return 0U;
        }
        id = (id << 1U) | ((s_axes[i].sign > 0) ? 1U : 0U);
    }
    return id;
}

void HomeReference_Init(void)
{
    s_stable_samples = 0U;
    s_sensor_error = false;
    memset(s_delta_counts, 0, sizeof(s_delta_counts));
    memset(s_settle_start, 0, sizeof(s_settle_start));
    s_reference_valid = HomeReference_CalibrationId() != 0U;
    if (s_reference_valid && !prv_ReadAll(s_previous_raw))
    {
        s_sensor_error = true;
        s_reference_valid = false;
    }
    s_last_sample = HAL_GetTick();
}

static bool prv_UpdateAxis(uint8_t index, uint16_t raw)
{
    int32_t delta = (int32_t)raw - s_previous_raw[index];
    if (delta > HOME_REF_SENSOR_HALF)
    {
        delta -= HOME_REF_SENSOR_TURN;
    }
    else if (delta < -HOME_REF_SENSOR_HALF)
    {
        delta += HOME_REF_SENSOR_TURN;
    }
    if ((delta == HOME_REF_SENSOR_HALF) || (delta == -HOME_REF_SENSOR_HALF))
    {
        return false;
    }
    s_previous_raw[index] = raw;
    s_delta_counts[index] += delta;
    return (s_delta_counts[index] >= -HOME_REF_MAX_COUNTS) &&
           (s_delta_counts[index] <= HOME_REF_MAX_COUNTS);
}

static bool prv_AxisIsStable(uint8_t index)
{
    int32_t span = s_delta_counts[index] - s_settle_start[index];
    return (span >= -HOME_REF_STABLE_COUNTS) && (span <= HOME_REF_STABLE_COUNTS);
}

void HomeReference_Poll(void)
{
    uint16_t raw[HOME_STORE_JOINT_COUNT];
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - s_last_sample;
    bool stable = true;
    if (!s_reference_valid || (elapsed < HOME_REF_SAMPLE_MS))
    {
        return;
    }
    if (elapsed >= HOME_REF_MAX_GAP_MS)
    {
        s_reference_valid = false;
        return;
    }
    if (!prv_ReadAll(raw))
    {
        s_sensor_error = true;
        s_reference_valid = false;
        return;
    }

    s_last_sample = now;
    for (uint8_t i = 0U; i < HOME_STORE_JOINT_COUNT; i++)
    {
        if (!prv_UpdateAxis(i, raw[i]))
        {
            s_reference_valid = false;
            return;
        }
        stable = stable && prv_AxisIsStable(i);
    }
    if (!stable)
    {
        memcpy(s_settle_start, s_delta_counts, sizeof(s_settle_start));
        s_stable_samples = 0U;
    }
    else if (s_stable_samples < HOME_REF_SETTLE_SAMPLES)
    {
        s_stable_samples++;
    }
}

HomeReference_Status_t HomeReference_GetPose(HomeStore_Pose_t *pose)
{
    uint16_t raw[HOME_STORE_JOINT_COUNT];

    HomeReference_Poll();
    if (s_sensor_error)
    {
        return HOME_REFERENCE_SENSOR;
    }
    if (!s_reference_valid || (pose == NULL))
    {
        return HOME_REFERENCE_LOST;
    }
    if (s_stable_samples < HOME_REF_SETTLE_SAMPLES)
    {
        return HOME_REFERENCE_MOVING;
    }

    /* Re-read all channels at the request, even between periodic samples. */
    if (!prv_ReadAll(raw))
    {
        s_sensor_error = true;
        s_reference_valid = false;
        return HOME_REFERENCE_SENSOR;
    }
    s_last_sample = HAL_GetTick();
    bool stable = true;
    for (uint8_t i = 0U; i < HOME_STORE_JOINT_COUNT; i++)
    {
        if (!prv_UpdateAxis(i, raw[i]))
        {
            s_reference_valid = false;
            return HOME_REFERENCE_LOST;
        }
        stable = stable && prv_AxisIsStable(i);
    }
    if (!stable)
    {
        memcpy(s_settle_start, s_delta_counts, sizeof(s_settle_start));
        s_stable_samples = 0U;
        return HOME_REFERENCE_MOVING;
    }

    for (uint8_t i = 0U; i < HOME_STORE_JOINT_COUNT; i++)
    {
        int64_t scaled = (int64_t)s_delta_counts[i] * HOME_REF_CDEG_PER_TURN *
                         s_axes[i].ratio_den * s_axes[i].sign;
        int32_t denominator = HOME_REF_SENSOR_TURN * s_axes[i].ratio_num;
        scaled += (scaled < 0) ? -(denominator / 2) : denominator / 2;
        pose->angle_cdeg[i] = (int32_t)(scaled / denominator);
    }
    return HOME_REFERENCE_OK;
}
