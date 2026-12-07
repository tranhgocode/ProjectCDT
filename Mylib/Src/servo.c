/**
 * @file servo.c
 * @brief Simple STM32 HAL servo motor control library implementation.
 */

#include "servo.h"

#include <stdbool.h>

static bool prv_IsPulseRangeValid(const Servo_t *servo)
{
    return (servo != NULL) && (servo->htim != NULL) &&
           (servo->min_period > 0U) &&
           (servo->min_period < servo->max_period) &&
           (servo->max_period < SERVO_FRAME_US);
}

void Servo_Init(Servo_t *servo, TIM_HandleTypeDef *htim, uint32_t channel)
{
    if ((servo == NULL) || (htim == NULL))
    {
        return;
    }

    servo->htim = htim;
    servo->channel = channel;

    servo->min_period = SERVO_MIN_PERIOD;
    servo->max_period = SERVO_MAX_PERIOD;
}

HAL_StatusTypeDef Servo_Start(Servo_t *servo)
{
    if ((servo == NULL) || (servo->htim == NULL))
    {
        return HAL_ERROR;
    }

    return HAL_TIM_PWM_Start(servo->htim, servo->channel);
}

HAL_StatusTypeDef Servo_Stop(Servo_t *servo)
{
    if ((servo == NULL) || (servo->htim == NULL))
    {
        return HAL_ERROR;
    }

    return HAL_TIM_PWM_Stop(servo->htim, servo->channel);
}

HAL_StatusTypeDef Servo_StartComplementary(Servo_t *servo)
{
    if ((servo == NULL) || (servo->htim == NULL))
    {
        return HAL_ERROR;
    }

    return HAL_TIMEx_PWMN_Start(servo->htim, servo->channel);
}

HAL_StatusTypeDef Servo_StopComplementary(Servo_t *servo)
{
    if ((servo == NULL) || (servo->htim == NULL))
    {
        return HAL_ERROR;
    }

    return HAL_TIMEx_PWMN_Stop(servo->htim, servo->channel);
}

void Servo_SetAngle(Servo_t *servo, uint8_t angle)
{
    uint16_t compare_value;
    uint16_t range;

    if (!prv_IsPulseRangeValid(servo))
    {
        return;
    }

    if (angle > SERVO_MAX_ANGLE)
    {
        angle = SERVO_MAX_ANGLE;
    }

    range = servo->max_period - servo->min_period;

    compare_value = servo->min_period +
                    (uint16_t)(((uint32_t)angle * range) / SERVO_MAX_ANGLE);

    __HAL_TIM_SET_COMPARE(servo->htim, servo->channel, compare_value);
}

HAL_StatusTypeDef Servo_SetPulseTicks(Servo_t *servo, uint16_t pulse_ticks)
{
    if (!prv_IsPulseRangeValid(servo))
    {
        return HAL_ERROR;
    }
    if ((pulse_ticks < servo->min_period) ||
        (pulse_ticks > servo->max_period))
    {
        return HAL_ERROR;
    }

    __HAL_TIM_SET_COMPARE(servo->htim, servo->channel, pulse_ticks);
    return HAL_OK;
}

HAL_StatusTypeDef Servo_SetPulseMicroseconds(Servo_t *servo, uint16_t pulse_us)
{
    if (!prv_IsPulseRangeValid(servo))
    {
        return HAL_ERROR;
    }
    if (pulse_us < servo->min_period)
    {
        pulse_us = servo->min_period;
    }
    else if (pulse_us > servo->max_period)
    {
        pulse_us = servo->max_period;
    }
    return Servo_SetPulseTicks(servo, pulse_us);
}

HAL_StatusTypeDef Servo_GetPulseMicroseconds(const Servo_t *servo,
                                            uint16_t *pulse_us)
{
    if (!prv_IsPulseRangeValid(servo) || (pulse_us == NULL))
    {
        return HAL_ERROR;
    }
    uint32_t compare = __HAL_TIM_GET_COMPARE(servo->htim, servo->channel);
    if ((compare < servo->min_period) || (compare > servo->max_period))
    {
        return HAL_ERROR;
    }
    *pulse_us = (uint16_t)compare;
    return HAL_OK;
}

HAL_StatusTypeDef Servo_GetAngle(const Servo_t *servo, uint8_t *angle_deg)
{
    uint16_t pulse_us = 0U;
    if ((angle_deg == NULL) ||
        (Servo_GetPulseMicroseconds(servo, &pulse_us) != HAL_OK))
    {
        return HAL_ERROR;
    }
    uint32_t range = (uint32_t)servo->max_period - servo->min_period;
    uint32_t offset = (uint32_t)pulse_us - servo->min_period;
    *angle_deg = (uint8_t)((offset * SERVO_MAX_ANGLE + range / 2U) / range);
    return HAL_OK;
}
