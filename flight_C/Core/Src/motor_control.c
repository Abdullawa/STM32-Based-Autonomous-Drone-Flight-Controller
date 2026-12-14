#include "motor_control.h"
#include <math.h>
#include "tim.h"
#include <stdio.h>

#define CLAMP(x, min, max) ((x) < (min) ? (min) : ((x) > (max) ? (max) : (x)))

MotorControl motor_mixing(float throttle, float pitch_output, float roll_output, float yaw_output)
{
    MotorControl output;

    // =========================================================
    // CORRECT X-CONFIG MIXER FOR YOUR MOTOR DIRECTION SETUP
    // FL = CW
    // FR = CCW
    // BL = CCW
    // BR = CW
    // =========================================================

    output.motor_front_left  = throttle + pitch_output + roll_output + yaw_output; // FL (CW)
    output.motor_front_right = throttle + pitch_output - roll_output - yaw_output; // FR (CCW)
    output.motor_back_left   = throttle - pitch_output + roll_output - yaw_output; // BL (CCW)
    output.motor_back_right  = throttle - pitch_output - roll_output + yaw_output; // BR (CW)

    // =========================================================
    // ONLY CLAMP (NO SHIFT, NO SCALING)
    // =========================================================

    output.motor_front_left  = CLAMP(output.motor_front_left,  0, MAX_MIX_OUTPUT);
    output.motor_front_right = CLAMP(output.motor_front_right, 0, MAX_MIX_OUTPUT);
    output.motor_back_left   = CLAMP(output.motor_back_left,   0, MAX_MIX_OUTPUT);
    output.motor_back_right  = CLAMP(output.motor_back_right,  0, MAX_MIX_OUTPUT);

    return output;
}

// =============================================================
// ARMING SEQUENCE (UNCHANGED - OK)
// =============================================================
void Motor_Arm(void)
{
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 1000);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 1000);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 1000);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 1000);

    uint32_t gesture_start = 0;
    const uint32_t required_hold_ms = 2000;

    while (1)
    {
        dataPacket pkt;
        if (RC_GetLatestPacket(&pkt))
        {
            bool throttle_low = (pkt.throttle < -1500);
            bool yaw_right    = (pkt.yaw > 1500);

            if (throttle_low && yaw_right)
            {
                if (gesture_start == 0) gesture_start = HAL_GetTick();
                if ((HAL_GetTick() - gesture_start) >= required_hold_ms)
                    break;
            }
            else
            {
                gesture_start = 0;
            }
        }

        HAL_Delay(20);
    }
}

// =============================================================
// PWM CONVERSION (UNCHANGED LOGIC, SAFE)
// =============================================================
int16_t pwm_from_output(float output)
{
    output = CLAMP(output, 0.0f, MAX_MIX_OUTPUT);

    float pwm = 1000.0f + (output / MAX_MIX_OUTPUT) * 1000.0f;

    if (pwm > 2000.0f) pwm = 2000.0f;
    if (pwm < 1000.0f) pwm = 1000.0f;

    return (int16_t)round(pwm);
}

// =============================================================
// PWM INIT
// =============================================================
void Motor_PWM_Init(void)
{
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 1000);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 1000);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 1000);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 1000);

    HAL_Delay(1000);

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 2000);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 2000);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 2000);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 2000);

    HAL_Delay(100);

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 1000);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 1000);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 1000);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 1000);

    HAL_Delay(1000);
}

// =============================================================
// APPLY OUTPUTS
// =============================================================
void motor_apply_outputs(MotorControl *mc)
{
    if (!mc) return;

    int16_t pwm_fl = pwm_from_output(mc->motor_front_left);
    int16_t pwm_fr = pwm_from_output(mc->motor_front_right);
    int16_t pwm_bl = pwm_from_output(mc->motor_back_left);
    int16_t pwm_br = pwm_from_output(mc->motor_back_right);

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pwm_fl);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pwm_fr);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, pwm_bl);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, pwm_br);
}

// =============================================================
// TELEMETRY
// =============================================================
void Motor_PrintTelemetry(MotorControl data)
{
    char msg[128];

    int16_t pwm_fl = pwm_from_output(data.motor_front_left);
    int16_t pwm_fr = pwm_from_output(data.motor_front_right);
    int16_t pwm_bl = pwm_from_output(data.motor_back_left);
    int16_t pwm_br = pwm_from_output(data.motor_back_right);

    int len = snprintf(msg, sizeof(msg),
        "PWM FL:%d FR:%d BL:%d BR:%d\r\n",
        pwm_fl, pwm_fr, pwm_bl, pwm_br);

    // HAL_UART_Transmit(&huart1, (uint8_t*)msg, (uint16_t)len, 100);
}