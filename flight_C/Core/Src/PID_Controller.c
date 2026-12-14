#include "PID_Controller.h"
#include "IMU.h"
#include <stdio.h>
#include <math.h>
#include "motor_control.h"
#include "tim.h"
#include "telemetry.h"
#include <stdlib.h>

// ============================================================================
// FIXED GAINS — Tuned for cascaded control
// ============================================================================
// Angle loop (outer) — generates rate setpoints
// KP/KI/KD should be SLOW (10-20 Hz bandwidth)
// F450 + 1045 props + 920KV — tuned starting point
// Rate loop (inner)
const float rate_pitch_kp  = 0.08f;   // F450 is slow — start very low
const float rate_pitch_ki  = 0.0f;
const float rate_pitch_kd  = 0.002f;

const float rate_roll_kp   = 0.08f;
const float rate_roll_ki   = 0.0f;
const float rate_roll_kd   = 0.002f;

const float rate_yaw_kp    = 1.2f;    // yaw needs more on big props
const float rate_yaw_ki    = 0.0f;
const float rate_yaw_kd    = 0.0f;

// Angle loop (outer)
const float angle_pitch_kp = 4.0f;
const float angle_pitch_ki = 0.0f;
const float angle_pitch_kd = 0.0f;

const float angle_roll_kp  = 4.0f;
const float angle_roll_ki  = 0.0f;
const float angle_roll_kd  = 0.0f;

// ============================================================================
// GLOBAL VARIABLES FOR TELEMETRY
// ============================================================================
// Expose to main.c for telemetry buffer
float g_pitch_cmd = 0.0f;
float g_roll_cmd = 0.0f;
float g_yaw_cmd = 0.0f;

extern volatile TelemetryBuffer telem_buffer;  // Declare from main.c

int outer_loop_counter = 0;

// ============================================================================
// PID INITIALIZATION
// ============================================================================
void PID_Init(PID *pid, float kp, float ki, float kd, float out_max)
{
    pid->kp               = kp;
    pid->ki               = ki;
    pid->kd               = kd;
    pid->out_max          = out_max;
    pid->prev_measurement = 0.0f;
    pid->integral         = 0.0f;
}

// ============================================================================
// PID_UPDATE — anti-saturation, gated on throttle only (no arming state)
// ============================================================================
// Integral accumulates whenever throttle is applied above a small
// threshold; resets to zero at/near-zero throttle so it doesn't wind up
// sitting on the ground. There is no separate "armed" concept anymore —
// the bench setup runs the flight loop unconditionally.
float PID_Update(PID *pid, float setpoint, float measurement, float dt,
                 float throttle)
{
    float error = setpoint - measurement;

    // ---- Only accumulate integral when throttle is applied ----
    if (throttle >= 0.05f) {
        pid->integral += error * dt;

        // Anti-windup: limit integral to output saturation point
        if (pid->ki != 0.0f) {
            float int_limit = pid->out_max / fabsf(pid->ki);
            if (pid->integral >  int_limit) pid->integral =  int_limit;
            if (pid->integral < -int_limit) pid->integral = -int_limit;
        }
    } else {
        // Throttle near zero: reset integral (prevents ground accumulation)
        pid->integral = 0.0f;
    }

    // ---- Derivative on measurement (not on error) to prevent derivative kick ----
    float derivative = 0.0f;
    if (dt > 0.0f)
        derivative = -(measurement - pid->prev_measurement) / dt;
    pid->prev_measurement = measurement;

    // ---- Calculate PID output ----
    float output = (pid->kp * error)
                 + (pid->ki * pid->integral)
                 + (pid->kd * derivative);

    // ---- Output saturation ----
    if (output >  pid->out_max) output =  pid->out_max;
    if (output < -pid->out_max) output = -pid->out_max;

    return output;
}

// ============================================================================
// ANTI-SATURATION HELPER
// ============================================================================
// When motors saturate, reduce integral to prevent windup
static void ApplyAntiSaturation(float max_motor_normalized, PID *pid)
{
    // If motor output is above 95% of maximum, decay integral slightly
    if (max_motor_normalized > 0.95f) {
        float decay_factor = (max_motor_normalized - 0.95f) / 0.05f;  // 0 to 1
        pid->integral *= (1.0f - decay_factor * 0.1f);  // Reduce by 0-10%
    }
}

// ============================================================================
// CASCADED FLIGHT CONTROL LOOP
// ============================================================================
// 1. Angle loop (outer) -> Rate setpoint
// 2. Rate loop (inner) -> Motor command
void flight_control_loop(IMUData imu_data, float pitch_sp, float roll_sp,
                         float yaw_sp, float throttle, float dt)
{
    HAL_GPIO_TogglePin(led_GPIO_Port, led_Pin);

    // Static PID controllers (initialized once)
    static PID pitch_angle_pid;
    static PID roll_angle_pid;
    static PID pitch_rate_pid;
    static PID roll_rate_pid;
    static PID yaw_rate_pid;
    static bool pid_initialized = false;

    static float pitch_rate_setpoint = 0.0f;
    static float roll_rate_setpoint  = 0.0f;

    // Initialize PIDs on first call
    if (!pid_initialized)
    {
        // ---- ANGLE LOOP (outer, slow) ----
        // Outputs rate setpoints (+-50 deg/s range)
        PID_Init(&pitch_angle_pid, angle_pitch_kp, angle_pitch_ki, angle_pitch_kd, 50.0f);
        PID_Init(&roll_angle_pid,  angle_roll_kp,  angle_roll_ki,  angle_roll_kd,  50.0f);

        // ---- RATE LOOP (inner, fast) ----
        // Outputs motor commands (0-300 range, will be scaled by mixer)
        PID_Init(&pitch_rate_pid,  rate_pitch_kp,  rate_pitch_ki,  rate_pitch_kd,  300.0f);
        PID_Init(&roll_rate_pid,   rate_roll_kp,   rate_roll_ki,   rate_roll_kd,   300.0f);
        PID_Init(&yaw_rate_pid,    rate_yaw_kp,    rate_yaw_ki,    rate_yaw_kd,    300.0f);

        pid_initialized = true;
    }

    // ===================================================================
    // OUTER LOOP — Angle to Rate Setpoint (every 11th pass, ~57 Hz at 630 Hz)
    // ===================================================================
    if (outer_loop_counter++ >= 10)  // Increment FIRST, then check
    {
        outer_loop_counter = 0;  // runs every 11th call (counter 0..10)

        pitch_rate_setpoint = PID_Update(&pitch_angle_pid, pitch_sp, imu_data.pitch,
                                            dt, throttle);
        roll_rate_setpoint  = PID_Update(&roll_angle_pid,  roll_sp,  imu_data.roll,
                                            dt, throttle);
    }

    // ===================================================================
    // INNER LOOP — Rate Setpoint to Motor Command (fast, ~500+ Hz)
    // ===================================================================
    float pitch_cmd = PID_Update(&pitch_rate_pid, pitch_rate_setpoint, imu_data.pitch_rate,
                                dt, throttle);
    float roll_cmd  = PID_Update(&roll_rate_pid,  roll_rate_setpoint,  imu_data.roll_rate,
                                dt, throttle);

    // Yaw is rate-only (no angle loop), but still stabilized
    float yaw_cmd   = PID_Update(&yaw_rate_pid, yaw_sp, imu_data.yaw_rate,
                                dt, throttle);

    // Store for telemetry
    g_pitch_cmd = pitch_cmd;
    g_roll_cmd = roll_cmd;
    g_yaw_cmd = yaw_cmd;

    // ===================================================================
    // MOTOR MIXING
    // ===================================================================
    if (throttle < 0.0f)           throttle = 0.0f;
    if (throttle > MAX_MIX_OUTPUT) throttle = MAX_MIX_OUTPUT;

    MotorControl mc = motor_mixing(throttle, pitch_cmd, roll_cmd, yaw_cmd);

    // MOTOR-OFF GATE: with (almost) no throttle - stick at zero, or link lost
    // (main.c zeroes throttle on link loss) - command every motor to minimum
    // instead of letting the stabilising terms spin them. The PIDs above keep
    // running so their state stays continuous when throttle comes back.
    if (throttle < MOTOR_OFF_THROTTLE)
    {
        mc.motor_front_left  = 0.0f;
        mc.motor_front_right = 0.0f;
        mc.motor_back_left   = 0.0f;
        mc.motor_back_right  = 0.0f;
    }

    // ===================================================================
    // ANTI-SATURATION CHECK
    // ===================================================================
    float max_motor = fmaxf(
        fmaxf(mc.motor_front_left,  mc.motor_front_right),
        fmaxf(mc.motor_back_left,   mc.motor_back_right)
    );

    float max_motor_normalized = max_motor / MAX_MIX_OUTPUT;

    ApplyAntiSaturation(max_motor_normalized, &pitch_rate_pid);
    ApplyAntiSaturation(max_motor_normalized, &roll_rate_pid);
    ApplyAntiSaturation(max_motor_normalized, &yaw_rate_pid);

    // ===================================================================
    // APPLY MOTOR OUTPUTS
    // ===================================================================
    motor_apply_outputs(&mc);
    Telemetry_Send(imu_data.pitch, imu_data.roll,
                    imu_data.pitch_rate, imu_data.roll_rate, imu_data.yaw_rate,
                    pitch_cmd, roll_cmd, yaw_cmd,
                    (uint16_t)pwm_from_output(mc.motor_front_left),
                    (uint16_t)pwm_from_output(mc.motor_front_right),
                    (uint16_t)pwm_from_output(mc.motor_back_left),
                    (uint16_t)pwm_from_output(mc.motor_back_right),
                    (uint32_t)(dt * 1000000));

    // ===================================================================
    // UPDATE TELEMETRY BUFFER (non-blocking)
    // ===================================================================
    telem_buffer.pitch_cmd = pitch_cmd;
    telem_buffer.roll_cmd = roll_cmd;
    telem_buffer.yaw_cmd = yaw_cmd;
    telem_buffer.m1 = (uint16_t)pwm_from_output(mc.motor_front_left);
    telem_buffer.m2 = (uint16_t)pwm_from_output(mc.motor_front_right);
    telem_buffer.m3 = (uint16_t)pwm_from_output(mc.motor_back_left);
    telem_buffer.m4 = (uint16_t)pwm_from_output(mc.motor_back_right);
}