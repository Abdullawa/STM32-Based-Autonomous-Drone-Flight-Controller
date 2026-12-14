#include "ADRC_Controller.h"
#include <math.h>
#include "motor_control.h"
#include "tim.h"
#include "telemetry.h"

// ============================================================================
// ADRC PARAMETERS — F450 + 1045 props + 920KV
//
// Tuning order:
//   1. b0      — hover, adjust until response feels proportional
//   2. omega_c — increase until responsive, back off if oscillating
//   3. omega_o — only touch if wind/disturbances not rejected fast enough
//
// Keep omega_o = 3-5x omega_c at all times
// ============================================================================
static const float PITCH_OMEGA_O = 15.0f;
static const float PITCH_OMEGA_C =  5.0f;
static const float PITCH_B0      = 50.0f;

static const float ROLL_OMEGA_O  = 15.0f;
static const float ROLL_OMEGA_C  =  5.0f;
static const float ROLL_B0       = 50.0f;

static const float YAW_OMEGA_O   = 10.0f;   // yaw slower — big prop inertia
static const float YAW_OMEGA_C   =  3.0f;
static const float YAW_B0        = 30.0f;

// ============================================================================
// TELEMETRY GLOBALS
// ============================================================================
float g_adrc_pitch_cmd = 0.0f;
float g_adrc_roll_cmd  = 0.0f;
float g_adrc_yaw_cmd   = 0.0f;

extern volatile TelemetryBuffer telem_buffer;

// ============================================================================
// ADRC_Init
// ============================================================================
void ADRC_Init(ADRC *a, float omega_o, float omega_c, float b0, float out_max)
{
    a->z1      = 0.0f;
    a->z2      = 0.0f;
    a->z3      = 0.0f;
    a->u_prev  = 0.0f;
    a->omega_o = omega_o;
    a->omega_c = omega_c;
    a->b0      = b0;
    a->out_max = out_max;
}

// ============================================================================
// ADRC_Reset
// Call on disarm — clears stale ESO state between flights
// ============================================================================
void ADRC_Reset(ADRC *a)
{
    a->z1     = 0.0f;
    a->z2     = 0.0f;
    a->z3     = 0.0f;
    a->u_prev = 0.0f;
}

// ============================================================================
// ADRC_Update
// Call every loop tick per axis
//
// setpoint    — desired angle (degrees) for pitch/roll
//               desired yaw rate (deg/s) for yaw
// measurement — IMU angle for pitch/roll, IMU yaw rate for yaw
// dt          — loop time in seconds
// ============================================================================
float ADRC_Update(ADRC *a, float setpoint, float measurement, float dt)
{
    // ---- Extended State Observer (ESO) ----
    // Poles placed at -omega_o (bandwidth parameterisation)
    float l1 = 3.0f * a->omega_o;
    float l2 = 3.0f * a->omega_o * a->omega_o;
    float l3 =        a->omega_o * a->omega_o * a->omega_o;

    // Prediction error
    float e = a->z1 - measurement;

    // ESO state update (Euler)
    a->z1 += dt * (a->z2                      - l1 * e);
    a->z2 += dt * (a->z3 + a->b0 * a->u_prev  - l2 * e);
    a->z3 += dt * (                            - l3 * e);

    // ---- PD Control Law (no integrator — z3 handles steady state) ----
    float u0 = (a->omega_c * a->omega_c) * (setpoint - a->z1)
             - (2.0f       * a->omega_c) *  a->z2;

    // ---- Disturbance cancellation ----
    float u = (u0 - a->z3) / a->b0;

    if (u >  a->out_max) u =  a->out_max;
    if (u < -a->out_max) u = -a->out_max;

    a->u_prev = u;
    return u;
}

// ============================================================================
// ADRC_flight_control_loop
// Drop-in replacement for flight_control_loop() in PID_Controller.c
// Call one or the other from main.c — never both
// ============================================================================
void ADRC_flight_control_loop(IMUData imu_data, float pitch_sp, float roll_sp,
                              float yaw_sp, float throttle, float dt)
{
    HAL_GPIO_TogglePin(led_GPIO_Port, led_Pin);

    static ADRC adrc_pitch, adrc_roll, adrc_yaw;
    static bool initialized = false;

    if (!initialized) {
        ADRC_Init(&adrc_pitch, PITCH_OMEGA_O, PITCH_OMEGA_C, PITCH_B0, 300.0f);
        ADRC_Init(&adrc_roll,  ROLL_OMEGA_O,  ROLL_OMEGA_C,  ROLL_B0,  300.0f);
        ADRC_Init(&adrc_yaw,   YAW_OMEGA_O,   YAW_OMEGA_C,   YAW_B0,   300.0f);
        initialized = true;
    }

    extern bool is_armed;

    // Reset ESO on disarm — prevents stale state carrying into next flight
    static bool was_armed = false;
    if (was_armed && !is_armed) {
        ADRC_Reset(&adrc_pitch);
        ADRC_Reset(&adrc_roll);
        ADRC_Reset(&adrc_yaw);
    }
    was_armed = is_armed;

    float pitch_cmd = 0.0f;
    float roll_cmd  = 0.0f;
    float yaw_cmd   = 0.0f;

    if (is_armed && throttle >= 0.05f) {
        // Pitch and roll: angle setpoint → IMU angle measurement
        // Yaw: rate setpoint → IMU yaw rate measurement
        pitch_cmd = ADRC_Update(&adrc_pitch, pitch_sp, imu_data.pitch,    dt);
        roll_cmd  = ADRC_Update(&adrc_roll,  roll_sp,  imu_data.roll,     dt);
        yaw_cmd   = ADRC_Update(&adrc_yaw,   yaw_sp,   imu_data.yaw_rate, dt);
    } else {
        ADRC_Reset(&adrc_pitch);
        ADRC_Reset(&adrc_roll);
        ADRC_Reset(&adrc_yaw);
    }

    g_adrc_pitch_cmd = pitch_cmd;
    g_adrc_roll_cmd  = roll_cmd;
    g_adrc_yaw_cmd   = yaw_cmd;

    if (throttle < 0.0f)           throttle = 0.0f;
    if (throttle > MAX_MIX_OUTPUT) throttle = MAX_MIX_OUTPUT;

    MotorControl mc = motor_mixing(throttle, pitch_cmd, roll_cmd, yaw_cmd);

    motor_apply_outputs(&mc);

    telem_buffer.pitch_cmd = pitch_cmd;
    telem_buffer.roll_cmd  = roll_cmd;
    telem_buffer.yaw_cmd   = yaw_cmd;
    telem_buffer.m1 = (uint16_t)pwm_from_output(mc.motor_front_left);
    telem_buffer.m2 = (uint16_t)pwm_from_output(mc.motor_front_right);
    telem_buffer.m3 = (uint16_t)pwm_from_output(mc.motor_back_left);
    telem_buffer.m4 = (uint16_t)pwm_from_output(mc.motor_back_right);
}