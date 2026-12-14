#ifndef ADRC_CONTROLLER_H
#define ADRC_CONTROLLER_H

#include <stdbool.h>
#include "IMU.h"
#include "main.h"

// ============================================================================
// ADRC STRUCTURE
// One per axis — replaces entire cascade PID
//
// Tuning (3 params only):
//   omega_o — observer bandwidth (rad/s) | start: 15.0
//             3-5x omega_c always
//   omega_c — controller bandwidth (rad/s) | start: 5.0
//             increase for more response, back off if oscillating
//   b0      — motor/prop gain estimate | start: 50.0
//             too low = sluggish, too high = overshoots
// ============================================================================
typedef struct {
    float z1;       // ESO: estimated angle
    float z2;       // ESO: estimated angular rate
    float z3;       // ESO: estimated total disturbance

    float omega_o;
    float omega_c;
    float b0;

    float u_prev;
    float out_max;
} ADRC;

// ============================================================================
// TELEMETRY GLOBALS
// ============================================================================
extern float g_adrc_pitch_cmd;
extern float g_adrc_roll_cmd;
extern float g_adrc_yaw_cmd;

// ============================================================================
// API
// ============================================================================
void  ADRC_Init(ADRC *a, float omega_o, float omega_c, float b0, float out_max);
float ADRC_Update(ADRC *a, float setpoint, float measurement, float dt);
void  ADRC_Reset(ADRC *a);

void  ADRC_flight_control_loop(IMUData imu_data, float pitch_sp, float roll_sp,
                               float yaw_sp, float throttle, float dt);

#endif // ADRC_CONTROLLER_H