#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdint.h>
#include "PID_Controller.h"

// Maximum mixer output (units used by PID/mixer). Adjust to match PID tuning.
#define MAX_MIX_OUTPUT 1000.0

// Below this throttle (mixer units, 0..MAX_MIX_OUTPUT) all motors are forced to
// minimum. 10 = 1% of range. Set to 0.0f to restore the old behaviour.
#define MOTOR_OFF_THROTTLE 10.0f

typedef struct{
    float motor_front_left;
    float motor_front_right;
    float motor_back_left;
    float motor_back_right;
} MotorControl;

MotorControl motor_mixing(float throttle, float pitch_output, float roll_output, float yaw_output);
int16_t pwm_from_output(float output);
void Motor_PWM_Init(void);
void Motor_Arm(void);

void motor_apply_outputs(MotorControl *mc);
void Motor_PrintTelemetry(MotorControl data);

#endif
