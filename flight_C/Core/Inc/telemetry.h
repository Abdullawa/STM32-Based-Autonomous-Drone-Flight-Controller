#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>

typedef struct {
    float pitch;
    float roll;
    float pitch_rate;
    float roll_rate;
    float yaw_rate;
    float pitch_cmd;
    float roll_cmd;
    float yaw_cmd;
    uint16_t m1;
    uint16_t m2;
    uint16_t m3;
    uint16_t m4;
    uint32_t loop_time_us;
} TelemetryBuffer;

extern volatile TelemetryBuffer telem_buffer;

void Telemetry_Init(void);

void Telemetry_Send(float pitch, float roll,
                    float pitch_rate, float roll_rate, float yaw_rate,
                    float pitch_pid, float roll_pid, float yaw_pid,
                    uint16_t FL_PWM, uint16_t FR_PWM, uint16_t BL_PWM, uint16_t BR_PWM,
                    uint32_t dt);

void Telemetry_ReceiveCheck(void);
void Telemetry_TxCpltCallback(void);
void Telemetry_Task_50Hz(void);

#endif // TELEMETRY_H