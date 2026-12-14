#ifndef RECEIVER_H
#define RECEIVER_H

#include <stdint.h>
#include <stdbool.h>

// Unified 28-byte packet, matching NRF24L01P_PAYLOAD_LENGTH and the
// TelemetryPacket size. Static RX_PW_P0 is set once at init on both
// radios and never touched again — RC and telemetry packets both ride
// the same fixed-width frame; the type byte distinguishes them.
//
// Layout: 8 bytes of int16 fields + 4 bytes of u8 fields + 16 spare
// bytes reserved for future packet types (0x02 waypoint, 0x03 vision
// tracking) or CRC/seq validation additions.
typedef struct __attribute__((packed))
{
    int16_t pitch;
    int16_t roll;
    int16_t yaw;
    int16_t throttle;
    uint8_t sync;      // 0xAA
    uint8_t type;       // 0x01
    uint8_t kill;
    uint8_t seq;
    uint8_t spare[16];  // pad 12 -> 28 bytes total
} dataPacket;

void Receiver_Init(void);
void Receiver_OnIrq(void);
bool Receiver_IsIrqPin(uint16_t GPIO_Pin);
bool Receiver_ReadPacket(dataPacket *packet);
dataPacket Receiver_GetPacket(void);

// Process pending RX events (deferred from IRQ). Call from main loop.
void Receiver_Process(void);

#endif