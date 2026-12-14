#include "telemetry.h"
#include "nrf24l01p.h"
#include "main.h"
#include <math.h>
#include <stdint.h>
#include <string.h>

// ============================================================================
// TELEMETRY PACKET STRUCTURE (matches receiver expectations)
// ============================================================================
#pragma pack(push, 1)
typedef struct
{
    uint8_t  sync;           // 0xAA
    uint8_t  type;           // 0x04 (telemetry packet)
    int16_t  pitch;          // pitch * 100
    int16_t  roll;           // roll * 100
    int16_t  pitch_rate;     // pitch_rate * 100
    int16_t  roll_rate;      // roll_rate * 100
    int16_t  yaw_rate;       // yaw_rate * 100
    int16_t  pitch_pid;      // pitch_pid * 100
    int16_t  roll_pid;       // roll_pid * 100
    int16_t  yaw_pid;        // yaw_pid * 100
    uint16_t FL_PWM;         // Front left motor PWM
    uint16_t FR_PWM;         // Front right motor PWM
    uint16_t BL_PWM;         // Back left motor PWM
    uint16_t BR_PWM;         // Back right motor PWM
    uint16_t dt_us;          // Loop time in microseconds (saturates at 65535)
} TelemetryPacket;
#pragma pack(pop)

// The radio sends exactly NRF24L01P_PAYLOAD_LENGTH bytes. Any struct growth
// beyond that would be silently truncated on air, so fail the build instead.
_Static_assert(sizeof(TelemetryPacket) == NRF24L01P_PAYLOAD_LENGTH,
               "TelemetryPacket must be exactly the radio payload length");

// Scale to 0.01 units and saturate to int16 range (casting an out-of-range
// float to int16_t is undefined behaviour and wrapped values mislead the plot).
static int16_t scale100_sat(float v)
{
    float s = v * 100.0f;
    if (s >  32767.0f) s =  32767.0f;
    if (s < -32768.0f) s = -32768.0f;
    return (int16_t)s;
}

// ============================================================================
// TELEMETRY STATE MACHINE
// ============================================================================
// Telemetry_Send() is called directly from the flight loop (630 Hz), NOT
// from a separate timer task. Its internal state machine self-throttles
// so the radio only actually keys up to TX every 50ms; the flight loop
// itself is never blocked waiting on SPI/radio timing.
// ============================================================================

static uint32_t last_tx_request_ms = 0;
static uint32_t tx_start_time_ms = 0;
static uint8_t tx_state = 0;  // 0=idle, 1=waiting for mode settle, 2=transmitting, 3=switching back to RX

#define TX_MODE_SETTLE_MS   5    // Time to switch to TX mode
#define TX_PULSE_MS         2    // CE pulse duration
#define RX_SWITCH_MS        5    // Time to switch back to RX

// ============================================================================
// TELEMETRY_INIT — resets the state machine to a known state at boot
// ============================================================================
// Radio register config (channel, data rate, address, payload width) is
// handled by nrf24l01p_rx_init()/nrf24l01p_set_tx_address() in main.c.
// This just makes sure the TX state machine starts clean at state 0
// (idle), rather than carrying over stale statics from a previous
// build/flash cycle or warm reset path.
void Telemetry_Init(void)
{
    tx_state = 0;
    last_tx_request_ms = HAL_GetTick();
    tx_start_time_ms = 0;
}

// ============================================================================
// TELEMETRY_SEND — Non-blocking, called every flight-loop iteration (630 Hz)
// ============================================================================
// Internally throttles to ~50 Hz actual radio activity via the state
// machine below. Safe to call every iteration; most calls just fall
// through the idle-state time check and do nothing.
//
void Telemetry_Send(float pitch, float roll,
                    float pitch_rate, float roll_rate, float yaw_rate,
                    float pitch_pid, float roll_pid, float yaw_pid,
                    uint16_t FL_PWM, uint16_t FR_PWM, uint16_t BL_PWM, uint16_t BR_PWM,
                    uint32_t dt)
{
    static TelemetryPacket pkt;
    uint32_t now = HAL_GetTick();

    switch (tx_state) {

        case 0:  // IDLE — wait for time to send next packet
        {
            // Only send every 50ms (20 Hz) — plenty for telemetry, keeps
            // the radio off the air (and out of the flight loop's way) more.
            if (now - last_tx_request_ms >= 50) {
                // Pack telemetry data
                pkt.sync       = 0xAA;
                pkt.type       = 0x04;
                pkt.pitch      = scale100_sat(pitch);
                pkt.roll       = scale100_sat(roll);
                pkt.pitch_rate = scale100_sat(pitch_rate);
                pkt.roll_rate  = scale100_sat(roll_rate);
                pkt.yaw_rate   = scale100_sat(yaw_rate);
                pkt.pitch_pid  = scale100_sat(pitch_pid);
                pkt.roll_pid   = scale100_sat(roll_pid);
                pkt.yaw_pid    = scale100_sat(yaw_pid);
                pkt.FL_PWM     = FL_PWM;
                pkt.FR_PWM     = FR_PWM;
                pkt.BL_PWM     = BL_PWM;
                pkt.BR_PWM     = BR_PWM;
                pkt.dt_us      = (dt > 65535u) ? 65535u : (uint16_t)dt;

                // Switch radio to TX mode (non-blocking register writes)
                nrf24l01p_switch_to_tx();

                tx_start_time_ms = now;
                tx_state = 1;  // Move to settle state
                last_tx_request_ms = now;
            }
            break;
        }

        case 1:  // WAIT FOR TX MODE TO SETTLE (5ms)
        {
            if (now - tx_start_time_ms >= TX_MODE_SETTLE_MS) {
                // Write payload to FIFO and pulse CE
                nrf24l01p_tx_transmit((uint8_t*)&pkt);

                // Blink LED once per actual transmission (overridden
                // solid-on if the RC link is lost — see main.c)
                HAL_GPIO_TogglePin(led_GPIO_Port, led_Pin);

                tx_start_time_ms = now;
                tx_state = 2;  // Move to transmit state
            }
            break;
        }

        case 2:  // TRANSMITTING — wait for packet to go out (2ms pulse)
        {
            if (now - tx_start_time_ms >= TX_PULSE_MS) {
                tx_start_time_ms = now;
                tx_state = 3;  // Move to RX switch state
            }
            break;
        }

        case 3:  // SWITCHING BACK TO RX — wait for mode to settle (5ms)
        {
            if (now - tx_start_time_ms >= RX_SWITCH_MS) {
                // Switch radio back to RX mode
                nrf24l01p_switch_to_rx();

                // Clear TX interrupt flags
                nrf24l01p_clear_tx_ds();
                nrf24l01p_clear_max_rt();

                tx_state = 0;  // Back to idle, ready for next packet
            }
            break;
        }

        default:
            tx_state = 0;
            break;
    }
}

// ============================================================================
// TELEMETRY_TXCPLTCALLBACK — UART completion callback (if using UART)
// ============================================================================
// Not used in NRF24 mode, but keeping for compatibility with HAL
void Telemetry_TxCpltCallback(void)
{
    // UART TX complete — nothing to do for NRF24 mode
}