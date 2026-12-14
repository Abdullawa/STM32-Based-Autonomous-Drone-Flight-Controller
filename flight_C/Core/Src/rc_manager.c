#include "rc_manager.h"
#include <stdio.h>

#define LINK_LOSS_TIMEOUT_MS 200

static uint32_t last_packet_ms  = 0;
static bool     latched_kill    = false;
static uint8_t  last_seq        = 0;
static bool     seq_initialized = false;
static dataPacket latest_packet = {0};
static bool     has_packet      = false;

void RC_Update(void)
{
    dataPacket controller;

    if (Receiver_ReadPacket(&controller) && controller.sync == 0xAA && controller.type == 0x01)
    {
        if (!seq_initialized || controller.seq != last_seq)
        {
            seq_initialized = true;
            last_seq        = controller.seq;
        }

        last_packet_ms = HAL_GetTick();
        latest_packet  = controller;
        has_packet     = true;

        if (controller.kill)
            latched_kill = true;

        HAL_GPIO_WritePin(led_GPIO_Port, led_Pin, GPIO_PIN_SET);
    }

    // link loss failsafe
    if ((HAL_GetTick() - last_packet_ms) > LINK_LOSS_TIMEOUT_MS)
        latched_kill = true;

    // LED reflects kill state
    if (latched_kill)
        HAL_GPIO_WritePin(led_GPIO_Port, led_Pin, GPIO_PIN_SET);
    else
        HAL_GPIO_WritePin(led_GPIO_Port, led_Pin, GPIO_PIN_RESET);
}

bool RC_GetLatestPacket(dataPacket *out)
{
    if (!has_packet) return false;
    *out = latest_packet;
    return true;
}

bool RC_IsKillActive(void)
{
    return latched_kill;
}