#include "receiver.h"
#include "nrf24l01p.h"
#include <string.h>

// Simple circular buffer to hold a few incoming packets
#define RX_BUFFER_SIZE 8

static dataPacket rx_buffer[RX_BUFFER_SIZE];
static volatile uint8_t rx_head = 0;
static volatile uint8_t rx_tail = 0;
static volatile bool irq_flag = false;
static volatile bool overflow_flag = false;

void Receiver_Init(void)
{
    // Radio init handled in main.c — nothing to do here
}

void Receiver_OnIrq(void)
{
  // Defer heavy work to main context
  irq_flag = true;
}

bool Receiver_IsIrqPin(uint16_t GPIO_Pin)
{
  return GPIO_Pin == NRF24L01P_IRQ_PIN_NUMBER;
}

// Call from main loop to service IRQs and read payloads via SPI (safe context)
void Receiver_Process(void)
{
    // The nRF24 RX FIFO is 3 packets deep, so never loop more than that (+1 for
    // a packet arriving mid-drain). Without this bound, a floating/unpowered
    // radio (MISO stuck low reads FIFO_STATUS = 0x00 = "never empty") would hang
    // the whole flight loop forever.
    for (uint8_t reads = 0; reads < 4; reads++)
    {
        uint8_t fifo_status = nrf24l01p_get_fifo_status();
        if (fifo_status == 0xFF)   // reserved bit 7 set => bus fault, not a real status
            break;
        if (fifo_status & 0x01)    // RX_EMPTY
            break;

        uint8_t payload[NRF24L01P_PAYLOAD_LENGTH];
        nrf24l01p_rx_receive(payload);

        // Validate before copying into ring buffer
        dataPacket *pkt = (dataPacket *)payload;
        if (pkt->sync != 0xAA || pkt->type != 0x01)
            continue;  // drop corrupted packet

        uint8_t next_head = (rx_head + 1) % RX_BUFFER_SIZE;
        if (next_head == rx_tail)
        {
            overflow_flag = true;
            rx_tail = (rx_tail + 1) % RX_BUFFER_SIZE;
        }

        memcpy(&rx_buffer[rx_head], payload, sizeof(dataPacket));
        rx_head = next_head;
    }

    __disable_irq();
    irq_flag = false;
    __enable_irq();
}

dataPacket Receiver_GetPacket(void)
{
  dataPacket empty = {0};
  return empty;
}

bool Receiver_ReadPacket(dataPacket *packet)
{
  // Check empty
  if (rx_head == rx_tail) return false;

  __disable_irq();
  *packet = rx_buffer[rx_tail];
  rx_tail = (rx_tail + 1) % RX_BUFFER_SIZE;
  __enable_irq();

  return true;
}