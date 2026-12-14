/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  *
  * STREAMLINED LOOP:
  *   1. Read dt
  *   2. Drain/process any incoming RC packets (via receiver.c ring buffer)
  *   3. If no packet received in the last 100ms, zero pitch/roll/yaw/throttle
  *   4. Read IMU
  *   5. Run flight_control_loop() unconditionally (telemetry sent inline)
  *
  * No arming state machine, no kill-switch gating (not wired up on the
  * remote yet) — bench test runs the flight loop unconditionally. This
  * is a TEMPORARY bypass; the kill switch bit already exists in
  * dataPacket.kill and should be wired back in before first free flight.
  ******************************************************************************
  */
/* USER CODE END Header */
#include "main.h"
#include "i2c.h"
#include "spi.h"
#include "usart.h"
#include "gpio.h"

/* USER CODE BEGIN Includes */
#include "IMU.h"
#include "receiver.h"
#include "tim.h"
#include "dma.h"
#include "rc_manager.h"
#include "PID_Controller.h"
#include "ADRC_Controller.h"
#include "telemetry.h"
#include "motor_control.h"
#include "nrf24l01p.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

/* USER CODE END Includes */

/* USER CODE BEGIN PV */

// Telemetry buffer (filled by flight loop, read by telemetry task)
volatile TelemetryBuffer telem_buffer = {0};
static volatile uint8_t dbg_radio_status = 0xFF;

// Loop frequency monitoring
static uint32_t loop_count = 0;
static float total_dt = 0.0f;
static uint32_t last_freq_log = 0;

// ============================================================================
// DT HELPER — measures actual loop time from TIM5
// ============================================================================
static inline float get_dt_seconds(void)
{
    static uint32_t last_tick = 0;
    uint32_t now  = __HAL_TIM_GET_COUNTER(&htim5);
    uint32_t diff = (now >= last_tick)
                  ? (now - last_tick)
                  : (0xFFFFFFFFU - last_tick + now + 1U);
    last_tick = now;
    return (float)diff * 1e-6f;  // us -> seconds
}

// ============================================================================
// WATCHDOG (disabled for now, can enable later)
// ============================================================================
static inline void MX_IWDG_Init(void) { /* no-op */ }
static inline void Watchdog_Refresh(void) { /* no-op */ }

/* USER CODE END PV */

void SystemClock_Config(void);

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_DMA_Init();
    MX_TIM2_Init();    // Motor PWM
    MX_TIM5_Init();    // Loop timing (microsecond counter)
    MX_USART1_UART_Init();
    MX_I2C1_Init();
    MX_SPI1_Init();
    MX_IWDG_Init();
    Motor_PWM_Init();

    Telemetry_Init();
    Receiver_Init();
    IMU_Init();
    IMU_Calibrate(500);

    // Radio: starts in RX mode, waiting for RC commands
    nrf24l01p_rx_init(100, _2Mbps);
    dbg_radio_status = nrf24l01p_get_status();
    nrf24l01p_set_tx_address();
    dbg_radio_status = dbg_radio_status;

    HAL_TIM_Base_Start(&htim5);
    get_dt_seconds();  // Seed the timer

    // ================================================================
    // STATE VARIABLES
    // ================================================================
    static dataPacket controller = {0};
    uint32_t last_packet_ms = 0;

    // ================================================================
    // MAIN LOOP (630 Hz)
    // ================================================================
    while (1)
    {
        float dt = get_dt_seconds();
        Watchdog_Refresh();

        // Monitor loop frequency
        loop_count++;
        total_dt += dt;
        uint32_t now = HAL_GetTick();
        if (now - last_freq_log >= 1000) {
            // float measured_freq = loop_count / total_dt;
            // Uncomment to log: printf("Loop: %.1f Hz (dt_ms=%.2f)\r\n", measured_freq, dt*1000);
            loop_count = 0;
            total_dt = 0.0f;
            last_freq_log = now;
        }

        // -------------------------------------------------------
        // 1. DRAIN/PROCESS INCOMING RC PACKETS (non-blocking)
        // -------------------------------------------------------
        Receiver_Process();

        dataPacket new_packet;
        if (Receiver_ReadPacket(&new_packet))
        {
            controller = new_packet;
            last_packet_ms = now;
        }

        // -------------------------------------------------------
        // 2. PACKET LOSS FAILSAFE (zero everything after 100ms)
        // -------------------------------------------------------
        bool link_lost = (now - last_packet_ms > 100);
        if (link_lost)
        {
            controller.pitch    = 0;
            controller.roll     = 0;
            controller.yaw      = 0;
            controller.throttle = 0;
        }

        // -------------------------------------------------------
        // 3. SCALE RC INPUTS (0-1000 -> physical units)
        // -------------------------------------------------------
        float pitch_sp = 0.00f; //((controller.pitch) / 1000.0f) * 30.0f;
        float roll_sp  = 0.00f; //((controller.roll)  / 1000.0f) * 30.0f;
        float yaw_sp   = 0.00f; //((controller.yaw)   / 1000.0f) * 150.0f;
        // Radio value is an unvalidated int16: clamp to the legal 0..1000 range
        int16_t throttle_raw = controller.throttle;
        if (throttle_raw < 0)    throttle_raw = 0;
        if (throttle_raw > 1000) throttle_raw = 1000;
        float throttle = (throttle_raw / 1000.0f) * MAX_MIX_OUTPUT;

        // -------------------------------------------------------
        // 4. READ IMU (non-blocking)
        // -------------------------------------------------------
        IMUData imu = IMU_GetAngles(dt);

        // -------------------------------------------------------
        // 5. FLIGHT CONTROL LOOP (runs unconditionally — no kill
        //    switch wired up yet; see header note above)
        // -------------------------------------------------------
        flight_control_loop(imu, pitch_sp, roll_sp, yaw_sp, throttle, dt);

        // -------------------------------------------------------
        // 6. LED — solid override on link loss. Blinking (once per
        //    actual telemetry TX) is driven from Telemetry_Send();
        //    this just forces solid ON as the last word this
        //    iteration if the link is down, regardless of whether a
        //    TX toggle already happened above.
        // -------------------------------------------------------
        if (link_lost)
            HAL_GPIO_WritePin(led_GPIO_Port, led_Pin, GPIO_PIN_SET);
    }

    return 0;  // Never reached
}

// ============================================================================
// CUBEMX CALLBACKS (unchanged)
// ============================================================================

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
        Telemetry_TxCpltCallback();
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (Receiver_IsIrqPin(GPIO_Pin))
    {
        Receiver_OnIrq();
    }
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  /* Add assertion handling */
}
#endif /* USE_FULL_ASSERT */
