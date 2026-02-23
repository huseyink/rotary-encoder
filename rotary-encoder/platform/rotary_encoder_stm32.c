/**
 * @file    rotary_encoder_stm32.c
 * @brief   STM32 platform bindings for the Rotary Encoder driver (v3)
 * @version 3.0.0
 *
 * This file provides ready-to-use function implementations that can be
 * assigned directly to the function pointer fields of rotary_encoder_config_t.
 *
 * There is NO separate HAL header to implement.
 * Porting = assigning function pointers in your config struct.
 *
 * =============================================================================
 * CubeMX Setup
 * =============================================================================
 *
 *  ENC_A / ENC_B pins:
 *    Mode    : GPIO_EXTI  (External Interrupt Mode)
 *    Trigger : Both Rising and Falling Edges
 *    Pull    : No pull (or Pull-Up if the encoder has no internal pull-up)
 *    NVIC    : Enable the corresponding EXTIx line
 *
 *  ENC_SW pin:
 *    Mode    : GPIO_EXTI
 *    Trigger : Both Edges
 *    Pull    : Pull-Up  (active-low switch)
 *    NVIC    : Enable
 *
 *  Timebase:
 *    HAL SysTick at 1 ms (default).
 *    No additional timer required.
 *
 * =============================================================================
 * Usage
 * =============================================================================
 *
 *   #include "rotary_encoder.h"
 *   #include "rotary_encoder_stm32.h"    // exposes enc_read_pin_xxx helpers
 *
 *   rotary_encoder_config_t cfg = {0};
 *   cfg.fn_read_pin_a     = enc_read_pin_a;      // defined below
 *   cfg.fn_read_pin_b     = enc_read_pin_b;
 *   cfg.fn_read_pin_sw    = enc_read_pin_sw;
 *   cfg.fn_get_time_ms    = enc_get_time_ms;
 *   cfg.fn_enter_critical = enc_enter_critical;
 *   cfg.fn_exit_critical  = enc_exit_critical;
 *   // ... fill encoder parameters ...
 *   rotary_encoder_init(&cfg, &g_enc);
 *
 * =============================================================================
 * ISR wiring  (stm32xxx_it.c)
 * =============================================================================
 *
 *   extern rotary_encoder_handle_t g_enc;
 *
 *   void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
 *   {
 *       if (GPIO_Pin == ENC_A_Pin)  { rotary_encoder_isr_pin_a(g_enc);  }
 *       if (GPIO_Pin == ENC_B_Pin)  { rotary_encoder_isr_pin_b(g_enc);  }
 *       if (GPIO_Pin == ENC_SW_Pin) { rotary_encoder_isr_pin_sw(g_enc); }
 *   }
 */

#include "rotary_encoder_stm32.h"

/* Adjust this include for your STM32 family: */
#include "stm32h7xx_hal.h"   /* e.g. stm32h7xx_hal.h, stm32f4xx_hal.h */

/*
 * Define the GPIO port and pin for each signal in your main.c or a
 * board configuration header, then reference them here.
 *
 * Example board_config.h:
 *   #define ENC_A_GPIO_Port   GPIOA
 *   #define ENC_A_Pin         GPIO_PIN_0
 *   #define ENC_B_GPIO_Port   GPIOA
 *   #define ENC_B_Pin         GPIO_PIN_1
 *   #define ENC_SW_GPIO_Port  GPIOA
 *   #define ENC_SW_Pin        GPIO_PIN_2
 */
#include "gpio.h"

/* ===========================================================================
 * Pin read callbacks
 *
 * Each returns true (HIGH) / false (LOW).
 * The switch is active-low: fn_read_pin_sw returns false when pressed.
 * =========================================================================== */

/**
 * @brief Read encoder channel A.
 */
bool enc_read_pin_a(void)
{
    return (HAL_GPIO_ReadPin(ROTARY_DT_GPIO_Port, ROTARY_DT_Pin) == GPIO_PIN_SET);
}

/**
 * @brief Read encoder channel B.
 */
bool enc_read_pin_b(void)
{
    return (HAL_GPIO_ReadPin(ROTARY_CLK_GPIO_Port, ROTARY_CLK_Pin) == GPIO_PIN_SET);
}

/**
 * @brief Read encoder switch (active-low: returns false when pressed).
 */
bool enc_read_pin_sw(void)
{
    return (HAL_GPIO_ReadPin(ROTARY_SW_GPIO_Port, ROTARY_SW_Pin) == GPIO_PIN_SET);
}

/* ===========================================================================
 * Time source
 * =========================================================================== */

/**
 * @brief Return HAL SysTick millisecond counter.
 *
 * HAL_GetTick() wraps at UINT32_MAX (~49.7 days).
 * The driver handles wrap-around via unsigned arithmetic.
 */
uint32_t enc_get_time_ms(void)
{
    return HAL_GetTick();
}

/* ===========================================================================
 * Critical section
 * =========================================================================== */

/**
 * @brief Disable all interrupts (PRIMASK).
 *
 * FreeRTOS alternative:  taskENTER_CRITICAL();
 */
void enc_enter_critical(void)
{
    __disable_irq();
}

/**
 * @brief Re-enable interrupts.
 *
 * FreeRTOS alternative:  taskEXIT_CRITICAL();
 */
void enc_exit_critical(void)
{
    __enable_irq();
}
