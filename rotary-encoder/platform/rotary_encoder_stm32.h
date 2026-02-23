/**
 * @file    rotary_encoder_stm32.h
 * @brief   STM32 platform binding declarations for Rotary Encoder driver (v3)
 * @version 3.0.0
 *
 * Include this header in the file where you call rotary_encoder_init()
 * to have the platform callback prototypes visible for assignment.
 */

#ifndef ROTARY_ENCODER_STM32_H
#define ROTARY_ENCODER_STM32_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

bool     enc_read_pin_a(void);
bool     enc_read_pin_b(void);
bool     enc_read_pin_sw(void);
uint32_t enc_get_time_ms(void);
void     enc_enter_critical(void);
void     enc_exit_critical(void);

#ifdef __cplusplus
}
#endif

#endif /* ROTARY_ENCODER_STM32_H */
