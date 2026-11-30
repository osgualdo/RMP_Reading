/**
 * @file    encoder.h
 * @brief   Quadrature encoder speed measurement (RPM).
 *
 * Uses one timer in encoder mode (counts edges) and one basic timer as a
 * periodic sample clock. Every sample period the count difference is
 * converted to RPM.
 */
#ifndef ENCODER_H
#define ENCODER_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* Counts per output-shaft revolution (x4 quadrature, measured by hand). */
#define ENCODER_DEFAULT_CPR  680u

/* RPM sample period at startup (step capture uses this). Change at runtime
 * with "set dt <ms>". */
#define ENCODER_DEFAULT_SAMPLE_MS  3u

/**
 * @param enc_tim     Timer configured in encoder mode (e.g. &htim3).
 * @param sample_tim  Basic timer that triggers sampling (e.g. &htim6).
 */
void     encoder_init(TIM_HandleTypeDef *enc_tim, TIM_HandleTypeDef *sample_tim);

/* Call from HAL_TIM_PeriodElapsedCallback when sample_tim overflows. */
void     encoder_on_sample(void);

float    encoder_get_rpm(void);
int16_t  encoder_get_count(void);        /* raw counter, for calibration */
int16_t  encoder_get_last_delta(void);   /* counts in the last sample period */

uint32_t encoder_get_cpr(void);
bool     encoder_set_cpr(uint32_t cpr);

uint32_t encoder_get_sample_ms(void);
bool     encoder_set_sample_ms(uint32_t ms);

#endif /* ENCODER_H */
