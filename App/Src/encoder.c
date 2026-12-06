/**
 * @file    encoder.c
 * @brief   Quadrature encoder speed measurement (RPM).
 */
#include "encoder.h"

static TIM_HandleTypeDef *s_enc;
static TIM_HandleTypeDef *s_smp;

static volatile float s_rpm;
static int16_t        s_last_count;
static volatile int16_t s_last_delta;  /* counts in the last sample period */
static uint32_t       s_cpr = ENCODER_DEFAULT_CPR;
static uint32_t       s_tick_hz;       /* sample timer counter frequency */
static uint32_t       s_period_ticks;  /* length of the period now running */

/* Clock feeding timers on APB1 (TIM2-7, TIM12-14). */
static uint32_t apb1_timer_clock_hz(void)
{
  uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
  return ((RCC->CFGR & RCC_CFGR_PPRE1) == RCC_CFGR_PPRE1_DIV1) ? pclk1 : 2u * pclk1;
}

void encoder_init(TIM_HandleTypeDef *enc_tim, TIM_HandleTypeDef *sample_tim)
{
  s_enc = enc_tim;
  s_smp = sample_tim;

  s_tick_hz      = apb1_timer_clock_hz() / (s_smp->Instance->PSC + 1u);

  /* Apply the default sample period now (ARR is preloaded, so force an
   * update event to load it, then clear the flag it sets). */
  encoder_set_sample_ms(ENCODER_DEFAULT_SAMPLE_MS);
  s_smp->Instance->EGR = TIM_EGR_UG;
  __HAL_TIM_CLEAR_FLAG(s_smp, TIM_FLAG_UPDATE);
  s_period_ticks = s_smp->Instance->ARR + 1u;

  HAL_TIM_Encoder_Start(s_enc, TIM_CHANNEL_ALL);
  s_last_count = (int16_t)__HAL_TIM_GET_COUNTER(s_enc);
  HAL_TIM_Base_Start_IT(s_smp);
}

void encoder_on_sample(void)
{
  int16_t now   = (int16_t)__HAL_TIM_GET_COUNTER(s_enc);
  int16_t delta = (int16_t)(now - s_last_count);   /* handles wrap-around */
  s_last_count  = now;
  s_last_delta  = delta;

  /* rpm = (delta / cpr) revolutions / (period_ticks / tick_hz) s * 60 */
  s_rpm = ((float)delta * 60.0f * (float)s_tick_hz) /
          ((float)s_cpr * (float)s_period_ticks);

  /* ARR is preloaded: the value read now is the period that just started. */
  s_period_ticks = s_smp->Instance->ARR + 1u;
}

float encoder_get_rpm(void)
{
  return s_rpm;
}

int16_t encoder_get_last_delta(void)
{
  return s_last_delta;
}

int16_t encoder_get_count(void)
{
  return (int16_t)__HAL_TIM_GET_COUNTER(s_enc);
}

uint32_t encoder_get_cpr(void)
{
  return s_cpr;
}

bool encoder_set_cpr(uint32_t cpr)
{
  if (cpr == 0u)
    return false;
  s_cpr = cpr;
  return true;
}

uint32_t encoder_get_sample_ms(void)
{
  return ((s_smp->Instance->ARR + 1u) * 1000u) / s_tick_hz; // ticks a milisegundos
}

bool encoder_set_sample_ms(uint32_t ms) // milisegundos a ticks
{
  uint32_t ticks = (ms * s_tick_hz) / 1000u;
  if (ms == 0u || ticks == 0u || ticks > 65536u)
    return false;
  __HAL_TIM_SET_AUTORELOAD(s_smp, ticks - 1u);  /* applied at next update */
  return true;
}
