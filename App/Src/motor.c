/**
 * @file    motor.c
 * @brief   DC motor speed/direction control through a BTS7960 H-bridge.
 */
#include "motor.h"

static TIM_HandleTypeDef *s_tim;
static uint32_t           s_ch_fwd;
static uint32_t           s_ch_rev;
static GPIO_TypeDef      *s_en_port;
static uint16_t           s_en_pin;
static float              s_percent;
static bool               s_enabled;

static void set_enable(bool on)
{
  HAL_GPIO_WritePin(s_en_port, s_en_pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
  s_enabled = on;
}

/* Percent (0..100) -> compare value (0..ARR+1). ARR+1 means 100 % high. */
static uint32_t percent_to_compare(float percent)
{
  uint32_t top = __HAL_TIM_GET_AUTORELOAD(s_tim) + 1u;
  return (uint32_t)((percent * (float)top) / 100.0f + 0.5f);
}

void motor_init(TIM_HandleTypeDef *pwm_tim, uint32_t ch_fwd, uint32_t ch_rev,
                GPIO_TypeDef *en_port, uint16_t en_pin)
{
  s_tim     = pwm_tim;
  s_ch_fwd  = ch_fwd;
  s_ch_rev  = ch_rev;
  s_en_port = en_port;
  s_en_pin  = en_pin;

  set_enable(false);
  __HAL_TIM_SET_COMPARE(s_tim, s_ch_fwd, 0);
  __HAL_TIM_SET_COMPARE(s_tim, s_ch_rev, 0);
  s_percent = 0.0f;

  /* For TIM1 (advanced timer) this also sets the MOE bit. */
  HAL_TIM_PWM_Start(s_tim, s_ch_fwd);
  HAL_TIM_PWM_Start(s_tim, s_ch_rev);
}

void motor_set(float percent)
{
  if (percent > 100.0f)
    percent = 100.0f;
  else if (percent < -100.0f)
    percent = -100.0f;

  uint32_t cmp = percent_to_compare(percent >= 0.0f ? percent : -percent);

  /* Only one side ever gets PWM; the other is held at 0. */
  if (percent >= 0.0f)
  {
    __HAL_TIM_SET_COMPARE(s_tim, s_ch_rev, 0);
    __HAL_TIM_SET_COMPARE(s_tim, s_ch_fwd, cmp);
  }
  else
  {
    __HAL_TIM_SET_COMPARE(s_tim, s_ch_fwd, 0);
    __HAL_TIM_SET_COMPARE(s_tim, s_ch_rev, cmp);
  }

  s_percent = percent;

  if (cmp > 0u && !s_enabled)
    set_enable(true);
}

float motor_get(void)
{
  return s_percent;
}

void motor_stop(void)
{
  __HAL_TIM_SET_COMPARE(s_tim, s_ch_fwd, 0);
  __HAL_TIM_SET_COMPARE(s_tim, s_ch_rev, 0);
  s_percent = 0.0f;
  set_enable(false);
}

bool motor_is_enabled(void)
{
  return s_enabled;
}
