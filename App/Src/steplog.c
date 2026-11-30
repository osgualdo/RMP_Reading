/**
 * @file    steplog.c
 * @brief   Step-response capture into RAM, printed as CSV afterwards.
 */
#include "steplog.h"
#include "cli.h"
#include "encoder.h"
#include "main.h"
#include "motor.h"
#include <stdio.h>

typedef enum { ST_IDLE, ST_RUNNING, ST_DONE } steplog_state_t;

static volatile steplog_state_t s_state = ST_IDLE;

static float    s_rpm[STEPLOG_MAX_SAMPLES];
static int16_t  s_counts[STEPLOG_MAX_SAMPLES];
static uint16_t s_idx;
static uint16_t s_pre;      /* samples before the step                 */
static uint16_t s_total;    /* pre + post                              */
static uint32_t s_dt_ms;
static float    s_pwm_before;
static float    s_pwm_step;

bool steplog_start(float pwm, uint32_t duration_ms, uint32_t pre_ms)
{
  if (s_state != ST_IDLE)
    return false;

  uint32_t dt   = encoder_get_sample_ms();
  uint32_t pre  = pre_ms / dt;
  uint32_t post = duration_ms / dt;
  if (pre < 1u)
    pre = 1u;               /* always record the t = 0 baseline sample */
  if (post < 1u || pre + post > STEPLOG_MAX_SAMPLES)
    return false;

  /* Set everything up atomically so the ISR never sees half a config. */
  __disable_irq();
  s_dt_ms      = dt;
  s_pre        = (uint16_t)pre;
  s_total      = (uint16_t)(pre + post);
  s_idx        = 0;
  s_pwm_before = motor_get();
  s_pwm_step   = pwm;
  s_state      = ST_RUNNING;
  __enable_irq();
  return true;
}

void steplog_abort(void)
{
  s_state = ST_IDLE;
}

bool steplog_busy(void)
{
  return s_state != ST_IDLE;
}

void steplog_on_sample(void)
{
  if (s_state != ST_RUNNING)
    return;

  /* Sample covering the period that just ended. */
  s_rpm[s_idx]    = encoder_get_rpm();
  s_counts[s_idx] = encoder_get_last_delta();
  s_idx++;

  /* Apply the step exactly on this tick: defines t = 0. */
  if (s_idx == s_pre)
    motor_set(s_pwm_step);

  if (s_idx >= s_total)
  {
    motor_stop();
    s_state = ST_DONE;
  }
}

void steplog_poll(void)
{
  if (s_state != ST_DONE)
    return;

  char a[16], b[16], r[16];
  printf("# step %s%% -> %s%%, dt = %lu ms, %u samples\r\n",
         cli_fmt1(a, sizeof a, s_pwm_before), cli_fmt1(b, sizeof b, s_pwm_step),
         (unsigned long)s_dt_ms, (unsigned)s_total);
  printf("t_ms,pwm,counts,rpm\r\n");

  /* t is the end of each sample interval; the step is applied at t = 0.
   * pwm is the value applied during the interval ending at t. */
  for (uint16_t i = 0; i < s_total; i++)
  {
    long  t   = ((long)i - (long)(s_pre - 1u)) * (long)s_dt_ms;
    float pwm = (i < s_pre) ? s_pwm_before : s_pwm_step;
    printf("%ld,%s,%d,%s\r\n", t, cli_fmt1(a, sizeof a, pwm),
           (int)s_counts[i], cli_fmt1(r, sizeof r, s_rpm[i]));
  }
  printf("# end\r\n");

  s_state = ST_IDLE;
}
