/**
 * @file    pid.c
 * @brief   Discrete PI speed controller as a difference equation.
 *          See pid.h for the design.
 */
#include "pid.h"
#include "main.h"
#include "cli.h"
#include "encoder.h"
#include "motor.h"
#include <stdio.h>

extern UART_HandleTypeDef huart2;

static bool     s_active = false;
static float    s_ref;            /* setpoint [RPM]                 */
static float    s_u_prev;         /* u(k-1) [%] (after saturation)  */
static float    s_e_prev;         /* e(k-1) [RPM]                   */
static uint32_t s_t0;             /* tick at start                  */
static uint32_t s_last_sample;    /* tick of the last sample        */
static int16_t  s_last_count;     /* encoder counter at last sample */
static uint32_t s_fault_ms;       /* time at high duty with no movement */

static void send_sample(uint32_t t, float ref, float rpm, float u)
{
  char line[48], r[16], y[16], d[16];
  int n = snprintf(line, sizeof line, "%lu,%s,%s,%s\r\n", (unsigned long)t,
                   cli_fmt1(r, sizeof r, ref), cli_fmt1(y, sizeof y, rpm),
                   cli_fmt1(d, sizeof d, u));
  HAL_UART_Transmit(&huart2, (uint8_t *)line, (uint16_t)n, 10);
}

void pid_start(float ref_rpm)
{
  if (ref_rpm < 0.0f)
    ref_rpm = 0.0f;
  else if (ref_rpm > PID_RPM_MAX)
    ref_rpm = PID_RPM_MAX;
  s_ref = ref_rpm;

  if (s_active)
    return;                       /* only a setpoint change */

  s_u_prev      = 0.0f;
  s_e_prev      = 0.0f;
  s_fault_ms    = 0u;
  s_t0          = HAL_GetTick();
  s_last_sample = s_t0;
  s_last_count  = encoder_get_count();
  s_active      = true;
}

void pid_stop(void)
{
  if (!s_active)
    return;
  s_active = false;
  motor_stop();
  HAL_UART_Transmit(&huart2, (uint8_t *)"END\r\n", 5, 10);
}

bool pid_active(void)
{
  return s_active;
}

float pid_get_ref(void)
{
  return s_ref;
}

void pid_poll(void)
{
  if (!s_active)
    return;

  uint32_t now = HAL_GetTick();
  if ((now - s_last_sample) < PID_TS_MS)
    return;

  /* Speed over the period that just ended. */
  uint32_t dt = now - s_last_sample;
  s_last_sample += PID_TS_MS;     /* fixed grid: a late sample doesn't shift the rest */

  int16_t count = encoder_get_count();
  int16_t delta = (int16_t)(count - s_last_count);   /* handles wrap-around */
  s_last_count  = count;
  float rpm = ((float)delta * 60000.0f) / ((float)dt * (float)encoder_get_cpr());

  /* Difference equation: u(k) = u(k-1) + B0*e(k) + B1*e(k-1) */
  float e = s_ref - rpm;
  float u = s_u_prev + PID_B0 * e + PID_B1 * s_e_prev;

  /* Saturation. Storing the clamped value as u(k-1) is the anti-windup. */
  if (u > PID_U_MAX)
    u = PID_U_MAX;
  else if (u < PID_U_MIN)
    u = PID_U_MIN;

  s_u_prev = u;
  s_e_prev = e;

  /* Protection: high duty but the encoder sees no forward movement means the
   * encoder signal is lost (or the motor is jammed / wired backwards). */
  if (u >= PID_FAULT_DUTY && delta <= 0)
    s_fault_ms += PID_TS_MS;
  else
    s_fault_ms = 0u;

  if (s_fault_ms >= PID_FAULT_MS)
  {
    send_sample(now - s_t0, s_ref, rpm, u);
    HAL_UART_Transmit(&huart2, (uint8_t *)"FAULT: encoder/stall\r\n", 22, 10);
    pid_stop();                   /* stops the motor and sends END */
    return;
  }

  motor_set(u);
  send_sample(now - s_t0, s_ref, rpm, u);
}
