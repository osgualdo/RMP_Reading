/**
 * @file    pos.c
 * @brief   Discrete position controller as a difference equation.
 *          See pos.h for the design.
 */
#include "pos.h"
#include "main.h"
#include "cli.h"
#include "encoder.h"
#include "motor.h"
#include <stdio.h>

extern UART_HandleTypeDef huart2;

static bool     s_active = false;
static float    s_ref;            /* setpoint [deg]                    */
static float    s_u_prev;         /* u(k-1) [%] (after saturation)     */
static float    s_e_prev;         /* e(k-1) [deg]                      */
static int32_t  s_pos_counts;     /* accumulated counts since start    */
static uint32_t s_t0;             /* tick at start                     */
static uint32_t s_last_sample;    /* tick of the last sample           */
static int16_t  s_last_count;     /* encoder counter at last sample    */
static uint32_t s_fault_ms;       /* time at high duty with no movement */

static void send_sample(uint32_t t, float ref, float deg, float u)
{
  char line[48], r[16], y[16], d[16];
  int n = snprintf(line, sizeof line, "%lu,%s,%s,%s\r\n", (unsigned long)t,
                   cli_fmt1(r, sizeof r, ref), cli_fmt1(y, sizeof y, deg),
                   cli_fmt1(d, sizeof d, u));
  HAL_UART_Transmit(&huart2, (uint8_t *)line, (uint16_t)n, 10);
}

void pos_start(float ref_deg)
{
  if (ref_deg > POS_REF_MAX)
    ref_deg = POS_REF_MAX;
  else if (ref_deg < -POS_REF_MAX)
    ref_deg = -POS_REF_MAX;
  s_ref = ref_deg;

  if (s_active)
    return;                       /* only a setpoint change */

  s_u_prev      = 0.0f;
  s_e_prev      = 0.0f;
  s_pos_counts  = 0;              /* current angle = 0 deg */
  s_fault_ms    = 0u;
  s_t0          = HAL_GetTick();
  s_last_sample = s_t0;
  s_last_count  = encoder_get_count();
  s_active      = true;
}

void pos_stop(void)
{
  if (!s_active)
    return;
  s_active = false;
  motor_stop();
  HAL_UART_Transmit(&huart2, (uint8_t *)"END\r\n", 5, 10);
}

bool pos_active(void)
{
  return s_active;
}

float pos_get_ref(void)
{
  return s_ref;
}

void pos_poll(void)
{
  if (!s_active)
    return;

  uint32_t now = HAL_GetTick();
  if ((now - s_last_sample) < POS_TS_MS)
    return;
  s_last_sample += POS_TS_MS;     /* fixed grid */

  /* Position: accumulate the 16-bit counter differences in 32 bits, so the
   * timer wrap-around never matters. */
  int16_t count = encoder_get_count();
  int16_t delta = (int16_t)(count - s_last_count);
  s_last_count  = count;
  s_pos_counts += delta;
  float deg = ((float)s_pos_counts * 360.0f) / (float)encoder_get_cpr();

  /* Difference equation: u(k) = A1*u(k-1) + B0*e(k) + B1*e(k-1) */
  float e = s_ref - deg;
  float u = POS_A1 * s_u_prev + POS_B0 * e + POS_B1 * s_e_prev;

  if (u > POS_U_MAX)
    u = POS_U_MAX;
  else if (u < -POS_U_MAX)
    u = -POS_U_MAX;

  s_u_prev = u;
  s_e_prev = e;

  /* Duty actually applied: hold inside the tolerance band, otherwise add the
   * dead-zone compensation in the direction of the command. */
  float out;
  if (e <= POS_TOL_DEG && e >= -POS_TOL_DEG)
    out = 0.0f;
  else if (u > 0.0f)
    out = u + POS_DEADZONE;
  else if (u < 0.0f)
    out = u - POS_DEADZONE;
  else
    out = 0.0f;

  if (out > POS_U_MAX)
    out = POS_U_MAX;
  else if (out < -POS_U_MAX)
    out = -POS_U_MAX;

  /* Protection: high duty but the shaft does not move in that direction. */
  bool no_motion = (out > 0.0f) ? (delta <= 0) : (delta >= 0);
  if ((out >= POS_FAULT_DUTY || out <= -POS_FAULT_DUTY) && no_motion)
    s_fault_ms += POS_TS_MS;
  else
    s_fault_ms = 0u;

  if (s_fault_ms >= POS_FAULT_MS)
  {
    send_sample(now - s_t0, s_ref, deg, out);
    HAL_UART_Transmit(&huart2, (uint8_t *)"FAULT: encoder/stall\r\n", 22, 10);
    pos_stop();                   /* stops the motor and sends END */
    return;
  }

  motor_set(out);                 /* 0 % keeps the driver on: both sides low = brake */
  send_sample(now - s_t0, s_ref, deg, out);
}
