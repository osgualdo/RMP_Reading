/**
 * @file    PD_oswaldo.c
 * @brief   Discrete PD position controller (Oswaldo's design) as a difference
 *          equation. See PD_oswaldo.h for the design.
 */
#include "PD_oswaldo.h"
#include "main.h"
#include "cli.h"
#include "encoder.h"
#include "motor.h"
#include <stdio.h>

extern UART_HandleTypeDef huart2;

static bool     s_active = false;
static float    s_ref;            /* setpoint [deg]                    */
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

void pd_oswaldo_start(float ref_deg)
{
  if (ref_deg > PDO_REF_MAX)
    ref_deg = PDO_REF_MAX;
  else if (ref_deg < -PDO_REF_MAX)
    ref_deg = -PDO_REF_MAX;
  s_ref = ref_deg;

  if (s_active)
    return;                       /* only a setpoint change */

  s_e_prev      = 0.0f;
  s_pos_counts  = 0;              /* current angle = 0 deg */
  s_fault_ms    = 0u;
  s_t0          = HAL_GetTick();
  s_last_sample = s_t0;
  s_last_count  = encoder_get_count();
  s_active      = true;
}

void pd_oswaldo_stop(void)
{
  if (!s_active)
    return;
  s_active = false;
  motor_stop();
  HAL_UART_Transmit(&huart2, (uint8_t *)"END\r\n", 5, 10);
}

bool pd_oswaldo_active(void)
{
  return s_active;
}

float pd_oswaldo_get_ref(void)
{
  return s_ref;
}

void pd_oswaldo_poll(void)
{
  if (!s_active)
    return;

  uint32_t now = HAL_GetTick();
  if ((now - s_last_sample) < PDO_TS_MS)
    return;
  s_last_sample += PDO_TS_MS;     /* fixed grid */

  /* Position: accumulate the 16-bit counter differences in 32 bits. */
  int16_t count = encoder_get_count();
  int16_t delta = (int16_t)(count - s_last_count);
  s_last_count  = count;
  s_pos_counts += delta;
  float deg = ((float)s_pos_counts * 360.0f) / (float)encoder_get_cpr();

  /* Difference equation: u(k) = 4.8 e(k) - 3.392 e(k-1)
   * (no u(k-1) term: the controller pole is at z = 0) */
  float e = s_ref - deg;
  float u = PDO_B0 * e + PDO_B1 * s_e_prev;
  s_e_prev = e;

  if (u > PDO_U_MAX)
    u = PDO_U_MAX;
  else if (u < -PDO_U_MAX)
    u = -PDO_U_MAX;

  /* Duty actually applied: hold inside the tolerance band, otherwise add the
   * dead-zone compensation in the direction of the command. */
  float out;
  if (e <= PDO_TOL_DEG && e >= -PDO_TOL_DEG)
    out = 0.0f;
  else if (u > 0.0f)
    out = u + PDO_DEADZONE;
  else if (u < 0.0f)
    out = u - PDO_DEADZONE;
  else
    out = 0.0f;

  if (out > PDO_U_MAX)
    out = PDO_U_MAX;
  else if (out < -PDO_U_MAX)
    out = -PDO_U_MAX;

  /* Protection: high duty but the shaft does not move in that direction. */
  bool no_motion = (out > 0.0f) ? (delta <= 0) : (delta >= 0);
  if ((out >= PDO_FAULT_DUTY || out <= -PDO_FAULT_DUTY) && no_motion)
    s_fault_ms += PDO_TS_MS;
  else
    s_fault_ms = 0u;

  if (s_fault_ms >= PDO_FAULT_MS)
  {
    send_sample(now - s_t0, s_ref, deg, out);
    HAL_UART_Transmit(&huart2, (uint8_t *)"FAULT: encoder/stall\r\n", 22, 10);
    pd_oswaldo_stop();            /* stops the motor and sends END */
    return;
  }

  motor_set(out);                 /* 0 % keeps the driver on: both sides low = brake */
  send_sample(now - s_t0, s_ref, deg, out);
}
