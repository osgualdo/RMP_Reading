/**
 * @file    PD_oswaldo.h
 * @brief   Discrete PD position controller (Oswaldo's design), implemented as
 *          a difference equation. Independent of pos.c.
 *
 * Plant (speed model from PRBS9 / ARX plus an integrator):
 *
 *   G_theta(s) = 6K / (s (tau s + 1))      [deg/%]    K = 4.021, tau = 0.0288
 *   G_theta(z) = 0.0708 / ((z - 1)(z - 0.7067))       (Ts = 10 ms)
 *
 * Controller (MATLAB Control System Designer):
 *
 *   C(z) = 4.8 (z - 0.7067) / z
 *
 *   u(k) = 4.8 e(k) - 3.392 e(k-1)
 *
 * The zero cancels the motor pole; Kc = 4.8 (> 3.533 critical) gives
 * closed-loop poles z = 0.5 +- j0.30 (zeta ~ 0.71, overshoot ~ 4.3 %).
 * Parallel form: Kp = 1.408 %/deg, Kd = 0.0339 %*s/deg.
 *
 * Position is relative to where the shaft was at start (0 deg).
 * CLI: "pd_oswaldo <deg>"  ("stop" to end). One CSV line per sample:
 *
 *   t_ms,ref_deg,pos_deg,duty
 *
 * "END" is sent when the controller is stopped.
 */
#ifndef PD_OSWALDO_H
#define PD_OSWALDO_H

#include <stdbool.h>

#define PDO_TS_MS      10u          /* sample period [ms] (must match the design) */
#define PDO_B0         4.8f         /* Kc                                         */
#define PDO_B1        (-3.392f)     /* -Kc * 0.7067                               */

#define PDO_U_MAX      100.0f       /* duty limit [%], used in both directions    */
#define PDO_REF_MAX    3600.0f      /* max |setpoint| accepted [deg]              */

/* Dead-zone compensation: added in the direction of the command, since the
 * motor does not move below ~DEADZONE % duty. Inside +-TOL_DEG of the target
 * the motor is held stopped. Set PDO_DEADZONE to 0 for the plain PD. */
#define PDO_DEADZONE   8.0f         /* [%]   */
#define PDO_TOL_DEG    1.0f         /* [deg] */

/* Encoder / stall protection. */
#define PDO_FAULT_DUTY 95.0f        /* [%]  */
#define PDO_FAULT_MS   300u         /* [ms] */

/* Start the loop (current shaft angle becomes 0 deg) with a setpoint, or
 * change the setpoint if already running. */
void  pd_oswaldo_start(float ref_deg);

/* Stop the loop and the motor, and send "END". Does nothing if idle. */
void  pd_oswaldo_stop(void);

/* Call often from the main loop. Does nothing while idle. */
void  pd_oswaldo_poll(void);

bool  pd_oswaldo_active(void);
float pd_oswaldo_get_ref(void);

#endif /* PD_OSWALDO_H */
