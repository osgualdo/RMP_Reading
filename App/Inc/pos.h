/**
 * @file    pos.h
 * @brief   Discrete position controller (angle of the output shaft),
 *          implemented as a difference equation.
 *
 * Plant (from the PRBS9 / ARX speed model plus an integrator):
 *
 *   G_theta(s) = 6K / (s (tau s + 1))      [deg / %]   K = 3.656, tau = 0.0162
 *
 * Controller (designed in MATLAB, tools/pos_design.m):
 *
 *   C(z) = (B0 + B1 z^-1) / (1 - A1 z^-1)
 *   u(k) = A1*u(k-1) + B0*e(k) + B1*e(k-1)
 *
 * Default: discrete PD that cancels the motor pole (z = 0.539) and places a
 * double closed-loop pole at z = 0.5 (critically damped, no overshoot):
 *
 *   C(z) = 2.474 (z - 0.539) / z     ->  A1 = 0, B0 = 2.474, B1 = -1.335
 *   (parallel form: Kp = 1.140 %/deg, Kd = 0.0133 %*s/deg)
 *
 * The position is measured relative to where the shaft was when the loop
 * started (incremental encoder: 0 deg = position at "pos" start).
 * One CSV line per sample:
 *
 *   t_ms,ref_deg,pos_deg,duty
 *
 * "END" is sent when the controller is stopped.
 */
#ifndef POS_H
#define POS_H

#include <stdbool.h>

#define POS_TS_MS      10u          /* sample period [ms] (must match the design) */

/* Difference-equation coefficients (copy them from pos_design.m). */
#define POS_A1         0.0f
#define POS_B0         2.474f
#define POS_B1        (-1.335f)

#define POS_U_MAX      100.0f       /* duty limit [%], used in both directions    */
#define POS_REF_MAX    3600.0f      /* max |setpoint| accepted [deg]              */

/* Dead-zone compensation: the motor does not move below ~DEADZONE % duty, so
 * that amount is added in the direction of the command. Inside +-TOL_DEG of
 * the target the motor is held stopped (avoids chattering).
 * Set POS_DEADZONE to 0 to see the plain linear controller. */
#define POS_DEADZONE   8.0f         /* [%]   */
#define POS_TOL_DEG    1.0f         /* [deg] */

/* Encoder / stall protection (same idea as the speed loop). */
#define POS_FAULT_DUTY 95.0f        /* [%]  */
#define POS_FAULT_MS   300u         /* [ms] */

/* Start the loop (current shaft angle becomes 0 deg) with a setpoint, or
 * change the setpoint if already running. */
void  pos_start(float ref_deg);

/* Stop the loop and the motor, and send "END". Does nothing if idle. */
void  pos_stop(void);

/* Call often from the main loop. Does nothing while idle. */
void  pos_poll(void);

bool  pos_active(void);
float pos_get_ref(void);

#endif /* POS_H */
