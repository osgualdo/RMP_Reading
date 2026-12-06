/**
 * @file    PI_oswaldo.h
 * @brief   Discrete PI speed controller (Oswaldo's design), implemented as a
 *          difference equation. Independent of pid.c.
 *
 * Model (PRBS9 0..80 %, ARX + least squares, Fit 86.5 %):
 *
 *   G(s) = 4.021 / (0.0288 s + 1)      [RPM/%]    pole in z: a = 0.7067
 *
 * Controller (MATLAB Control System Designer, Ts = 10 ms):
 *
 *   C(z) = 0.26 (z - 0.7067) / (z - 1)
 *
 *   u(k) = u(k-1) + 0.26 e(k) - 0.1837 e(k-1)
 *
 * The zero cancels the motor pole; Kc = 0.26 (> 0.212 critical) gives
 * closed-loop poles z = 0.5 +- j0.238 (zeta ~ 0.80, overshoot ~ 1.5 %).
 * Parallel form: Kp = 0.26 %/RPM, Ki = 7.63 %/(RPM*s).
 *
 * CLI: "pi_oswaldo <rpm>"  ("stop" to end). One CSV line per sample:
 *
 *   t_ms,ref_rpm,rpm,duty
 *
 * "END" is sent when the controller is stopped.
 */
#ifndef PI_OSWALDO_H
#define PI_OSWALDO_H

#include <stdbool.h>

#define PIO_TS_MS       10u          /* sample period [ms] (must match the design) */
#define PIO_B0          0.26f        /* Kc                                         */
#define PIO_B1         (-0.1837f)    /* -Kc * 0.7067                               */
#define PIO_U_MIN       0.0f         /* duty limits [%]                            */
#define PIO_U_MAX       100.0f
#define PIO_RPM_MAX     350.0f       /* max setpoint accepted                      */

/* Encoder / stall protection: duty >= PIO_FAULT_DUTY with no forward
 * movement for PIO_FAULT_MS stops the motor ("FAULT: encoder/stall"). */
#define PIO_FAULT_DUTY  95.0f        /* [%]  */
#define PIO_FAULT_MS    200u         /* [ms] */

/* Start the loop with a setpoint, or change the setpoint if already running
 * (bumpless: the controller state is kept). */
void  pi_oswaldo_start(float ref_rpm);

/* Stop the loop and the motor, and send "END". Does nothing if idle. */
void  pi_oswaldo_stop(void);

/* Call often from the main loop. Does nothing while idle. */
void  pi_oswaldo_poll(void);

bool  pi_oswaldo_active(void);
float pi_oswaldo_get_ref(void);

#endif /* PI_OSWALDO_H */
