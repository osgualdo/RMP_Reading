/**
 * @file    PI_celeste.h
 * @brief   Discrete PI speed controller (Celeste's design), implemented as a
 *          difference equation. Independent of pid.c and PI_oswaldo.c.
 *
 *   u(k) = u(k-1) + 0.18 e(k) - 0.11358 e(k-1)
 *
 * Equivalent transfer function (Ts = 10 ms):
 *
 *   C(z) = 0.18 (z - 0.631) / (z - 1)        zero = 0.11358 / 0.18 = 0.631
 *
 * Parallel form: Kp = 0.18 %/RPM, Ki = 0.18 (1 - 0.631) / 0.01 = 6.64 %/(RPM*s).
 *
 * CLI: "pi_celeste <rpm>"  ("stop" to end). One CSV line per sample:
 *
 *   t_ms,ref_rpm,rpm,duty
 *
 * "END" is sent when the controller is stopped.
 */
#ifndef PI_CELESTE_H
#define PI_CELESTE_H

#include <stdbool.h>

#define PIC_TS_MS       10u          /* sample period [ms] (must match the design) */
#define PIC_B0          0.18f        /* Kc                                         */
#define PIC_B1         (-0.11358f)   /* -Kc * 0.631                                */
#define PIC_U_MIN       0.0f         /* duty limits [%]                            */
#define PIC_U_MAX       100.0f
#define PIC_RPM_MAX     350.0f       /* max setpoint accepted                      */

/* Encoder / stall protection: duty >= PIC_FAULT_DUTY with no forward
 * movement for PIC_FAULT_MS stops the motor ("FAULT: encoder/stall"). */
#define PIC_FAULT_DUTY  95.0f        /* [%]  */
#define PIC_FAULT_MS    200u         /* [ms] */

/* Start the loop with a setpoint, or change the setpoint if already running
 * (bumpless: the controller state is kept). */
void  pi_celeste_start(float ref_rpm);

/* Stop the loop and the motor, and send "END". Does nothing if idle. */
void  pi_celeste_stop(void);

/* Call often from the main loop. Does nothing while idle. */
void  pi_celeste_poll(void);

bool  pi_celeste_active(void);
float pi_celeste_get_ref(void);

#endif /* PI_CELESTE_H */
