/**
 * @file    PI_monse.h
 * @brief   Discrete PI speed controller (Monse's design), implemented as a
 *          difference equation. Independent of pid.c and the other PI modules.
 *
 *   u(k) = u(k-1) + 0.25 e(k) - 0.1705 e(k-1)
 *
 * Equivalent transfer function (Ts = 10 ms):
 *
 *   C(z) = 0.25 (z - 0.682) / (z - 1)        zero = 0.1705 / 0.25 = 0.682
 *
 * Parallel form: Kp = 0.25 %/RPM, Ki = 0.25 (1 - 0.682) / 0.01 = 7.95 %/(RPM*s).
 *
 * CLI: "pi_monse <rpm>"  ("stop" to end). One CSV line per sample:
 *
 *   t_ms,ref_rpm,rpm,duty
 *
 * "END" is sent when the controller is stopped.
 */
#ifndef PI_MONSE_H
#define PI_MONSE_H

#include <stdbool.h>

#define PIM_TS_MS       10u          /* sample period [ms] (must match the design) */
#define PIM_B0          0.25f        /* Kc                                         */
#define PIM_B1         (-0.1705f)    /* -Kc * 0.682                                */
#define PIM_U_MIN       0.0f         /* duty limits [%]                            */
#define PIM_U_MAX       100.0f
#define PIM_RPM_MAX     350.0f       /* max setpoint accepted                      */

/* Encoder / stall protection: duty >= PIM_FAULT_DUTY with no forward
 * movement for PIM_FAULT_MS stops the motor ("FAULT: encoder/stall"). */
#define PIM_FAULT_DUTY  95.0f        /* [%]  */
#define PIM_FAULT_MS    200u         /* [ms] */

/* Start the loop with a setpoint, or change the setpoint if already running
 * (bumpless: the controller state is kept). */
void  pi_monse_start(float ref_rpm);

/* Stop the loop and the motor, and send "END". Does nothing if idle. */
void  pi_monse_stop(void);

/* Call often from the main loop. Does nothing while idle. */
void  pi_monse_poll(void);

bool  pi_monse_active(void);
float pi_monse_get_ref(void);

#endif /* PI_MONSE_H */
