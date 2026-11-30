/**
 * @file    pid.h
 * @brief   Discrete PI speed controller (designed in MATLAB Control System
 *          Designer), implemented as a difference equation.
 *
 *   C(z) = Kc (z - zc) / (z - 1)        Kc = 0.148, zc = 0.538, Ts = 10 ms
 *
 *   u(k) = u(k-1) + B0*e(k) + B1*e(k-1)   B0 = Kc, B1 = -Kc*zc
 *
 * Equivalent parallel form: Kp = 0.148 %/RPM, Ki = 6.84 %/(RPM*s).
 *
 * The loop runs from pid_poll() every PID_TS_MS, measures the speed from
 * the encoder counter over that same period (same measurement used for the
 * PRBS identification) and streams one CSV line per sample:
 *
 *   t_ms,ref_rpm,rpm,duty
 *
 * "END" is sent when the controller is stopped.
 */
#ifndef PID_H
#define PID_H

#include <stdbool.h>

#define PID_TS_MS     10u          /* sample period [ms] (must match the design) */
#define PID_B0        0.148f       /* Kc                                         */
#define PID_B1       (-0.0796f)    /* -Kc * 0.538                                */
#define PID_U_MIN     0.0f         /* duty limits [%]                            */
#define PID_U_MAX     100.0f
#define PID_RPM_MAX   350.0f       /* max setpoint accepted                      */

/* Encoder / stall protection: if the duty stays >= PID_FAULT_DUTY while the
 * encoder reports no forward movement for PID_FAULT_MS, the motor is stopped
 * and "FAULT: encoder/stall" is sent (followed by "END"). */
#define PID_FAULT_DUTY  95.0f      /* [%]  */
#define PID_FAULT_MS    200u       /* [ms] */

/* Start the loop with a setpoint, or change the setpoint if already running
 * (bumpless: the controller state is kept). */
void  pid_start(float ref_rpm);

/* Stop the loop and the motor, and send "END". Does nothing if idle. */
void  pid_stop(void);

/* Call often from the main loop. Does nothing while idle. */
void  pid_poll(void);

bool  pid_active(void);
float pid_get_ref(void);

#endif /* PID_H */
