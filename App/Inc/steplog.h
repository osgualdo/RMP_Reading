/**
 * @file    steplog.h
 * @brief   Step-response capture: applies a PWM step at an exact sample
 *          tick, records RPM every sample period into RAM, then prints the
 *          result as a CSV table.
 *
 * Recording happens in the sample-timer interrupt, so timing is exact and
 * independent of the serial port. The table is printed after the capture.
 */
#ifndef STEPLOG_H
#define STEPLOG_H

#include <stdbool.h>
#include <stdint.h>

#define STEPLOG_MAX_SAMPLES  1000u   /* 3 s at 3 ms, 10 s at 10 ms */

/**
 * Start a capture.
 * @param pwm          Step value in percent (-100 .. 100).
 * @param duration_ms  Time recorded after the step.
 * @param pre_ms       Time recorded before the step (baseline).
 * @return false if busy or the total doesn't fit in STEPLOG_MAX_SAMPLES.
 *
 * The motor is stopped automatically when the capture ends.
 */
bool steplog_start(float pwm, uint32_t duration_ms, uint32_t pre_ms);

/* Abort a running capture (does not touch the motor). */
void steplog_abort(void);

/* True while capturing or while the table is pending to be printed. */
bool steplog_busy(void);

/* Call from the sample-timer ISR, right after encoder_on_sample(). */
void steplog_on_sample(void);

/* Call from the main loop: prints the table once the capture is done. */
void steplog_poll(void);

#endif /* STEPLOG_H */
