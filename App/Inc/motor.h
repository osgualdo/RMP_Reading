/**
 * @file    motor.h
 * @brief   DC motor speed/direction control through a BTS7960 (HW-039 /
 *          IBT-2) H-bridge.
 *
 * Wiring: RPWM <- PWM channel "forward", LPWM <- PWM channel "reverse",
 *         R_EN + L_EN <- enable GPIO.
 * Forward: RPWM = duty, LPWM = 0.  Reverse: RPWM = 0, LPWM = duty.
 */
#ifndef MOTOR_H
#define MOTOR_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/**
 * @param pwm_tim  Timer with both PWM channels (e.g. &htim1).
 * @param ch_fwd   Channel wired to RPWM (e.g. TIM_CHANNEL_1).
 * @param ch_rev   Channel wired to LPWM (e.g. TIM_CHANNEL_2).
 * @param en_port  Enable GPIO port (e.g. MOTOR_EN_GPIO_Port).
 * @param en_pin   Enable GPIO pin  (e.g. MOTOR_EN_Pin).
 *
 * Starts the PWM outputs at 0 % with the driver disabled.
 */
void  motor_init(TIM_HandleTypeDef *pwm_tim, uint32_t ch_fwd, uint32_t ch_rev,
                 GPIO_TypeDef *en_port, uint16_t en_pin);

/**
 * Set duty cycle in percent: -100.0 (full reverse) .. +100.0 (full forward).
 * Values outside the range are clamped. Any non-zero value enables the driver.
 */
void  motor_set(float percent);

/* Duty cycle currently applied, in percent (-100 .. 100). */
float motor_get(void);

/* Zero duty on both channels and disable the driver (motor coasts). */
void  motor_stop(void);

bool  motor_is_enabled(void);

#endif /* MOTOR_H */
