/**
 * @file pwm_driver.h
 * @brief PWM driver for 3-phase inverter
 *
 * Generates complementary PWM with deadtime for 3-phase BLDC motor.
 * Timer outputs: CH1(A), CH2(B), CH3(C) with complementary outputs.
 */
#ifndef __PWM_DRIVER_H
#define __PWM_DRIVER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    PWM_STATE_STOP    = 0,  /* All outputs low (high-side off, low-side off) */
    PWM_STATE_RUNNING = 1,  /* Normal PWM operation */
    PWM_STATE_BRAKE   = 2,  /* All low-side on (braking) */
    PWM_STATE_FAULT   = 3,  /* All outputs disabled */
} PWM_State_t;

/**
 * @brief Initialize PWM timer and outputs
 * @param frequency_hz PWM frequency (e.g., 16000)
 * @param deadtime_ns  Deadtime between high/low side switching (e.g., 50)
 */
void PWM_Driver_Init(uint32_t frequency_hz, uint32_t deadtime_ns);

/**
 * @brief Set three-phase duty cycles
 * @param duty_a Phase A duty (0.0 to 1.0)
 * @param duty_b Phase B duty (0.0 to 1.0)
 * @param duty_c Phase C duty (0.0 to 1.0)
 */
void PWM_Driver_SetDuty(float duty_a, float duty_b, float duty_c);

/**
 * @brief Set PWM state
 */
void PWM_Driver_SetState(PWM_State_t state);

/**
 * @brief Enable PWM outputs
 */
void PWM_Driver_Enable(void);

/**
 * @brief Disable PWM outputs (safe state)
 */
void PWM_Driver_Disable(void);

/**
 * @brief Get current PWM state
 */
PWM_State_t PWM_Driver_GetState(void);

#ifdef __cplusplus
}
#endif

#endif /* __PWM_DRIVER_H */
