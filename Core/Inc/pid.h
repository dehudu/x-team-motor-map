/**
 * @file pid.h
 * @brief PID controller for motor control loops (current/velocity/position)
 * 
 * Standard PID with anti-windup, output limiting, and reset functionality.
 * Optimized for STM32 FOC control loops (10kHz-40kHz).
 */
#ifndef __PID_H
#define __PID_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float kp;           /**< Proportional gain */
    float ki;           /**< Integral gain */
    float kd;           /**< Derivative gain */
    float output_min;   /**< Minimum output limit */
    float output_max;   /**< Maximum output limit */
    float integrator_min; /**< Anti-windup: min integrator */
    float integrator_max; /**< Anti-windup: max integrator */
    float integrator;   /**< Current integrator value */
    float prev_error;   /**< Previous error for derivative */
    float output;       /**< Current output */
    bool enabled;       /**< PID enabled flag */
} PID_t;

/**
 * @brief Initialize PID controller
 */
void PID_Init(PID_t *pid, float kp, float ki, float kd,
              float out_min, float out_max);

/**
 * @brief Reset PID state (clear integrator and previous error)
 */
void PID_Reset(PID_t *pid);

/**
 * @brief Enable PID controller
 */
void PID_Enable(PID_t *pid);

/**
 * @brief Disable PID controller (output forced to 0)
 */
void PID_Disable(PID_t *pid);

/**
 * @brief Compute PID output
 * @param error Current error (setpoint - measured)
 * @param dt Time step in seconds
 * @return Limited output value
 */
float PID_Compute(PID_t *pid, float error, float dt);

/**
 * @brief Compute PID with feed-forward
 * @param error Current error
 * @param feed_forward Feed-forward term added to output
 * @param dt Time step
 */
float PID_ComputeFF(PID_t *pid, float error, float feed_forward, float dt);

#ifdef __cplusplus
}
#endif

#endif /* __PID_H */
