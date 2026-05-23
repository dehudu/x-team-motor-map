/**
 * @file app_car.h
 * @brief Application layer: RC car (forward + reverse)
 *
 * Characteristics:
 *   - Throttle positive → forward
 *   - Throttle negative → reverse (电机反转实现倒退)
 *   - Deadzone around center (neutral/coast)
 *   - Smooth transition between forward/reverse
 *   - No active brake (reverse to slow down)
 */
#ifndef __APP_CAR_H
#define __APP_CAR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "motor.h"

typedef struct {
    Motor_t *motor;

    /* Throttle handling */
    float deadzone;          /**< Deadzone width (e.g., 0.05 = 5%) */
    float ramp_rate_fwd;     /**< Forward ramp rate */
    float ramp_rate_rev;     /**< Reverse ramp rate (usually slower for safety) */
    float current_throttle;  /**< Current ramped throttle */

    /* Reverse protection */
    float max_reverse_speed; /**< Max reverse speed limit (lower than forward) */
    float reverse_timeout_ms;/**< Time before reverse allowed from forward */
    uint32_t last_fwd_tick;  /**< Last forward command tick */
} AppCar_t;

/**
 * @brief Initialize RC car application
 */
void AppCar_Init(AppCar_t *app, Motor_t *motor);

/**
 * @brief Update loop
 * @param raw_throttle Raw input (-1.0 to 1.0)
 *                     positive = forward, negative = reverse
 */
void AppCar_Update(AppCar_t *app, float raw_throttle);

/**
 * @brief Set deadzone
 */
static inline void AppCar_SetDeadzone(AppCar_t *app, float dz)
{
    app->deadzone = dz;
    app->motor->config.deadzone_pct = dz;
}

#ifdef __cplusplus
}
#endif

#endif /* __APP_CAR_H */
