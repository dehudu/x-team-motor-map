/**
 * @file pll_estimator.h
 * @brief PLL-based sensorless position/speed estimator
 *
 * Estimates electrical angle and speed from back-EMF using a
 * Phase-Locked Loop. Used when no encoder/hall sensor is available.
 */
#ifndef __PLL_ESTIMATOR_H
#define __PLL_ESTIMATOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float kp;                /**< PLL proportional gain */
    float ki;                /**< PLL integral gain */
    float estimated_angle;   /**< Estimated electrical angle (rad) */
    float estimated_speed;   /**< Estimated electrical speed (rad/s) */
    float integrator;        /**< Speed integrator */
    float lpf_alpha;         /**< Low-pass filter coefficient */
    float filtered_valpha;   /**< Filtered alpha voltage */
    float filtered_vbeta;    /**< Filtered beta voltage */
    bool initialized;        /**< PLL initialized flag */
} PLL_Estimator_t;

/**
 * @brief Initialize PLL estimator
 * @param kp PLL proportional gain (typical: 500-2000)
 * @param ki PLL integral gain (typical: 10000-50000)
 */
void PLL_Init(PLL_Estimator_t *pll, float kp, float ki);

/**
 * @brief Update PLL estimator
 * @param Valpha Alpha-axis voltage (from inverse Park)
 * @param Vbeta  Beta-axis voltage
 * @param Iq     Q-axis current (for back-EMF estimation)
 * @param Id     D-axis current
 * @param dt     Time step (seconds)
 */
void PLL_Update(PLL_Estimator_t *pll, float Valpha, float Vbeta,
                float Iq, float Id, float dt);

/**
 * @brief Get estimated electrical angle (radians, 0 to 2*pi)
 */
static inline float PLL_GetAngle(const PLL_Estimator_t *pll)
{
    return pll->estimated_angle;
}

/**
 * @brief Get estimated electrical speed (rad/s)
 */
static inline float PLL_GetSpeed(const PLL_Estimator_t *pll)
{
    return pll->estimated_speed;
}

/**
 * @brief Reset PLL state
 */
void PLL_Reset(PLL_Estimator_t *pll);

#ifdef __cplusplus
}
#endif

#endif /* __PLL_ESTIMATOR_H */
