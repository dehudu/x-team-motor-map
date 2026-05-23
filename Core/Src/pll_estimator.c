/**
 * @file pll_estimator.c
 * @brief PLL-based sensorless estimator implementation
 */
#include "pll_estimator.h"
#include <math.h>

#ifndef M_PI_F
#define M_PI_F 3.14159265359f
#endif

void PLL_Init(PLL_Estimator_t *pll, float kp, float ki)
{
    pll->kp = kp;
    pll->ki = ki;
    pll->estimated_angle = 0.0f;
    pll->estimated_speed = 0.0f;
    pll->integrator = 0.0f;
    pll->lpf_alpha = 0.1f;
    pll->filtered_valpha = 0.0f;
    pll->filtered_vbeta = 0.0f;
    pll->initialized = false;
}

void PLL_Update(PLL_Estimator_t *pll, float Valpha, float Vbeta,
                float Iq, float Id, float dt)
{
    if (dt <= 0.0f) return;

    /* Low-pass filter the voltages */
    pll->filtered_valpha = pll->lpf_alpha * Valpha + (1.0f - pll->lpf_alpha) * pll->filtered_valpha;
    pll->filtered_vbeta  = pll->lpf_alpha * Vbeta  + (1.0f - pll->lpf_alpha) * pll->filtered_vbeta;

    /* Back-EMF estimation: E = V - R*I - L*dI/dt (simplified: ignore L*dI/dt at low speed) */
    float emf_alpha = pll->filtered_valpha;
    float emf_beta  = pll->filtered_vbeta;

    /* Transform back-EMF to estimated dq frame */
    float sin_a = sinf(pll->estimated_angle);
    float cos_a = cosf(pll->estimated_angle);
    float emf_d =  cos_a * emf_alpha + sin_a * emf_beta;
    float emf_q = -sin_a * emf_alpha + cos_a * emf_beta;

    /* Phase error: we want emf_d = 0 (aligned) */
    float phase_error = emf_d;

    /* PI controller on phase error */
    pll->integrator += pll->ki * phase_error * dt;

    /* Anti-windup on integrator */
    float max_integrator = 2000.0f;
    if (pll->integrator > max_integrator) pll->integrator = max_integrator;
    if (pll->integrator < -max_integrator) pll->integrator = -max_integrator;

    pll->estimated_speed = pll->kp * phase_error + pll->integrator;

    /* Integrate speed to get angle */
    pll->estimated_angle += pll->estimated_speed * dt;

    /* Wrap angle to [0, 2*pi) */
    while (pll->estimated_angle >= 2.0f * M_PI_F)
        pll->estimated_angle -= 2.0f * M_PI_F;
    while (pll->estimated_angle < 0.0f)
        pll->estimated_angle += 2.0f * M_PI_F;

    pll->initialized = true;
}

void PLL_Reset(PLL_Estimator_t *pll)
{
    pll->estimated_angle = 0.0f;
    pll->estimated_speed = 0.0f;
    pll->integrator = 0.0f;
    pll->filtered_valpha = 0.0f;
    pll->filtered_vbeta = 0.0f;
    pll->initialized = false;
}
