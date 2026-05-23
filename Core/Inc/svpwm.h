/**
 * @file svpwm.h
 * @brief Space Vector PWM (SVPWM) modulation
 *
 * Converts Valpha, Vbeta (stationary frame) into three-phase duty cycles
 * for PWM generation. Maximizes DC bus utilization (15% more than SPWM).
 */
#ifndef __SVPWM_H
#define __SVPWM_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <math.h>

#define SVPWM_SQRT3       1.73205080757f
#define SVPWM_INV_SQRT3   0.57735026919f
#define SVPWM_HALF        0.5f

/**
 * @brief SVPWM: Valpha, Vbeta → duty cycles Ta, Tb, Tc
 * @param Valpha  Alpha-axis voltage (normalized 0-1)
 * @param Vbeta   Beta-axis voltage (normalized 0-1)
 * @param Ta      Phase A duty cycle (0-1, 0.5 = 50%)
 * @param Tb      Phase B duty cycle
 * @param Tc      Phase C duty cycle
 *
 * Input voltages should be normalized: V_actual / V_bus
 * Output duty cycles are in range [0, 1], where 0.5 = center (50%)
 */
static inline void SVPWM_Calculate(float Valpha, float Vbeta,
                                   float *Ta, float *Tb, float *Tc)
{
    /* Determine sector */
    float Vref1 =  Vbeta;
    float Vref2 =  SVPWM_SQRT3 * 0.5f * Valpha + SVPWM_HALF * Vbeta;
    float Vref3 = -SVPWM_SQRT3 * 0.5f * Valpha + SVPWM_HALF * Vbeta;

    int sector = 0;
    if (Vref1 > 0) sector |= 1;
    if (Vref2 > 0) sector |= 2;
    if (Vref3 > 0) sector |= 4;

    float T1, T2, T0;

    switch (sector) {
        case 1:  /* Sector 1: 0-60°   */
            T1 =  Vref2 - Vref3;
            T2 =  Vref1;
            break;
        case 2:  /* Sector 3: 60-120° */
            T1 =  Vref1 + Vref3;
            T2 = -Vref2;
            break;
        case 3:  /* Sector 2: 120-180°*/
            T1 =  Vref2;
            T2 =  Vref1 - Vref3;
            break;
        case 4:  /* Sector 5: 180-240°*/
            T1 = -Vref1;
            T2 =  Vref2 + Vref3;
            break;
        case 5:  /* Sector 4: 240-300°*/
            T1 =  Vref3;
            T2 = -Vref1 - Vref2;
            break;
        default: /* Sector 6: 300-360°*/
            T1 = -Vref2 - Vref3;
            T2 =  Vref1;
            break;
    }

    /* Calculate duty cycles with zero-vector time distribution */
    T0 = 1.0f - T1 - T2;
    if (T0 < 0) {
        /* Over-modulation: scale down */
        float scale = 1.0f / (T1 + T2);
        T1 *= scale;
        T2 *= scale;
        T0 = 0.0f;
    }

    /* Map to three-phase duty cycles */
    switch (sector) {
        case 1:  *Ta = 0.5f * (1.0f + T1 + T2); *Tb = 0.5f * (1.0f - T1 + T2); *Tc = 0.5f * (1.0f - T1 - T2); break;
        case 2:  *Ta = 0.5f * (1.0f + T1);        *Tb = 0.5f * (1.0f - T1);        *Tc = 0.5f * (1.0f - T1 - 2.0f*T2); break;
        case 3:  *Ta = 0.5f * (1.0f - T2);        *Tb = 0.5f * (1.0f + T1 + T2); *Tc = 0.5f * (1.0f + T1 - T2); break;
        case 4:  *Ta = 0.5f * (1.0f - T1 - T2);   *Tb = 0.5f * (1.0f + T1 + T2); *Tc = 0.5f * (1.0f + T1); break;
        case 5:  *Ta = 0.5f * (1.0f - T1);        *Tb = 0.5f * (1.0f + T1);        *Tc = 0.5f * (1.0f + T1 + 2.0f*T2); break;
        default: *Ta = 0.5f * (1.0f + T2);        *Tb = 0.5f * (1.0f - T1 - T2); *Tc = 0.5f * (1.0f - T1 + T2); break;
    }

    /* Clamp to [0, 1] */
    if (*Ta > 1.0f) *Ta = 1.0f; else if (*Ta < 0.0f) *Ta = 0.0f;
    if (*Tb > 1.0f) *Tb = 1.0f; else if (*Tb < 0.0f) *Tb = 0.0f;
    if (*Tc > 1.0f) *Tc = 1.0f; else if (*Tc < 0.0f) *Tc = 0.0f;
}

#ifdef __cplusplus
}
#endif

#endif /* __SVPWM_H */
