/**
 * @file clarke_park.h
 * @brief Clarke and Park transforms for FOC
 *
 * Clarke: 3-phase (a,b,c) → 2-phase stationary (alpha, beta)
 * Park:   2-phase stationary (alpha, beta) → rotating (d, q)
 */
#ifndef __CLARKE_PARK_H
#define __CLARKE_PARK_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/**
 * @brief Clarke transform: Ia, Ib, Ic → Ialpha, Ibeta
 * Uses: Ialpha = Ia
 *       Ibeta  = (Ia + 2*Ib) / sqrt(3)
 * Note: Ia + Ib + Ic = 0 assumed
 */
static inline void Clarke_Transform(float Ia, float Ib,
                                    float *Ialpha, float *Ibeta)
{
    *Ialpha = Ia;
    *Ibeta  = (Ia + 2.0f * Ib) * 0.57735026919f; /* 1/sqrt(3) */
}

/**
 * @brief Park transform: Ialpha, Ibeta → Id, Iq
 * @param angle Electrical angle in radians
 */
static inline void Park_Transform(float Ialpha, float Ibeta,
                                  float *Id, float *Iq, float angle)
{
    float sin_a = __sinf(angle);
    float cos_a = __cosf(angle);
    *Id =  cos_a * Ialpha + sin_a * Ibeta;
    *Iq = -sin_a * Ialpha + cos_a * Ibeta;
}

/**
 * @brief Inverse Park transform: Vd, Vq → Valpha, Vbeta
 */
static inline void Inv_Park_Transform(float Vd, float Vq,
                                      float *Valpha, float *Vbeta, float angle)
{
    float sin_a = __sinf(angle);
    float cos_a = __cosf(angle);
    *Valpha = cos_a * Vd - sin_a * Vq;
    *Vbeta  = sin_a * Vd + cos_a * Vq;
}

#ifdef __cplusplus
}
#endif

#endif /* __CLARKE_PARK_H */
