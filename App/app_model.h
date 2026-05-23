/**
 * @file app_model.h
 * @brief Application layer: RC plane/boat/drone (forward only, no brake)
 *
 * Characteristics:
 *   - Throttle 0~100% → forward
 *   - No reverse (propeller can't reverse)
 *   - No active brake (coast when throttle = 0)
 *   - Soft start ramp (prevent current spikes)
 */
#ifndef __APP_MODEL_H
#define __APP_MODEL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "motor.h"

typedef struct {
    Motor_t *motor;

    /* Throttle ramp */
    float ramp_rate;         /**< Throttle ramp rate per second (e.g., 2.0 = 0→100% in 0.5s) */
    float current_throttle;  /**< Current ramped throttle */

    /* Battery protection */
    float lvc_per_cell;      /**< Low-voltage cutoff per cell (e.g., 3.0V for LiPo) */
    uint8_t cell_count;      /**< Battery cell count (e.g., 4 for 4S) */
} AppModel_t;

/**
 * @brief Initialize RC model application
 */
void AppModel_Init(AppModel_t *app, Motor_t *motor);

/**
 * @brief Update loop (call every FOC cycle or from main loop)
 * @param raw_throttle Raw input from PPM/SBUS (0.0 to 1.0)
 */
void AppModel_Update(AppModel_t *app, float raw_throttle);

/**
 * @brief Set ramp rate (0→100% time in seconds)
 */
static inline void AppModel_SetRampTime(AppModel_t *app, float seconds)
{
    app->ramp_rate = 1.0f / seconds;
}

/**
 * @brief Set battery low-voltage cutoff
 * @param vpc Volts per cell
 * @param cells Number of cells
 */
static inline void AppModel_SetLVC(AppModel_t *app, float vpc, uint8_t cells)
{
    app->lvc_per_cell = vpc;
    app->cell_count = cells;
}

/**
 * @brief Check if LVC triggered
 */
bool AppModel_IsLVC(const AppModel_t *app);

#ifdef __cplusplus
}
#endif

#endif /* __APP_MODEL_H */
