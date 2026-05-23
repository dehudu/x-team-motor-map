/**
 * @file app_model.c
 * @brief RC model (plane/boat/drone) application - forward only
 */
#include "app_model.h"
#include "platform_config.h"
#include <math.h>
#include <string.h>

void AppModel_Init(AppModel_t *app, Motor_t *motor)
{
    memset(app, 0, sizeof(AppModel_t));
    app->motor = motor;
    app->ramp_rate = 2.0f;  /* 0→100% in 0.5s */
    app->current_throttle = 0.0f;
    app->lvc_per_cell = 3.0f;
    app->cell_count = 4;
}

void AppModel_Update(AppModel_t *app, float raw_throttle)
{
    /* Clamp to [0, 1] - no reverse for model applications */
    if (raw_throttle < 0.0f) raw_throttle = 0.0f;
    if (raw_throttle > 1.0f) raw_throttle = 1.0f;

    /* Apply ramp (soft start) */
    float dt = 1.0f / app->motor->config.foc_frequency;
    float diff = raw_throttle - app->current_throttle;

    if (diff > 0.0f) {
        /* Increasing throttle - ramp up */
        float ramp = app->ramp_rate * dt;
        if (diff > ramp) diff = ramp;
    } else {
        /* Decreasing throttle - ramp down (can be faster) */
        float ramp = app->ramp_rate * 2.0f * dt;
        if (diff < -ramp) diff = -ramp;
    }

    app->current_throttle += diff;

    /* Low-voltage cutoff check */
    if (AppModel_IsLVC(app)) {
        /* Gradually reduce throttle to prevent sudden loss of power */
        if (app->current_throttle > 0.5f) {
            app->current_throttle = 0.5f;
        }
    }

    /* Apply to motor */
    Motor_SetThrottle(app->motor, app->current_throttle);
}

bool AppModel_IsLVC(const AppModel_t *app)
{
    float lvc_total = app->lvc_per_cell * app->cell_count;
    return app->motor->v_bus < lvc_total && app->motor->v_bus > 0.1f;
}
