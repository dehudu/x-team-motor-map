/**
 * @file app_car.c
 * @brief RC car application - forward + reverse
 *
 * 遥控车特性：
 *   - 油门正 → 前进
 *   - 油门负 → 倒车（电机反转）
 *   - 中位死区 → 空挡/滑行
 *   - 无主动刹车，通过反转减速
 */
#include "app_car.h"
#include <math.h>
#include <string.h>

void AppCar_Init(AppCar_t *app, Motor_t *motor)
{
    memset(app, 0, sizeof(AppCar_t));
    app->motor = motor;
    app->deadzone = 0.05f;      /* 5% deadzone */
    app->ramp_rate_fwd = 2.0f;  /* Forward: 0→100% in 0.5s */
    app->ramp_rate_rev = 1.5f;  /* Reverse: slower for safety */
    app->max_reverse_speed = 0.5f; /* Max reverse = 50% of max forward */
    app->current_throttle = 0.0f;
}

void AppCar_Update(AppCar_t *app, float raw_throttle)
{
    /* Clamp to [-1, 1] */
    if (raw_throttle > 1.0f) raw_throttle = 1.0f;
    if (raw_throttle < -1.0f) raw_throttle = -1.0f;

    /* Apply deadzone */
    if (fabsf(raw_throttle) < app->deadzone) {
        raw_throttle = 0.0f;
    } else {
        /* Normalize outside deadzone */
        if (raw_throttle > 0.0f) {
            raw_throttle = (raw_throttle - app->deadzone) / (1.0f - app->deadzone);
        } else {
            raw_throttle = (raw_throttle + app->deadzone) / (1.0f - app->deadzone);
        }
    }

    /* Reverse speed limit */
    if (raw_throttle < -app->max_reverse_speed) {
        raw_throttle = -app->max_reverse_speed;
    }

    /* Forward→Reverse protection: brief neutral when changing direction */
    float dt = 1.0f / app->motor->config.foc_frequency;

    if (raw_throttle > 0.05f && app->current_throttle < -0.05f) {
        /* Forward command while reversing → go through neutral */
        if (app->current_throttle < 0.0f) {
            app->current_throttle += dt * app->ramp_rate_rev;
            if (app->current_throttle > 0.0f) app->current_throttle = 0.0f;
            Motor_SetThrottle(app->motor, app->current_throttle);
            return;
        }
    }

    if (raw_throttle < -0.05f && app->current_throttle > 0.05f) {
        /* Reverse command while going forward → go through neutral */
        if (app->current_throttle > 0.0f) {
            app->current_throttle -= dt * app->ramp_rate_fwd;
            if (app->current_throttle < 0.0f) app->current_throttle = 0.0f;
            Motor_SetThrottle(app->motor, app->current_throttle);
            return;
        }
    }

    /* Apply ramp */
    float diff = raw_throttle - app->current_throttle;
    float ramp = (raw_throttle >= 0.0f) ?
                 app->ramp_rate_fwd * dt :
                 app->ramp_rate_rev * dt;

    if (diff > ramp) diff = ramp;
    else if (diff < -ramp) diff = -ramp;

    app->current_throttle += diff;

    /* Track direction for protection */
    if (app->current_throttle > 0.05f) {
        app->last_fwd_tick = app->motor->foc_tick_count;
    }

    Motor_SetThrottle(app->motor, app->current_throttle);
}
