/**
 * @file pid.c
 * @brief PID controller implementation with anti-windup
 */
#include "pid.h"
#include <math.h>

void PID_Init(PID_t *pid, float kp, float ki, float kd,
              float out_min, float out_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->output_min = out_min;
    pid->output_max = out_max;
    pid->integrator_min = out_min / ki; /* safe bounds */
    pid->integrator_max = out_max / ki;
    pid->integrator = 0.0f;
    pid->prev_error = 0.0f;
    pid->output = 0.0f;
    pid->enabled = false;
}

void PID_Reset(PID_t *pid)
{
    pid->integrator = 0.0f;
    pid->prev_error = 0.0f;
    pid->output = 0.0f;
}

void PID_Enable(PID_t *pid)  { pid->enabled = true;  }
void PID_Disable(PID_t *pid) { pid->enabled = false; pid->output = 0.0f; }

float PID_Compute(PID_t *pid, float error, float dt)
{
    if (!pid->enabled || dt <= 0.0f) {
        return 0.0f;
    }

    /* Proportional term */
    float p_term = pid->kp * error;

    /* Integral term with anti-windup (clamping) */
    pid->integrator += error * dt;
    if (pid->integrator > pid->integrator_max)
        pid->integrator = pid->integrator_max;
    else if (pid->integrator < pid->integrator_min)
        pid->integrator = pid->integrator_min;
    float i_term = pid->ki * pid->integrator;

    /* Derivative term (on error, not on measurement) */
    float d_term = pid->kd * (error - pid->prev_error) / dt;
    pid->prev_error = error;

    /* Sum and limit */
    pid->output = p_term + i_term + d_term;
    if (pid->output > pid->output_max)
        pid->output = pid->output_max;
    else if (pid->output < pid->output_min)
        pid->output = pid->output_min;

    return pid->output;
}

float PID_ComputeFF(PID_t *pid, float error, float ff, float dt)
{
    return PID_Compute(pid, error, dt) + ff;
}
