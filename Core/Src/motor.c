/**
 * @file motor.c
 * @brief FOC motor control engine implementation
 *
 * Main FOC loop:
 *   1. Read currents → Clarke → Park → PID → InvPark → SVPWM → PWM
 *
 * Supports:
 *   - FORWARD_ONLY:  航模/船模/无人机 (油门 0~100%, 无反转)
 *   - FORWARD_REVERSE: 遥控车 (前进 + 倒车 via 反转)
 */
#include "motor.h"
#include "clarke_park.h"
#include "svpwm.h"
#include <string.h>
#include <math.h>

#ifndef M_PI_F
#define M_PI_F 3.14159265359f
#endif

/* Alignment parameters */
#define ALIGN_CURRENT    2.0f    /* Alignment current (A) */
#define ALIGN_TIME_MS    1000    /* Alignment duration (ms) */
#define ALIGN_ANGLE      0.0f    /* Alignment electrical angle */

/* Throttle filter */
#define THROTTLE_FILTER_ALPHA  0.3f

/* Deadzone for RC car mode */
#define DEFAULT_DEADZONE  0.05f

/* Forward declarations */
static void Motor_RunCurrentLoop(Motor_t *motor);
static void Motor_RunVelocityLoop(Motor_t *motor);
static void Motor_ApplyPWM(Motor_t *motor);
static float Motor_MapThrottle(Motor_t *motor, float raw);

/* ============================================
 * Initialization
 * ============================================ */
void Motor_Init(Motor_t *motor, const MotorConfig_t *config)
{
    memset(motor, 0, sizeof(Motor_t));
    memcpy(&motor->config, config, sizeof(MotorConfig_t));

    motor->state = MOTOR_STATE_IDLE;
    motor->fault_flags = FAULT_NONE;

    /* Set default deadzone */
    if (motor->config.deadzone_pct <= 0.0f)
        motor->config.deadzone_pct = DEFAULT_DEADZONE;

    /* Initialize PID controllers */
    /* Current loop - Iq (torque) */
    PID_Init(&motor->pid_iq,
             motor->config.pid_iq_kp, motor->config.pid_iq_ki, 0.0f,
             -1.0f, 1.0f);

    /* Current loop - Id (flux) */
    PID_Init(&motor->pid_id,
             motor->config.pid_id_kp, motor->config.pid_id_ki, 0.0f,
             -1.0f, 1.0f);

    /* Velocity loop */
    PID_Init(&motor->pid_vel,
             motor->config.pid_vel_kp, motor->config.pid_vel_ki, motor->config.pid_vel_kd,
             -1.0f, 1.0f);

    /* Position loop */
    PID_Init(&motor->pid_pos,
             motor->config.pid_pos_kp, motor->config.pid_pos_ki, 0.0f,
             -motor->config.max_rpm * 0.1f, motor->config.max_rpm * 0.1f);

    /* Initialize PLL estimator */
    PLL_Init(&motor->pll, 1000.0f, 30000.0f);
}

/* ============================================
 * Main FOC Loop
 * Call this from a timer interrupt at foc_frequency
 * ============================================ */
void Motor_RunFOC(Motor_t *motor)
{
    if (Motor_HasFault(motor)) {
        motor->state = MOTOR_STATE_FAULT;
        motor->duty_a = 0.5f;  /* All phases off (50% = centered) */
        motor->duty_b = 0.5f;
        motor->duty_c = 0.5f;
        Motor_ApplyPWM(motor);
        return;
    }

    motor->foc_tick_count++;

    /* Protection check */
    Motor_CheckProtection(motor);
    if (Motor_HasFault(motor)) return;

    /* Map throttle to target */
    motor->throttle_filtered = THROTTLE_FILTER_ALPHA * motor->throttle_input
                             + (1.0f - THROTTLE_FILTER_ALPHA) * motor->throttle_filtered;

    switch (motor->config.control_mode) {
        case CTRL_MODE_FOC_CURRENT:
            Motor_RunCurrentLoop(motor);
            break;

        case CTRL_MODE_FOC_VELOCITY:
            Motor_RunVelocityLoop(motor);
            break;

        case CTRL_MODE_FOC_POSITION:
            /* Position → Velocity → Current cascade */
            Motor_RunVelocityLoop(motor);
            break;

        default:
            /* Open-loop voltage mode */
            motor->v_q = motor->throttle_filtered;
            motor->v_d = 0.0f;
            break;
    }

    /* Inverse Park: dq → alpha-beta */
    Inv_Park_Transform(motor->v_d, motor->v_q,
                       &motor->v_alpha, &motor->v_beta,
                       motor->electrical_angle);

    /* SVPWM: alpha-beta → duty cycles */
    SVPWM_Calculate(motor->v_alpha, motor->v_beta,
                    &motor->duty_a, &motor->duty_b, &motor->duty_c);

    /* Apply PWM */
    Motor_ApplyPWM(motor);

    /* Update PLL (sensorless) */
    if (motor->config.sensor_type == SENSOR_NONE) {
        float dt = 1.0f / motor->config.foc_frequency;
        PLL_Update(&motor->pll, motor->v_alpha, motor->v_beta,
                   motor->i_q, motor->i_d, dt);
        motor->electrical_angle = PLL_GetAngle(&motor->pll);
        motor->electrical_speed = PLL_GetSpeed(&motor->pll);
    }

    /* Calculate RPM */
    motor->mechanical_speed = motor->electrical_speed / motor->config.pole_pairs;
    motor->rpm = motor->mechanical_speed * 60.0f / (2.0f * M_PI_F);
    motor->mechanical_angle = motor->electrical_angle / motor->config.pole_pairs;
}

/* ============================================
 * Current Loop (Inner Loop)
 * ============================================ */
static void Motor_RunCurrentLoop(Motor_t *motor)
{
    /* 1. Clarke transform: Ia, Ib → Ialpha, Ibeta */
    Clarke_Transform(motor->i_a, motor->i_b,
                     &motor->i_alpha, &motor->i_beta);

    /* 2. Park transform: Ialpha, Ibeta → Id, Iq */
    Park_Transform(motor->i_alpha, motor->i_beta,
                   &motor->i_d, &motor->i_q,
                   motor->electrical_angle);

    /* 3. Target currents from throttle */
    float target_iq = motor->throttle_filtered * motor->config.current_max;
    float target_id = motor->config.enable_field_weakening ?
                      motor->config.max_field_weakening_current : 0.0f;

    /* For FORWARD_ONLY mode, clamp to positive only */
    if (motor->config.app_mode == APP_MODE_FORWARD_ONLY && target_iq < 0.0f)
        target_iq = 0.0f;

    /* 4. PID control - Iq (torque) */
    float iq_error = target_iq - motor->i_q;
    float dt = 1.0f / motor->config.foc_frequency;
    motor->v_q = PID_Compute(&motor->pid_iq, iq_error, dt);

    /* 5. PID control - Id (flux) */
    float id_error = target_id - motor->i_d;
    motor->v_d = PID_Compute(&motor->pid_id, id_error, dt);

    /* 6. Normalize voltages to [0, 1] for SVPWM */
    float v_bus = motor->v_bus > 0.0f ? motor->v_bus : motor->config.voltage_max;
    float v_max = v_bus * 0.577f;  /* 1/sqrt(3) for max linear modulation */
    if (v_max > 0.0f) {
        motor->v_q /= v_max;
        motor->v_d /= v_max;
    }

    /* Clamp */
    if (motor->v_q > 1.0f) motor->v_q = 1.0f;
    if (motor->v_q < -1.0f) motor->v_q = -1.0f;
    if (motor->v_d > 1.0f) motor->v_d = 1.0f;
    if (motor->v_d < -1.0f) motor->v_d = -1.0f;
}

/* ============================================
 * Velocity Loop (Outer Loop)
 * ============================================ */
static void Motor_RunVelocityLoop(Motor_t *motor)
{
    /* Run current loop first */
    Motor_RunCurrentLoop(motor);

    /* Velocity PID output adjusts Iq target */
    float target_vel = motor->throttle_filtered * motor->config.max_rpm * (2.0f * M_PI_F / 60.0f);

    /* FORWARD_ONLY: no negative velocity */
    if (motor->config.app_mode == APP_MODE_FORWARD_ONLY && target_vel < 0.0f)
        target_vel = 0.0f;

    float vel_error = target_vel - motor->mechanical_speed;
    float dt = 1.0f / motor->config.foc_frequency;

    /* Velocity PID output is the Iq reference */
    float iq_ref = PID_Compute(&motor->pid_vel, vel_error, dt);

    /* Clamp Iq reference to max current */
    if (iq_ref > motor->config.current_max) iq_ref = motor->config.current_max;
    if (iq_ref < -motor->config.current_max) iq_ref = -motor->config.current_max;

    /* Override the Iq from current loop with velocity loop output */
    motor->v_q = iq_ref / motor->config.current_max;
}

/* ============================================
 * Throttle Mapping (Application Layer)
 * ============================================ */
static float Motor_MapThrottle(Motor_t *motor, float raw)
{
    if (motor->config.app_mode == APP_MODE_FORWARD_ONLY) {
        /* 航模/船模/无人机: 只有前进，无反转 */
        if (raw < 0.0f) raw = 0.0f;
        if (raw > 1.0f) raw = 1.0f;
        return raw;
    }

    /* 遥控车: 前进 + 倒车 */
    float dz = motor->config.deadzone_pct;

    if (raw > -dz && raw < dz) {
        return 0.0f;  /* Deadzone → neutral */
    } else if (raw >= dz) {
        /* Forward: map [dz, 1.0] → [0.0, 1.0] */
        return (raw - dz) / (1.0f - dz);
    } else {
        /* Reverse: map [-1.0, -dz] → [-1.0, 0.0] */
        return (raw + dz) / (1.0f - dz);
    }
}

void Motor_SetThrottle(Motor_t *motor, float throttle)
{
    motor->throttle_input = Motor_MapThrottle(motor, throttle);

    if (motor->state == MOTOR_STATE_IDLE && motor->throttle_input != 0.0f) {
        motor->state = MOTOR_STATE_RUNNING;
    }

    if (motor->throttle_input == 0.0f && motor->state == MOTOR_STATE_RUNNING) {
        /* Check if coasting or braking based on mode */
        if (motor->config.app_mode == APP_MODE_FORWARD_REVERSE && motor->throttle_filtered > 0.05f) {
            /* In RC car mode, small negative throttle = brake via reverse */
        }
    }
}

void Motor_SetVelocity(Motor_t *motor, float vel_rad_s)
{
    float normalized = vel_rad_s / (motor->config.max_rpm * 2.0f * M_PI_F / 60.0f);
    Motor_SetThrottle(motor, normalized);
}

void Motor_SetPosition(Motor_t *motor, float pos_rad)
{
    /* Position loop: error → velocity → current */
    float pos_error = pos_rad - motor->mechanical_angle;
    float vel_target = PID_Compute(&motor->pid_pos, pos_error, 0.001f);
    Motor_SetVelocity(motor, vel_target);
}

void Motor_SetMode(Motor_t *motor, ControlMode_t mode)
{
    PID_Reset(&motor->pid_iq);
    PID_Reset(&motor->pid_id);
    PID_Reset(&motor->pid_vel);
    PID_Reset(&motor->pid_pos);
    motor->config.control_mode = mode;
}

void Motor_Stop(Motor_t *motor, bool hard_stop)
{
    if (hard_stop) {
        motor->duty_a = 0.5f;
        motor->duty_b = 0.5f;
        motor->duty_c = 0.5f;
        Motor_ApplyPWM(motor);
    }
    motor->throttle_input = 0.0f;
    motor->throttle_filtered = 0.0f;
    PID_Reset(&motor->pid_iq);
    PID_Reset(&motor->pid_id);
    PID_Reset(&motor->pid_vel);
    motor->state = MOTOR_STATE_IDLE;
}

void Motor_EmergencyStop(Motor_t *motor)
{
    motor->duty_a = 0.5f;
    motor->duty_b = 0.5f;
    motor->duty_c = 0.5f;
    Motor_ApplyPWM(motor);
    motor->throttle_input = 0.0f;
    motor->throttle_filtered = 0.0f;
    PID_Reset(&motor->pid_iq);
    PID_Reset(&motor->pid_id);
    PID_Reset(&motor->pid_vel);
    PID_Reset(&motor->pid_pos);
    PLL_Reset(&motor->pll);
    motor->fault_flags = FAULT_NONE;
    motor->state = MOTOR_STATE_IDLE;
}

void Motor_AlignRotor(Motor_t *motor)
{
    motor->state = MOTOR_STATE_ALIGNING;
    motor->v_d = ALIGN_CURRENT / motor->config.current_max;
    motor->v_q = 0.0f;
    motor->electrical_angle = ALIGN_ANGLE;

    /* Apply alignment voltage */
    Inv_Park_Transform(motor->v_d, motor->v_q,
                       &motor->v_alpha, &motor->v_beta,
                       motor->electrical_angle);
    SVPWM_Calculate(motor->v_alpha, motor->v_beta,
                    &motor->duty_a, &motor->duty_b, &motor->duty_c);
    Motor_ApplyPWM(motor);
}

/* ============================================
 * PWM Apply (Hardware abstraction)
 * Override this function for your specific hardware
 * ============================================ */
__weak void Motor_ApplyPWM(Motor_t *motor)
{
    /* This should be implemented in pwm_driver.c */
    /* Example: set timer compare registers */
    /* TIM1->CCR1 = (uint32_t)(motor->duty_a * TIM1->ARR); */
    /* TIM1->CCR2 = (uint32_t)(motor->duty_b * TIM1->ARR); */
    /* TIM1->CCR3 = (uint32_t)(motor->duty_c * TIM1->ARR); */
    (void)motor;
}

/* ============================================
 * Protection
 * ============================================ */
void Motor_CheckProtection(Motor_t *motor)
{
    /* Over-voltage */
    if (motor->v_bus > motor->config.ovp_threshold) {
        motor->fault_flags |= FAULT_OVER_VOLTAGE;
    }

    /* Under-voltage */
    if (motor->v_bus > 0.0f && motor->v_bus < motor->config.uvp_threshold) {
        motor->fault_flags |= FAULT_UNDER_VOLTAGE;
    }

    /* Over-current */
    float i_mag = sqrtf(motor->i_d * motor->i_d + motor->i_q * motor->i_q);
    if (i_mag > motor->config.ocp_threshold) {
        motor->fault_flags |= FAULT_OVER_CURRENT;
    }

    /* Over-temperature */
    if (motor->temp_motor > motor->config.otp_threshold) {
        motor->fault_flags |= FAULT_OVER_TEMP;
    }

    /* Stall detection: high current but low speed for extended time */
    if (i_mag > motor->config.stall_current &&
        fabsf(motor->rpm) < 100.0f) {
        if (motor->stall_start_tick == 0) {
            motor->stall_start_tick = motor->foc_tick_count;
        }
        uint32_t stall_duration = (motor->foc_tick_count - motor->stall_start_tick) /
                                  (motor->config.foc_frequency / 1000);
        if (stall_duration > motor->config.stall_time_ms) {
            motor->fault_flags |= FAULT_STALL;
        }
    } else {
        motor->stall_start_tick = 0;
    }
}

void Motor_ClearFaults(Motor_t *motor)
{
    motor->fault_flags = FAULT_NONE;
    motor->stall_start_tick = 0;
}

const char* Motor_GetFaultString(uint8_t flags)
{
    if (flags & FAULT_OVER_VOLTAGE)   return "OVER_VOLTAGE";
    if (flags & FAULT_UNDER_VOLTAGE)  return "UNDER_VOLTAGE";
    if (flags & FAULT_OVER_CURRENT)   return "OVER_CURRENT";
    if (flags & FAULT_OVER_TEMP)      return "OVER_TEMP";
    if (flags & FAULT_STALL)          return "STALL";
    if (flags & FAULT_ENCODER_ERROR)  return "ENCODER_ERROR";
    if (flags & FAULT_HARDWARE)       return "HARDWARE_FAULT";
    return "NO_FAULT";
}
