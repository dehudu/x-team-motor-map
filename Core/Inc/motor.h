/**
 * @file motor.h
 * @brief Main motor abstraction layer - FOC control engine
 *
 * This is the top-level interface for the FOC motor control platform.
 * Supports both sensor-based (encoder/hall) and sensorless (PLL) modes.
 *
 * Application modes:
 *   - FORWARD_ONLY:  RC plane/boat/drone (forward throttle only)
 *   - FORWARD_REVERSE: RC car (forward + reverse for backing up)
 */
#ifndef __MOTOR_H
#define __MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "pid.h"
#include "pll_estimator.h"

/* ========================================
 * Application Mode
 * ======================================== */
typedef enum {
    APP_MODE_FORWARD_ONLY   = 0,  /**< 航模/船模/无人机: 前进无刹车 */
    APP_MODE_FORWARD_REVERSE = 1, /**< 遥控车: 前进+倒车 */
} AppMode_t;

/* ========================================
 * Control Mode
 * ======================================== */
typedef enum {
    CTRL_MODE_VOLTAGE_OPENLOOP = 0, /**< Voltage open-loop (startup/alignment) */
    CTRL_MODE_VELOCITY_OPENLOOP,    /**< Velocity open-loop */
    CTRL_MODE_FOC_VOLTAGE,          /**< FOC with voltage control */
    CTRL_MODE_FOC_CURRENT,          /**< FOC with current control (Iq) */
    CTRL_MODE_FOC_VELOCITY,         /**< FOC velocity closed-loop */
    CTRL_MODE_FOC_POSITION,         /**< FOC position closed-loop */
} ControlMode_t;

/* ========================================
 * Sensor Type
 * ======================================== */
typedef enum {
    SENSOR_NONE      = 0,  /**< Sensorless (PLL) */
    SENSOR_HALL      = 1,  /**< Hall effect sensors */
    SENSOR_ENCODER   = 2,  /**< Magnetic encoder (AS5047/AS5600) */
    SENSOR_ABI       = 3,  /**< AB incremental encoder */
} SensorType_t;

/* ========================================
 * Motor State
 * ======================================== */
typedef enum {
    MOTOR_STATE_IDLE      = 0,
    MOTOR_STATE_ALIGNING  = 1,  /**< Rotor alignment */
    MOTOR_STATE_RUNNING   = 2,
    MOTOR_STATE_BRAKING   = 3,
    MOTOR_STATE_FAULT     = 4,
} MotorState_t;

/* ========================================
 * Fault Flags
 * ======================================== */
typedef enum {
    FAULT_NONE            = 0x00,
    FAULT_OVER_VOLTAGE    = 0x01,
    FAULT_UNDER_VOLTAGE   = 0x02,
    FAULT_OVER_CURRENT    = 0x04,
    FAULT_OVER_TEMP       = 0x08,
    FAULT_STALL           = 0x10,
    FAULT_ENCODER_ERROR   = 0x20,
    FAULT_HARDWARE        = 0x80,
} FaultFlag_t;

/* ========================================
 * Motor Configuration
 * ======================================== */
typedef struct {
    /* Electrical parameters */
    float voltage_max;         /**< Maximum bus voltage (V), e.g. 300.0 */
    float voltage_min;         /**< Minimum bus voltage (V), e.g. 7.4 */
    float current_max;         /**< Maximum phase current (A), e.g. 100.0 */
    float phase_resistance;    /**< Phase-to-phase resistance (Ohm) */
    float phase_inductance;    /**< Phase inductance (H) */

    /* Motor parameters */
    uint8_t pole_pairs;        /**< Number of pole pairs */
    uint16_t kv_rating;        /**< KV rating (RPM/V, no-load) */
    uint16_t max_rpm;          /**< Maximum RPM */

    /* Control parameters */
    float pwm_frequency;       /**< PWM frequency (Hz), e.g. 16000 */
    float foc_frequency;       /**< FOC loop frequency (Hz), e.g. 16000 */
    ControlMode_t control_mode; /**< Default control mode */
    SensorType_t sensor_type;  /**< Position sensor type */

    /* Application mode */
    AppMode_t app_mode;        /**< FORWARD_ONLY or FORWARD_REVERSE */

    /* PID gains - Current loop (Iq) */
    float pid_iq_kp;
    float pid_iq_ki;

    /* PID gains - Current loop (Id) */
    float pid_id_kp;
    float pid_id_ki;

    /* PID gains - Velocity loop */
    float pid_vel_kp;
    float pid_vel_ki;
    float pid_vel_kd;

    /* PID gains - Position loop (optional) */
    float pid_pos_kp;
    float pid_pos_ki;

    /* RC car specific */
    float deadzone_pct;        /**< Deadzone percentage (0.0-0.1, default 0.05 = 5%) */

    /* Protection thresholds */
    float ovp_threshold;       /**< Over-voltage protection (V) */
    float uvp_threshold;       /**< Under-voltage protection (V) */
    float ocp_threshold;       /**< Over-current protection (A) */
    float otp_threshold;       /**< Over-temperature protection (C) */
    float stall_current;       /**< Stall detection current (A) */
    float stall_time_ms;       /**< Stall detection time (ms) */

    /* Weak field weakening */
    bool enable_field_weakening; /**< Enable field weakening for high speed */
    float max_field_weakening_current; /**< Max Id for field weakening (A) */
} MotorConfig_t;

/* ========================================
 * Motor Handle
 * ======================================== */
typedef struct MotorHandle {
    MotorConfig_t config;
    MotorState_t state;
    uint8_t fault_flags;

    /* Electrical measurements */
    float v_bus;               /**< Bus voltage (V) */
    float i_a, i_b, i_c;       /**< Phase currents (A) */
    float i_alpha, i_beta;     /**< Stationary frame currents */
    float i_d, i_q;            /**< Rotating frame currents */
    float temp_motor;          /**< Motor temperature (C) */

    /* FOC variables */
    float v_alpha, v_beta;     /**< Stationary frame voltages */
    float v_d, v_q;            /**< Rotating frame voltages */
    float electrical_angle;    /**< Electrical angle (rad) */
    float mechanical_angle;    /**< Mechanical angle (rad) */
    float electrical_speed;    /**< Electrical speed (rad/s) */
    float mechanical_speed;    /**< Mechanical speed (rad/s) */
    float rpm;                 /**< Speed in RPM */

    /* PWM outputs */
    float duty_a, duty_b, duty_c; /**< Phase duty cycles (0-1) */

    /* PID controllers */
    PID_t pid_iq;
    PID_t pid_id;
    PID_t pid_vel;
    PID_t pid_pos;

    /* PLL estimator (sensorless) */
    PLL_Estimator_t pll;

    /* Throttle input */
    float throttle_input;      /**< Normalized throttle (-1.0 to 1.0) */
    float throttle_filtered;   /**< Filtered throttle */

    /* Timing */
    uint32_t foc_tick_count;   /**< FOC loop counter */
    uint32_t stall_start_tick; /**< Stall detection start time */

    /* Encoder/sensor data */
    float raw_sensor_angle;    /**< Raw sensor angle (rad) */
    int32_t encoder_offset;    /**< Encoder zero offset */
} Motor_t;

/* ========================================
 * Public API
 * ======================================== */

/**
 * @brief Initialize motor with configuration
 */
void Motor_Init(Motor_t *motor, const MotorConfig_t *config);

/**
 * @brief Run one FOC iteration (call at foc_frequency)
 * 
 * This is the main loop function that should be called from
 * a timer interrupt at the FOC frequency (e.g., 16kHz).
 *
 * Steps:
 *   1. Read phase currents (ADC)
 *   2. Read position (encoder or PLL estimate)
 *   3. Clarke transform
 *   4. Park transform
 *   5. PID current control (Id, Iq)
 *   6. Inverse Park transform
 *   7. SVPWM calculation
 *   8. Update PWM duty cycles
 *   9. Check protections
 */
void Motor_RunFOC(Motor_t *motor);

/**
 * @brief Set throttle input (-1.0 to 1.0)
 * 
 * For FORWARD_ONLY mode:
 *   0.0 ~ 1.0 → forward (0% to 100%)
 *   < 0.0 → treated as 0.0 (no reverse)
 *
 * For FORWARD_REVERSE mode:
 *   0.0 ~ 1.0 → forward (0% to 100%)
 *  -1.0 ~ 0.0 → reverse (0% to 100% reverse)
 *   -deadzone ~ +deadzone → neutral (coast)
 */
void Motor_SetThrottle(Motor_t *motor, float throttle);

/**
 * @brief Set target velocity (rad/s)
 */
void Motor_SetVelocity(Motor_t *motor, float vel_rad_s);

/**
 * @brief Set target position (rad)
 */
void Motor_SetPosition(Motor_t *motor, float pos_rad);

/**
 * @brief Set control mode
 */
void Motor_SetMode(Motor_t *motor, ControlMode_t mode);

/**
 * @brief Stop motor (ramp down or hard stop)
 */
void Motor_Stop(Motor_t *motor, bool hard_stop);

/**
 * @brief Emergency stop (immediate, clears faults)
 */
void Motor_EmergencyStop(Motor_t *motor);

/**
 * @brief Align rotor (inject current to find zero position)
 */
void Motor_AlignRotor(Motor_t *motor);

/**
 * @brief Check and update protection flags
 */
void Motor_CheckProtection(Motor_t *motor);

/**
 * @brief Clear fault flags (after fault condition resolved)
 */
void Motor_ClearFaults(Motor_t *motor);

/**
 * @brief Get fault description string
 */
const char* Motor_GetFaultString(uint8_t fault_flags);

/* ========================================
 * Inline Helpers
 * ======================================== */

static inline bool Motor_HasFault(const Motor_t *motor) {
    return motor->fault_flags != FAULT_NONE;
}

static inline MotorState_t Motor_GetState(const Motor_t *motor) {
    return motor->state;
}

static inline float Motor_GetRPM(const Motor_t *motor) {
    return motor->rpm;
}

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H */
