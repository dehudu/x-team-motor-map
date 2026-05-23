/**
 * @file main.c (RC Model Example)
 * @brief Example: ESC for RC plane/boat/drone
 *
 * Hardware: STM32G474 + DRV8353 + AS5047
 * Application: Forward only (no reverse, no brake)
 * Input: PPM (1-2ms)
 *
 * This example shows how to use the X-TEAM Motor Map
 * for a typical RC ESC application.
 */
#include "motor.h"
#include "app_model.h"
#include "platform_config.h"
#include "adc_driver.h"
#include "pwm_driver.h"

/* ========================================
 * Motor configuration - adjust for your motor
 * ======================================== */
static Motor_t motor;
static AppModel_t app;

static const MotorConfig_t motor_config = {
    /* Electrical limits */
    .voltage_max       = 25.2f,   /* 6S LiPo max */
    .voltage_min       = 18.0f,   /* 6S LiPo cutoff (3.0V/cell) */
    .current_max       = 80.0f,   /* 80A max */
    .phase_resistance  = 0.015f,  /* Phase-to-phase resistance */
    .phase_inductance  = 0.00002f, /* 20uH */

    /* Motor: e.g., T-Motor MN5006 KV340 */
    .pole_pairs        = 7,
    .kv_rating         = 340,
    .max_rpm           = 8500,    /* KV * Vmax = 340 * 25.2 ≈ 8500 */

    /* Control */
    .pwm_frequency     = 16000,   /* 16kHz PWM */
    .foc_frequency     = 16000,   /* 16kHz FOC loop */
    .control_mode      = CTRL_MODE_FOC_CURRENT,
    .sensor_type       = SENSOR_ENCODER,  /* AS5047 */
    .app_mode          = APP_MODE_FORWARD_ONLY,

    /* PID gains - Current loop */
    .pid_iq_kp         = 0.5f,
    .pid_iq_ki         = 500.0f,
    .pid_id_kp         = 0.5f,
    .pid_id_ki         = 500.0f,

    /* PID gains - Velocity */
    .pid_vel_kp        = 0.01f,
    .pid_vel_ki        = 0.1f,
    .pid_vel_kd        = 0.0f,

    /* PID gains - Position */
    .pid_pos_kp        = 1.0f,
    .pid_pos_ki        = 0.0f,

    /* Protection */
    .ovp_threshold     = 26.0f,
    .uvp_threshold     = 18.0f,
    .ocp_threshold     = 100.0f,
    .otp_threshold     = 100.0f,
    .stall_current     = 60.0f,
    .stall_time_ms     = 500,

    .deadzone_pct      = 0.0f,    /* Not used in FORWARD_ONLY */
    .enable_field_weakening = false,
    .max_field_weakening_current = 0.0f,
};

/* ========================================
 * PPM Input (1-2ms pulse)
 * ======================================== */
__weak float PPM_ReadThrottle(void)
{
    /* Override for your hardware */
    /* Example: read input capture timer value */
    /* 1000us = 0%, 2000us = 100% */
    /* uint32_t pulse_us = TIM_GetCapture(); */
    /* return (float)(pulse_us - 1000) / 1000.0f; */
    return 0.0f;
}

/* ========================================
 * FOC Timer Interrupt (16kHz)
 * ======================================== */
void FOC_Timer_IRQHandler(void)
{
    /* Clear interrupt flag */
    /* __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE); */

    /* 1. Read ADC (currents + voltage) */
    ADC_Driver_StartConversion();
    /* Wait for conversion or use DMA */

    /* 2. Run FOC */
    Motor_RunFOC(&motor);
}

/* ========================================
 * Main
 * ======================================== */
int main(void)
{
    /* HAL and system initialization */
    /* HAL_Init(); */
    /* SystemClock_Config(); */

    /* Initialize drivers */
    ADC_Driver_Init();
    PWM_Driver_Init(motor_config.pwm_frequency, 50);

    /* Calibrate current offsets (motor stationary) */
    /* ADC_Driver_CalibrateOffsets(&adc_state); */

    /* Initialize motor */
    Motor_Init(&motor, &motor_config);

    /* Initialize application */
    AppModel_Init(&app, &motor);
    AppModel_SetRampTime(&app, 0.5f);    /* 0→100% in 0.5s */
    AppModel_SetLVC(&app, 3.0f, 6);      /* 6S LiPo, 3.0V/cell cutoff */

    /* Align rotor */
    Motor_AlignRotor(&motor);
    /* Wait for alignment (1 second) */
    /* HAL_Delay(1000); */

    /* Enable PWM */
    PWM_Driver_Enable();

    /* Main loop */
    while (1) {
        /* Read PPM throttle */
        float throttle = PPM_ReadThrottle();

        /* Update application */
        AppModel_Update(&app, throttle);

        /* Check for faults */
        if (Motor_HasFault(&motor)) {
            const char *fault = Motor_GetFaultString(motor.fault_flags);
            /* Handle fault: LED blink, UART message, etc. */
            (void)fault;

            if (Protection_IsCritical(/* prot */ false)) {
                Motor_EmergencyStop(&motor);
            }
        }
    }
}
