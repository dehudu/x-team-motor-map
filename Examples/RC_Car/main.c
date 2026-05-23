/**
 * @file main.c (RC Car Example)
 * @brief Example: ESC for RC car/truck
 *
 * Hardware: STM32G474 + DRV8353 + AS5047
 * Application: Forward + Reverse (电机反转实现倒退)
 * Input: PPM (1-2ms, center = neutral)
 *
 * This example shows how to use the X-TEAM Motor Map
 * for an RC car ESC with forward and reverse.
 */
#include "motor.h"
#include "app_car.h"
#include "platform_config.h"
#include "adc_driver.h"
#include "pwm_driver.h"

/* ========================================
 * Motor configuration
 * ======================================== */
static Motor_t motor;
static AppCar_t app;

static const MotorConfig_t motor_config = {
    /* Electrical limits - e.g., 4S LiPo */
    .voltage_max       = 16.8f,   /* 4S LiPo max */
    .voltage_min       = 12.0f,   /* 4S LiPo cutoff (3.0V/cell) */
    .current_max       = 120.0f,  /* 120A max */
    .phase_resistance  = 0.008f,  /* Low resistance for high current */
    .phase_inductance  = 0.000015f,

    /* Motor: e.g., Hobbywing XR10 4300KV */
    .pole_pairs        = 4,
    .kv_rating         = 4300,
    .max_rpm           = 50000,   /* High KV racing motor */

    /* Control */
    .pwm_frequency     = 20000,   /* 20kHz PWM (above audible range) */
    .foc_frequency     = 20000,
    .control_mode      = CTRL_MODE_FOC_CURRENT,
    .sensor_type       = SENSOR_ENCODER,
    .app_mode          = APP_MODE_FORWARD_REVERSE,

    /* PID gains - Current loop */
    .pid_iq_kp         = 0.8f,
    .pid_iq_ki         = 800.0f,
    .pid_id_kp         = 0.8f,
    .pid_id_ki         = 800.0f,

    /* PID gains - Velocity */
    .pid_vel_kp        = 0.02f,
    .pid_vel_ki        = 0.2f,
    .pid_vel_kd        = 0.0f,

    /* PID gains - Position */
    .pid_pos_kp        = 2.0f,
    .pid_pos_ki        = 0.0f,

    /* RC car specific */
    .deadzone_pct      = 0.05f,   /* 5% center deadzone */

    /* Protection */
    .ovp_threshold     = 17.5f,
    .uvp_threshold     = 12.0f,
    .ocp_threshold     = 150.0f,
    .otp_threshold     = 100.0f,
    .stall_current     = 80.0f,
    .stall_time_ms     = 300,

    .enable_field_weakening = false,
    .max_field_weakening_current = 0.0f,
};

/* ========================================
 * PPM Input for RC car
 * 1000us = full reverse
 * 1500us = neutral (deadzone)
 * 2000us = full forward
 * ======================================== */
__weak float PPM_ReadThrottleCar(void)
{
    /* Override for your hardware */
    /* uint32_t pulse_us = TIM_GetCapture(); */
    /* float normalized = (float)(pulse_us - 1500) / 500.0f; */
    /* return normalized; */
    return 0.0f;
}

/* ========================================
 * FOC Timer Interrupt
 * ======================================== */
void FOC_Timer_IRQHandler_Car(void)
{
    ADC_Driver_StartConversion();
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

    /* Calibrate current offsets */
    /* ADC_Driver_CalibrateOffsets(&adc_state); */

    /* Initialize motor */
    Motor_Init(&motor, &motor_config);

    /* Initialize RC car application */
    AppCar_Init(&app, &motor);
    AppCar_SetDeadzone(&app, 0.05f);  /* 5% deadzone */

    /* Align rotor */
    Motor_AlignRotor(&motor);
    /* HAL_Delay(1000); */

    /* Enable PWM */
    PWM_Driver_Enable();

    /* Main loop */
    while (1) {
        /* Read PPM throttle (-1.0 to 1.0) */
        float throttle = PPM_ReadThrottleCar();

        /* Update RC car application */
        AppCar_Update(&app, throttle);

        /* Check for faults */
        if (Motor_HasFault(&motor)) {
            const char *fault = Motor_GetFaultString(motor.fault_flags);
            (void)fault;

            if (Protection_IsCritical(/* prot */ false)) {
                Motor_EmergencyStop(&motor);
            }
        }

        /* Optional: UART debug output */
        /* printf("RPM: %.0f | I: %.1fA | V: %.1fV | Throttle: %.2f\n", */
        /*        Motor_GetRPM(&motor), */
        /*        sqrtf(motor.i_d*motor.i_d + motor.i_q*motor.i_q), */
        /*        motor.v_bus, */
        /*        throttle); */
    }
}
