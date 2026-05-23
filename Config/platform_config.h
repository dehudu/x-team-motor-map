/**
 * @file platform_config.h
 * @brief Platform-wide configuration for X-TEAM Motor Map
 *
 * Edit these defines to match your hardware.
 */
#ifndef __PLATFORM_CONFIG_H
#define __PLATFORM_CONFIG_H

/* ========================================
 * MCU Selection
 * ======================================== */
#define MCU_FAMILY_STM32G4   1
#define MCU_FAMILY_STM32F4   2
#define MCU_FAMILY_STM32H7   3

/* Select your MCU family */
#ifndef MCU_FAMILY
#define MCU_FAMILY  MCU_FAMILY_STM32G4  /* Default: STM32G4 */
#endif

/* ========================================
 * Motor Electrical Limits
 * ======================================== */
#define MOTOR_VOLTAGE_MAX       300.0f   /* Maximum bus voltage (V) */
#define MOTOR_VOLTAGE_MIN       7.4f     /* Minimum bus voltage (V) */
#define MOTOR_CURRENT_MAX       330.0f   /* Maximum phase current (A) */

/* ========================================
 * PWM Configuration
 * ======================================== */
#define PWM_FREQUENCY_HZ        16000    /* PWM switching frequency (Hz) */
#define PWM_DEADTIME_NS         50       /* Deadtime between high/low side (ns) */
#define PWM_RESOLUTION_BITS     16       /* Timer resolution */

/* ========================================
 * FOC Configuration
 * ======================================== */
#define FOC_FREQUENCY_HZ        16000    /* FOC loop frequency (Hz) */
#define FOC_USE_FLOAT           1        /* Use float (1) or fixed-point (0) */

/* ========================================
 * ADC Configuration
 * ======================================== */
#define ADC_RESOLUTION_BITS     12       /* ADC resolution */
#define ADC_VREF                3.3f     /* ADC reference voltage */
#define ADC_CURRENT_GAIN        20.0f    /* Current sense amplifier gain */
#define ADC_CURRENT_SHUNT       0.001f   /* Shunt resistor value (Ohm) */
#define ADC_VOLTAGE_DIVIDER     0.02f    /* Voltage sensing divider ratio */

/* ========================================
 * Current Sense Configuration
 * ======================================== */
#define CURRENT_SENSE_LOW_SIDE  1        /* Low-side current sensing */
#define CURRENT_SENCe_HIGH_SIDE 0        /* High-side current sensing */

/* ========================================
 * Encoder Configuration
 * ======================================== */
#define ENCODER_SPI             1        /* SPI encoder (AS5047) */
#define ENCODER_I2C             2        /* I2C encoder (AS5600) */
#define ENCODER_ABI             3        /* AB incremental */
#define ENCODER_HALL            4        /* Hall sensors */

#ifndef ENCODER_TYPE
#define ENCODER_TYPE            ENCODER_SPI
#endif

/* ========================================
 * Communication
 * ======================================== */
#define COMM_PPM_ENABLE         1        /* PPM/PWM input */
#define COMM_SBUS_ENABLE        0        /* SBUS input */
#define COMM_CAN_ENABLE         0        /* CAN bus */
#define COMM_UART_ENABLE        1        /* UART debug/config */

/* ========================================
 * Application Mode
 * ======================================== */
#define APP_MODE_FORWARD_ONLY   0        /* 航模/船模/无人机 */
#define APP_MODE_FORWARD_REVERSE 1       /* 遥控车 */

#ifndef APP_DEFAULT_MODE
#define APP_DEFAULT_MODE        APP_MODE_FORWARD_ONLY
#endif

/* ========================================
 * Protection Thresholds
 * ======================================== */
#define PROTECTION_OVP          310.0f   /* Over-voltage (V) */
#define PROTECTION_UVP          7.0f     /* Under-voltage (V) */
#define PROTECTION_OCP          350.0f   /* Over-current (A) */
#define PROTECTION_OTP          100.0f   /* Over-temperature (C) */
#define PROTECTION_STALL_MS     500      /* Stall detection time (ms) */

/* ========================================
 * Debug
 * ======================================== */
#define DEBUG_ENABLE            0        /* Enable debug output */
#define DEBUG_UART              USART1   /* Debug UART peripheral */

/* ========================================
 * MCU-specific pin mappings
 * (Override these in your board header)
 * ======================================== */
#if MCU_FAMILY == MCU_FAMILY_STM32G4

/* STM32G474 default pin mapping */
#define PWM_TIM                 TIM1
#define PWM_CH_A_PIN            GPIO_PIN_8
#define PWM_CH_B_PIN            GPIO_PIN_9
#define PWM_CH_C_PIN            GPIO_PIN_10
#define PWM_GPIO_PORT           GPIOA
#define PWM_GPIO_CLK            __HAL_RCC_GPIOA_CLK_ENABLE()

#define ADC_I_A_PIN             GPIO_PIN_0
#define ADC_I_B_PIN             GPIO_PIN_1
#define ADC_V_BUS_PIN           GPIO_PIN_2
#define ADC_GPIO_PORT           GPIOA

#define ENCODER_SPI_INSTANCE    SPI2
#define ENCODER_CS_PIN          GPIO_PIN_12
#define ENCODER_GPIO_PORT       GPIOB

#define UART_DEBUG              USART1
#define UART_TX_PIN             GPIO_PIN_9
#define UART_RX_PIN             GPIO_PIN_10
#define UART_GPIO_PORT          GPIOA

#elif MCU_FAMILY == MCU_FAMILY_STM32F4

/* STM32F405 default pin mapping */
#define PWM_TIM                 TIM1
#define PWM_CH_A_PIN            GPIO_PIN_8
#define PWM_CH_B_PIN            GPIO_PIN_9
#define PWM_CH_C_PIN            GPIO_PIN_10
#define PWM_GPIO_PORT           GPIOA

#define ADC_I_A_PIN             GPIO_PIN_0
#define ADC_I_B_PIN             GPIO_PIN_1
#define ADC_V_BUS_PIN           GPIO_PIN_2
#define ADC_GPIO_PORT           GPIOA

#define UART_DEBUG              USART1

#endif

/* ========================================
 * Compiler helpers
 * ======================================== */
#ifndef __weak
#define __weak  __attribute__((weak))
#endif

#ifndef __packed
#define __packed  __attribute__((packed))
#endif

#endif /* __PLATFORM_CONFIG_H */
