/**
 * @file adc_driver.h
 * @brief ADC driver for current and voltage sensing
 *
 * Supports:
 *   - Low-side current sensing (shunt resistors)
 *   - Bus voltage sensing (divider)
 *   - Temperature sensing (NTC)
 */
#ifndef __ADC_DRIVER_H
#define __ADC_DRIVER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ========================================
 * ADC Channel Definitions
 * ======================================== */
typedef enum {
    ADC_CH_I_A     = 0,  /* Phase A current */
    ADC_CH_I_B     = 1,  /* Phase B current */
    ADC_CH_I_C     = 2,  /* Phase C current (calculated) */
    ADC_CH_V_BUS   = 3,  /* Bus voltage */
    ADC_CH_TEMP_M  = 4,  /* Motor temperature (NTC) */
    ADC_CH_TEMP_D  = 5,  /* Driver temperature (NTC) */
    ADC_CH_COUNT   = 6,
} ADC_Channel_t;

typedef struct {
    uint16_t raw[ADC_CH_COUNT];      /* Raw ADC values */
    float    voltage[ADC_CH_COUNT];   /* Converted voltages */

    /* Current readings */
    float i_a;      /* Phase A current (A) */
    float i_b;      /* Phase B current (A) */
    float i_c;      /* Phase C current (A) */
    float i_offset_a;  /* Phase A offset (calibration) */
    float i_offset_b;  /* Phase B offset (calibration) */
    float i_offset_c;  /* Phase C offset (calibration) */

    /* Bus voltage */
    float v_bus;    /* Bus voltage (V) */
    float v_bus_filtered;  /* Filtered bus voltage */

    /* Temperature */
    float temp_motor;   /* Motor temp (C) */
    float temp_driver;  /* Driver temp (C) */

    /* Calibration state */
    bool calibrated;    /* Offset calibration done */
} ADC_State_t;

/**
 * @brief Initialize ADC peripherals and channels
 */
void ADC_Driver_Init(void);

/**
 * @brief Start ADC conversion (triggered by PWM timer)
 */
void ADC_Driver_StartConversion(void);

/**
 * @brief Read all ADC channels (call after conversion complete)
 */
void ADC_Driver_Read(ADC_State_t *state);

/**
 * @brief Calibrate current offsets (motor must be stationary)
 * Takes 1024 samples and averages
 */
void ADC_Driver_CalibrateOffsets(ADC_State_t *state);

/**
 * @brief Convert raw ADC value to current (A)
 */
float ADC_RawToCurrent(uint16_t raw, float offset, float gain);

/**
 * @brief Convert raw ADC value to voltage (V)
 */
float ADC_RawToVoltage(uint16_t raw);

/**
 * @brief Convert NTC resistance to temperature (C)
 * Uses Beta parameter model
 */
float ADC_NTCToTemperature(float resistance);

#ifdef __cplusplus
}
#endif

#endif /* __ADC_DRIVER_H */
