/**
 * @file adc_driver.c
 * @brief ADC driver implementation for STM32
 */
#include "adc_driver.h"
#include "platform_config.h"
#include <math.h>
#include <stdbool.h>

#ifndef M_PI_F
#define M_PI_F 3.14159265359f
#endif

#define ADC_MAX_VALUE       ((1 << ADC_RESOLUTION_BITS) - 1)
#define ADC_HALF_VREF       (ADC_VREF / 2.0f)
#define CURRENT_SENSE_FACTOR (ADC_VREF / (float)ADC_MAX_VALUE / ADC_CURRENT_GAIN / ADC_CURRENT_SHUNT)

/* NTC Beta model parameters (default: 10K, B=3950) */
#define NTC_R25        10000.0f
#define NTC_BETA       3950.0f
#define NTC_T25_KELVIN 298.15f

static float v_bus_filter_alpha = 0.05f;

__weak void ADC_Driver_Init(void)
{
    /* STM32 HAL initialization - override for your board */
    /* Example:
       __HAL_RCC_ADC12_CLK_ENABLE();
       hadc1.Instance = ADC1;
       hadc1.Init.Resolution = ADC_RESOLUTION_12B;
       HAL_ADC_Init(&hadc1);
       ...
    */
}

__weak void ADC_Driver_StartConversion(void)
{
    /* Trigger ADC via timer - override for your board */
    /* Example: HAL_ADC_Start(&hadc1); */
}

__weak void ADC_Driver_Read(ADC_State_t *state)
{
    /* Read ADC results - override for your board */
    /* Example:
       state->raw[ADC_CH_I_A] = HAL_ADC_GetValue(&hadc1);
       state->raw[ADC_CH_I_B] = HAL_ADC_GetValue(&hadc1);
       ...
    */
    /* Placeholder: assume raw values are filled by DMA */
    (void)state;
}

void ADC_Driver_CalibrateOffsets(ADC_State_t *state)
{
    uint32_t sum_a = 0, sum_b = 0;
    const uint32_t samples = 1024;

    for (uint32_t i = 0; i < samples; i++) {
        ADC_Driver_StartConversion();
        /* Wait for conversion - override for your board */
        ADC_Driver_Read(state);
        sum_a += state->raw[ADC_CH_I_A];
        sum_b += state->raw[ADC_CH_I_B];
    }

    state->i_offset_a = (float)sum_a / samples;
    state->i_offset_b = (float)sum_b / samples;
    state->i_offset_c = (state->i_offset_a + state->i_offset_b) * 0.5f;
    state->calibrated = true;
}

float ADC_RawToCurrent(uint16_t raw, float offset, float gain)
{
    float voltage = ((float)raw / (float)ADC_MAX_VALUE) * ADC_VREF;
    float offset_v = ((float)offset / (float)ADC_MAX_VALUE) * ADC_VREF;
    return (voltage - offset_v) / gain;
}

float ADC_RawToVoltage(uint16_t raw)
{
    float adc_voltage = ((float)raw / (float)ADC_MAX_VALUE) * ADC_VREF;
    return adc_voltage / ADC_VOLTAGE_DIVIDER;
}

float ADC_NTCToTemperature(float resistance)
{
    /* Beta parameter model: 1/T = 1/T0 + (1/B) * ln(R/R0) */
    float inv_t = 1.0f / NTC_T25_KELVIN + (1.0f / NTC_BETA) * logf(resistance / NTC_R25);
    return (1.0f / inv_t) - 273.15f;
}
