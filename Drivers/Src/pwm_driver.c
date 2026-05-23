/**
 * @file pwm_driver.c
 * @brief PWM driver implementation for STM32
 */
#include "pwm_driver.h"
#include "platform_config.h"

static PWM_State_t pwm_state = PWM_STATE_STOP;
static uint32_t pwm_max_count = 0;

__weak void PWM_Driver_Init(uint32_t frequency_hz, uint32_t deadtime_ns)
{
    /* STM32 HAL initialization - override for your board */
    /*
     * Example for STM32G4:
     *
     * // Timer 1: Advanced control timer, 3-phase PWM
     * TIM_HandleTypeDef htim1 = {0};
     * htim1.Instance = TIM1;
     * htim1.Init.Prescaler = 0;
     * htim1.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
     * htim1.Init.Period = (SystemCoreClock / frequency_hz) - 1;
     * htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
     * htim1.Init.RepetitionCounter = 1;  // Update every 2 PWM cycles
     * HAL_TIM_PWM_Init(&htim1);
     *
     * // Deadtime configuration
     * uint32_t deadtime_ticks = (deadtime_ns * SystemCoreClock) / 1000000000;
     *
     * // Channel configuration (complementary PWM)
     * TIM_OC_InitTypeDef oc_config = {0};
     * oc_config.OCMode = TIM_OCMODE_PWM1;
     * oc_config.Pulse = 0;
     * oc_config.OCPolarity = TIM_OCPOLARITY_HIGH;
     * oc_config.OCNPolarity = TIM_OCNPOLARITY_HIGH;
     * oc_config.OCFastMode = TIM_OCFAST_DISABLE;
     * oc_config.OCIdleState = TIM_OCIDLESTATE_RESET;
     * oc_config.OCNIdleState = TIM_OCNIDLESTATE_RESET;
     *
     * HAL_TIM_PWM_ConfigChannel(&htim1, &oc_config, TIM_CHANNEL_1);
     * HAL_TIM_PWM_ConfigChannel(&htim1, &oc_config, TIM_CHANNEL_2);
     * HAL_TIM_PWM_ConfigChannel(&htim1, &oc_config, TIM_CHANNEL_3);
     *
     * // Enable main output (MOE bit)
     * __HAL_TIM_ENABLE(&htim1);
     * HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
     * HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
     * HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
     * HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
     * HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
     * HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
     */

    pwm_max_count = 65535; /* Default 16-bit */
    pwm_state = PWM_STATE_STOP;
}

__weak void PWM_Driver_SetDuty(float duty_a, float duty_b, float duty_c)
{
    if (pwm_state != PWM_STATE_RUNNING) return;

    /* Clamp duty cycles */
    if (duty_a > 1.0f) duty_a = 1.0f; else if (duty_a < 0.0f) duty_a = 0.0f;
    if (duty_b > 1.0f) duty_b = 1.0f; else if (duty_b < 0.0f) duty_b = 0.0f;
    if (duty_c > 1.0f) duty_c = 1.0f; else if (duty_c < 0.0f) duty_c = 0.0f;

    uint32_t ccr_a = (uint32_t)(duty_a * (float)pwm_max_count);
    uint32_t ccr_b = (uint32_t)(duty_b * (float)pwm_max_count);
    uint32_t ccr_c = (uint32_t)(duty_c * (float)pwm_max_count);

    /* Override for your hardware */
    /* Example:
     * PWM_TIM->CCR1 = ccr_a;
     * PWM_TIM->CCR2 = ccr_b;
     * PWM_TIM->CCR3 = ccr_c;
     */
    (void)ccr_a; (void)ccr_b; (void)ccr_c;
}

__weak void PWM_Driver_SetState(PWM_State_t state)
{
    pwm_state = state;
    /* Override for your hardware */
}

__weak void PWM_Driver_Enable(void)
{
    pwm_state = PWM_STATE_RUNNING;
    /* Override: enable timer outputs */
}

__weak void PWM_Driver_Disable(void)
{
    pwm_state = PWM_STATE_STOP;
    /* Override: disable timer outputs, set all to low */
}

PWM_State_t PWM_Driver_GetState(void)
{
    return pwm_state;
}
