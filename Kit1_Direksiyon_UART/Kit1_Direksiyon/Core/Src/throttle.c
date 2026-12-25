/**
 * @file    throttle.c
 * @brief   Gas pedal reading.
 *
 * TIM6 TRGO (1 kHz) starts one ADC conversion; DMA (circular) writes it into
 * s_adc_buf. The CPU only averages the buffer when it needs a value, so the
 * sampling itself costs no CPU time and has a fixed, jitter-free rate.
 */
#include "throttle.h"
#include "app_config.h"
#include <math.h>

static volatile uint16_t s_adc_buf[THR_ADC_SAMPLES];

/* ADC value -> resistance between wiper and GND (ohm), which is linear in pedal travel.
 * With B = that resistance, S = total and Rd = pull-down the divider gives
 *   v = B*Rd / (S*Rd + B*(S - B))   ->   v*B^2 + (Rd - v*S)*B - v*S*Rd = 0            */
static float Throttle_Linearize(float raw)
{
    const float total = THR_R_TOP + THR_R_POT + THR_R_BOTTOM;
    float v = raw / (float)THR_ADC_FULL_SCALE;

    if (v <= 0.0f)
    {
        return 0.0f;
    }
    float b = THR_R_PULLDOWN - (v * total);
    return (sqrtf((b * b) + (4.0f * v * v * total * THR_R_PULLDOWN)) - b) / (2.0f * v);
}

HAL_StatusTypeDef Throttle_Init(ADC_HandleTypeDef *hadc, TIM_HandleTypeDef *htim_trigger)
{
    /* F3 ADC must be calibrated while disabled, i.e. before starting it */
    if (HAL_ADCEx_Calibration_Start(hadc, ADC_SINGLE_ENDED) != HAL_OK)
    {
        return HAL_ERROR;
    }
    if (HAL_ADC_Start_DMA(hadc, (uint32_t *)s_adc_buf, THR_ADC_SAMPLES) != HAL_OK)
    {
        return HAL_ERROR;
    }
    return HAL_TIM_Base_Start(htim_trigger);   /* starts the 1 kHz conversion trigger */
}

void Throttle_Read(ThrottleData_t *out)
{
    uint32_t sum = 0U;
    for (uint32_t i = 0U; i < THR_ADC_SAMPLES; i++)
    {
        sum += s_adc_buf[i];
    }
    uint16_t raw = (uint16_t)(sum / THR_ADC_SAMPLES);

#if THR_INVERT
    raw = (uint16_t)(THR_ADC_FULL_SCALE - raw);
#endif

    /* Map [THR_RAW_MIN .. THR_RAW_MAX] -> [0 .. 1000]; below MIN acts as dead zone */
    float lo  = Throttle_Linearize((float)THR_RAW_MIN);
    float hi  = Throttle_Linearize((float)THR_RAW_MAX);
    float pos = (Throttle_Linearize((float)raw) - lo) / (hi - lo);
    if (pos < 0.0f) { pos = 0.0f; }
    if (pos > 1.0f) { pos = 1.0f; }

    out->raw      = raw;
    out->permille = (uint16_t)((pos * (float)THR_MAX_PERMILLE) + 0.5f);
}
