#include "bsp_encoder.h"
#include "tim.h"

/**
 * @brief  Start encoder mode and reset counter.
 */
void Encoder_Init(TIM_HandleTypeDef *htim)
{
    HAL_TIM_Encoder_Start(htim, TIM_CHANNEL_ALL);
    __HAL_TIM_SET_COUNTER(htim, 0);
}

/**
 * @brief  Read raw counter value.
 */
int32_t Encoder_GetCount(TIM_HandleTypeDef *htim)
{
    return (int32_t)__HAL_TIM_GET_COUNTER(htim);
}

/**
 * @brief  Compute output-shaft RPM from the delta since the last call.
 *
 * Internally:
 *   motor_rpm = (delta_counts * dir * 60000) / (CPR * dt_ms)
 *   output_rpm = motor_rpm / gear_ratio
 *
 * CPR = ENCODER_PULSE_PER_MOTOR_REV * ENCODER_QUADRATURE_MULTIPLE = 44
 */
float Encoder_GetRPM(TIM_HandleTypeDef *htim,
                     int16_t  *last_count,
                     uint32_t *last_tick,
                     int8_t    direction)
{
    uint32_t now_tick = HAL_GetTick();
    uint32_t dt_ms    = now_tick - *last_tick;

    if (dt_ms == 0u)
    {
        return 0.0f;
    }

    int16_t now_count   = (int16_t)__HAL_TIM_GET_COUNTER(htim);
    int16_t delta_count = (int16_t)(now_count - *last_count);

    *last_count = now_count;
    *last_tick  = now_tick;

    float motor_rpm = ((float)delta_count * (float)direction * 60000.0f)
                      / ((float)ENCODER_COUNTS_PER_MOTOR_REV * (float)dt_ms);

    return motor_rpm / ENCODER_GEAR_RATIO;
}
