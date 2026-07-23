#include "bsp_pwm.h"
#include "tim.h"

#define PWM_MAX_DUTY 4999u

/**
 * @brief  Set PWM duty cycle on a specified TIM5 channel.
 *
 * @param  channel  TIM_CHANNEL_1 ~ TIM_CHANNEL_4
 * @param  duty     Compare value, clamped internally to 0 - 4999
 */
void setPwmDuty(uint32_t channel, uint32_t duty)
{
    if (duty > PWM_MAX_DUTY)
    {
        duty = PWM_MAX_DUTY;
    }

    __HAL_TIM_SET_COMPARE(&htim5, channel, duty);
}
