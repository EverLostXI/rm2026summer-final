#pragma once

#include "main.h"

/**
 * @brief  Set PWM duty cycle on a specified TIM5 channel.
 *
 * @param  channel  TIM_CHANNEL_1 ~ TIM_CHANNEL_4 (Motor A ~ D)
 * @param  duty     Compare value, clamped to 0 - 4999
 */
void setPwmDuty(uint32_t channel, uint32_t duty);
