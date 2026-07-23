#pragma once

#include "main.h"

/* Motor-side encoder: 11 pulses per motor revolution. */
#define ENCODER_PULSE_PER_MOTOR_REV 11u
#define ENCODER_QUADRATURE_MULTIPLE 4u
#define ENCODER_GEAR_RATIO          21.3f

/** Derived: 44 encoder counts per motor revolution (before gearbox). */
#define ENCODER_COUNTS_PER_MOTOR_REV \
    (ENCODER_PULSE_PER_MOTOR_REV * ENCODER_QUADRATURE_MULTIPLE)

/**
 * @brief  Start encoder mode on a timer. Counter is reset to zero.
 *
 * @param  htim  Pointer to encoder timer handle (TIM1 - TIM4).
 */
void Encoder_Init(TIM_HandleTypeDef *htim);

/**
 * @brief  Read raw encoder counter value.
 *
 * @param  htim  Pointer to encoder timer handle.
 * @return Current 16-bit counter value as int32_t.
 */
int32_t Encoder_GetCount(TIM_HandleTypeDef *htim);

/**
 * @brief  Compute output-shaft RPM from encoder delta since last call.
 *
 * @param  htim        Pointer to encoder timer handle.
 * @param  last_count  Pointer to caller-owned last-count variable (updated in-place).
 * @param  last_tick   Pointer to caller-owned last-tick variable (updated in-place).
 * @param  direction   Encoder sign correction: 1 or -1.
 * @return Output-shaft RPM (motor RPM / gear ratio).
 *
 * @note   Call this at 100 Hz (or close to it) for stable results.
 *         The function computes delta counts * direction * 60000 / (CPR * dt_ms)
 *         then divides by gear ratio.
 */
float Encoder_GetRPM(TIM_HandleTypeDef *htim,
                     int16_t  *last_count,
                     uint32_t *last_tick,
                     int8_t    direction);
