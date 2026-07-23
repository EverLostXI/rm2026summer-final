#pragma once

#include "main.h"
#include "dsp/controller_functions.h"

/* --------------------------------------------------------------------------
 *  TB6612 / motor constants
 * -------------------------------------------------------------------------- */
#define TB6612_PWM_MAX_DUTY 4999u
#define TB6612_MAX_RPM      282.0f
#define TB6612_RPM_DIR      1.0f

/* --------------------------------------------------------------------------
 *  Direction enum
 * -------------------------------------------------------------------------- */
typedef enum
{
    TB6612_DIR_STOP = 0,
    TB6612_DIR_FORWARD,
    TB6612_DIR_REVERSE,
    TB6612_DIR_BRAKE
} TB6612_Dir_t;

/* --------------------------------------------------------------------------
 *  Motor descriptor
 *
 *  One instance per physical motor.  Holds all hardware references and
 *  run-time state so that every driver / BSP / PID function can work
 *  through a single pointer.
 * -------------------------------------------------------------------------- */
typedef struct
{
    /* ---- hardware identity (set once at init, never modified) ---- */
    uint8_t          index;          /* 0-A, 1-B, 2-C, 3-D               */
    uint32_t         pwm_channel;    /* TIM_CHANNEL_1 .. TIM_CHANNEL_4    */
    GPIO_TypeDef    *in1_port;       /* TB6612 IN1 GPIO port              */
    uint16_t         in1_pin;        /* TB6612 IN1 GPIO pin               */
    GPIO_TypeDef    *in2_port;       /* TB6612 IN2 GPIO port              */
    uint16_t         in2_pin;        /* TB6612 IN2 GPIO pin               */
    TIM_HandleTypeDef *enc_tim;      /* encoder timer (TIM1 ~ TIM4)       */
    int8_t           enc_direction;  /* sign correction: 1 or -1          */

    /* ---- encoder run-time state ---- */
    int16_t          enc_last_count;
    uint32_t         enc_last_tick;

    /* ---- control set-point & feedback ---- */
    float            target_rpm;
    float            measured_rpm;

    /* ---- PID state ---- */
    arm_pid_instance_f32 pid;
    float            last_target_rpm;  /* for direction-change detection  */
} Motor_t;

/* --------------------------------------------------------------------------
 *  Public API  --  every function takes a Motor_t * as first argument
 * -------------------------------------------------------------------------- */
void  TB6612_Init(Motor_t *m);
void  TB6612_SetRPM(Motor_t *m, float rpm);
void  TB6612_SetControlOutput(Motor_t *m, float output);
float TB6612_GetTargetRPM(Motor_t *m);
