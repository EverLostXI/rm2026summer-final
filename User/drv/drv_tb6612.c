#include "drv_tb6612.h"
#include "bsp_pwm.h"
#include "tim.h"

/* --------------------------------------------------------------------------
 *  Internal helpers  (no motor index needed — operate on Motor_t *)
 * -------------------------------------------------------------------------- */
static void  TB6612_SetDirection(Motor_t *m, TB6612_Dir_t dir);
static void  TB6612_SetDuty(Motor_t *m, uint32_t duty);
static void  TB6612_Stop(Motor_t *m);
static float TB6612_AbsFloat(float value);

/* --------------------------------------------------------------------------
 *  TB6612_Init
 * -------------------------------------------------------------------------- */
void TB6612_Init(Motor_t *m)
{
    HAL_TIM_PWM_Start(&htim5, m->pwm_channel);
    TB6612_Stop(m);
}

/* --------------------------------------------------------------------------
 *  TB6612_SetDirection
 *
 *  Operates on the IN1 / IN2 GPIOs stored in m.
 * -------------------------------------------------------------------------- */
static void TB6612_SetDirection(Motor_t *m, TB6612_Dir_t dir)
{
    switch (dir)
    {
    case TB6612_DIR_FORWARD:
        HAL_GPIO_WritePin(m->in1_port, m->in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(m->in2_port, m->in2_pin, GPIO_PIN_RESET);
        break;

    case TB6612_DIR_REVERSE:
        HAL_GPIO_WritePin(m->in1_port, m->in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(m->in2_port, m->in2_pin, GPIO_PIN_SET);
        break;

    case TB6612_DIR_BRAKE:
        HAL_GPIO_WritePin(m->in1_port, m->in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(m->in2_port, m->in2_pin, GPIO_PIN_SET);
        break;

    case TB6612_DIR_STOP:
    default:
        HAL_GPIO_WritePin(m->in1_port, m->in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(m->in2_port, m->in2_pin, GPIO_PIN_RESET);
        break;
    }
}

/* --------------------------------------------------------------------------
 *  TB6612_SetDuty
 * -------------------------------------------------------------------------- */
static void TB6612_SetDuty(Motor_t *m, uint32_t duty)
{
    if (duty > TB6612_PWM_MAX_DUTY)
    {
        duty = TB6612_PWM_MAX_DUTY;
    }

    setPwmDuty(m->pwm_channel, duty);
}

/* --------------------------------------------------------------------------
 *  TB6612_Stop  (coast)
 * -------------------------------------------------------------------------- */
static void TB6612_Stop(Motor_t *m)
{
    TB6612_SetDuty(m, 0u);
    TB6612_SetDirection(m, TB6612_DIR_STOP);
}

/* --------------------------------------------------------------------------
 *  TB6612_AbsFloat
 * -------------------------------------------------------------------------- */
static float TB6612_AbsFloat(float value)
{
    return (value < 0.0f) ? (-value) : value;
}

/* --------------------------------------------------------------------------
 *  TB6612_SetRPM  --  set target speed (does NOT drive motor directly)
 * -------------------------------------------------------------------------- */
void TB6612_SetRPM(Motor_t *m, float rpm)
{
    if (rpm > TB6612_MAX_RPM)
    {
        rpm = TB6612_MAX_RPM;
    }
    else if (rpm < -TB6612_MAX_RPM)
    {
        rpm = -TB6612_MAX_RPM;
    }

    m->target_rpm = rpm;
}

/* --------------------------------------------------------------------------
 *  TB6612_SetControlOutput  --  PID output  ->  PWM duty + direction
 * -------------------------------------------------------------------------- */
void TB6612_SetControlOutput(Motor_t *m, float output)
{
    float    motor_output = output * TB6612_RPM_DIR;
    float    abs_output   = TB6612_AbsFloat(motor_output);
    uint32_t duty         = 0u;

    if (abs_output <= 0.0f)
    {
        TB6612_SetDuty(m, 0u);
        TB6612_SetDirection(m, TB6612_DIR_STOP);
        return;
    }

    if (abs_output > (float)TB6612_PWM_MAX_DUTY)
    {
        abs_output = (float)TB6612_PWM_MAX_DUTY;
    }

    duty = (uint32_t)abs_output;

    if (motor_output > 0.0f)
    {
        TB6612_SetDirection(m, TB6612_DIR_FORWARD);
    }
    else
    {
        TB6612_SetDirection(m, TB6612_DIR_REVERSE);
    }

    TB6612_SetDuty(m, duty);
}

/* --------------------------------------------------------------------------
 *  TB6612_GetTargetRPM
 * -------------------------------------------------------------------------- */
float TB6612_GetTargetRPM(Motor_t *m)
{
    return m->target_rpm;
}
