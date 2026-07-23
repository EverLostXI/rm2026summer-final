#include "app_task.h"
#include "bsp_encoder.h"
#include "bsp_pwm.h"
#include "bsp_uart.h"
#include "drv_tb6612.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

/* --------------------------------------------------------------------------
 *  Constants
 * -------------------------------------------------------------------------- */
#define SPEED_CONTROL_HZ               100.0f
#define SPEED_SAMPLE_QUEUE_LENGTH      1u
#define SPEED_SAMPLE_TASK_STACK_WORDS  256u
#define SPEED_PID_TASK_STACK_WORDS     256u
#define SPEED_SAMPLE_TASK_PRIORITY     (tskIDLE_PRIORITY + 3u)
#define SPEED_PID_TASK_PRIORITY        (tskIDLE_PRIORITY + 2u)

#define SPEED_PID_KP                   50.0f
#define SPEED_PID_KI                   45.0f
#define SPEED_PID_KD                   0.0f
#define SPEED_PID_OUTPUT_LIMIT         ((float)TB6612_PWM_MAX_DUTY)

#define NUM_MOTORS                     4u

#define PI_F                           3.14159265358979323846f

/* Converts robot angular velocity (deg/s) to wheel RPM contribution.
 * Depends on wheelbase geometry:  FACTOR = (R * gear_ratio) / (6 * r_wheel)
 * where R = distance from robot centre to wheel, r_wheel = wheel radius.
 * Start small (e.g. 0.05f) and increase until rotation rate feels right.
 */
#define CHASSIS_ROTATION_FACTOR         0.05f

/* ---- Remote-control protocol ---- */
#define REMOTE_PACKET_SIZE             8u
#define REMOTE_PACKET_SYNC             0xAAu
#define REMOTE_CMD_QUEUE_LENGTH        1u         /* keep only the latest command  */
#define REMOTE_TASK_STACK_WORDS        256u
#define REMOTE_TASK_PRIORITY           (tskIDLE_PRIORITY + 1u)
#define REMOTE_WATCHDOG_MS             500u       /* stop motors if no cmd within  */
#define REMOTE_MAX_SPEED_WEB           1000u      /* web-joystick raw max          */
#define REMOTE_MAX_OMEGA_DPS           720        /* angular-rate joystick range   */

/* --------------------------------------------------------------------------
 *  Types
 * -------------------------------------------------------------------------- */
typedef struct
{
    float target_rpm;
    float measured_rpm;
} SpeedSample_t;

typedef struct
{
    uint16_t angle;   /* 0 – 360  deg                              */
    uint16_t speed;   /* 0 – 1000  (web raw, scaled → RPM later)   */
    int16_t  omega;   /* °/s,  signed  (CW positive)               */
} RemoteCommand_t;

/* --------------------------------------------------------------------------
 *  Static motor pool
 *
 *  Hardware identity fields are compile-time initialised; run-time state
 *  (encoder deltas, PID state, target / measured RPM) is zero-initialised
 *  by virtue of static storage duration.
 * -------------------------------------------------------------------------- */
static Motor_t motors[NUM_MOTORS] = {
    {
        /* Motor A */
        .index         = 0,
        .pwm_channel   = TIM_CHANNEL_1,
        .in1_port      = AIN1_GPIO_Port,
        .in1_pin       = AIN1_Pin,
        .in2_port      = AIN2_GPIO_Port,
        .in2_pin       = AIN2_Pin,
        .enc_tim       = &htim1,
        .enc_direction = -1,
    },
    {
        /* Motor B */
        .index         = 1,
        .pwm_channel   = TIM_CHANNEL_2,
        .in1_port      = BIN1_GPIO_Port,
        .in1_pin       = BIN1_Pin,
        .in2_port      = BIN2_GPIO_Port,
        .in2_pin       = BIN2_Pin,
        .enc_tim       = &htim2,
        .enc_direction = 1,
    },
    {
        /* Motor C */
        .index         = 2,
        .pwm_channel   = TIM_CHANNEL_3,
        .in1_port      = CIN1_GPIO_Port,
        .in1_pin       = CIN1_Pin,
        .in2_port      = CIN2_GPIO_Port,
        .in2_pin       = CIN2_Pin,
        .enc_tim       = &htim3,
        .enc_direction = -1,
    },
    {
        /* Motor D */
        .index         = 3,
        .pwm_channel   = TIM_CHANNEL_4,
        .in1_port      = DIN1_GPIO_Port,
        .in1_pin       = DIN1_Pin,
        .in2_port      = DIN2_GPIO_Port,
        .in2_pin       = DIN2_Pin,
        .enc_tim       = &htim4,
        .enc_direction = -1,
    },
};

/* --------------------------------------------------------------------------
 *  RTOS primitives
 * -------------------------------------------------------------------------- */
static SemaphoreHandle_t speed_tick_sem = NULL;
static QueueHandle_t     pid_queues[NUM_MOTORS];
static QueueHandle_t     remote_cmd_queue = NULL;

/* --------------------------------------------------------------------------
 *  Task prototypes
 * -------------------------------------------------------------------------- */
static void SpeedSampleTask(void *argument);
static void SpeedPidTask(void *argument);
static void RemoteTask(void *argument);
static float App_ClampFloat(float value, float min_value, float max_value);

/* --------------------------------------------------------------------------
 *  App_FREERTOS_Init
 * -------------------------------------------------------------------------- */
void App_FREERTOS_Init(void)
{
    speed_tick_sem = xSemaphoreCreateBinary();

    for (uint8_t i = 0u; i < NUM_MOTORS; i++)
    {
        motors[i].pid.Kp = SPEED_PID_KP;
        motors[i].pid.Ki = SPEED_PID_KI / SPEED_CONTROL_HZ;
        motors[i].pid.Kd = SPEED_PID_KD * SPEED_CONTROL_HZ;
        arm_pid_init_f32(&motors[i].pid, 1);

        pid_queues[i] = xQueueCreate(SPEED_SAMPLE_QUEUE_LENGTH,
                                     sizeof(SpeedSample_t));
    }

    xTaskCreate(SpeedSampleTask,
                "spd_samp",
                SPEED_SAMPLE_TASK_STACK_WORDS,
                NULL,
                SPEED_SAMPLE_TASK_PRIORITY,
                NULL);

    static const char *pid_task_names[] = {
        "spd_p0", "spd_p1", "spd_p2", "spd_p3"
    };

    for (uint8_t i = 0u; i < NUM_MOTORS; i++)
    {
        xTaskCreate(SpeedPidTask,
                    pid_task_names[i],
                    SPEED_PID_TASK_STACK_WORDS,
                    &motors[i],
                    SPEED_PID_TASK_PRIORITY,
                    NULL);
    }

    remote_cmd_queue = xQueueCreate(REMOTE_CMD_QUEUE_LENGTH,
                                      sizeof(RemoteCommand_t));

    xTaskCreate(RemoteTask,
                "remote",
                REMOTE_TASK_STACK_WORDS,
                NULL,
                REMOTE_TASK_PRIORITY,
                NULL);
}

/* --------------------------------------------------------------------------
 *  App_Timer100HzISR
 * -------------------------------------------------------------------------- */
void App_Timer100HzISR(void)
{
    BaseType_t higher_priority_task_woken = pdFALSE;

    if ((speed_tick_sem != NULL)
        && (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING))
    {
        xSemaphoreGiveFromISR(speed_tick_sem, &higher_priority_task_woken);
        portYIELD_FROM_ISR(higher_priority_task_woken);
    }
}

/* --------------------------------------------------------------------------
 *  SpeedSampleTask  (producer — single instance)
 *
 *  Triggers on the 100 Hz semaphore.
 *    1. Reads all four encoder RPMs.
 *    2. Writes a SpeedSample_t to each motor's dedicated queue.
 *    3. Sends an 8-byte telemetry frame for Motor A only (debug).
 * -------------------------------------------------------------------------- */
static void SpeedSampleTask(void *argument)
{
    (void)argument;

    for (;;)
    {
        if (xSemaphoreTake(speed_tick_sem, portMAX_DELAY) != pdTRUE)
        {
            continue;
        }

        for (uint8_t i = 0u; i < NUM_MOTORS; i++)
        {
            Motor_t *m = &motors[i];

            m->measured_rpm = Encoder_GetRPM(m->enc_tim,
                                             &m->enc_last_count,
                                             &m->enc_last_tick,
                                             m->enc_direction);

            SpeedSample_t sample;
            sample.target_rpm   = m->target_rpm;
            sample.measured_rpm = m->measured_rpm;

            xQueueOverwrite(pid_queues[i], &sample);
        }

        /* Telemetry: Motor A only — 8 bytes, 2× float LE */
        uint8_t telemetry[8];
        memcpy(&telemetry[0], &motors[0].measured_rpm,
               sizeof(motors[0].measured_rpm));
        memcpy(&telemetry[4], &motors[0].target_rpm,
               sizeof(motors[0].target_rpm));
        (void)UART_SendData(telemetry, sizeof(telemetry));
    }
}

/* --------------------------------------------------------------------------
 *  SpeedPidTask  (consumer — 4 instances)
 *
 *  Each instance receives a Motor_t * via the task argument.
 *  Blocks on its own queue, runs PID, drives the motor.
 * -------------------------------------------------------------------------- */
static void SpeedPidTask(void *argument)
{
    Motor_t *m = (Motor_t *)argument;

    for (;;)
    {
        SpeedSample_t sample;

        if (xQueueReceive(pid_queues[m->index], &sample,
                          portMAX_DELAY) != pdTRUE)
        {
            continue;
        }

        float error;
        float output;

        /* Direction reversal — reset PID to clear integral wind-up */
        if (((m->last_target_rpm > 0.0f) && (sample.target_rpm < 0.0f))
            || ((m->last_target_rpm < 0.0f) && (sample.target_rpm > 0.0f)))
        {
            arm_pid_reset_f32(&m->pid);
        }

        m->last_target_rpm = sample.target_rpm;
        error  = sample.target_rpm - sample.measured_rpm;
        output = arm_pid_f32(&m->pid, error);
        output = App_ClampFloat(output,
                                -SPEED_PID_OUTPUT_LIMIT,
                                 SPEED_PID_OUTPUT_LIMIT);

        TB6612_SetControlOutput(m, output);
    }
}

/* --------------------------------------------------------------------------
 *  App_ClampFloat
 * -------------------------------------------------------------------------- */
static float App_ClampFloat(float value, float min_value, float max_value)
{
    if (value > max_value) { return max_value; }
    if (value < min_value) { return min_value; }
    return value;
}

/* --------------------------------------------------------------------------
 *  User_init  (called before RTOS starts)
 * -------------------------------------------------------------------------- */
void User_init(void)
{
    Encoder_Init(&htim1);
    Encoder_Init(&htim2);
    Encoder_Init(&htim3);
    Encoder_Init(&htim4);

    TB6612_Init(&motors[0]);
    TB6612_Init(&motors[1]);
    TB6612_Init(&motors[2]);
    TB6612_Init(&motors[3]);

    UART_Init();
}

/* --------------------------------------------------------------------------
 *  app_startMotor  —  init all motors to stop (kept for testing convenience)
 * -------------------------------------------------------------------------- */
void app_startMotor(void)
{
    chassis_move(0.0f, 0.0f, 0.0f);
    // TB6612_SetRPM(&motors[0], 100.0f);
    // TB6612_SetRPM(&motors[1], 100.0f);
    // TB6612_SetRPM(&motors[2], 100.0f);
    // TB6612_SetRPM(&motors[3], 100.0f);
}

/* --------------------------------------------------------------------------
 *  chassis_move  --  mecanum omnidirectional control (translation + rotation)
 *
 *  @param  angle_deg        0 = forward, clockwise to 360 (deg)
 *  @param  speed_rpm        desired translation speed (output-shaft RPM)
 *  @param  angular_vel_dps  robot spin rate (deg/s), CW > 0, CCW < 0
 *
 *  Motor sign correction (from wiring):
 *    forward →  A(-)  B(-)  C(+)  D(+)
 *
 *  Rotation contribution at each wheel is scaled from deg/s to RPM
 *  by CHASSIS_ROTATION_FACTOR (tune per physical wheelbase).
 * -------------------------------------------------------------------------- */
void chassis_move(float angle_deg, float speed_rpm, float angular_vel_dps)
{
    float rad = angle_deg * (PI_F / 180.0f);
    float Vy  = speed_rpm * cosf(rad);   /* forward component */
    float Vx  = speed_rpm * sinf(rad);   /* right   component */

    /* Rotation contribution (RPM-equivalent) — CW positive per user convention */
    float omega = angular_vel_dps * CHASSIS_ROTATION_FACTOR;

    /* Mecanum inverse kinematics — full translation + rotation     */
    /* Layout:  B(front-left)  A(front-right)                      */
    /*          C(rear-left)   D(rear-right)                       */
    float wa = Vy + Vx + omega;   /* A: front-right */
    float wb = Vy - Vx - omega;   /* B: front-left  */
    float wc = Vy - Vx + omega;   /* C: rear-left   */
    float wd = Vy + Vx - omega;   /* D: rear-right  */

    /* Scale down proportionally if any wheel exceeds max RPM */
    float max_wheel = fabsf(wa);
    if (fabsf(wb) > max_wheel) max_wheel = fabsf(wb);
    if (fabsf(wc) > max_wheel) max_wheel = fabsf(wc);
    if (fabsf(wd) > max_wheel) max_wheel = fabsf(wd);

    if (max_wheel > TB6612_MAX_RPM)
    {
        float scale = TB6612_MAX_RPM / max_wheel;
        wa *= scale;
        wb *= scale;
        wc *= scale;
        wd *= scale;
    }

    /* Apply per-motor sign correction */
    TB6612_SetRPM(&motors[0], -wa);   /* A: neg in forward */
    TB6612_SetRPM(&motors[1], -wb);   /* B: neg in forward */
    TB6612_SetRPM(&motors[2],  wc);   /* C: pos in forward */
    TB6612_SetRPM(&motors[3],  wd);   /* D: pos in forward */
}

/* --------------------------------------------------------------------------
 *  DemoTask  —  omnidirectional movement showcase
 *
 *  Sequence:  Square → Circle (CW) → Reverse circle (CCW, 2× speed)
 *  All motions are translation-only; the robot body does not rotate.
 * -------------------------------------------------------------------------- */
static void DemoTask(void *argument)
{
    (void)argument;

    /* Give the operator 5 s to put the robot down and step back */
    vTaskDelay(pdMS_TO_TICKS(5000));

    const float    square_speed = 80.0f;
    const float    circle_speed = 80.0f;
    const float    step_deg     = 5.0f;
    const TickType_t step_tick  = pdMS_TO_TICKS(25);   /* 5°/25ms → 1.8s/circle */
    float angle;

    /* ---- Phase 1: Square (keep heading, slide 4 sides) ---- */
    chassis_move(0.0f,   square_speed, 0.0f);   /* forward  */
    vTaskDelay(pdMS_TO_TICKS(1000));
    chassis_move(90.0f,  square_speed, 0.0f);   /* right    */
    vTaskDelay(pdMS_TO_TICKS(1000));
    chassis_move(180.0f, square_speed, 0.0f);   /* backward */
    vTaskDelay(pdMS_TO_TICKS(1000));
    chassis_move(270.0f, square_speed, 0.0f);   /* left     */
    vTaskDelay(pdMS_TO_TICKS(1000));

    /* Short pause between shapes */
    chassis_move(0.0f, 0.0f, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(300));

    /* ---- Phase 2: Circle (CW, angle sweeps 0°→360°) ---- */
    for (angle = 0.0f; angle < 360.0f; angle += step_deg)
    {
        chassis_move(angle, circle_speed, 0.0f);
        vTaskDelay(step_tick);
    }

    /* ---- Phase 3: Reverse circle (CCW, 2× speed, 2× angular rate → same size) ---- */
    for (angle = 360.0f; angle > 0.0f; angle -= step_deg * 2.0f)
    {
        chassis_move(angle, circle_speed * 2.0f, 0.0f);
        vTaskDelay(step_tick);
    }

    /* All done — coast to stop */
    chassis_move(0.0f, 0.0f, 0.0f);
    vTaskDelete(NULL);
}

/* --------------------------------------------------------------------------
 *  UART_RxCallback  —  override the __weak default in bsp_uart.c
 *
 *  Called from HAL_UARTEx_RxEventCallback (ISR context) for every
 *  idle-terminated DMA burst.  Runs a tiny state machine that hunts for
 *  0xAA-sync'ed 8-byte packets, validates XOR checksums, and pushes
 *  valid RemoteCommand_t frames onto remote_cmd_queue.
 * -------------------------------------------------------------------------- */
void UART_RxCallback(uint8_t *data, uint16_t len)
{
    /* Silently discard data received before the RTOS scheduler is running
     * or before App_FREERTOS_Init has created the command queue. */
    if ((remote_cmd_queue == NULL)
        || (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING))
    {
        return;
    }

    static uint8_t  packet_buf[REMOTE_PACKET_SIZE];
    static uint8_t  packet_idx = 0u;
    static bool     packet_synced = false;

    BaseType_t higher_priority_task_woken = pdFALSE;

    for (uint16_t i = 0u; i < len; i++)
    {
        uint8_t byte = data[i];

        if (!packet_synced)
        {
            /* Hunt for sync byte */
            if (byte == REMOTE_PACKET_SYNC)
            {
                packet_synced = true;
                packet_idx    = 0u;
                packet_buf[packet_idx++] = byte;
            }
        }
        else
        {
            packet_buf[packet_idx++] = byte;

            if (packet_idx >= REMOTE_PACKET_SIZE)
            {
                /* Full packet — verify XOR checksum over bytes [0..6] */
                uint8_t cksum = 0u;
                for (uint8_t j = 0u; j < (REMOTE_PACKET_SIZE - 1u); j++)
                {
                    cksum ^= packet_buf[j];
                }

                if (cksum == packet_buf[REMOTE_PACKET_SIZE - 1u])
                {
                    RemoteCommand_t cmd;
                    cmd.angle = (uint16_t)packet_buf[1]
                              | ((uint16_t)packet_buf[2] << 8u);
                    cmd.speed = (uint16_t)packet_buf[3]
                              | ((uint16_t)packet_buf[4] << 8u);
                    cmd.omega = (int16_t)packet_buf[5]
                              | ((int16_t)packet_buf[6] << 8u);

                    (void)xQueueOverwriteFromISR(remote_cmd_queue,
                                                  &cmd,
                                                  &higher_priority_task_woken);
                }

                /* Ready for next packet */
                packet_synced = false;
            }
        }
    }

    portYIELD_FROM_ISR(higher_priority_task_woken);
}

/* --------------------------------------------------------------------------
 *  RemoteTask  —  receive parsed remote commands & drive chassis
 *
 *  Blocks on remote_cmd_queue with a watchdog timeout.  On receipt,
 *  scales the web speed value (0–1000) to motor RPM (0–TB6612_MAX_RPM)
 *  and calls chassis_move().  If no command arrives within
 *  REMOTE_WATCHDOG_MS the motors are stopped as a safety measure.
 * -------------------------------------------------------------------------- */
static void RemoteTask(void *argument)
{
    (void)argument;

    RemoteCommand_t cmd;
    bool            active = false;

    for (;;)
    {
        if (xQueueReceive(remote_cmd_queue,
                          &cmd,
                          pdMS_TO_TICKS(REMOTE_WATCHDOG_MS)) == pdTRUE)
        {
            active = true;

            float speed_rpm = ((float)cmd.speed * TB6612_MAX_RPM)
                            / (float)REMOTE_MAX_SPEED_WEB;

            chassis_move((float)cmd.angle, speed_rpm, (float)cmd.omega);
        }
        else
        {
            /* Watchdog — stop motors once */
            if (active)
            {
                chassis_move(0.0f, 0.0f, 0.0f);
                active = false;
            }
        }
    }
}
