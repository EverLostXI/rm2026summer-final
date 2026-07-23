#pragma once

#include "main.h"
#include "tim.h"

void app_task(void);
void app_startMotor(void);
void chassis_move(float angle_deg, float speed_rpm, float angular_vel_dps);
void User_init(void);
void App_FREERTOS_Init(void);
void App_Timer100HzISR(void);

