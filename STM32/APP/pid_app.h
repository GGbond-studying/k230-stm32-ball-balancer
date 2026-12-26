#ifndef __PID_APP_H__
#define __PID_APP_H__

#include "MyDefine.h"

// PID参数结构体
typedef struct
{
    float kp;          // 比例系数
    float ki;          // 积分系数
    float kd;          // 微分系数
    float out_min;     // 输出最小值
    float out_max;     // 输出最大值
} PidParams_t;

typedef enum
{
    PID_WHEEL_LEFT = 0,
    PID_WHEEL_RIGHT,
    PID_WHEEL_BOTH
} PID_Wheel_t;

void PID_Init(void);
void PID_Task(void);
void PID_Telemetry_Task(void);
void PID_SetTarget(PID_Wheel_t wheel, float target_cm_s);
void PID_SetGains(PID_Wheel_t wheel, float kp, float ki, float kd);
void PID_SetEnabled(bool enabled);
bool PID_IsEnabled(void);
void PID_SendStatus(void);

float Angle_Loop_Control(float target_angle, float measured_angle);

#endif
