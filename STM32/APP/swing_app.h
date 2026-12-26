#ifndef SWING_APP_H
#define SWING_APP_H

#include <stdbool.h>

void SwingApp_Init(void);
void SwingApp_Task(void);
void SwingApp_Telemetry_Task(void);

bool SwingApp_Arm(void);
void SwingApp_Disable(void);
void SwingApp_Stop(void);
bool SwingApp_SetManualHome(void);
bool SwingApp_RequestReturnToZero(void);
bool SwingApp_SetBenchVelocityHz(float signed_hz);
bool SwingApp_SetVelocityTargetCountPerSecond(float signed_qdot_count_s);
bool SwingApp_SetVelocityConfig(float kp_hz_per_count_s,
                                float ki_hz_per_count,
                                float min_effective_hz,
                                float max_hz);
bool SwingApp_SetVelocityPidConfig(float kp_hz_per_count_s,
                                   float ki_hz_per_count,
                                   float kd_hz_s_per_count,
                                   float integral_limit_hz,
                                   float min_effective_hz,
                                   float max_hz);
bool SwingApp_SetDirectionReversed(bool reversed);
bool SwingApp_SetEncoderReversed(bool reversed);
bool SwingApp_IsArmedAndHomed(void);
bool SwingApp_IsBenchActive(void);
bool SwingApp_IsVelocityBenchActive(void);
void SwingApp_SendStatus(void);

#endif
