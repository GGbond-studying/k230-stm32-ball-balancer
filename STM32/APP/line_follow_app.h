#ifndef __LINE_FOLLOW_APP_H__
#define __LINE_FOLLOW_APP_H__

#include <stdbool.h>
#include <stdint.h>

void LineFollow_Init(void);
void LineFollow_Task(void);
bool LineFollow_Start(float base_speed_cm_s);
void LineFollow_Stop(void);
bool LineFollow_IsRunning(void);
bool LineFollow_SetBaseSpeed(float base_speed_cm_s);
void LineFollow_SetMarkerStopEnabled(bool enabled);
bool LineFollow_SetLossHoldMs(uint16_t hold_ms);
uint16_t LineFollow_GetLossHoldMs(void);
void LineFollow_SetGains(float kp, float kd);
void LineFollow_GetGains(float *kp, float *kd);
void LineFollow_SetSensorReverse(bool reverse);
bool LineFollow_SensorReverse(void);
void LineFollow_SetSmoothBallMode(bool enabled);
bool LineFollow_IsSmoothBallMode(void);
float LineFollow_GetAbsError(void);
void LineFollow_SendStatus(void);

#endif
