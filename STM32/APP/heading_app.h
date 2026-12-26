#ifndef __HEADING_APP_H__
#define __HEADING_APP_H__

#include <stdbool.h>
#include <stdint.h>

void Heading_Init(void);
void Heading_Task(void);
void Heading_Telemetry_Task(void);
bool Heading_ImuInitialize(void);
bool Heading_ImuIsReady(void);
uint8_t Heading_ImuAddress(void);
/* Bit 0: 0x4A ACK, bit 1: 0x4B ACK during the latest IMU INIT attempt. */
uint8_t Heading_ImuProbeAckMask(void);
/* 0=success, 1=no ACK, 3=product-ID TX, 4=product-ID timeout, 5=feature TX. */
uint8_t Heading_ImuInitStage(void);
bool Heading_SetReferenceNow(void);
void Heading_SetReverse(bool reverse);
bool Heading_IsReverse(void);
void Heading_SetGains(float kp, float kd);
void Heading_GetGains(float *kp, float *kd);
bool Heading_Start(float base_speed_cm_s);
void Heading_Stop(void);
bool Heading_IsRunning(void);
void Heading_SendStatus(void);

#endif
