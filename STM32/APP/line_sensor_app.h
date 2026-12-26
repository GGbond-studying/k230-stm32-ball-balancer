#ifndef __LINE_SENSOR_APP_H__
#define __LINE_SENSOR_APP_H__

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/*
 * MSPM0 auxiliary-board serial interface.
 * PA0 drives CLK and PA1 samples DAT.  A frame is eight channels, bit 0 first.
 */
void LineSensor_Init(void);
void LineSensor_Task(void);
bool LineSensor_IsValid(void);
uint8_t LineSensor_GetRawBitmap(void);
uint8_t LineSensor_GetBlackBitmap(void);
uint8_t LineSensor_GetBlackCount(void);
void LineSensor_SetBlackIsOne(bool black_is_one);
bool LineSensor_BlackIsOne(void);
void LineSensor_SendStatus(void);

#endif
