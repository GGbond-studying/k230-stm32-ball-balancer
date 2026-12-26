#ifndef HALPORT_SWING_H
#define HALPORT_SWING_H

#include <stdbool.h>
#include <stdint.h>

/*
 * L1 HAL port for the D36A/MS42CG interface.
 * All functions are fail-safe: initialization and Stop() leave STEP low and
 * EN low.  The port deliberately contains no balance-control policy.
 */
void HalportSwing_Init(void);
void HalportSwing_SetEnabled(bool enabled);
void HalportSwing_SetDirection(bool positive);
bool HalportSwing_ReadDirectionOutput(void);
bool HalportSwing_SetStepFrequencyHz(float frequency_hz);
void HalportSwing_StopStep(void);
uint8_t HalportSwing_ReadEncoderAB(void);
bool HalportSwing_ReadEncoderZ(void);
bool HalportSwing_ReadEncoderPwm(void);
uint32_t HalportSwing_CycleCount(void);
uint32_t HalportSwing_CyclesPerSecond(void);

#endif
