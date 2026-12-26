#ifndef __LAP_CONTROL_APP_H__
#define __LAP_CONTROL_APP_H__

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    LAP_STATE_IDLE = 0,
    LAP_STATE_LAUNCH,
    LAP_STATE_FOLLOW,
    LAP_STATE_PARK,
    /* Shared requirement-4/5/6 run: pass B, finish at A with smooth stop. */
    LAP_STATE_BALANCE_LAUNCH,
    LAP_STATE_BALANCE_FOLLOW,
    LAP_STATE_BALANCE_STOPPING,
    LAP_STATE_DONE,
    LAP_STATE_FAULT
} LapControl_State_t;

typedef enum
{
    LAP_RUN_MODE_NONE = 0,
    LAP_RUN_MODE_TASK2,
    LAP_RUN_MODE_TASK4_AB,
    LAP_RUN_MODE_TASK5_LAP,
    LAP_RUN_MODE_TASK6_LAP
} LapControl_RunMode_t;

void LapControl_Init(void);
void LapControl_KeyTask(void);
void LapControl_Task(void);
void LapControl_Telemetry_Task(void);

void LapControl_OnKeyPress(void);
void LapControl_OnKeyLongPress(void);
void LapControl_Stop(void);
void LapControl_EmergencyStop(void);

/* KEY2 short: 1st press manually homes/holds level, 2nd press starts task 3.
   KEY2 long (1 s): starts standalone task 4 (A -> B center balance, <=8 s).
   KEY3 starts task 4/5: A -> B -> ... -> A.
   KEY4 short press 1 captures & pre-holds the current valid ball coordinate;
   short press 2 starts the one-lap balance-follow run holding that coordinate
   for requirement 6. Hold KEY4 for one second to stop and disable swing. */
bool LapControl_StartTask2(void);
bool LapControl_StartTask4AB(void);
bool LapControl_StartTask5Lap(void);
bool LapControl_CaptureHoldTarget(float *captured_mm);
bool LapControl_StartTask6Lap(float target_mm);
bool LapControl_StartBalanceLap(void);

bool LapControl_IsActive(void);
bool LapControl_SetSpeed(float cruise_cm_s, float park_cm_s);
bool LapControl_SetCurveSpeed(float curve_cm_s);
bool LapControl_SetBalanceCurveSpeed(float curve_cm_s);
bool LapControl_SetBalanceSpeedProfile(float cruise_cm_s,
                                       float launch_cm_s,
                                       uint16_t ramp_ms);
bool LapControl_SetOffsetPulses(uint32_t offset_pulses);
/* A value of zero disables the pre-marker slowdown. Unit: average encoder pulses. */
bool LapControl_SetSlowdownPulses(uint32_t slowdown_pulses);
/* Gradient launch and pre-marker slowdown configuration. */
bool LapControl_SetLaunchRamp(float launch_cm_s, uint16_t ramp_ms);
bool LapControl_SetDecelPulses(uint32_t decel_pulses);
bool LapControl_SetTask4DistancePulses(uint32_t ab_pulses);
bool LapControl_SetMarker(uint8_t black_count, uint16_t confirm_ms);

LapControl_State_t LapControl_GetState(void);
LapControl_RunMode_t LapControl_GetRunMode(void);
const char *LapControl_GetStateText(void);
uint32_t LapControl_GetElapsedMs(void);
uint32_t LapControl_GetBSplitElapsedMs(void);
uint32_t LapControl_GetParkProgressPulses(void);
uint32_t LapControl_GetOffsetPulses(void);
uint32_t LapControl_GetLapProgressPulses(void);
uint32_t LapControl_GetSlowdownPulses(void);
uint32_t LapControl_GetDecelPulses(void);
uint32_t LapControl_GetTask4DistancePulses(void);
float LapControl_GetCruiseSpeed(void);
float LapControl_GetParkSpeed(void);
float LapControl_GetLaunchSpeed(void);
float LapControl_GetBalanceCurveSpeed(void);
bool LapControl_IsTask3Prepared(void);
bool LapControl_GetCapturedTarget(float *target_mm);
/* KEY3 commanded chassis profile and its 5 ms finite-difference acceleration.
   These are command-profile values, intentionally independent of unverified
   wheel PPR/diameter conversion. */
float LapControl_GetBalanceCommandedSpeedCmS(void);
float LapControl_GetBalanceLongitudinalAccelCmS2(void);
uint16_t LapControl_GetLaunchRampMs(void);
uint8_t LapControl_GetMarkerCount(void);
uint16_t LapControl_GetMarkerConfirmMs(void);
bool LapControl_MarkerArmed(void);
bool LapControl_MarkerConfirmed(void);
bool LapControl_SlowdownActive(void);
const char *LapControl_GetFaultText(void);
void LapControl_SendStatus(void);

#endif
