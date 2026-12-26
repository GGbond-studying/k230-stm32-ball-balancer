#ifndef __BALANCE_APP_H__
#define __BALANCE_APP_H__

#include <stdbool.h>
#include <stdint.h>

#include "ball_estimator.h"
#include "ball_cascade_controller.h"
#include "ball_reference_controller.h"

typedef enum
{
    BALANCE_STATE_DISABLED = 0,
    BALANCE_STATE_WAIT_VISION,
    BALANCE_STATE_HOLD_TARGET,
    BALANCE_STATE_MOVE_POS_5,
    BALANCE_STATE_MOVE_NEG_5,
    BALANCE_STATE_HOLD_NEG_5,
    /* Timed task-3 fallback: ball trajectory open-loop, q remains encoder closed-loop. */
    BALANCE_STATE_OPEN_POS,
    BALANCE_STATE_OPEN_NEG,
    BALANCE_STATE_OPEN_HOLD,
    BALANCE_STATE_DONE,
    BALANCE_STATE_FAULT
} BalanceApp_State_t;

typedef enum
{
    BALANCE_FAULT_NONE = 0,
    BALANCE_FAULT_STOP,
    BALANCE_FAULT_SIM_REQUIRED,
    BALANCE_FAULT_HARDWARE_REQUIRED,
    BALANCE_FAULT_OUTER_ACTIVE,
    BALANCE_FAULT_VISION_INVALID,
    BALANCE_FAULT_VISION_TIMEOUT,
    BALANCE_FAULT_ENCODER_INVALID
} BalanceApp_Fault_t;

typedef struct
{
    float position_tolerance_mm;
    float speed_tolerance_mm_s;
    uint16_t dwell_ms;
    uint16_t vision_timeout_ms;
} BalanceApp_JudgeConfig_t;

typedef struct
{
    /* Absolute MS42CG encoder q targets after the operator's SWING ZERO. */
    int32_t q_positive_count;
    uint16_t positive_hold_ms;
    int32_t q_negative_count;
    uint16_t negative_hold_ms;
    int32_t q_finish_count;
} BalanceApp_OpenTask3Config_t;

typedef struct
{
    float launch_angle_deg;
    uint16_t launch_delay_ms;
    uint16_t launch_hold_ms;
    float accel_ff_deg_per_cm_s2;
} BalanceApp_PreActionConfig_t;

typedef struct
{
    int32_t q_count;
    float qdot_count_s;
    bool valid;
} SwingEncoderFeedback_t;

/*
 * Command-only interface.  The SwingApp backend may consume this value only
 * after explicit arm + manual q-zero; all other states keep STEP stopped.
 */
typedef struct
{
    /* Reference controller requests signed STEP Hz directly. qdot is diagnostic
       only; SwingApp must not run the legacy velocity PI on this command. */
    float qdot_ref_count_s;
    float requested_pulse_hz;
    bool valid;
} SwingActuatorCommand_t;

void BalanceApp_Init(void);
void BalanceApp_Task(void);
void BalanceApp_Telemetry_Task(void);

bool BalanceApp_SetSimulationEnabled(bool enabled);
bool BalanceApp_IsSimulationEnabled(void);
/* Hardware mode is accepted only after the swing app's manual-zero gate. */
void BalanceApp_SetHardwareReady(bool ready);
bool BalanceApp_IsHardwareControlActive(void);
bool BalanceApp_IsHardwareSessionActive(void);
/* True only while a newly started task needs the latest already-valid vision fix. */
bool BalanceApp_NeedsVisionSeed(void);
bool BalanceApp_CanAutoRecoverVision(void);
int32_t BalanceApp_GetVisionRecoverTargetQ(void);
bool BalanceApp_IsOuterControlActive(void);
bool BalanceApp_StartTask3(void);
bool BalanceApp_StartHoldTarget(float target_mm);
bool BalanceApp_EnsureHoldTarget(float target_mm);
bool BalanceApp_IsTask3Mode(void);
bool BalanceApp_SetOpenTask3Config(int32_t q_positive_count,
                                   uint16_t positive_hold_ms,
                                   int32_t q_negative_count,
                                   uint16_t negative_hold_ms,
                                   int32_t q_finish_count);
bool BalanceApp_StartOpenTask3(void);
bool BalanceApp_SetControlReversed(bool reversed);
bool BalanceApp_IsControlReversed(void);
void BalanceApp_Stop(void);
void BalanceApp_Reset(void);

/* K230 receive adapter calls this only after CRC and reliability checks. */
BallEstimator_Result_t BalanceApp_VisionInput_Push(const BallVisionSample_t *sample);
/* Hardware observations: use the K230 position AND velocity without another
   alpha-beta filter. Capture/receive clocks remain separate. */
BallEstimator_Result_t BalanceApp_VisionInputWithVelocity_Push(
    const BallVisionSample_t *sample, float velocity_mm_s,
    uint32_t receive_tick_ms, uint32_t source_age_ms);
void BalanceApp_InvalidateVision(void);
bool BalanceApp_SetReferencePid(float kp, float ki, float kd);
bool BalanceApp_SetReferenceVelocity(float kff, float kff2);
bool BalanceApp_SetReferenceMechanics(float counts_per_rev, float max_angle_deg,
                                      float max_step_hz);
bool BalanceApp_SetReferenceAsymmetry(float positive_scale, float negative_scale);
bool BalanceApp_SetReferenceTracker(float start_deg, float stop_deg,
                                    float slow_hz, float medium_hz, float fast_hz);
bool BalanceApp_SetPreActionConfig(float launch_angle_deg,
                                   uint16_t launch_delay_ms,
                                   uint16_t launch_hold_ms,
                                   float accel_ff_deg_per_cm_s2);
void BalanceApp_NotifyCarLaunch(void);
bool BalanceApp_ResetReferenceConfig(void);
const BallReferenceConfig *BalanceApp_GetReferenceConfig(void);
const BalanceApp_PreActionConfig_t *BalanceApp_GetPreActionConfig(void);
void BalanceApp_SendReferenceConfig(void);
/* MS42CG capture adapter calls this after its own validity checks. */
void BalanceApp_SwingEncoder_SetFeedback(int32_t q_count, float qdot_count_s, bool valid);
/* 100 Hz chassis wheel encoder speeds (cm/s) for longitudinal PVA Kalman feedforward. */
void BalanceApp_ChassisEncoder_Update(float left_cm_s, float right_cm_s, float dt_s);
float BalanceApp_GetChassisAccelCmS2(void);
/* SwingApp reads this only after its hardware enable gates are satisfied. */
SwingActuatorCommand_t BalanceApp_SwingActuator_GetCommand(void);

/* Legacy tuning APIs are retained for source compatibility and return false.
   Use REF/VFB/MECH for the reference controller; old gains have different units. */
bool BalanceApp_SetPositionConfig(float x_kp_per_s, float qref_limit_count);
/* Legacy controller, rejected. */
bool BalanceApp_SetVelocityConfig(float velocity_kp,
                                  float qtrack_kp,
                                  float max_qdot_count_s);
/* Legacy controller, rejected. */
bool BalanceApp_SetBiasConfig(float position_ki,
                              float min_motion_qdot_count_s);
/* Legacy commanded-chassis feedforward, rejected. */
bool BalanceApp_SetChassisFeedforwardConfig(float speed_q_per_cm_s,
                                            float accel_q_per_cm_s2,
                                            float q_limit_count);
/* Legacy controller, rejected. */
bool BalanceApp_SetVelocityDampingConfig(float toward_positive_damp,
                                         float toward_negative_damp);
/* Legacy controller, rejected. */
bool BalanceApp_SetBrakeConfig(float toward_positive_decel_mm_s2,
                               float toward_negative_decel_mm_s2);
/* Deprecated: returns false. Use REF/VFB/MECH instead. */
bool BalanceApp_SetSafeConfig(float q_center_kp,
                              float capture_distance_mm,
                              float brake_enter_speed_mm_s,
                              float brake_qdot_count_s);
/* Deprecated: returns false; REF sends STEP Hz through SwingApp safety gates. */
bool BalanceApp_SetActuatorConfig(float kp, float ki, float pulse_per_q_count, float max_pulse_hz);
bool BalanceApp_SetJudgeConfig(float position_tolerance_mm,
                               float speed_tolerance_mm_s,
                               uint16_t dwell_ms,
                               uint16_t vision_timeout_ms);

BalanceApp_State_t BalanceApp_GetState(void);
const char *BalanceApp_GetStateText(void);
const char *BalanceApp_GetFaultText(void);
uint32_t BalanceApp_GetElapsedMs(void);
const BallEstimator_t *BalanceApp_GetEstimator(void);
const BallEstimator_Config_t *BalanceApp_GetEstimatorConfig(void);
const BallCascade_Config_t *BalanceApp_GetCascadeConfig(void);
const BallCascade_Output_t *BalanceApp_GetCascadeOutput(void);
const BalanceApp_JudgeConfig_t *BalanceApp_GetJudgeConfig(void);
const BalanceApp_OpenTask3Config_t *BalanceApp_GetOpenTask3Config(void);
const SwingEncoderFeedback_t *BalanceApp_GetEncoderFeedback(void);
void BalanceApp_SendStatus(void);

#endif
