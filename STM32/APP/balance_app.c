#include "balance_app.h"
#include "heading_app.h"
#include "lap_control_app.h"
#include "line_follow_app.h"
#include "pid_app.h"
#include "speed_console.h"
#include "swing_app.h"
#include "main.h"
#include <math.h>
#include <string.h>

/* K230 already estimates x/v; hardware mode never filters them a second time.
 * All encoder coordinates and angles refer to the MOTOR shaft, not the beam. */
#define BALANCE_FRESH_MS                  100U
#define BALANCE_TARGET_LIMIT_MM           80.0f
#define BALANCE_POSITION_LIMIT_MM         120.0f
#define BALANCE_VELOCITY_LIMIT_MM_S       500.0f
#define BALANCE_STEP_LIMIT_HZ             6400.0f
#define BALANCE_T3_POS_RAMP_MS            650U
#define BALANCE_T3_NEG_RAMP_MS            1000U
#define BALANCE_T3_TURNAROUND_DWELL_MS    40U
#define BALANCE_T3_TURNAROUND_SPEED_MM_S  45.0f
#define BALANCE_T3_OVERSHOOT_GUARD_MM     56.5f
#define BALANCE_T3_OVERSHOOT_BRAKE_DEG    18.0f
#define BALANCE_T3_REQUIREMENT_MS         5000U
#define BALANCE_PRE_ANGLE_LIMIT_DEG       25.0f
#define BALANCE_PRE_DELAY_LIMIT_MS        2000U
#define BALANCE_PRE_HOLD_LIMIT_MS         10000U
#define BALANCE_ACCEL_FF_LIMIT_DEG_PER_CMS2 2.0f
#define BALANCE_ACCEL_FF_CLAMP_DEG        14.0f
#define BALANCE_CHASSIS_KF_LAMBDA             0.96f
#define BALANCE_CHASSIS_KF_Q_JERK             500000.0f
#define BALANCE_CHASSIS_KF_R_POS_CM2          0.005f
#define BALANCE_CHASSIS_ACCEL_LIMIT_CM_S2     250.0f
#define BALANCE_CHASSIS_ACCEL_DEADZONE_CM_S2  10.0f
#define BALANCE_CHASSIS_ACCEL_FF_DEFAULT      0.090f

typedef struct
{
    float e_p;
    float v_hat;
    float a_hat;
    float p00, p01, p02;
    float p11, p12, p22;
    float accel_out_cm_s2;
    uint8_t zero_streak;
    bool initialized;
} BalanceChassisKf_t;

typedef struct
{
    BallReferenceConfig config;
    BallReferenceState controller;
    BallReferenceOutput output;
    /* Compatibility view: raw accepted K230 observation in hardware mode. */
    BallEstimator_t observation;
    BallEstimator_Config_t observation_limits;
    BallCascade_Config_t legacy_config;
    BallCascade_Output_t diagnostics;
    BalanceApp_JudgeConfig_t judge;
    BalanceApp_OpenTask3Config_t open;
    BalanceApp_PreActionConfig_t pre_action;
    BalanceChassisKf_t chassis_kf;
    SwingEncoderFeedback_t encoder;
    SwingActuatorCommand_t command;
    BalanceApp_State_t state;
    BalanceApp_State_t next_state;
    BalanceApp_State_t recover_state;
    BalanceApp_Fault_t fault;
    bool simulation, hardware_ready, reversed, pending, gap, stable, task3, completed;
    bool auto_recover_hold;
    bool car_launch_active;
    bool ff_overlay_applied;
    float hold_target_mm, ramp_start_mm, q_ref_smooth, chassis_ff_deg;
    uint32_t source_age_ms, started_ms, completed_ms, stage_started_ms, stable_since_ms;
    uint32_t last_control_capture_ms, vision_updates, car_launch_ms;
    bool have_control_capture, q_ref_smooth_valid;
} BalanceContext;
static BalanceContext balance;

static void BalanceApp_ChassisKfReset(BalanceChassisKf_t *kf)
{
    kf->e_p = 0.0f;
    kf->v_hat = 0.0f;
    kf->a_hat = 0.0f;
    kf->p00 = 0.01f;
    kf->p01 = 0.0f;
    kf->p02 = 0.0f;
    kf->p11 = 1.0f;
    kf->p12 = 0.0f;
    kf->p22 = 100.0f;
    kf->accel_out_cm_s2 = 0.0f;
    kf->zero_streak = 0U;
    kf->initialized = true;
}

static bool BalanceApp_Active(void)
{
    return balance.state != BALANCE_STATE_DISABLED && balance.state != BALANCE_STATE_FAULT;
}
static bool BalanceApp_Open(void)
{
    return balance.state == BALANCE_STATE_OPEN_POS || balance.state == BALANCE_STATE_OPEN_NEG ||
           balance.state == BALANCE_STATE_OPEN_HOLD;
}
bool BalanceApp_IsOuterControlActive(void)
{
    return LapControl_IsActive() || LineFollow_IsRunning() || Heading_IsRunning() || PID_IsEnabled();
}
static void BalanceApp_ClearControl(void)
{
    BallReference_Reset(&balance.controller);
    memset(&balance.output, 0, sizeof(balance.output));
    memset(&balance.diagnostics, 0, sizeof(balance.diagnostics));
    memset(&balance.command, 0, sizeof(balance.command));
    balance.pending = false;
    balance.stable = false;
    balance.have_control_capture = false;
    balance.car_launch_active = false;
    balance.car_launch_ms = 0U;
    balance.q_ref_smooth = 0.0f;
    balance.q_ref_smooth_valid = false;
    balance.chassis_ff_deg = 0.0f;
    balance.ff_overlay_applied = false;
}
static void BalanceApp_Fault(BalanceApp_Fault_t fault)
{
    BalanceApp_ClearControl();
    SwingApp_Stop();
    balance.state = BALANCE_STATE_FAULT;
    balance.fault = fault;
    balance.auto_recover_hold = false;
}
void BalanceApp_Init(void)
{
    memset(&balance, 0, sizeof(balance));
    BallReference_DefaultConfig(&balance.config);
    balance.config.kp = 0.40f;
    balance.config.ki = 0.022f;
    balance.config.kd = 0.16f;
    balance.config.kff = -0.185f;
    balance.config.kff2 = -0.00024f;
    balance.config.integral_sep_mm = 22.0f;
    balance.config.max_angle_deg = 24.0f;
    balance.config.start_threshold_deg = 0.25f;
    balance.config.stop_threshold_deg = 0.10f;
    balance.config.medium_threshold_deg = 1.5f;
    balance.config.fast_threshold_deg = 7.0f;
    balance.config.slow_step_hz = 140.0f;
    balance.config.medium_step_hz = 2400.0f;
    balance.config.fast_step_hz = 4800.0f;
    balance.config.max_step_hz = 4800.0f;
    BallEstimator_DefaultConfig(&balance.observation_limits);
    balance.observation_limits.max_abs_position_mm = BALANCE_POSITION_LIMIT_MM;
    balance.observation_limits.max_abs_speed_mm_s = BALANCE_VELOCITY_LIMIT_MM_S;
    balance.judge.position_tolerance_mm = 6.0f;
    balance.judge.speed_tolerance_mm_s = 18.0f;
    balance.judge.dwell_ms = 250U;
    balance.judge.vision_timeout_ms = 500U;
    balance.open.q_positive_count = 140;
    balance.open.positive_hold_ms = 780U;
    balance.open.q_negative_count = -180;
    balance.open.negative_hold_ms = 680U;
    balance.open.q_finish_count = -5;
    balance.pre_action.launch_angle_deg = 0.0f;
    balance.pre_action.launch_delay_ms = 80U;
    balance.pre_action.launch_hold_ms = 2200U;
    balance.pre_action.accel_ff_deg_per_cm_s2 = BALANCE_CHASSIS_ACCEL_FF_DEFAULT;
    BalanceApp_ChassisKfReset(&balance.chassis_kf);
    balance.state = BALANCE_STATE_DISABLED;
}
void BalanceApp_Stop(void)
{
    BalanceApp_ClearControl();
    SwingApp_Stop();
    balance.state = BALANCE_STATE_DISABLED;
    balance.fault = BALANCE_FAULT_STOP;
    balance.gap = false;
    balance.auto_recover_hold = false;
}
void BalanceApp_Reset(void)
{
    bool simulation = balance.simulation;
    bool ready = balance.hardware_ready;
    bool reversed = balance.reversed;
    SwingEncoderFeedback_t encoder = balance.encoder;
    BalanceApp_PreActionConfig_t pre_action = balance.pre_action;
    BalanceChassisKf_t chassis_kf = balance.chassis_kf;
    SwingApp_Stop();
    BalanceApp_Init();
    balance.simulation = simulation;
    balance.hardware_ready = ready;
    balance.reversed = reversed;
    balance.encoder = encoder;
    balance.pre_action = pre_action;
    balance.chassis_kf = chassis_kf;
}
bool BalanceApp_SetSimulationEnabled(bool enabled)
{
    BalanceApp_Stop();
    balance.simulation = enabled;
    return true;
}
bool BalanceApp_IsSimulationEnabled(void) { return balance.simulation; }
void BalanceApp_SetHardwareReady(bool ready)
{
    if (!ready) BalanceApp_Stop();
    balance.hardware_ready = ready;
}
bool BalanceApp_IsHardwareSessionActive(void)
{
    return !balance.simulation && balance.hardware_ready && BalanceApp_Active();
}
bool BalanceApp_IsHardwareControlActive(void)
{
    return BalanceApp_IsHardwareSessionActive() && balance.state != BALANCE_STATE_WAIT_VISION;
}
bool BalanceApp_NeedsVisionSeed(void)
{
    return balance.state == BALANCE_STATE_WAIT_VISION && !balance.observation.initialized;
}
bool BalanceApp_CanAutoRecoverVision(void)
{
    return !balance.simulation &&
           balance.hardware_ready &&
           balance.encoder.valid &&
           balance.auto_recover_hold &&
           balance.state == BALANCE_STATE_FAULT &&
           balance.fault == BALANCE_FAULT_VISION_TIMEOUT &&
           !BalanceApp_IsOuterControlActive();
}
int32_t BalanceApp_GetVisionRecoverTargetQ(void)
{
    if (balance.observation.initialized && balance.observation.x_hat_mm > 70.0f)
    {
        return balance.reversed ? 80 : -80;
    }
    if (balance.observation.initialized && balance.observation.x_hat_mm < -70.0f)
    {
        return balance.reversed ? -80 : 80;
    }
    return 0;
}
static bool BalanceApp_Start(BalanceApp_State_t next_state, float target_mm)
{
    if (!balance.simulation && !balance.hardware_ready)
    {
        balance.fault = BALANCE_FAULT_HARDWARE_REQUIRED;
        return false;
    }
    if (BalanceApp_IsOuterControlActive())
    {
        balance.fault = BALANCE_FAULT_OUTER_ACTIVE;
        return false;
    }
    if (!balance.simulation && !balance.encoder.valid)
    {
        balance.fault = BALANCE_FAULT_ENCODER_INVALID;
        return false;
    }
    /* A former BENCH/VEL command must not retain priority over ball control. */
    SwingApp_Stop();
    BalanceApp_ClearControl();
    BallEstimator_Reset(&balance.observation);
    if (balance.simulation)
    {
        balance.encoder.q_count = 0;
        balance.encoder.qdot_count_s = 0.0f;
        balance.encoder.valid = true;
    }
    balance.state = BALANCE_STATE_WAIT_VISION;
    balance.next_state = next_state;
    balance.hold_target_mm = target_mm;
    balance.fault = BALANCE_FAULT_NONE;
    balance.gap = false;
    balance.auto_recover_hold = false;
    balance.task3 = next_state == BALANCE_STATE_MOVE_POS_5;
    balance.completed = false;
    balance.started_ms = HAL_GetTick();
    balance.stage_started_ms = balance.started_ms;
    balance.vision_updates = 0U;
    return true;
}
bool BalanceApp_StartTask3(void)
{
    return BalanceApp_Start(BALANCE_STATE_MOVE_POS_5, 50.0f);
}
bool BalanceApp_StartHoldTarget(float target_mm)
{
    if (!isfinite(target_mm) || fabsf(target_mm) > BALANCE_TARGET_LIMIT_MM) return false;
    return BalanceApp_Start(BALANCE_STATE_HOLD_TARGET, target_mm);
}
bool BalanceApp_EnsureHoldTarget(float target_mm)
{
    if (!isfinite(target_mm) || fabsf(target_mm) > BALANCE_TARGET_LIMIT_MM) return false;
    if (!balance.simulation &&
        balance.hardware_ready &&
        balance.encoder.valid &&
        !BalanceApp_IsOuterControlActive() &&
        balance.state == BALANCE_STATE_HOLD_TARGET &&
        fabsf(balance.hold_target_mm - target_mm) <= 0.5f)
    {
        balance.hold_target_mm = target_mm;
        balance.fault = BALANCE_FAULT_NONE;
        return true;
    }
    return BalanceApp_StartHoldTarget(target_mm);
}
bool BalanceApp_IsTask3Mode(void)
{
    return balance.task3 && (BalanceApp_Active() || balance.completed);
}
bool BalanceApp_SetControlReversed(bool reversed)
{
    BalanceApp_Stop();
    balance.reversed = reversed;
    return true;
}
bool BalanceApp_IsControlReversed(void) { return balance.reversed; }

/* Short vision dropouts (< vision_timeout_ms) hold the previous target angle
 * and preserve PID derivative/integral history so STEP does not stall mid-tilt.
 * Hard stop happens at vision_timeout_ms (500 ms default).
 * OPEN is explicitly actuator-only and does not consume visual feedback. */
void BalanceApp_InvalidateVision(void)
{
    if (!BalanceApp_Active() || BalanceApp_Open()) return;
    balance.observation.valid = false;
    balance.gap = true;
    balance.pending = false;
}
BallEstimator_Result_t BalanceApp_VisionInputWithVelocity_Push(
    const BallVisionSample_t *sample, float velocity_mm_s,
    uint32_t receive_tick_ms, uint32_t source_age_ms)
{
    uint32_t now_ms = HAL_GetTick();
    if (sample == 0 || (sample->flags & 7U) != 7U) return BALL_ESTIMATOR_REJECT_FLAG;
    if (sample->quality < balance.observation_limits.min_quality) return BALL_ESTIMATOR_REJECT_QUALITY;
    if (!isfinite(sample->x_mm) || !isfinite(velocity_mm_s) ||
        fabsf(sample->x_mm) > BALANCE_POSITION_LIMIT_MM ||
        fabsf(velocity_mm_s) > BALANCE_VELOCITY_LIMIT_MM_S) return BALL_ESTIMATOR_REJECT_RANGE;
    if (source_age_ms > BALANCE_FRESH_MS ||
        (uint32_t)(now_ms - receive_tick_ms) > BALANCE_FRESH_MS - source_age_ms)
        return BALL_ESTIMATOR_REJECT_TIME;
    if (balance.observation.initialized)
    {
        int32_t delta = (int32_t)(sample->capture_tick_ms - balance.observation.last_capture_tick_ms);
        if (delta <= 0)
        {
            if ((uint32_t)(receive_tick_ms - balance.observation.last_receive_ms) <= 250U &&
                delta >= -2000)
            {
                return BALL_ESTIMATOR_REJECT_SEQUENCE;
            }
            balance.controller.has_observation = 0U;
            balance.have_control_capture = false;
        }
    }
    if (BalanceApp_CanAutoRecoverVision())
    {
        BalanceApp_ClearControl();
        balance.state = balance.recover_state;
        balance.fault = BALANCE_FAULT_NONE;
        balance.auto_recover_hold = false;
        balance.stage_started_ms = now_ms;
    }
    balance.observation.initialized = true;
    balance.observation.valid = true;
    balance.observation.last_sequence = sample->sequence;
    balance.observation.last_capture_tick_ms = sample->capture_tick_ms;
    balance.observation.last_receive_ms = receive_tick_ms;
    balance.observation.last_quality = sample->quality;
    balance.observation.last_flags = sample->flags;
    balance.observation.x_hat_mm = sample->x_mm;
    balance.observation.v_hat_mm_s = velocity_mm_s;
    balance.source_age_ms = source_age_ms;
    balance.pending = true;
    balance.gap = false;
    ++balance.vision_updates;
    return BALL_ESTIMATOR_ACCEPTED;
}
/* BAL V is position-only simulation; real hardware must use the x/v API. */
BallEstimator_Result_t BalanceApp_VisionInput_Push(const BallVisionSample_t *sample)
{
    BallVisionSample_t timed;
    float velocity = 0.0f;
    uint32_t now = HAL_GetTick();
    if (!balance.simulation || sample == 0) return BALL_ESTIMATOR_REJECT_FLAG;
    timed = *sample;
    if (timed.capture_tick_ms == 0U) timed.capture_tick_ms = now;
    if (balance.observation.initialized)
    {
        uint32_t dt = timed.capture_tick_ms - balance.observation.last_capture_tick_ms;
        if (dt > 0U && dt <= BALANCE_FRESH_MS)
            velocity = (timed.x_mm - balance.observation.x_hat_mm) * 1000.0f / (float)dt;
    }
    return BalanceApp_VisionInputWithVelocity_Push(&timed, velocity, now, 0U);
}
void BalanceApp_SwingEncoder_SetFeedback(int32_t q_count, float qdot_count_s, bool valid)
{
    balance.encoder.q_count = q_count;
    balance.encoder.qdot_count_s = qdot_count_s;
    balance.encoder.valid = valid && isfinite(qdot_count_s);
    if (!balance.encoder.valid && BalanceApp_Active()) BalanceApp_Fault(BALANCE_FAULT_ENCODER_INVALID);
}
void BalanceApp_ChassisEncoder_Update(float left_cm_s, float right_cm_s, float dt_s)
{
    BalanceChassisKf_t *kf = &balance.chassis_kf;
    float v_avg;
    float delta_cm;
    float dt2;
    float dt3;
    float dt4;
    float dt5;
    float lam;
    float q;
    float ep_pred;
    float v_pred;
    float a_pred;
    float fp00, fp01, fp02;
    float fp11, fp12;
    float fp22;
    float pp00, pp01, pp02;
    float pp11, pp12;
    float pp22;
    float s;
    float k0, k1, k2;
    float innov;
    float dz;

    if (!isfinite(left_cm_s) || !isfinite(right_cm_s) ||
        !isfinite(dt_s) || dt_s < 0.001f || dt_s > 0.1f)
    {
        return;
    }
    if (!kf->initialized)
    {
        BalanceApp_ChassisKfReset(kf);
    }

    v_avg = 0.5f * (left_cm_s + right_cm_s);
    delta_cm = v_avg * dt_s;
    dt2 = dt_s * dt_s;
    dt3 = dt2 * dt_s;
    dt4 = dt3 * dt_s;
    dt5 = dt4 * dt_s;
    lam = BALANCE_CHASSIS_KF_LAMBDA;
    q = BALANCE_CHASSIS_KF_Q_JERK;

    ep_pred = kf->e_p + dt_s * kf->v_hat + 0.5f * dt2 * kf->a_hat - delta_cm;
    v_pred = kf->v_hat + dt_s * kf->a_hat;
    a_pred = lam * kf->a_hat;

    fp00 = kf->p00 + dt_s * kf->p01 + 0.5f * dt2 * kf->p02;
    fp01 = kf->p01 + dt_s * kf->p11 + 0.5f * dt2 * kf->p12;
    fp02 = kf->p02 + dt_s * kf->p12 + 0.5f * dt2 * kf->p22;
    fp11 = kf->p11 + dt_s * kf->p12;
    fp12 = kf->p12 + dt_s * kf->p22;
    fp22 = lam * kf->p22;

    pp00 = fp00 + dt_s * fp01 + 0.5f * dt2 * fp02 + q * dt5 / 20.0f;
    pp01 = fp01 + dt_s * fp02 + q * dt4 / 8.0f;
    pp02 = lam * fp02 + q * dt3 / 6.0f;
    pp11 = fp11 + dt_s * fp12 + q * dt3 / 3.0f;
    pp12 = lam * fp12 + q * dt2 / 2.0f;
    pp22 = lam * fp22 + q * dt_s;

    s = pp00 + BALANCE_CHASSIS_KF_R_POS_CM2;
    if (!isfinite(s) || s <= 1e-6f)
    {
        BalanceApp_ChassisKfReset(kf);
        return;
    }

    k0 = pp00 / s;
    k1 = pp01 / s;
    k2 = pp02 / s;
    innov = -ep_pred;

    kf->e_p = ep_pred + k0 * innov;
    kf->v_hat = v_pred + k1 * innov;
    kf->a_hat = a_pred + k2 * innov;
    if (kf->a_hat > BALANCE_CHASSIS_ACCEL_LIMIT_CM_S2)
    {
        kf->a_hat = BALANCE_CHASSIS_ACCEL_LIMIT_CM_S2;
    }
    else if (kf->a_hat < -BALANCE_CHASSIS_ACCEL_LIMIT_CM_S2)
    {
        kf->a_hat = -BALANCE_CHASSIS_ACCEL_LIMIT_CM_S2;
    }

    kf->p00 = (1.0f - k0) * pp00;
    kf->p01 = (1.0f - k0) * pp01;
    kf->p02 = (1.0f - k0) * pp02;
    kf->p11 = pp11 - k1 * pp01;
    kf->p12 = pp12 - k1 * pp02;
    kf->p22 = pp22 - k2 * pp02;

    if (!isfinite(kf->e_p) || !isfinite(kf->v_hat) || !isfinite(kf->a_hat))
    {
        BalanceApp_ChassisKfReset(kf);
        return;
    }

    if (fabsf(v_avg) < 0.01f)
    {
        if (kf->zero_streak < 20U)
        {
            ++kf->zero_streak;
        }
        if (kf->zero_streak >= 4U)
        {
            kf->v_hat *= 0.5f;
            kf->a_hat *= 0.5f;
        }
    }
    else
    {
        kf->zero_streak = 0U;
    }

    dz = BALANCE_CHASSIS_ACCEL_DEADZONE_CM_S2;
    if (fabsf(kf->a_hat) <= dz)
    {
        kf->accel_out_cm_s2 = 0.0f;
    }
    else
    {
        kf->accel_out_cm_s2 = (kf->a_hat > 0.0f) ? (kf->a_hat - dz) : (kf->a_hat + dz);
    }
}
float BalanceApp_GetChassisAccelCmS2(void)
{
    return balance.chassis_kf.accel_out_cm_s2;
}
SwingActuatorCommand_t BalanceApp_SwingActuator_GetCommand(void) { return balance.command; }
static void BalanceApp_Track(void)
{
    float hz = 0.0f;
    if (BalanceApp_Open())
    {
        hz = BallReference_TrackPosition(&balance.controller, &balance.config,
                                         (float)balance.encoder.q_count);
    }
    else if (balance.controller.q_ref_valid)
    {
        float current_q = (float)balance.encoder.q_count;
        float counts_per_deg = balance.config.encoder_counts_per_rev / 360.0f;
        float target_q = balance.controller.q_ref_count;
        float delta_q;
        float alpha;
        float angle_error;
        float magnitude;

        if (!balance.q_ref_smooth_valid)
        {
            balance.q_ref_smooth = current_q;
            balance.q_ref_smooth_valid = true;
        }
        delta_q = target_q - balance.q_ref_smooth;
        alpha = (fabsf(delta_q) > 45.0f || fabsf(balance.chassis_ff_deg) >= 0.5f) ? 0.25f : 0.065f;
        balance.q_ref_smooth += alpha * delta_q;
        if (balance.q_ref_smooth < balance.config.q_min_count)
        {
            balance.q_ref_smooth = balance.config.q_min_count;
        }
        else if (balance.q_ref_smooth > balance.config.q_max_count)
        {
            balance.q_ref_smooth = balance.config.q_max_count;
        }

        angle_error = (balance.q_ref_smooth - current_q) / counts_per_deg;
        magnitude = fabsf(angle_error);
        if ((balance.controller.tracking_active == 0U &&
             magnitude <= balance.config.start_threshold_deg) ||
            (balance.controller.tracking_active != 0U &&
             magnitude <= balance.config.stop_threshold_deg) ||
            balance.config.max_step_hz == 0.0f)
        {
            balance.controller.tracking_active = 0U;
            hz = 0.0f;
        }
        else if ((current_q >= balance.config.q_max_count && angle_error > 0.0f) ||
                 (current_q <= balance.config.q_min_count && angle_error < 0.0f))
        {
            balance.controller.tracking_active = 0U;
            hz = 0.0f;
        }
        else
        {
            float min_hz = balance.config.slow_step_hz;
            float peak_hz = (balance.config.fast_step_hz < balance.config.max_step_hz) ?
                            balance.config.fast_step_hz : balance.config.max_step_hz;
            float span_deg;
            float ratio;
            float mag_hz;

            if (min_hz > peak_hz)
            {
                min_hz = peak_hz;
            }
            span_deg = balance.config.fast_threshold_deg - balance.config.stop_threshold_deg;
            ratio = (span_deg > 0.01f) ?
                    ((magnitude - balance.config.stop_threshold_deg) / span_deg) : 1.0f;
            if (ratio < 0.0f) ratio = 0.0f;
            if (ratio > 1.0f) ratio = 1.0f;
            mag_hz = min_hz + ratio * (peak_hz - min_hz);
            balance.controller.tracking_active = 1U;
            hz = (angle_error > 0.0f) ? mag_hz : -mag_hz;
        }
    }
    balance.command.requested_pulse_hz = hz;
    /* Diagnostic conversion only: 1.8 degree / 32 microsteps = 6400 pulses/rev.
       STEP is consumed directly and does not depend on this qdot estimate. */
    balance.command.qdot_ref_count_s = hz * balance.config.encoder_counts_per_rev / 6400.0f;
    balance.command.valid = true;
    balance.diagnostics.target_x_mm = balance.output.target_x_mm;
    balance.diagnostics.q_ref_base_count = balance.controller.q_ref_count;
    balance.diagnostics.q_ref_count = balance.controller.q_ref_count;
    balance.diagnostics.requested_pulse_hz = hz;
    balance.diagnostics.qdot_ref_count_s = balance.command.qdot_ref_count_s;
    balance.diagnostics.capture_active = hz == 0.0f ? 1U : 0U;
    balance.diagnostics.phase = hz == 0.0f ? BALL_CASCADE_PHASE_CAPTURE : BALL_CASCADE_PHASE_DRIVE;
}
static float BalanceApp_RampTarget(uint32_t now, bool *finished)
{
    float target, fraction;
    uint32_t duration;
    *finished = true;
    if (balance.state == BALANCE_STATE_HOLD_TARGET) return balance.hold_target_mm;
    if (balance.state == BALANCE_STATE_DONE || balance.state == BALANCE_STATE_HOLD_NEG_5) return -50.0f;
    target = balance.state == BALANCE_STATE_MOVE_POS_5 ? 50.0f : -50.0f;
    duration = balance.state == BALANCE_STATE_MOVE_POS_5 ? BALANCE_T3_POS_RAMP_MS : BALANCE_T3_NEG_RAMP_MS;
    fraction = (float)(now - balance.stage_started_ms) / (float)duration;
    if (fraction >= 1.0f) return target;
    *finished = false;
    return balance.ramp_start_mm + fraction * (target - balance.ramp_start_mm);
}
static float BalanceApp_ComputeMotionFeedforwardDeg(uint32_t now)
{
    float extra_deg = 0.0f;
    float q_sign = balance.reversed ? -1.0f : 1.0f;

    if (balance.car_launch_active)
    {
        uint32_t elapsed = now - balance.car_launch_ms;
        if (elapsed >= (uint32_t)balance.pre_action.launch_delay_ms)
        {
            uint32_t active_ms = elapsed - (uint32_t)balance.pre_action.launch_delay_ms;
            if (balance.pre_action.launch_hold_ms > 0U &&
                active_ms < (uint32_t)balance.pre_action.launch_hold_ms)
            {
                float decay = 1.0f - (float)active_ms / (float)balance.pre_action.launch_hold_ms;
                extra_deg += balance.pre_action.launch_angle_deg * decay;
            }
            else
            {
                balance.car_launch_active = false;
            }
        }
    }

    if (balance.pre_action.accel_ff_deg_per_cm_s2 != 0.0f)
    {
        float a_cmd = LapControl_GetBalanceLongitudinalAccelCmS2();
        float a_enc = balance.chassis_kf.accel_out_cm_s2;
        float a_eff = LapControl_IsActive() ? (0.60f * a_cmd + 0.40f * a_enc) : a_enc;
        float accel_deg = balance.pre_action.accel_ff_deg_per_cm_s2 * a_eff;
        if (accel_deg > BALANCE_ACCEL_FF_CLAMP_DEG) accel_deg = BALANCE_ACCEL_FF_CLAMP_DEG;
        if (accel_deg < -BALANCE_ACCEL_FF_CLAMP_DEG) accel_deg = -BALANCE_ACCEL_FF_CLAMP_DEG;
        extra_deg += accel_deg;
    }

    return q_sign * extra_deg;
}

static void BalanceApp_ApplyTargetOverlays(uint32_t now)
{
    float q_sign = balance.reversed ? -1.0f : 1.0f;
    float base_deg;
    float extra_deg;
    float final_deg;

    if (!balance.controller.q_ref_valid) return;

    if (balance.task3 && !balance.gap && balance.observation.valid)
    {
        if (balance.state == BALANCE_STATE_MOVE_POS_5 &&
            balance.observation.x_hat_mm > BALANCE_T3_OVERSHOOT_GUARD_MM &&
            balance.observation.v_hat_mm_s > 5.0f)
        {
            base_deg = q_sign * (-BALANCE_T3_OVERSHOOT_BRAKE_DEG);
            (void)BallReference_AdjustTargetAngleDeg(&balance.controller, &balance.config,
                                                     base_deg, 0.0f, &final_deg);
            balance.output.target_axis_deg = final_deg;
            balance.output.q_ref_count = balance.controller.q_ref_count;
            balance.output.limited = 1U;
            balance.chassis_ff_deg = 0.0f;
            balance.ff_overlay_applied = false;
            return;
        }
        if (balance.state == BALANCE_STATE_MOVE_NEG_5 &&
            balance.observation.x_hat_mm < -62.0f &&
            balance.observation.v_hat_mm_s < -40.0f)
        {
            base_deg = q_sign * BALANCE_T3_OVERSHOOT_BRAKE_DEG;
            (void)BallReference_AdjustTargetAngleDeg(&balance.controller, &balance.config,
                                                     base_deg, 0.0f, &final_deg);
            balance.output.target_axis_deg = final_deg;
            balance.output.q_ref_count = balance.controller.q_ref_count;
            balance.output.limited = 1U;
            balance.chassis_ff_deg = 0.0f;
            balance.ff_overlay_applied = false;
            return;
        }
    }

    if (!balance.gap && balance.observation.valid)
    {
        float predicted_x = balance.observation.x_hat_mm +
                            balance.observation.v_hat_mm_s * 0.18f;
        if (predicted_x > 84.0f && balance.observation.v_hat_mm_s > 60.0f)
        {
            base_deg = q_sign * (-balance.config.max_angle_deg);
            (void)BallReference_AdjustTargetAngleDeg(&balance.controller, &balance.config,
                                                     base_deg, 0.0f, &final_deg);
            balance.output.target_axis_deg = final_deg;
            balance.output.q_ref_count = balance.controller.q_ref_count;
            balance.output.limited = 1U;
            balance.chassis_ff_deg = 0.0f;
            balance.ff_overlay_applied = false;
            return;
        }
        if (predicted_x < -84.0f && balance.observation.v_hat_mm_s < -60.0f)
        {
            base_deg = q_sign * balance.config.max_angle_deg;
            (void)BallReference_AdjustTargetAngleDeg(&balance.controller, &balance.config,
                                                     base_deg, 0.0f, &final_deg);
            balance.output.target_axis_deg = final_deg;
            balance.output.q_ref_count = balance.controller.q_ref_count;
            balance.output.limited = 1U;
            balance.chassis_ff_deg = 0.0f;
            balance.ff_overlay_applied = false;
            return;
        }
    }

    extra_deg = BalanceApp_ComputeMotionFeedforwardDeg(now);
    balance.chassis_ff_deg = extra_deg;
    if (extra_deg != 0.0f || balance.ff_overlay_applied)
    {
        (void)BallReference_AdjustTargetAngleDeg(&balance.controller, &balance.config,
                                                 balance.output.target_axis_deg,
                                                 extra_deg, &final_deg);
        balance.output.q_ref_count = balance.controller.q_ref_count;
        balance.ff_overlay_applied = (extra_deg != 0.0f);
    }
}

static void BalanceApp_AdvanceTask3(uint32_t now, bool ramp_finished)
{
    float target;
    float speed_limit;
    uint32_t required_dwell_ms;

    if (!balance.task3 || balance.completed) return;
    if (balance.state == BALANCE_STATE_MOVE_POS_5)
    {
        target = 50.0f;
        speed_limit = (balance.judge.speed_tolerance_mm_s > BALANCE_T3_TURNAROUND_SPEED_MM_S) ?
                      balance.judge.speed_tolerance_mm_s : BALANCE_T3_TURNAROUND_SPEED_MM_S;
        required_dwell_ms = BALANCE_T3_TURNAROUND_DWELL_MS;
    }
    else
    {
        if (!ramp_finished)
        {
            balance.stable = false;
            return;
        }
        target = -50.0f;
        speed_limit = balance.judge.speed_tolerance_mm_s;
        required_dwell_ms = balance.judge.dwell_ms;
    }

    if (fabsf(balance.observation.x_hat_mm - target) > balance.judge.position_tolerance_mm ||
        fabsf(balance.observation.v_hat_mm_s) > speed_limit)
    {
        balance.stable = false;
        return;
    }
    if (!balance.stable)
    {
        balance.stable = true;
        balance.stable_since_ms = now;
        return;
    }
    if ((uint32_t)(now - balance.stable_since_ms) < required_dwell_ms) return;
    balance.stable = false;
    if (balance.state == BALANCE_STATE_MOVE_POS_5)
    {
        balance.state = BALANCE_STATE_MOVE_NEG_5;
        balance.ramp_start_mm = balance.observation.x_hat_mm;
        balance.stage_started_ms = now;
        /* Return leg drops only the old equilibrium bias while keeping Kd uninterrupted. */
        BallReference_ResetIntegral(&balance.controller);
    }
    else
    {
        balance.state = BALANCE_STATE_DONE;
        balance.completed = true;
        balance.completed_ms = now - balance.started_ms;
    }
}
bool BalanceApp_SetOpenTask3Config(int32_t qp, uint16_t tp, int32_t qn, uint16_t tn, int32_t qf)
{
    if (qp < -260 || qp > 330 || qn < -260 || qn > 330 || qf < -260 || qf > 330 ||
        tp < 50U || tp > 4000U || tn < 50U || tn > 4000U || BalanceApp_Active()) return false;
    balance.open.q_positive_count = qp;
    balance.open.positive_hold_ms = tp;
    balance.open.q_negative_count = qn;
    balance.open.negative_hold_ms = tn;
    balance.open.q_finish_count = qf;
    return true;
}
bool BalanceApp_StartOpenTask3(void)
{
    if (!BalanceApp_Start(BALANCE_STATE_OPEN_POS, 0.0f)) return false;
    balance.state = BALANCE_STATE_OPEN_POS;
    balance.task3 = false;
    return true;
}
static void BalanceApp_RunOpen(uint32_t now)
{
    float q;
    uint32_t elapsed = now - balance.stage_started_ms;
    if (balance.state == BALANCE_STATE_OPEN_POS && elapsed >= balance.open.positive_hold_ms)
    {
        balance.state = BALANCE_STATE_OPEN_NEG;
        balance.stage_started_ms = now;
    }
    else if (balance.state == BALANCE_STATE_OPEN_NEG && elapsed >= balance.open.negative_hold_ms)
    {
        balance.state = BALANCE_STATE_OPEN_HOLD;
        balance.stage_started_ms = now;
    }
    q = balance.state == BALANCE_STATE_OPEN_POS ? (float)balance.open.q_positive_count :
        balance.state == BALANCE_STATE_OPEN_NEG ? (float)balance.open.q_negative_count :
        (float)balance.open.q_finish_count;
    if (!BallReference_SetPositionTarget(&balance.controller, &balance.config, q))
    {
        BalanceApp_Fault(BALANCE_FAULT_ENCODER_INVALID);
        return;
    }
    BalanceApp_Track();
}
void BalanceApp_Task(void)
{
    uint32_t now, since_good;
    float dt, target;
    bool ramp_finished;
    bool fresh_now;
    if (!BalanceApp_Active()) return;
    now = HAL_GetTick();
    if (!balance.encoder.valid)
    {
        BalanceApp_Fault(BALANCE_FAULT_ENCODER_INVALID);
        return;
    }
    if (BalanceApp_Open())
    {
        BalanceApp_RunOpen(now);
        return;
    }
    since_good = balance.observation.initialized ?
        now - balance.observation.last_receive_ms : now - balance.started_ms;
    if (since_good > balance.judge.vision_timeout_ms)
    {
        BalanceApp_State_t prev_state = balance.state;
        bool allow_recover = !balance.simulation &&
                             !BalanceApp_IsOuterControlActive() &&
                             (prev_state == BALANCE_STATE_HOLD_TARGET ||
                              prev_state == BALANCE_STATE_DONE ||
                              prev_state == BALANCE_STATE_MOVE_POS_5 ||
                              prev_state == BALANCE_STATE_MOVE_NEG_5 ||
                              prev_state == BALANCE_STATE_HOLD_NEG_5);
        BalanceApp_Fault(BALANCE_FAULT_VISION_TIMEOUT);
        if (allow_recover)
        {
            balance.auto_recover_hold = true;
            if (prev_state == BALANCE_STATE_HOLD_TARGET ||
                prev_state == BALANCE_STATE_DONE)
            {
                balance.recover_state = prev_state;
            }
            else
            {
                balance.recover_state = BALANCE_STATE_HOLD_TARGET;
                balance.hold_target_mm = 0.0f;
                balance.task3 = false;
            }
        }
        return;
    }
    fresh_now = balance.observation.valid &&
                balance.source_age_ms <= BALANCE_FRESH_MS &&
                since_good <= (BALANCE_FRESH_MS - balance.source_age_ms);
    if (!fresh_now)
    {
        balance.observation.valid = false;
        balance.gap = true;
        balance.pending = false;
        if (balance.controller.q_ref_valid)
        {
            if (balance.observation.initialized && !BalanceApp_Open() &&
                fabsf(balance.observation.x_hat_mm) > 70.0f)
            {
                float q_sign = balance.reversed ? -1.0f : 1.0f;
                float rescue_deg = q_sign * ((balance.observation.x_hat_mm > 0.0f) ? -14.0f : 14.0f);
                float final_deg;
                (void)BallReference_AdjustTargetAngleDeg(&balance.controller, &balance.config,
                                                         rescue_deg, 0.0f, &final_deg);
                balance.output.target_axis_deg = final_deg;
                balance.output.q_ref_count = balance.controller.q_ref_count;
            }
            BalanceApp_ApplyTargetOverlays(now);
            BalanceApp_Track();
        }
        return;
    }
    if (balance.state == BALANCE_STATE_WAIT_VISION)
    {
        balance.state = balance.next_state;
        balance.ramp_start_mm = balance.observation.x_hat_mm;
        balance.stage_started_ms = now;
    }
    if (balance.pending)
    {
        balance.pending = false;
        target = BalanceApp_RampTarget(now, &ramp_finished);
        dt = balance.have_control_capture ?
             (float)(balance.observation.last_capture_tick_ms - balance.last_control_capture_ms) * 0.001f :
             BALL_REFERENCE_NOMINAL_DT_S;
        if (dt > balance.config.max_dt_s)
        {
            BallReference_Reset(&balance.controller);
            dt = BALL_REFERENCE_NOMINAL_DT_S;
        }
        if (!BallReference_UpdatePosition(&balance.controller, &balance.config, dt, target,
                balance.observation.x_hat_mm, balance.observation.v_hat_mm_s,
                balance.reversed ? -1.0f : 1.0f, true, &balance.output))
        {
            BalanceApp_InvalidateVision();
            return;
        }
        balance.last_control_capture_ms = balance.observation.last_capture_tick_ms;
        balance.have_control_capture = true;
        BalanceApp_AdvanceTask3(now, ramp_finished);
    }
    if (balance.controller.q_ref_valid)
    {
        BalanceApp_ApplyTargetOverlays(now);
        BalanceApp_Track();
    }
}
static bool BalanceApp_CommitConfig(const BallReferenceConfig *config)
{
    if (BalanceApp_Active() || !BallReference_ConfigIsValid(config) ||
        config->max_step_hz > BALANCE_STEP_LIMIT_HZ ||
        config->q_min_count != -280.0f || config->q_max_count != 355.0f) return false;
    balance.config = *config;
    BalanceApp_ClearControl();
    return true;
}
bool BalanceApp_SetReferencePid(float kp, float ki, float kd)
{
    BallReferenceConfig config = balance.config;
    config.kp = kp; config.ki = ki; config.kd = kd;
    return BalanceApp_CommitConfig(&config);
}
bool BalanceApp_SetReferenceVelocity(float kff, float kff2)
{
    BallReferenceConfig config = balance.config;
    config.kff = kff; config.kff2 = kff2;
    return BalanceApp_CommitConfig(&config);
}
bool BalanceApp_SetReferenceMechanics(float cpr, float angle, float hz)
{
    BallReferenceConfig config = balance.config;
    config.encoder_counts_per_rev = cpr;
    config.max_angle_deg = angle;
    config.max_step_hz = hz;
    return BalanceApp_CommitConfig(&config);
}
bool BalanceApp_SetReferenceAsymmetry(float positive_scale, float negative_scale)
{
    BallReferenceConfig config = balance.config;
    config.positive_output_scale = positive_scale;
    config.negative_output_scale = negative_scale;
    return BalanceApp_CommitConfig(&config);
}
bool BalanceApp_SetReferenceTracker(float start_deg, float stop_deg,
                                    float slow_hz, float medium_hz, float fast_hz)
{
    BallReferenceConfig config = balance.config;
    config.start_threshold_deg = start_deg;
    config.stop_threshold_deg = stop_deg;
    config.slow_step_hz = slow_hz;
    config.medium_step_hz = medium_hz;
    config.fast_step_hz = fast_hz;
    return BalanceApp_CommitConfig(&config);
}
bool BalanceApp_SetPreActionConfig(float launch_angle_deg,
                                   uint16_t launch_delay_ms,
                                   uint16_t launch_hold_ms,
                                   float accel_ff_deg_per_cm_s2)
{
    if (BalanceApp_Active() || !isfinite(launch_angle_deg) ||
        !isfinite(accel_ff_deg_per_cm_s2) ||
        fabsf(launch_angle_deg) > BALANCE_PRE_ANGLE_LIMIT_DEG ||
        launch_delay_ms > BALANCE_PRE_DELAY_LIMIT_MS ||
        launch_hold_ms > BALANCE_PRE_HOLD_LIMIT_MS ||
        fabsf(accel_ff_deg_per_cm_s2) > BALANCE_ACCEL_FF_LIMIT_DEG_PER_CMS2)
    {
        return false;
    }
    balance.pre_action.launch_angle_deg = launch_angle_deg;
    balance.pre_action.launch_delay_ms = launch_delay_ms;
    balance.pre_action.launch_hold_ms = launch_hold_ms;
    balance.pre_action.accel_ff_deg_per_cm_s2 = accel_ff_deg_per_cm_s2;
    return true;
}
void BalanceApp_NotifyCarLaunch(void)
{
    if (!BalanceApp_Active()) return;
    balance.car_launch_active = true;
    balance.car_launch_ms = HAL_GetTick();
    if (balance.pre_action.launch_angle_deg != 0.0f)
    {
        BallReference_ResetIntegral(&balance.controller);
    }
}
bool BalanceApp_ResetReferenceConfig(void)
{
    BallReferenceConfig config;
    BallReference_DefaultConfig(&config);
    return BalanceApp_CommitConfig(&config);
}
bool BalanceApp_SetJudgeConfig(float x, float v, uint16_t dwell, uint16_t timeout)
{
    if (BalanceApp_Active() || !isfinite(x) || !isfinite(v) || x <= 0.0f || x > 10.0f ||
        v <= 0.0f || dwell == 0U || timeout < BALANCE_FRESH_MS || timeout > 5000U) return false;
    balance.judge.position_tolerance_mm = x;
    balance.judge.speed_tolerance_mm_s = v;
    balance.judge.dwell_ms = dwell;
    balance.judge.vision_timeout_ms = timeout;
    return true;
}
/* Legacy gain APIs deliberately reject incompatible units. */
bool BalanceApp_SetPositionConfig(float a, float b) { (void)a; (void)b; return false; }
bool BalanceApp_SetVelocityConfig(float a, float b, float c) { (void)a; (void)b; (void)c; return false; }
bool BalanceApp_SetBiasConfig(float a, float b) { (void)a; (void)b; return false; }
bool BalanceApp_SetChassisFeedforwardConfig(float a, float b, float c) { (void)a; (void)b; (void)c; return false; }
bool BalanceApp_SetVelocityDampingConfig(float a, float b) { (void)a; (void)b; return false; }
bool BalanceApp_SetBrakeConfig(float a, float b) { (void)a; (void)b; return false; }
bool BalanceApp_SetSafeConfig(float a, float b, float c, float d) { (void)a; (void)b; (void)c; (void)d; return false; }
bool BalanceApp_SetActuatorConfig(float a, float b, float c, float d) { (void)a; (void)b; (void)c; (void)d; return false; }

BalanceApp_State_t BalanceApp_GetState(void) { return balance.state; }
const BallEstimator_t *BalanceApp_GetEstimator(void) { return &balance.observation; }
const BallEstimator_Config_t *BalanceApp_GetEstimatorConfig(void) { return &balance.observation_limits; }
const BallCascade_Config_t *BalanceApp_GetCascadeConfig(void) { return &balance.legacy_config; }
const BallCascade_Output_t *BalanceApp_GetCascadeOutput(void) { return &balance.diagnostics; }
const BalanceApp_JudgeConfig_t *BalanceApp_GetJudgeConfig(void) { return &balance.judge; }
const BalanceApp_OpenTask3Config_t *BalanceApp_GetOpenTask3Config(void) { return &balance.open; }
const SwingEncoderFeedback_t *BalanceApp_GetEncoderFeedback(void) { return &balance.encoder; }
const BallReferenceConfig *BalanceApp_GetReferenceConfig(void) { return &balance.config; }
const BalanceApp_PreActionConfig_t *BalanceApp_GetPreActionConfig(void) { return &balance.pre_action; }
uint32_t BalanceApp_GetElapsedMs(void)
{
    if (balance.completed) return balance.completed_ms;
    if (!BalanceApp_Active()) return 0U;
    return HAL_GetTick() - balance.started_ms;
}
const char *BalanceApp_GetStateText(void)
{
    switch (balance.state)
    {
    case BALANCE_STATE_DISABLED: return "DISABLED";
    case BALANCE_STATE_WAIT_VISION: return "WAIT_VISION";
    case BALANCE_STATE_HOLD_TARGET: return "HOLD_TARGET";
    case BALANCE_STATE_MOVE_POS_5: return "MOVE_POS_5";
    case BALANCE_STATE_MOVE_NEG_5: return "MOVE_NEG_5";
    case BALANCE_STATE_HOLD_NEG_5: return "HOLD_NEG_5";
    case BALANCE_STATE_OPEN_POS: return "OPEN_POS";
    case BALANCE_STATE_OPEN_NEG: return "OPEN_NEG";
    case BALANCE_STATE_OPEN_HOLD: return "OPEN_HOLD";
    case BALANCE_STATE_DONE: return "DONE";
    default: return "FAULT";
    }
}
const char *BalanceApp_GetFaultText(void)
{
    switch (balance.fault)
    {
    case BALANCE_FAULT_NONE: return "NONE";
    case BALANCE_FAULT_STOP: return "STOP";
    case BALANCE_FAULT_SIM_REQUIRED: return "SIM_REQUIRED";
    case BALANCE_FAULT_HARDWARE_REQUIRED: return "HARDWARE_REQUIRED";
    case BALANCE_FAULT_OUTER_ACTIVE: return "OUTER_ACTIVE";
    case BALANCE_FAULT_VISION_INVALID: return "VISION_INVALID";
    case BALANCE_FAULT_VISION_TIMEOUT: return "VISION_TIMEOUT";
    case BALANCE_FAULT_ENCODER_INVALID: return "ENCODER_INVALID";
    default: return "UNKNOWN";
    }
}
void BalanceApp_SendReferenceConfig(void)
{
    SpeedConsole_Printf("@BALCFG,ALG=REF,KP=%.4f,KI=%.4f,KD=%.4f,KFF=%.4f,KFF2=%.4f,DZ=%.2f,CPR=%.1f,ANG=%.1f,HZMAX=%.1f,POS=%.2f,NEG=%.2f,START=%.2f,STOP=%.2f,TRK=%.0f/%.0f/%.0f,PRE=%.1f/%u/%u/%.3f,REV=%u\r\n",
        balance.config.kp, balance.config.ki, balance.config.kd, balance.config.kff, balance.config.kff2,
        balance.config.deadzone_mm,
        balance.config.encoder_counts_per_rev, balance.config.max_angle_deg, balance.config.max_step_hz,
        balance.config.positive_output_scale, balance.config.negative_output_scale,
        balance.config.start_threshold_deg, balance.config.stop_threshold_deg,
        balance.config.slow_step_hz, balance.config.medium_step_hz, balance.config.fast_step_hz,
        balance.pre_action.launch_angle_deg, (unsigned int)balance.pre_action.launch_delay_ms,
        (unsigned int)balance.pre_action.launch_hold_ms, balance.pre_action.accel_ff_deg_per_cm_s2,
        balance.reversed ? 1U : 0U);
}
void BalanceApp_SendStatus(void)
{
    SpeedConsole_Printf("@BAL,ALG=REF,S=%s,T=%lu,TG=%.1f,X=%.1f,V=%.1f,AGE=%lu,SA=%lu,SEQ=%lu,VU=%lu,QC=%ld,QREF=%.1f,QE=%.1f,PH=%.1f,SAT=%u,GAP=%u,PASS=%u,FLT=%s,SIM=%u,HW=%u,REV=%u,CA=%.1f,CFF=%.2f\r\n",
        BalanceApp_GetStateText(), (unsigned long)BalanceApp_GetElapsedMs(),
        balance.output.target_x_mm, balance.observation.x_hat_mm, balance.observation.v_hat_mm_s,
        (unsigned long)BallEstimator_AgeMs(&balance.observation, HAL_GetTick()),
        (unsigned long)balance.source_age_ms, (unsigned long)balance.observation.last_sequence,
        (unsigned long)balance.vision_updates, (long)balance.encoder.q_count,
        balance.controller.q_ref_count, balance.controller.q_ref_count - (float)balance.encoder.q_count,
        balance.command.requested_pulse_hz, (unsigned int)balance.output.limited, balance.gap ? 1U : 0U,
        balance.task3 && balance.completed && balance.completed_ms <= BALANCE_T3_REQUIREMENT_MS ? 1U : 0U,
        BalanceApp_GetFaultText(), balance.simulation ? 1U : 0U, balance.hardware_ready ? 1U : 0U,
        balance.reversed ? 1U : 0U,
        balance.chassis_kf.accel_out_cm_s2,
        balance.chassis_ff_deg);
}
void BalanceApp_Telemetry_Task(void)
{
    if (BalanceApp_Active()) BalanceApp_SendStatus();
}
