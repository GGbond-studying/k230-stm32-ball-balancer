#include "swing_app.h"

#include "balance_app.h"
#include "bsp_swing_actuator.h"
#include "bsp_swing_encoder.h"
#include "halport_swing.h"
#include "speed_console.h"
#include "main.h"

#include <math.h>
#include <string.h>

#define SWING_WORKING_Q_MIN_COUNT  (-280)
#define SWING_WORKING_Q_MAX_COUNT  (355)
/*
 * Unlocked reference-tracking ceiling: matches 2026-H-balance's 2200 Hz fast
 * bin (247.5 deg/s at 16x microstep) with room up to 3200 Hz while still
 * bounded by the working q soft limits and smooth acceleration ramp.
 */
#define SWING_WORKING_MAX_STEP_HZ        6400.0f
#define SWING_BALANCE_START_HZ           140.0f
#define SWING_BALANCE_STOP_SNAP_HZ       260.0f
#define SWING_BALANCE_ACCEL_HZ_PER_S     45000.0f
#define SWING_BALANCE_DECEL_HZ_PER_S     55000.0f
#define SWING_BALANCE_REV_DECEL_HZ_PER_S 85000.0f
#define SWING_MIN_EFFECTIVE_STEP_HZ 10.0f
#define SWING_QDOT_TARGET_LIMIT_COUNT_S 180.0f
#define SWING_QDOT_DEADBAND_COUNT_S     0.5f
/* Fast enough for ball braking; electrical direction reversal still has a guard. */
#define SWING_VELOCITY_SLEW_HZ_PER_S    4000.0f
#define SWING_VELOCITY_D_FILTER_HZ      5.0f
#define SWING_DEFAULT_VELOCITY_INTEGRAL_LIMIT_HZ 160.0f
#define SWING_DEFAULT_VELOCITY_MAX_HZ            160.0f
/* At 10 Hz a burst must last at least one complete STEP period. */
#define SWING_MIN_PULSE_BURST_MS        120U

typedef enum
{
    SWING_LIMIT_BLOCK_NONE = 0,
    SWING_LIMIT_BLOCK_MIN,
    SWING_LIMIT_BLOCK_MAX
} SwingLimitBlock_t;

typedef struct
{
    bool manually_homed;
    bool bench_active;
    float bench_velocity_hz;
    bool velocity_bench_active;
    bool balance_velocity_active;
    float velocity_target_count_s;
    float velocity_kp_hz_per_count_s;
    float velocity_ki_hz_per_count;
    float velocity_kd_hz_s_per_count;
    float velocity_integral_limit_hz;
    float velocity_min_effective_hz;
    float velocity_max_hz;
    float velocity_integral_hz;
    float velocity_last_error_count_s;
    float velocity_filtered_derivative_count_s2;
    float velocity_applied_request_hz;
    uint32_t velocity_last_ms;
    uint32_t velocity_min_burst_until_ms;
    bool velocity_pid_initialized;
    float balance_applied_hz;
    uint32_t balance_slew_last_ms;
    bool balance_slew_initialized;
    uint8_t enc_wake_phase;
    uint32_t enc_wake_started_ms;
    int32_t enc_wake_origin_q;
    bool return_zero_active;
    SwingLimitBlock_t limit_block;
} SwingApp_Context_t;

static SwingApp_Context_t swing;

static SwingLimitBlock_t SwingApp_GetOutwardLimitBlock(int32_t q_count,
                                                        float requested_hz)
{
    if (requested_hz <= -1.0f && q_count <= SWING_WORKING_Q_MIN_COUNT)
    {
        return SWING_LIMIT_BLOCK_MIN;
    }
    if (requested_hz >= 1.0f && q_count >= SWING_WORKING_Q_MAX_COUNT)
    {
        return SWING_LIMIT_BLOCK_MAX;
    }
    return SWING_LIMIT_BLOCK_NONE;
}

static const char *SwingApp_GetLimitBlockText(void)
{
    switch (swing.limit_block)
    {
    case SWING_LIMIT_BLOCK_MIN: return "MIN";
    case SWING_LIMIT_BLOCK_MAX: return "MAX";
    default:                    return "NONE";
    }
}

static float SwingApp_Clamp(float value, float lower, float upper)
{
    if (value < lower)
    {
        return lower;
    }
    if (value > upper)
    {
        return upper;
    }
    return value;
}

static void SwingApp_ResetVelocityBench(void)
{
    swing.velocity_bench_active = false;
    swing.velocity_target_count_s = 0.0f;
    swing.velocity_integral_hz = 0.0f;
    swing.velocity_last_error_count_s = 0.0f;
    swing.velocity_filtered_derivative_count_s2 = 0.0f;
    swing.velocity_applied_request_hz = 0.0f;
    swing.velocity_last_ms = 0U;
    swing.velocity_min_burst_until_ms = 0U;
    swing.velocity_pid_initialized = false;
}

static float SwingApp_UpdateVelocityControl(const BspSwingEncoder_Status_t *encoder,
                                            float target_count_s,
                                            uint32_t now_ms)
{
    float dt_s;
    float error_count_s;
    float candidate_integral_hz;
    float raw_derivative_count_s2;
    float derivative_alpha;
    float raw_hz;
    float limited_hz;
    float max_delta_hz;
    bool in_minimum_burst;
    bool minimum_output_required = false;

    target_count_s = SwingApp_Clamp(target_count_s,
                                    -SWING_QDOT_TARGET_LIMIT_COUNT_S,
                                    SWING_QDOT_TARGET_LIMIT_COUNT_S);
    swing.velocity_target_count_s = target_count_s;
    if (swing.velocity_last_ms == 0U)
    {
        swing.velocity_last_ms = now_ms;
        swing.velocity_last_error_count_s = target_count_s - encoder->qdot_count_s;
        swing.velocity_filtered_derivative_count_s2 = 0.0f;
        swing.velocity_pid_initialized = true;
        return 0.0f;
    }

    dt_s = (float)(now_ms - swing.velocity_last_ms) * 0.001f;
    if (now_ms == swing.velocity_last_ms)
    {
        return swing.velocity_applied_request_hz;
    }
    swing.velocity_last_ms = now_ms;
    if (dt_s <= 0.0f || dt_s > 0.100f)
    {
        SwingApp_ResetVelocityBench();
        return 0.0f;
    }

    if (fabsf(target_count_s) < SWING_QDOT_DEADBAND_COUNT_S)
    {
        swing.velocity_integral_hz = 0.0f;
        swing.velocity_last_error_count_s = 0.0f;
        swing.velocity_filtered_derivative_count_s2 = 0.0f;
        swing.velocity_applied_request_hz = 0.0f;
        swing.velocity_min_burst_until_ms = 0U;
        swing.velocity_pid_initialized = false;
        return 0.0f;
    }

    /*
     * A ball-braking request may need the crank to reverse before the ball
     * crosses the visual end.  Do not spend more than a second slewing a
     * 20/30 Hz request through zero: stop STEP now, then the actuator layer
     * applies its 2 ms low-pulse guard before it changes DIR on the next call.
     */
    if ((target_count_s > 0.0f && swing.velocity_applied_request_hz < -1.0f) ||
        (target_count_s < 0.0f && swing.velocity_applied_request_hz > 1.0f))
    {
        swing.velocity_integral_hz = 0.0f;
        swing.velocity_last_error_count_s = 0.0f;
        swing.velocity_filtered_derivative_count_s2 = 0.0f;
        swing.velocity_applied_request_hz = 0.0f;
        swing.velocity_min_burst_until_ms = 0U;
        return 0.0f;
    }

    error_count_s = target_count_s - encoder->qdot_count_s;
    if (!swing.velocity_pid_initialized)
    {
        swing.velocity_last_error_count_s = error_count_s;
        swing.velocity_filtered_derivative_count_s2 = 0.0f;
        swing.velocity_pid_initialized = true;
    }
    raw_derivative_count_s2 = (error_count_s - swing.velocity_last_error_count_s) / dt_s;
    derivative_alpha = (SWING_VELOCITY_D_FILTER_HZ * dt_s) /
                       (1.0f + SWING_VELOCITY_D_FILTER_HZ * dt_s);
    swing.velocity_filtered_derivative_count_s2 +=
        derivative_alpha * (raw_derivative_count_s2 - swing.velocity_filtered_derivative_count_s2);
    swing.velocity_last_error_count_s = error_count_s;
    candidate_integral_hz = swing.velocity_integral_hz +
                            swing.velocity_ki_hz_per_count * error_count_s * dt_s;
    candidate_integral_hz = SwingApp_Clamp(candidate_integral_hz,
                                            -swing.velocity_integral_limit_hz,
                                            swing.velocity_integral_limit_hz);
    raw_hz = swing.velocity_kp_hz_per_count_s * error_count_s +
             candidate_integral_hz +
             swing.velocity_kd_hz_s_per_count *
                 swing.velocity_filtered_derivative_count_s2;
    limited_hz = SwingApp_Clamp(raw_hz,
                                -swing.velocity_max_hz,
                                swing.velocity_max_hz);

    /* Do not reverse merely because the quantised speed estimate overshoots. */
    if ((target_count_s > 0.0f && limited_hz <= 0.0f) ||
        (target_count_s < 0.0f && limited_hz >= 0.0f))
    {
        limited_hz = 0.0f;
        swing.velocity_integral_hz *= 0.5f;
    }
    else if ((raw_hz == limited_hz) ||
             (raw_hz > limited_hz && error_count_s < 0.0f) ||
             (raw_hz < limited_hz && error_count_s > 0.0f))
    {
        swing.velocity_integral_hz = candidate_integral_hz;
    }

    /* A non-zero target may require the measured minimum STEP rate to move. */
    if (limited_hz > 0.0f && limited_hz < swing.velocity_min_effective_hz)
    {
        limited_hz = swing.velocity_min_effective_hz;
        minimum_output_required = true;
    }
    else if (limited_hz < 0.0f && limited_hz > -swing.velocity_min_effective_hz)
    {
        limited_hz = -swing.velocity_min_effective_hz;
        minimum_output_required = true;
    }

    in_minimum_burst = (swing.velocity_min_burst_until_ms != 0U) &&
                       ((int32_t)(now_ms - swing.velocity_min_burst_until_ms) < 0);
    if (in_minimum_burst)
    {
        /* A short true 10 Hz burst is needed; do not slew it below 10 Hz. */
        limited_hz = target_count_s > 0.0f ?
                         swing.velocity_min_effective_hz :
                         -swing.velocity_min_effective_hz;
        swing.velocity_applied_request_hz = limited_hz;
        return limited_hz;
    }

    max_delta_hz = SWING_VELOCITY_SLEW_HZ_PER_S * dt_s;
    limited_hz = SwingApp_Clamp(limited_hz,
                                swing.velocity_applied_request_hz - max_delta_hz,
                                swing.velocity_applied_request_hz + max_delta_hz);
    if ((minimum_output_required ||
         (fabsf(limited_hz) > 0.0f &&
          fabsf(limited_hz) < swing.velocity_min_effective_hz)) &&
        ((target_count_s > 0.0f && limited_hz > 0.0f) ||
         (target_count_s < 0.0f && limited_hz < 0.0f)))
    {
        limited_hz = target_count_s > 0.0f ?
                         swing.velocity_min_effective_hz :
                         -swing.velocity_min_effective_hz;
        swing.velocity_min_burst_until_ms = now_ms + SWING_MIN_PULSE_BURST_MS;
    }
    swing.velocity_applied_request_hz = limited_hz;
    return limited_hz;
}

void SwingApp_Init(void)
{
    (void)memset(&swing, 0, sizeof(swing));
    BspSwingActuator_Init();
    BspSwingEncoder_Init();
    /* User-selected balance baseline; still bounded by q soft limits. */
    swing.velocity_kp_hz_per_count_s = 1.50f;
    swing.velocity_ki_hz_per_count = 0.50f;
    swing.velocity_kd_hz_s_per_count = 0.0f;
    swing.velocity_integral_limit_hz = SWING_DEFAULT_VELOCITY_INTEGRAL_LIMIT_HZ;
    swing.velocity_min_effective_hz = SWING_MIN_EFFECTIVE_STEP_HZ;
    /* Safe startup tuning baseline; the absolute hardware ceiling remains 160 Hz. */
    swing.velocity_max_hz = SWING_DEFAULT_VELOCITY_MAX_HZ;
    BalanceApp_SetHardwareReady(false);
}

bool SwingApp_Arm(void)
{
    if (BalanceApp_IsOuterControlActive())
    {
        return false;
    }
    if (!BspSwingActuator_Arm())
    {
        return false;
    }
    if (swing.enc_wake_phase == 0U &&
        !BspSwingEncoder_GetStatus()->valid &&
        !BspSwingEncoder_GetStatus()->fault_latched)
    {
        swing.enc_wake_phase = 1U;
        swing.enc_wake_started_ms = HAL_GetTick();
        swing.enc_wake_origin_q = BspSwingEncoder_GetStatus()->q_count;
    }
    return true;
}

static float SwingApp_RampBalanceRequestHz(float target_hz, uint32_t now_ms)
{
    float dt_s;
    float cur;
    float cur_mag;
    float tgt_mag;
    float applied_mag;

    target_hz = SwingApp_Clamp(target_hz,
                               -SWING_WORKING_MAX_STEP_HZ,
                               SWING_WORKING_MAX_STEP_HZ);
    if (!swing.balance_slew_initialized)
    {
        dt_s = 0.001f;
    }
    else
    {
        dt_s = (float)(now_ms - swing.balance_slew_last_ms) * 0.001f;
        if (dt_s < 0.001f)
        {
            dt_s = 0.001f;
        }
        else if (dt_s > 0.050f)
        {
            dt_s = 0.050f;
        }
    }
    swing.balance_slew_last_ms = now_ms;
    swing.balance_slew_initialized = true;

    cur = swing.balance_applied_hz;
    cur_mag = fabsf(cur);
    tgt_mag = fabsf(target_hz);

    if (tgt_mag < 1.0f)
    {
        if (cur_mag <= SWING_BALANCE_STOP_SNAP_HZ)
        {
            swing.balance_applied_hz = 0.0f;
        }
        else
        {
            applied_mag = cur_mag - SWING_BALANCE_DECEL_HZ_PER_S * dt_s;
            if (applied_mag < 0.0f)
            {
                applied_mag = 0.0f;
            }
            swing.balance_applied_hz = (cur > 0.0f) ? applied_mag : -applied_mag;
        }
        return swing.balance_applied_hz;
    }

    if (cur_mag >= 1.0f && target_hz * cur < 0.0f)
    {
        if (cur_mag <= SWING_BALANCE_STOP_SNAP_HZ)
        {
            applied_mag = (tgt_mag < SWING_BALANCE_START_HZ) ? tgt_mag : SWING_BALANCE_START_HZ;
            swing.balance_applied_hz = (target_hz > 0.0f) ? applied_mag : -applied_mag;
        }
        else
        {
            applied_mag = cur_mag - SWING_BALANCE_REV_DECEL_HZ_PER_S * dt_s;
            if (applied_mag < SWING_BALANCE_STOP_SNAP_HZ)
            {
                swing.balance_applied_hz = 0.0f;
            }
            else
            {
                swing.balance_applied_hz = (cur > 0.0f) ? applied_mag : -applied_mag;
            }
        }
        return swing.balance_applied_hz;
    }

    if (cur_mag < 1.0f)
    {
        applied_mag = (tgt_mag < SWING_BALANCE_START_HZ) ? tgt_mag : SWING_BALANCE_START_HZ;
        swing.balance_applied_hz = (target_hz > 0.0f) ? applied_mag : -applied_mag;
        return swing.balance_applied_hz;
    }

    if (tgt_mag > cur_mag)
    {
        applied_mag = (cur_mag < SWING_BALANCE_START_HZ) ? SWING_BALANCE_START_HZ : cur_mag;
        applied_mag += SWING_BALANCE_ACCEL_HZ_PER_S * dt_s;
        if (applied_mag > tgt_mag)
        {
            applied_mag = tgt_mag;
        }
    }
    else
    {
        applied_mag = cur_mag - SWING_BALANCE_DECEL_HZ_PER_S * dt_s;
        if (applied_mag < tgt_mag)
        {
            applied_mag = tgt_mag;
        }
    }
    swing.balance_applied_hz = (target_hz > 0.0f) ? applied_mag : -applied_mag;
    return swing.balance_applied_hz;
}

void SwingApp_Disable(void)
{
    swing.bench_active = false;
    swing.balance_velocity_active = false;
    SwingApp_ResetVelocityBench();
    swing.balance_applied_hz = 0.0f;
    swing.balance_slew_last_ms = 0U;
    swing.balance_slew_initialized = false;
    swing.enc_wake_phase = 0U;
    swing.manually_homed = false;
    swing.return_zero_active = false;
    swing.limit_block = SWING_LIMIT_BLOCK_NONE;
    BalanceApp_SetHardwareReady(false);
    BspSwingActuator_Disable();
}

void SwingApp_Stop(void)
{
    swing.bench_active = false;
    swing.balance_velocity_active = false;
    SwingApp_ResetVelocityBench();
    swing.balance_applied_hz = 0.0f;
    swing.balance_slew_last_ms = 0U;
    swing.balance_slew_initialized = false;
    swing.enc_wake_phase = 0U;
    swing.return_zero_active = false;
    BspSwingActuator_Stop();
}

bool SwingApp_SetManualHome(void)
{
    const BspSwingActuator_Status_t *actuator = BspSwingActuator_GetStatus();

    if (!actuator->enabled || !BspSwingEncoder_GetStatus()->valid ||
        swing.enc_wake_phase == 1U || swing.enc_wake_phase == 2U ||
        BalanceApp_IsOuterControlActive() ||
        BalanceApp_IsHardwareSessionActive())
    {
        return false;
    }
    SwingApp_Stop();
    BspSwingEncoder_SetZero();
    swing.manually_homed = true;
    swing.return_zero_active = false;
    swing.limit_block = SWING_LIMIT_BLOCK_NONE;
    BalanceApp_SetHardwareReady(true);
    return true;
}

bool SwingApp_RequestReturnToZero(void)
{
    if (!SwingApp_IsArmedAndHomed() ||
        BalanceApp_IsOuterControlActive() ||
        BalanceApp_IsHardwareSessionActive())
    {
        return false;
    }
    swing.bench_active = false;
    swing.balance_velocity_active = false;
    SwingApp_ResetVelocityBench();
    swing.return_zero_active = true;
    return true;
}

bool SwingApp_SetBenchVelocityHz(float signed_hz)
{
    if (!swing.manually_homed || BalanceApp_IsOuterControlActive() ||
        BalanceApp_IsHardwareSessionActive() ||
        !isfinite(signed_hz))
    {
        return false;
    }
    signed_hz = SwingApp_Clamp(signed_hz,
                                -SWING_WORKING_MAX_STEP_HZ,
                                SWING_WORKING_MAX_STEP_HZ);
    swing.limit_block = SwingApp_GetOutwardLimitBlock(
        BspSwingEncoder_GetStatus()->q_count, signed_hz);
    if (swing.limit_block != SWING_LIMIT_BLOCK_NONE ||
        !BspSwingActuator_SetVelocityHz(signed_hz))
    {
        return false;
    }
    SwingApp_ResetVelocityBench();
    swing.return_zero_active = false;
    swing.bench_velocity_hz = signed_hz;
    swing.bench_active = fabsf(signed_hz) >= 1.0f;
    return true;
}

bool SwingApp_SetVelocityTargetCountPerSecond(float signed_qdot_count_s)
{
    float new_target_count_s;

    if (!swing.manually_homed || BalanceApp_IsOuterControlActive() ||
        BalanceApp_IsHardwareSessionActive() || !isfinite(signed_qdot_count_s))
    {
        return false;
    }

    new_target_count_s = SwingApp_Clamp(signed_qdot_count_s,
                                        -SWING_QDOT_TARGET_LIMIT_COUNT_S,
                                        SWING_QDOT_TARGET_LIMIT_COUNT_S);
    /* Same-direction retuning must not tear down the active STEP train. */
    if (swing.velocity_bench_active &&
        (new_target_count_s * swing.velocity_target_count_s > 0.0f))
    {
        swing.velocity_target_count_s = new_target_count_s;
        return true;
    }

    swing.bench_active = false;
    swing.balance_velocity_active = false;
    swing.return_zero_active = false;
    BspSwingActuator_Stop();
    SwingApp_ResetVelocityBench();
    swing.velocity_target_count_s = new_target_count_s;
    swing.velocity_bench_active = fabsf(swing.velocity_target_count_s) >=
                                  SWING_QDOT_DEADBAND_COUNT_S;
    return true;
}

bool SwingApp_SetVelocityConfig(float kp_hz_per_count_s,
                                float ki_hz_per_count,
                                float min_effective_hz,
                                float max_hz)
{
    return SwingApp_SetVelocityPidConfig(kp_hz_per_count_s,
                                         ki_hz_per_count,
                                         swing.velocity_kd_hz_s_per_count,
                                         swing.velocity_integral_limit_hz,
                                         min_effective_hz,
                                         max_hz);
}

bool SwingApp_SetVelocityPidConfig(float kp_hz_per_count_s,
                                   float ki_hz_per_count,
                                   float kd_hz_s_per_count,
                                   float integral_limit_hz,
                                   float min_effective_hz,
                                   float max_hz)
{
    if (!isfinite(kp_hz_per_count_s) || !isfinite(ki_hz_per_count) ||
        !isfinite(kd_hz_s_per_count) || !isfinite(integral_limit_hz) ||
        !isfinite(min_effective_hz) || !isfinite(max_hz) ||
        kp_hz_per_count_s < 0.0f || ki_hz_per_count < 0.0f ||
        kd_hz_s_per_count < 0.0f || integral_limit_hz <= 0.0f ||
        min_effective_hz < SWING_MIN_EFFECTIVE_STEP_HZ ||
        max_hz < min_effective_hz || max_hz > SWING_WORKING_MAX_STEP_HZ)
    {
        return false;
    }

    SwingApp_Stop();
    swing.velocity_kp_hz_per_count_s = kp_hz_per_count_s;
    swing.velocity_ki_hz_per_count = ki_hz_per_count;
    swing.velocity_kd_hz_s_per_count = kd_hz_s_per_count;
    swing.velocity_integral_limit_hz = integral_limit_hz;
    swing.velocity_min_effective_hz = min_effective_hz;
    swing.velocity_max_hz = max_hz;
    return true;
}

bool SwingApp_SetDirectionReversed(bool reversed)
{
    if (swing.manually_homed)
    {
        return false;
    }
    return BspSwingActuator_SetDirectionReversed(reversed);
}

bool SwingApp_SetEncoderReversed(bool reversed)
{
    if (swing.manually_homed)
    {
        return false;
    }
    BalanceApp_Stop();
    SwingApp_Stop();
    BspSwingEncoder_SetCountReversed(reversed);
    return true;
}

bool SwingApp_IsArmedAndHomed(void)
{
    return swing.manually_homed && BspSwingActuator_GetStatus()->enabled;
}

bool SwingApp_IsBenchActive(void)
{
    return swing.bench_active;
}

bool SwingApp_IsVelocityBenchActive(void)
{
    return swing.velocity_bench_active;
}

void SwingApp_Task(void)
{
    const BspSwingEncoder_Status_t *encoder;
    SwingActuatorCommand_t command;
    float requested_hz = 0.0f;
    bool has_request = false;
    uint32_t now_ms = HAL_GetTick();

    BspSwingEncoder_Task(now_ms);
    encoder = BspSwingEncoder_GetStatus();
    if (!BalanceApp_IsSimulationEnabled())
    {
        BalanceApp_SwingEncoder_SetFeedback(encoder->q_count,
                                            encoder->qdot_count_s,
                                            encoder->valid);
    }

    if (BspSwingActuator_GetStatus()->enabled &&
        !swing.manually_homed &&
        (swing.enc_wake_phase == 1U || swing.enc_wake_phase == 2U))
    {
        uint32_t wake_elapsed = now_ms - swing.enc_wake_started_ms;
        if (encoder->fault_latched)
        {
            swing.enc_wake_phase = 0U;
            BspSwingActuator_Stop();
        }
        else if (swing.enc_wake_phase == 1U)
        {
            if ((encoder->q_count - swing.enc_wake_origin_q) >= 8 || wake_elapsed >= 90U)
            {
                swing.enc_wake_phase = 2U;
                swing.enc_wake_started_ms = now_ms;
                BspSwingActuator_Stop();
            }
            else
            {
                (void)BspSwingActuator_SetVelocityHz(240.0f);
            }
            BspSwingActuator_Task(now_ms);
            return;
        }
        else
        {
            if (encoder->q_count <= swing.enc_wake_origin_q || wake_elapsed >= 110U)
            {
                swing.enc_wake_phase = 3U;
                BspSwingActuator_Stop();
            }
            else
            {
                (void)BspSwingActuator_SetVelocityHz(-240.0f);
            }
            BspSwingActuator_Task(now_ms);
            return;
        }
    }

    if (!SwingApp_IsArmedAndHomed())
    {
        swing.balance_applied_hz = 0.0f;
        swing.balance_slew_initialized = false;
        BspSwingActuator_Stop();
    }
    else if (swing.bench_active)
    {
        swing.balance_applied_hz = 0.0f;
        swing.balance_slew_initialized = false;
        requested_hz = swing.bench_velocity_hz;
        has_request = true;
    }
    else if (swing.velocity_bench_active)
    {
        swing.balance_applied_hz = 0.0f;
        swing.balance_slew_initialized = false;
        if (!encoder->valid)
        {
            /* Closed-loop bench mode must never continue as open-loop drive. */
            SwingApp_ResetVelocityBench();
            BspSwingActuator_Stop();
        }
        else
        {
            requested_hz = SwingApp_UpdateVelocityControl(encoder,
                                                           swing.velocity_target_count_s,
                                                           now_ms);
            has_request = true;
        }
    }
    else if (BalanceApp_IsHardwareControlActive())
    {
        command = BalanceApp_SwingActuator_GetCommand();
        if (command.valid && isfinite(command.requested_pulse_hz))
        {
            if (!encoder->valid)
            {
                BalanceApp_Stop();
                SwingApp_ResetVelocityBench();
                swing.balance_applied_hz = 0.0f;
                swing.balance_slew_initialized = false;
                BspSwingActuator_Stop();
            }
            else
            {
                /* REF already closes encoder POSITION and returns STEP Hz.
                   Smooth acceleration avoids stepper stall without holding back braking. */
                SwingApp_ResetVelocityBench();
                swing.balance_velocity_active = false;
                requested_hz = SwingApp_RampBalanceRequestHz(command.requested_pulse_hz, now_ms);
                has_request = true;
            }
        }
        else
        {
            swing.balance_applied_hz = 0.0f;
            swing.balance_slew_initialized = false;
        }
    }
    else if (BalanceApp_CanAutoRecoverVision() && encoder->valid)
    {
        int32_t recover_q = BalanceApp_GetVisionRecoverTargetQ();
        float recover_target_hz = 0.0f;
        if (encoder->q_count > recover_q + 4)
        {
            recover_target_hz = -440.0f;
        }
        else if (encoder->q_count < recover_q - 4)
        {
            recover_target_hz = 440.0f;
        }
        requested_hz = SwingApp_RampBalanceRequestHz(recover_target_hz, now_ms);
        has_request = fabsf(requested_hz) >= 1.0f;
    }
    else if (swing.return_zero_active && encoder->valid)
    {
        float zero_target_hz = 0.0f;
        if (encoder->q_count > 4)
        {
            zero_target_hz = -640.0f;
        }
        else if (encoder->q_count < -4)
        {
            zero_target_hz = 640.0f;
        }
        requested_hz = SwingApp_RampBalanceRequestHz(zero_target_hz, now_ms);
        has_request = fabsf(requested_hz) >= 1.0f;
        if (encoder->q_count >= -4 && encoder->q_count <= 4 && !has_request)
        {
            swing.return_zero_active = false;
        }
    }
    else
    {
        swing.balance_applied_hz = 0.0f;
        swing.balance_slew_initialized = false;
    }

    if (has_request)
    {
        swing.limit_block = SwingApp_GetOutwardLimitBlock(encoder->q_count,
                                                           requested_hz);
        if (swing.limit_block != SWING_LIMIT_BLOCK_NONE)
        {
            swing.bench_active = false;
            swing.balance_velocity_active = false;
            SwingApp_ResetVelocityBench();
            swing.balance_applied_hz = 0.0f;
            swing.balance_slew_initialized = false;
            /* Block outward pulses at the soft limit without killing active ball control. */
            BspSwingActuator_Stop();
        }
        else
        {
            requested_hz = SwingApp_Clamp(requested_hz,
                                           -SWING_WORKING_MAX_STEP_HZ,
                                           SWING_WORKING_MAX_STEP_HZ);
            (void)BspSwingActuator_SetVelocityHz(requested_hz);
        }
    }
    else if (!swing.bench_active)
    {
        if (swing.balance_velocity_active)
        {
            SwingApp_ResetVelocityBench();
            swing.balance_velocity_active = false;
        }
        BspSwingActuator_Stop();
    }

    BspSwingActuator_Task(now_ms);
}

void SwingApp_Telemetry_Task(void)
{
    SwingApp_SendStatus();
}

void SwingApp_SendStatus(void)
{
    const BspSwingActuator_Status_t *actuator = BspSwingActuator_GetStatus();
    const BspSwingEncoder_Status_t *encoder = BspSwingEncoder_GetStatus();

    (void)SpeedConsole_Printf(
        "@SWING,S=%s,EN=%u,HOME=%u,BENCH=%u,VEL=%u,Q=%ld,QD=%.1f,OK=%lu,ILL=%lu,EF=%u,EV=%u,AB=0x%X,EA=%u,EB=%u,Z=%lu,QZ=%ld,PWM=%u,DU=%.4f,REQ=%.1f,AP=%.1f,LIM=%d:%d,BLK=%s,DIR=%u,DIRPIN=%u,DIRREV=%u,ENCREV=%u\r\n",
        BspSwingActuator_GetStateText(),
        actuator->enabled ? 1U : 0U,
        swing.manually_homed ? 1U : 0U,
        swing.bench_active ? 1U : 0U,
        (swing.velocity_bench_active || swing.balance_velocity_active) ? 1U : 0U,
        (long)encoder->q_count,
        encoder->qdot_count_s,
        (unsigned long)encoder->legal_transition_count,
        (unsigned long)encoder->illegal_transition_count,
        encoder->fault_latched ? 1U : 0U,
        encoder->valid ? 1U : 0U,
        (unsigned int)BspSwingEncoder_GetRawAB(),
        BspSwingEncoder_HasSeenAEdge() ? 1U : 0U,
        BspSwingEncoder_HasSeenBEdge() ? 1U : 0U,
        (unsigned long)encoder->z_event_count,
        (long)encoder->q_count_at_last_z,
        encoder->pwm_valid ? 1U : 0U,
        encoder->pwm_duty,
        actuator->requested_hz,
        actuator->applied_hz,
        SWING_WORKING_Q_MIN_COUNT,
        SWING_WORKING_Q_MAX_COUNT,
        SwingApp_GetLimitBlockText(),
        actuator->direction_positive ? 1U : 0U,
        HalportSwing_ReadDirectionOutput() ? 1U : 0U,
        actuator->direction_reversed ? 1U : 0U,
        encoder->count_reversed ? 1U : 0U);
    (void)SpeedConsole_Printf(
        "@SWINGVEL,REF=%.1f,KP=%.3f,KI=%.3f,KD=%.3f,ILIM=%.1f,MIN=%.1f,MAX=%.1f\r\n",
        swing.velocity_target_count_s,
        swing.velocity_kp_hz_per_count_s,
        swing.velocity_ki_hz_per_count,
        swing.velocity_kd_hz_s_per_count,
        swing.velocity_integral_limit_hz,
        swing.velocity_min_effective_hz,
        swing.velocity_max_hz);
}
