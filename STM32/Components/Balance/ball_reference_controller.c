#include "ball_reference_controller.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/* Algorithm reference: https://github.com/good1example/2026-H-balance
 * ca760e90be740240d7c9a9ae9f11dcda17f8202a, user_driver/balance_pid.c + pid.c.
 * Source gains are initial tuning values, not validation of this mechanism.
 * Added here: actual-dt normalization, no setpoint derivative kick, atomic
 * invalid-input rejection, uniform orientation, finite-travel q limits and
 * the existing local 160 Hz default actuator ceiling.
 */

static bool finite_value(float value)
{
    return isfinite(value) != 0;
}

static float clamp_value(float value, float lower, float upper)
{
    if (value < lower) return lower;
    if (value > upper) return upper;
    return value;
}

static bool state_is_valid(const BallReferenceState *state)
{
    return state != NULL
        && finite_value(state->integral_mm)
        && finite_value(state->last_x_mm)
        && finite_value(state->last_target_mm)
        && finite_value(state->q_ref_count)
        && state->has_observation <= 1U
        && state->q_ref_valid <= 1U
        && state->tracking_active <= 1U;
}

static float clamp_q(const BallReferenceConfig *config, float q_count)
{
    float span = config->max_angle_deg
               * (config->encoder_counts_per_rev / 360.0f);
    q_count = clamp_value(q_count, config->q_zero_count - span,
                         config->q_zero_count + span);
    return clamp_value(q_count, config->q_min_count, config->q_max_count);
}

void BallReference_DefaultConfig(BallReferenceConfig *config)
{
    if (config == NULL) return;
    memset(config, 0, sizeof(*config));
    config->kp = 0.40f;
    config->ki = 0.018f;
    config->kd = 5.0f;
    config->kff = -0.325f;
    config->kff2 = -0.002f;
    config->deadzone_mm = 1.0f;
    config->integral_sep_mm = 10.0f;
    config->integral_limit_mm = 300.0f;
    config->positive_output_scale = 1.0f;
    config->negative_output_scale = 1.0f;
    config->max_angle_deg = 30.0f;
    config->encoder_counts_per_rev = 4096.0f;
    config->q_zero_count = 0.0f;
    config->q_min_count = -280.0f;
    config->q_max_count = 355.0f;
    config->min_dt_s = 0.001f;
    config->max_dt_s = 0.250f;
    config->start_threshold_deg = 0.60f;
    config->stop_threshold_deg = 0.25f;
    config->medium_threshold_deg = 4.0f;
    config->fast_threshold_deg = 14.0f;
    config->slow_step_hz = 260.0f;
    config->medium_step_hz = 900.0f;
    config->fast_step_hz = 2200.0f;
    config->max_step_hz = 2200.0f;
}

bool BallReference_ConfigIsValid(const BallReferenceConfig *config)
{
    float span;
    if (config == NULL) return false;
#define REQUIRE_FINITE(field) \
    do { if (!finite_value(config->field)) return false; } while (0)
    REQUIRE_FINITE(kp);
    REQUIRE_FINITE(ki);
    REQUIRE_FINITE(kd);
    REQUIRE_FINITE(kff);
    REQUIRE_FINITE(kff2);
    REQUIRE_FINITE(deadzone_mm);
    REQUIRE_FINITE(integral_sep_mm);
    REQUIRE_FINITE(integral_limit_mm);
    REQUIRE_FINITE(positive_output_scale);
    REQUIRE_FINITE(negative_output_scale);
    REQUIRE_FINITE(max_angle_deg);
    REQUIRE_FINITE(encoder_counts_per_rev);
    REQUIRE_FINITE(q_zero_count);
    REQUIRE_FINITE(q_min_count);
    REQUIRE_FINITE(q_max_count);
    REQUIRE_FINITE(min_dt_s);
    REQUIRE_FINITE(max_dt_s);
    REQUIRE_FINITE(start_threshold_deg);
    REQUIRE_FINITE(stop_threshold_deg);
    REQUIRE_FINITE(medium_threshold_deg);
    REQUIRE_FINITE(fast_threshold_deg);
    REQUIRE_FINITE(slow_step_hz);
    REQUIRE_FINITE(medium_step_hz);
    REQUIRE_FINITE(fast_step_hz);
    REQUIRE_FINITE(max_step_hz);
#undef REQUIRE_FINITE

    if (config->kp < 0.0f || config->ki < 0.0f || config->kd < 0.0f
        || config->deadzone_mm < 0.0f || config->deadzone_mm > 10.0f
        || config->integral_sep_mm < 0.0f
        || config->integral_limit_mm < 0.0f
        || config->positive_output_scale <= 0.0f
        || config->positive_output_scale > 2.0f
        || config->negative_output_scale <= 0.0f
        || config->negative_output_scale > 2.0f
        || config->max_angle_deg <= 0.0f || config->max_angle_deg > 180.0f
        || config->encoder_counts_per_rev / 360.0f <= 0.0f
        || config->q_min_count >= config->q_max_count
        || config->q_zero_count < config->q_min_count
        || config->q_zero_count > config->q_max_count
        || config->min_dt_s <= 0.0f
        || config->min_dt_s > BALL_REFERENCE_NOMINAL_DT_S
        || config->max_dt_s < BALL_REFERENCE_NOMINAL_DT_S
        || config->max_dt_s > 0.500f
        || config->stop_threshold_deg < 0.0f
        || config->start_threshold_deg <= config->stop_threshold_deg
        || config->medium_threshold_deg < config->start_threshold_deg
        || config->fast_threshold_deg <= config->medium_threshold_deg
        || config->slow_step_hz <= 0.0f
        || config->medium_step_hz < config->slow_step_hz
        || config->fast_step_hz < config->medium_step_hz
        || config->max_step_hz < 0.0f) return false;

    span = config->max_angle_deg
         * (config->encoder_counts_per_rev / 360.0f);
    return finite_value(span)
        && finite_value(config->q_zero_count - span)
        && finite_value(config->q_zero_count + span);
}

void BallReference_Reset(BallReferenceState *state)
{
    if (state != NULL) memset(state, 0, sizeof(*state));
}

void BallReference_ResetIntegral(BallReferenceState *state)
{
    if (state != NULL) state->integral_mm = 0.0f;
}

bool BallReference_AdjustTargetAngleDeg(BallReferenceState *state,
                                        const BallReferenceConfig *config,
                                        float base_oriented_deg,
                                        float extra_oriented_deg,
                                        float *out_final_axis_deg)
{
    float combined_deg;
    float limited_deg;
    float raw_q;
    float final_q;
    float counts_per_deg;

    if (!state_is_valid(state) || !BallReference_ConfigIsValid(config)
        || !finite_value(base_oriented_deg)
        || !finite_value(extra_oriented_deg))
    {
        return false;
    }

    combined_deg = base_oriented_deg + extra_oriented_deg;
    if (!finite_value(combined_deg)) return false;
    limited_deg = clamp_value(combined_deg, -config->max_angle_deg,
                              config->max_angle_deg);
    counts_per_deg = config->encoder_counts_per_rev / 360.0f;
    raw_q = config->q_zero_count + limited_deg * counts_per_deg;
    if (!finite_value(raw_q)) return false;
    final_q = clamp_q(config, raw_q);
    state->q_ref_count = final_q;
    state->q_ref_valid = 1U;
    if (out_final_axis_deg != NULL)
    {
        *out_final_axis_deg = (final_q - config->q_zero_count) / counts_per_deg;
    }
    return true;
}

bool BallReference_UpdatePosition(BallReferenceState *state,
                                 const BallReferenceConfig *config,
                                 float dt_s,
                                 float target_mm,
                                 float x_mm,
                                 float v_mm_s,
                                 float q_sign,
                                 bool fresh_observation,
                                 BallReferenceOutput *output)
{
    BallReferenceState next;
    BallReferenceOutput result;
    float normalized_dt;
    float raw_error_mm;
    float effective_error_mm;
    float integral;
    float raw_pid;
    float combined_deg;
    float oriented_deg;
    float limited_deg;
    float raw_q;
    float final_q;

    /* Rejection is transactional: never write state/output until every
     * input and calculated term has been checked. */
    if (!fresh_observation || output == NULL || !state_is_valid(state)
        || !BallReference_ConfigIsValid(config)
        || !finite_value(dt_s) || dt_s < config->min_dt_s
        || dt_s > config->max_dt_s
        || !finite_value(target_mm) || !finite_value(x_mm)
        || !finite_value(v_mm_s) || !finite_value(q_sign)
        || (q_sign != 1.0f && q_sign != -1.0f)) return false;

    next = *state;
    memset(&result, 0, sizeof(result));
    result.target_x_mm = target_mm;
    raw_error_mm = target_mm - x_mm;
    result.error_mm = raw_error_mm;
    if (!finite_value(raw_error_mm)) return false;
    effective_error_mm = (fabsf(raw_error_mm) < config->deadzone_mm) ? 0.0f : raw_error_mm;
    normalized_dt = dt_s / BALL_REFERENCE_NOMINAL_DT_S;
    integral = clamp_value(state->integral_mm,
                           -config->integral_limit_mm,
                           config->integral_limit_mm);
    if (fabsf(raw_error_mm) < config->integral_sep_mm) {
        integral += effective_error_mm * normalized_dt;
        if (!finite_value(integral)) return false;
        integral = clamp_value(integral, -config->integral_limit_mm,
                               config->integral_limit_mm);
    }
    result.p_deg = config->kp * effective_error_mm;
    result.i_deg = config->ki * integral;
    /* Exclude a changed setpoint from D. For a constant target this is
     * exactly delta(error), while a target ramp cannot kick the motor. */
    if (state->has_observation != 0U) {
        result.d_deg = config->kd * (state->last_x_mm - x_mm)
                     / normalized_dt;
    }
    result.velocity_deg = config->kff * v_mm_s
                        + config->kff2 * v_mm_s * fabsf(v_mm_s);
    if (!finite_value(result.p_deg) || !finite_value(result.i_deg)
        || !finite_value(result.d_deg)
        || !finite_value(result.velocity_deg)) return false;
    raw_pid = result.p_deg + result.i_deg + result.d_deg;
    if (!finite_value(raw_pid)) return false;
    result.pid_deg = clamp_value(raw_pid, -config->max_angle_deg,
                                 config->max_angle_deg);
    combined_deg = result.pid_deg + result.velocity_deg;
    if (!finite_value(combined_deg)) return false;
    /* Source mechanical compensation is defined BEFORE coordinate mapping.
     * Thus q_sign reverses the full physical command, including damping. */
    if (combined_deg > 0.0f) combined_deg *= config->positive_output_scale;
    else if (combined_deg < 0.0f) combined_deg *= config->negative_output_scale;
    oriented_deg = q_sign * combined_deg;
    limited_deg = clamp_value(oriented_deg, -config->max_angle_deg,
                              config->max_angle_deg);
    raw_q = config->q_zero_count + limited_deg
          * (config->encoder_counts_per_rev / 360.0f);
    if (!finite_value(raw_q)) return false;
    final_q = clamp_q(config, raw_q);
    result.q_ref_count = final_q;
    result.target_axis_deg = (final_q - config->q_zero_count)
                          / (config->encoder_counts_per_rev / 360.0f);
    if (!finite_value(result.target_axis_deg)) return false;
    result.limited = (uint8_t)(raw_pid != result.pid_deg
                            || oriented_deg != limited_deg || raw_q != final_q);

    next.integral_mm = integral;
    next.last_x_mm = x_mm;
    next.last_target_mm = target_mm;
    next.q_ref_count = final_q;
    next.has_observation = 1U;
    next.q_ref_valid = 1U;
    *state = next;
    *output = result;
    return true;
}

bool BallReference_SetPositionTarget(BallReferenceState *state,
                                    const BallReferenceConfig *config,
                                    float q_count)
{
    BallReferenceState next;
    float final_q;
    if (!state_is_valid(state) || !BallReference_ConfigIsValid(config)
        || !finite_value(q_count)) return false;
    next = *state;
    final_q = clamp_q(config, q_count);
    if (state->q_ref_valid == 0U || state->q_ref_count != final_q)
        next.tracking_active = 0U;
    next.integral_mm = 0.0f;
    next.last_x_mm = 0.0f;
    next.last_target_mm = 0.0f;
    next.has_observation = 0U;
    next.q_ref_count = final_q;
    next.q_ref_valid = 1U;
    *state = next;
    return true;
}

float BallReference_TrackPosition(BallReferenceState *state,
                                  const BallReferenceConfig *config,
                                  float current_q_count)
{
    float q_target;
    float angle_error;
    float magnitude;
    float frequency;
    if (!state_is_valid(state) || !BallReference_ConfigIsValid(config)
        || state->q_ref_valid == 0U || !finite_value(current_q_count))
        return 0.0f;

    q_target = clamp_q(config, state->q_ref_count);
    angle_error = (q_target - current_q_count)
                / (config->encoder_counts_per_rev / 360.0f);
    if (!finite_value(angle_error)) return 0.0f;
    magnitude = fabsf(angle_error);
    /* Never wrap this angle: the crank has finite travel. */
    if ((state->tracking_active == 0U
         && magnitude <= config->start_threshold_deg)
        || (state->tracking_active != 0U
            && magnitude <= config->stop_threshold_deg)
        || config->max_step_hz == 0.0f) {
        state->tracking_active = 0U;
        return 0.0f;
    }
    if (magnitude > config->fast_threshold_deg)
        frequency = config->fast_step_hz;
    else if (magnitude > config->medium_threshold_deg)
        frequency = config->medium_step_hz;
    else frequency = config->slow_step_hz;
    if (frequency > config->max_step_hz) frequency = config->max_step_hz;
    /* Directional soft boundary: permit inward recovery, never outward. */
    if ((current_q_count >= config->q_max_count && angle_error > 0.0f)
        || (current_q_count <= config->q_min_count && angle_error < 0.0f)) {
        state->tracking_active = 0U;
        return 0.0f;
    }
    state->tracking_active = 1U;
    return (angle_error > 0.0f) ? frequency : -frequency;
}
