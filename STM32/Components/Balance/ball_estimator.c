#include "ball_estimator.h"

#include <string.h>

/*
 * The K230 capture clock is the physical sampling clock.  ZigBee/UART
 * delivery jitter must never be used as the denominator of a ball-speed
 * estimate: a short receive-side burst otherwise turns an ordinary position
 * change into a fictitious several-hundred-mm/s velocity.
 */
#define BALL_ESTIMATOR_MAX_ACCEL_MM_S2        1200.0f
#define BALL_ESTIMATOR_MAX_INNOVATION_MM_S     300.0f

static float BallEstimator_Clamp(float value, float lower, float upper)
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

void BallEstimator_DefaultConfig(BallEstimator_Config_t *config)
{
    if (config == 0)
    {
        return;
    }

    /*
     * These are UART simulation / bench plausibility limits, not mechanical
     * limits of the crank-link mechanism.  They must be reviewed with the
     * camera calibration and installed swing hardware before real enable.
     */
    config->alpha = 0.55f;
    config->beta = 0.06f;
    config->min_quality = 30U;
    config->max_abs_position_mm = 200.0f;
    config->max_position_jump_mm = 80.0f;
    config->max_abs_speed_mm_s = 250.0f;
}

void BallEstimator_Init(BallEstimator_t *estimator)
{
    if (estimator != 0)
    {
        (void)memset(estimator, 0, sizeof(*estimator));
    }
}

void BallEstimator_Reset(BallEstimator_t *estimator)
{
    BallEstimator_Init(estimator);
}

BallEstimator_Result_t BallEstimator_Push(BallEstimator_t *estimator,
                                          const BallEstimator_Config_t *config,
                                          const BallVisionSample_t *sample,
                                          uint32_t receive_tick_ms)
{
    float dt_s;
    float predicted_x;
    float residual;
    float candidate_x;
    float candidate_v;
    float innovation_velocity_mm_s;
    float max_velocity_step_mm_s;

    if (estimator == 0 || config == 0 || sample == 0)
    {
        return BALL_ESTIMATOR_REJECT_FLAG;
    }
    if ((sample->flags & (BALL_VISION_FLAG_BALL_VALID |
                          BALL_VISION_FLAG_CAMERA_OK |
                          BALL_VISION_FLAG_CALIBRATED)) !=
        (BALL_VISION_FLAG_BALL_VALID |
         BALL_VISION_FLAG_CAMERA_OK |
         BALL_VISION_FLAG_CALIBRATED))
    {
        return BALL_ESTIMATOR_REJECT_FLAG;
    }
    if (sample->quality < config->min_quality)
    {
        return BALL_ESTIMATOR_REJECT_QUALITY;
    }
    if (sample->x_mm != sample->x_mm ||
        sample->x_mm > config->max_abs_position_mm ||
        sample->x_mm < -config->max_abs_position_mm)
    {
        return BALL_ESTIMATOR_REJECT_RANGE;
    }

    if (!estimator->initialized)
    {
        estimator->initialized = true;
        estimator->valid = true;
        estimator->last_sequence = sample->sequence;
        estimator->last_capture_tick_ms = sample->capture_tick_ms;
        estimator->last_receive_ms = receive_tick_ms;
        estimator->last_quality = sample->quality;
        estimator->last_flags = sample->flags;
        estimator->x_hat_mm = sample->x_mm;
        estimator->v_hat_mm_s = 0.0f;
        return BALL_ESTIMATOR_ACCEPTED;
    }

    /*
     * ZigBee/UART delivery can duplicate or reorder sequence values around a
     * K230 restart.  The producer capture clock is the ordering authority for
     * a physical ball observation: never feed an equal/older image into the
     * estimator, but do not discard a newer image merely because its sequence
     * restarted or skipped.
     */
    if ((int32_t)(sample->capture_tick_ms - estimator->last_capture_tick_ms) <= 0)
    {
        return BALL_ESTIMATOR_REJECT_SEQUENCE;
    }
    /*
     * Do not use receive_tick_ms here.  A transparent serial radio is free
     * to batch several already-captured frames into one interrupt burst;
     * using that arrival spacing produces false velocity spikes and makes
     * the balance controller alternate the linkage target end-to-end.
     */
    dt_s = (float)(sample->capture_tick_ms - estimator->last_capture_tick_ms) * 0.001f;
    if (dt_s < 0.001f || dt_s > 0.250f)
    {
        return BALL_ESTIMATOR_REJECT_TIME;
    }

    predicted_x = estimator->x_hat_mm + estimator->v_hat_mm_s * dt_s;
    residual = sample->x_mm - predicted_x;
    if (residual > config->max_position_jump_mm || residual < -config->max_position_jump_mm)
    {
        return BALL_ESTIMATOR_REJECT_JUMP;
    }

    candidate_x = predicted_x + BallEstimator_Clamp(config->alpha, 0.0f, 1.0f) * residual;
    innovation_velocity_mm_s = BallEstimator_Clamp(residual / dt_s,
                                                    -BALL_ESTIMATOR_MAX_INNOVATION_MM_S,
                                                     BALL_ESTIMATOR_MAX_INNOVATION_MM_S);
    candidate_v = estimator->v_hat_mm_s +
                  BallEstimator_Clamp(config->beta, 0.0f, 1.0f) *
                  innovation_velocity_mm_s;
    max_velocity_step_mm_s = BALL_ESTIMATOR_MAX_ACCEL_MM_S2 * dt_s;
    candidate_v = BallEstimator_Clamp(candidate_v,
                                      estimator->v_hat_mm_s - max_velocity_step_mm_s,
                                      estimator->v_hat_mm_s + max_velocity_step_mm_s);
    candidate_v = BallEstimator_Clamp(candidate_v,
                                      -config->max_abs_speed_mm_s,
                                      config->max_abs_speed_mm_s);

    estimator->last_sequence = sample->sequence;
    estimator->last_capture_tick_ms = sample->capture_tick_ms;
    estimator->last_receive_ms = receive_tick_ms;
    estimator->last_quality = sample->quality;
    estimator->last_flags = sample->flags;
    estimator->x_hat_mm = candidate_x;
    estimator->v_hat_mm_s = candidate_v;
    estimator->valid = true;
    return BALL_ESTIMATOR_ACCEPTED;
}

uint32_t BallEstimator_AgeMs(const BallEstimator_t *estimator, uint32_t now_ms)
{
    if (estimator == 0 || !estimator->valid)
    {
        return 0xFFFFFFFFUL;
    }
    return now_ms - estimator->last_receive_ms;
}

const char *BallEstimator_ResultText(BallEstimator_Result_t result)
{
    switch (result)
    {
    case BALL_ESTIMATOR_ACCEPTED:        return "OK";
    case BALL_ESTIMATOR_REJECT_FLAG:     return "FLAG";
    case BALL_ESTIMATOR_REJECT_QUALITY:  return "QUALITY";
    case BALL_ESTIMATOR_REJECT_SEQUENCE: return "SEQ";
    case BALL_ESTIMATOR_REJECT_TIME:     return "TIME";
    case BALL_ESTIMATOR_REJECT_RANGE:    return "RANGE";
    case BALL_ESTIMATOR_REJECT_JUMP:     return "JUMP";
    default:                             return "UNKNOWN";
    }
}
