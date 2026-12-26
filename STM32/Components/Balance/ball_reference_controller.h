#ifndef BALL_REFERENCE_CONTROLLER_H
#define BALL_REFERENCE_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

/* Algorithm reference: good1example/2026-H-balance,
 * commit ca760e90be740240d7c9a9ae9f11dcda17f8202a.
 * This is a hardware-independent adaptation, not the MSPM0 driver code.
 * All angles below describe the encoder/motor shaft, NOT pipe inclination.
 */
#define BALL_REFERENCE_NOMINAL_DT_S 0.020f

typedef struct
{
    /* Discrete gains referred to a 20 ms update period. */
    float kp;
    float ki;
    float kd;
    float kff;                   /* deg / (ball mm/s), velocity feedback */
    float kff2;                  /* deg / (ball mm/s)^2 */
    float deadzone_mm;           /* P/I error deadband around target */
    float integral_sep_mm;
    float integral_limit_mm;     /* normalized sum(e * dt / 20 ms) */
    float positive_output_scale; /* empirical reference-coordinate factor */
    float negative_output_scale; /* empirical reference-coordinate factor */
    float max_angle_deg;
    float encoder_counts_per_rev;
    float q_zero_count;          /* caller's manually established zero */
    float q_min_count;
    float q_max_count;
    float min_dt_s;
    float max_dt_s;
    float start_threshold_deg;
    float stop_threshold_deg;
    float medium_threshold_deg;
    float fast_threshold_deg;
    float slow_step_hz;
    float medium_step_hz;
    float fast_step_hz;
    float max_step_hz;           /* 2200 Hz default; unlocked up to 3200 Hz */
} BallReferenceConfig;

typedef struct
{
    float integral_mm;
    float last_x_mm;
    float last_target_mm;
    float q_ref_count;
    uint8_t has_observation;
    uint8_t q_ref_valid;
    uint8_t tracking_active;
} BallReferenceState;

typedef struct
{
    float target_x_mm;
    float error_mm;
    float p_deg;
    float i_deg;
    float d_deg;
    float velocity_deg;
    float pid_deg;             /* PID sum after the source +/- angle clamp */
    float target_axis_deg;     /* effective shaft angle after ALL limits */
    float q_ref_count;         /* final absolute encoder-coordinate target */
    uint8_t limited;
} BallReferenceOutput;

void BallReference_DefaultConfig(BallReferenceConfig *config);
bool BallReference_ConfigIsValid(const BallReferenceConfig *config);
void BallReference_Reset(BallReferenceState *state);
void BallReference_ResetIntegral(BallReferenceState *state);
bool BallReference_AdjustTargetAngleDeg(BallReferenceState *state,
                                        const BallReferenceConfig *config,
                                        float base_oriented_deg,
                                        float extra_oriented_deg,
                                        float *out_final_axis_deg);

/* Call only once per fresh, accepted camera observation. dt_s is the capture
 * interval, not UART arrival spacing. q_sign must be exactly +1 or -1 and
 * orients the ENTIRE controller, including measured-velocity feedback.
 * D is initialized to zero on the first frame and excludes target changes;
 * for a fixed target it equals Kd * delta(error) * 20 ms / dt.
 * false (including fresh_observation=false, invalid dt or non-finite input)
 * leaves BOTH state and output untouched. Target changes are only applied
 * with a new observation. After a >100 ms gap, the app must stop/reset and
 * reacquire, not continue tracking the previous reference indefinitely.
 */
bool BallReference_UpdatePosition(BallReferenceState *state,
                                 const BallReferenceConfig *config,
                                 float dt_s,
                                 float target_mm,
                                 float x_mm,
                                 float v_mm_s,
                                 float q_sign,
                                 bool fresh_observation,
                                 BallReferenceOutput *output);

/* Explicit actuator-only q target for the legacy OPEN/manual trajectory.
 * Clamps to BOTH the shaft-angle envelope and q limits. It clears ball PID
 * history. Repeating an unchanged q target preserves tracker hysteresis.
 * false leaves state untouched. This function does not assert visual validity.
 */
bool BallReference_SetPositionTarget(BallReferenceState *state,
                                    const BallReferenceConfig *config,
                                    float q_count);

/* Fast encoder position loop: signed STEP Hz, no qdot PI and no angle wrap.
 * Sign means desired encoder-q direction; the hardware layer owns DIR mapping.
 * Invalid input/reference returns zero without changing state. The application
 * must independently enforce fresh vision, encoder health, ARM/ZERO and stop
 * conditions before sending this result to hardware.
 */
float BallReference_TrackPosition(BallReferenceState *state,
                                  const BallReferenceConfig *config,
                                  float current_q_count);

#endif
