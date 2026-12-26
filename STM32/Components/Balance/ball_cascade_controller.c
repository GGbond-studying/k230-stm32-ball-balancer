#include "ball_cascade_controller.h"

#include <math.h>
#include <string.h>

#define BALL_VELOCITY_FILTER_TAU_S       0.075f
/* K230 finite-difference speed can briefly spike when a frame is delayed or
   a ball edge is partially occluded.  A 90 mm/s input bound still covers the
   useful working range, but no longer lets one camera frame request a full
   linkage reversal. */
#define BALL_VELOCITY_INPUT_LIMIT_MM_S    90.0f
#define BALL_CAPTURE_SPEED_MM_S          3.0f
#define BALL_INTEGRAL_WINDOW_MM          18.0f
#define BALL_INTEGRAL_SPEED_MM_S         12.0f
#define BALL_Q_REFERENCE_DEADBAND_COUNT  1.0f
#define BALL_Q_REFERENCE_SLEW_MIN_CPS    45.0f
#define BALL_Q_REFERENCE_SLEW_SCALE      1.80f
/* Put the linkage onto the reverse slope before the ball reaches x_ref. */
#define BALL_PREDICTIVE_BRAKE_SPEED_MM_S 20.0f
/* The measured linkage needs substantially more distance than an ideal
   ball-on-incline model.  Bias the estimate low so reverse slope starts
   before the ball reaches the target, rather than after it crosses it. */
#define BALL_PREDICTIVE_BRAKE_DECEL_MM_S2 20.0f
#define BALL_PREDICTIVE_BRAKE_MARGIN_MM  8.0f
#define BALL_PREDICTIVE_BRAKE_VELOCITY_SCALE 1.50f
#define BALL_Q_REFERENCE_BRAKE_SLEW_SCALE 2.50f
/*
 * q is the only actuator coordinate available in real time.  The former
 * inner loop used only q_ref - q, so it kept commanding in the same
 * direction while the crank/linkage was already moving quickly.  This is
 * especially harmful when chassis acceleration suddenly changes ball speed.
 * Feed back measured qdot as a local viscous brake before the STEP velocity
 * loop, without claiming that q is a linear pipe angle.
 */
#define BALL_Q_TRACK_VELOCITY_DAMP       0.80f
/* A camera-speed spike must not flip the virtual linkage target across the
   whole range in one frame.  Leave enough authority for a real recovery but
   bound the velocity-only correction to a local, repeatable offset. */
#define BALL_VELOCITY_Q_CORRECTION_RATIO 1.10f
/*
 * Bench evidence: with DIRREV=0, positive q is the mechanically downward
 * slope direction (SWING BENCH +20).  The former symmetric QREF range did
 * not create enough downhill slope to break the pipe's shallow +2 cm dimple.
 * The actuator soft limits remain in SwingApp; this only enlarges the
 * virtual reference available in the confirmed downhill direction.
 */
#define BALL_DOWNHILL_Q_REFERENCE_SCALE  2.50f
/* Outside the ±5 mm quiet window, a q target only a few encoder counts from
   the present q falls below the real 12 Hz start threshold.  This bounded
   escape target is only for releasing the observed shallow pipe dimple; it
   is an encoder-coordinate displacement, never an assumed pipe angle. */
#define BALL_BREAKAWAY_ERROR_MAX_MM       12.0f
#define BALL_BREAKAWAY_ENTRY_SPEED_MM_S    3.0f
#define BALL_BREAKAWAY_EXIT_SPEED_MM_S     4.0f
#define BALL_BREAKAWAY_Q_OFFSET_COUNT     16.0f
#define BALL_BREAKAWAY_MAX_TIME_S           0.16f
#define BALL_BREAKAWAY_COOLDOWN_S           0.25f
/* The shallow-pipe escape pulse is useful only after its direction and
   threshold are separately characterised.  In closed-loop tests it was
   observed to inject energy at 5--12 mm errors, so keep it disabled by
   default.  The code remains available for a later deliberate bench test. */
#define BALL_BREAKAWAY_ENABLE                0U

static float BallCascade_Clamp(float value, float lower, float upper)
{
    if (value < lower) return lower;
    if (value > upper) return upper;
    return value;
}

const char *BallCascade_PhaseText(BallCascade_Phase_t phase)
{
    switch (phase)
    {
    case BALL_CASCADE_PHASE_CAPTURE: return "CAPTURE";
    case BALL_CASCADE_PHASE_DRIVE:   return "DRIVE";
    case BALL_CASCADE_PHASE_BRAKE:   return "BRAKE";
    default:                         return "UNKNOWN";
    }
}

void BallCascade_DefaultConfig(BallCascade_Config_t *config)
{
    if (config == 0) return;

    /* Five tunable terms, mapped to position -> virtual q -> qdot loops. */
    config->position_kp_per_s = 1.00f;
    config->max_ball_speed_mm_s = 45.0f;
    config->velocity_kp_count_per_mm = 1.20f;
    config->ball_accel_damp_count_per_mm_s2 = 2.00f;
    config->velocity_ki_count_per_mm_s_s = 0.0f;
    config->min_motion_qdot_count_s = 10.0f;
    config->qtrack_max_count_s = 100.0f;
    config->integral_limit_qdot_count_s = 20.0f;
    /* The vision zero has an observed millimetre-scale offset.  Keep an
       8 mm quiet window: it is inside the ±10 mm scoring limit while leaving
       margin for optical noise, and prevents a 10--12 Hz minimum STEP burst
       from re-launching an already settled ball. */
    config->capture_distance_mm = 8.0f;
}

void BallCascade_Init(BallCascadeController_t *controller)
{
    if (controller != 0)
    {
        (void)memset(controller, 0, sizeof(*controller));
    }
}

void BallCascade_Reset(BallCascadeController_t *controller)
{
    BallCascade_Init(controller);
}

void BallCascade_Update(BallCascadeController_t *controller,
                        const BallCascade_Config_t *config,
                        float dt_s,
                        float target_x_mm,
                        float ball_x_mm,
                        float ball_v_mm_s,
                        int32_t q_count,
                        float qdot_feedback_count_s,
                        float q_reference_sign,
                        BallCascade_Output_t *output)
{
    float position_error_mm;
    float raw_accel_mm_s2;
    float velocity_alpha;
    float bounded_ball_v_mm_s;
    float virtual_q_unoriented;
    float q_reference_slew_count_s;
    float max_q_reference_step_count;
    float predicted_stop_distance_mm;
    float velocity_q_gain;
    float current_q_unoriented;
    float breakaway_direction;
    uint8_t capture_active;
    uint8_t near_quiet_target;
    uint8_t brake_active;
    uint8_t breakaway_candidate;

    if (controller == 0 || config == 0 || output == 0 ||
        dt_s < 0.001f || dt_s > 0.100f)
    {
        return;
    }

    position_error_mm = target_x_mm - ball_x_mm;
    /* The K230 velocity is a finite difference.  One bad/late frame used to
       create a several-hundred-mm/s spike and flip QREF from +limit to
       -limit in one camera period.  Keep the D term physical and bounded. */
    bounded_ball_v_mm_s = BallCascade_Clamp(ball_v_mm_s,
                                             -BALL_VELOCITY_INPUT_LIMIT_MM_S,
                                              BALL_VELOCITY_INPUT_LIMIT_MM_S);
    if (controller->velocity_initialized == 0U)
    {
        controller->last_ball_v_mm_s = bounded_ball_v_mm_s;
        controller->filtered_ball_v_mm_s = bounded_ball_v_mm_s;
        controller->velocity_initialized = 1U;
    }

    raw_accel_mm_s2 = (bounded_ball_v_mm_s - controller->last_ball_v_mm_s) / dt_s;
    controller->last_ball_v_mm_s = bounded_ball_v_mm_s;
    raw_accel_mm_s2 = BallCascade_Clamp(raw_accel_mm_s2, -800.0f, 800.0f);
    velocity_alpha = BallCascade_Clamp(dt_s / BALL_VELOCITY_FILTER_TAU_S,
                                       0.15f, 0.70f);
    controller->filtered_ball_v_mm_s += velocity_alpha *
        (bounded_ball_v_mm_s - controller->filtered_ball_v_mm_s);

    capture_active =
        (fabsf(position_error_mm) <= config->capture_distance_mm &&
         fabsf(controller->filtered_ball_v_mm_s) <= BALL_CAPTURE_SPEED_MM_S) ? 1U : 0U;
    near_quiet_target =
        (fabsf(position_error_mm) <= BALL_INTEGRAL_WINDOW_MM &&
         fabsf(controller->filtered_ball_v_mm_s) <= BALL_INTEGRAL_SPEED_MM_S) ? 1U : 0U;

    /* Reference-project mapping without pretending q is an absolute angle:
       outer position/velocity loop creates a bounded local linkage target. */
    if (near_quiet_target != 0U)
    {
        controller->position_integral_q_count +=
            config->velocity_ki_count_per_mm_s_s * position_error_mm * dt_s;
        controller->position_integral_q_count = BallCascade_Clamp(
            controller->position_integral_q_count,
            -config->integral_limit_qdot_count_s,
             config->integral_limit_qdot_count_s);
    }
    else
    {
        /* Do not carry a quiet-target bias into a fast recovery. */
        controller->position_integral_q_count *= 0.98f;
    }

    /*
     * A reverse slope is useful only when the ball is already moving TOWARD
     * x_ref quickly.  The old implementation also marked a slow ball moving
     * away from x_ref as BRAKE.  That multiplied the velocity term at only a
     * few mm/s and repeatedly pumped the linkage between its two slopes.
     *
     * position_error = x_ref - x, therefore position_error*v > 0 means the
     * ball is approaching the target.  Apply predictive braking only in that
     * case and only above the verified useful visual-speed threshold.
     */
    predicted_stop_distance_mm =
        (controller->filtered_ball_v_mm_s * controller->filtered_ball_v_mm_s) /
        (2.0f * BALL_PREDICTIVE_BRAKE_DECEL_MM_S2);
    brake_active = 0U;
    if ((fabsf(controller->filtered_ball_v_mm_s) >= BALL_PREDICTIVE_BRAKE_SPEED_MM_S) &&
        ((position_error_mm * controller->filtered_ball_v_mm_s) > 0.0f) &&
        (fabsf(position_error_mm) <=
         (predicted_stop_distance_mm + BALL_PREDICTIVE_BRAKE_MARGIN_MM)))
    {
        brake_active = 1U;
    }

    /* CAPTURE is diagnostic-only.  The normal velocity term is multiplied
       only during a genuine high-speed approach, where the linkage delay
       would otherwise put the reverse slope in too late. */
    velocity_q_gain = config->velocity_kp_count_per_mm;
    if (brake_active != 0U)
    {
        velocity_q_gain *= BALL_PREDICTIVE_BRAKE_VELOCITY_SCALE;
    }
    virtual_q_unoriented = config->position_kp_per_s * position_error_mm -
        BallCascade_Clamp(velocity_q_gain * controller->filtered_ball_v_mm_s,
                          -config->max_ball_speed_mm_s *
                              BALL_VELOCITY_Q_CORRECTION_RATIO,
                           config->max_ball_speed_mm_s *
                              BALL_VELOCITY_Q_CORRECTION_RATIO) +
        controller->position_integral_q_count;
    if (virtual_q_unoriented > 0.0f)
    {
        virtual_q_unoriented *= BALL_DOWNHILL_Q_REFERENCE_SCALE;
    }
    virtual_q_unoriented = BallCascade_Clamp(
        virtual_q_unoriented,
        -config->max_ball_speed_mm_s,
         config->max_ball_speed_mm_s * BALL_DOWNHILL_Q_REFERENCE_SCALE);

    current_q_unoriented = (q_reference_sign >= 0.0f) ?
        (float)q_count : -(float)q_count;
    if (controller->breakaway_cooldown_s > 0.0f)
    {
        controller->breakaway_cooldown_s -= dt_s;
        if (controller->breakaway_cooldown_s < 0.0f)
        {
            controller->breakaway_cooldown_s = 0.0f;
        }
    }
    breakaway_candidate =
        (BALL_BREAKAWAY_ENABLE != 0U &&
         capture_active == 0U &&
         controller->breakaway_used == 0U &&
         fabsf(position_error_mm) > config->capture_distance_mm &&
         fabsf(position_error_mm) <= BALL_BREAKAWAY_ERROR_MAX_MM &&
         fabsf(controller->filtered_ball_v_mm_s) <= BALL_BREAKAWAY_ENTRY_SPEED_MM_S &&
         controller->breakaway_cooldown_s <= 0.0f) ? 1U : 0U;
    if (controller->breakaway_active != 0U)
    {
        controller->breakaway_elapsed_s += dt_s;
        if (capture_active != 0U ||
            fabsf(controller->filtered_ball_v_mm_s) >= BALL_BREAKAWAY_EXIT_SPEED_MM_S ||
            controller->breakaway_elapsed_s >= BALL_BREAKAWAY_MAX_TIME_S)
        {
            /* The measured ball has responded (or the bounded kick expired):
               remove the artificial offset before normal control resumes. */
            controller->breakaway_active = 0U;
            controller->breakaway_elapsed_s = 0.0f;
            controller->breakaway_cooldown_s = BALL_BREAKAWAY_COOLDOWN_S;
            controller->limited_q_ref_count = current_q_unoriented;
        }
    }
    if (controller->breakaway_active == 0U && breakaway_candidate != 0U)
    {
        breakaway_direction = virtual_q_unoriented - current_q_unoriented;
        if (fabsf(breakaway_direction) < BALL_Q_REFERENCE_DEADBAND_COUNT)
        {
            breakaway_direction = virtual_q_unoriented;
        }
        controller->breakaway_direction =
            (breakaway_direction >= 0.0f) ? 1.0f : -1.0f;
        controller->breakaway_elapsed_s = 0.0f;
        controller->breakaway_active = 1U;
        controller->breakaway_used = 1U;
    }

    /* q is the controlled physical linkage coordinate.  A target jump is
       worse than a modest delay: the q loop then accelerates the linkage in
       the wrong direction after one noisy velocity sample.  Limit target
       motion to a value compatible with the configured qdot capability.
       This is deliberately independent of the five user gains. */
    if (controller->q_reference_initialized == 0U)
    {
        /* A reset may occur after an end-recovery brake or a short radio
           gap, where the linkage is deliberately not at manual q=0.  Starting
           the virtual target from zero makes the fast q loop "catch up" by a
           large, unrelated swing and can launch the ball toward the opposite
           end.  Re-anchor to the measured linkage coordinate instead; a
           manual SWING ZERO naturally still starts from zero. */
        controller->limited_q_ref_count = current_q_unoriented;
        controller->q_reference_initialized = 1U;
    }
    q_reference_slew_count_s = config->qtrack_max_count_s *
        (brake_active ? BALL_Q_REFERENCE_BRAKE_SLEW_SCALE :
                        BALL_Q_REFERENCE_SLEW_SCALE);
    if (q_reference_slew_count_s < BALL_Q_REFERENCE_SLEW_MIN_CPS)
    {
        q_reference_slew_count_s = BALL_Q_REFERENCE_SLEW_MIN_CPS;
    }
    max_q_reference_step_count = q_reference_slew_count_s * dt_s;
    if (capture_active != 0U)
    {
        /* A stopped ball already inside the scoring window must not be moved
           by q-loop quantisation.  Lock the local q target to the current
           encoder coordinate; this suppresses the 10--12 Hz static-friction
           pulse train while preserving the driver's holding torque.  Once
           the ball leaves this 5 mm/low-speed window, normal closed-loop
           tracking resumes from this coordinate on the next camera frame. */
        controller->limited_q_ref_count =
            (q_reference_sign >= 0.0f) ? (float)q_count : -(float)q_count;
    }
    else if (controller->breakaway_active != 0U)
    {
        /* The usual slew would move q only a few counts before this short
           kick expires.  The 28-count target remains far inside q limits. */
        controller->limited_q_ref_count = current_q_unoriented +
            controller->breakaway_direction * BALL_BREAKAWAY_Q_OFFSET_COUNT;
    }
    else
    {
        controller->limited_q_ref_count += BallCascade_Clamp(
            virtual_q_unoriented - controller->limited_q_ref_count,
            -max_q_reference_step_count,
             max_q_reference_step_count);
    }

    output->target_x_mm = target_x_mm;
    /* Retained for existing diagnostics; the effective intermediate target is QREF. */
    output->v_ref_mm_s = config->position_kp_per_s * position_error_mm;
    output->v_error_mm_s = -controller->filtered_ball_v_mm_s;
    output->ball_accel_mm_s2 = raw_accel_mm_s2;
    output->integral_qdot_count_s = controller->position_integral_q_count;
    output->q_ref_base_count = q_reference_sign * controller->limited_q_ref_count;
    output->q_ref_count = output->q_ref_base_count;
    output->chassis_speed_cm_s = 0.0f;
    output->chassis_accel_cm_s2 = 0.0f;
    output->chassis_feedforward_q_count = 0.0f;
    output->qdot_ref_count_s = 0.0f;
    output->requested_pulse_hz = 0.0f;
    output->capture_active = capture_active;
    output->brake_active = brake_active;
    output->dimple_active = controller->breakaway_active;
    output->phase = capture_active ? BALL_CASCADE_PHASE_CAPTURE :
                    (output->brake_active ? BALL_CASCADE_PHASE_BRAKE :
                                            BALL_CASCADE_PHASE_DRIVE);
    controller->outer_reference_valid = 1U;

    (void)q_count;
    (void)qdot_feedback_count_s;
}

void BallCascade_TrackQReference(const BallCascadeController_t *controller,
                                 const BallCascade_Config_t *config,
                                 int32_t q_count,
                                 float qdot_feedback_count_s,
                                 BallCascade_Output_t *output)
{
    float q_error_count;
    float qdot_command_count_s;
    float command_before_min_count_s;

    if (controller == 0 || config == 0 || output == 0 ||
        controller->outer_reference_valid == 0U)
    {
        return;
    }

    q_error_count = output->q_ref_count - (float)q_count;
    if (output->capture_active != 0U)
    {
        /* The stepper driver promotes every non-zero low-speed request to its
           physical start threshold.  In the quiet in-tolerance window that
           turns encoder-speed noise into a repeated STEP burst, so command
           an explicit zero and rely on enabled-coil holding torque instead. */
        output->qdot_ref_count_s = 0.0f;
        output->requested_pulse_hz = 0.0f;
        output->dimple_active = 0U;
        output->phase = BALL_CASCADE_PHASE_CAPTURE;
        return;
    }

    qdot_command_count_s = config->ball_accel_damp_count_per_mm_s2 * q_error_count -
                           BALL_Q_TRACK_VELOCITY_DAMP * qdot_feedback_count_s;
    qdot_command_count_s = BallCascade_Clamp(qdot_command_count_s,
                                              -config->qtrack_max_count_s,
                                               config->qtrack_max_count_s);
    if (fabsf(q_error_count) <= BALL_Q_REFERENCE_DEADBAND_COUNT)
    {
        /* At q_ref a stopped STEP stream is not enough: the linkage can
           still carry speed through the crank/rod compliance.  Command an
           opposite, bounded qdot to remove that speed before it turns into a
           ball-position overshoot. */
        qdot_command_count_s = -BALL_Q_TRACK_VELOCITY_DAMP *
                               qdot_feedback_count_s;
        qdot_command_count_s = BallCascade_Clamp(qdot_command_count_s,
                                                  -config->qtrack_max_count_s,
                                                   config->qtrack_max_count_s);
    }
    command_before_min_count_s = qdot_command_count_s;

    if (fabsf(q_error_count) > BALL_Q_REFERENCE_DEADBAND_COUNT &&
        fabsf(qdot_command_count_s) > 0.5f &&
             fabsf(qdot_command_count_s) < config->min_motion_qdot_count_s)
    {
        qdot_command_count_s = qdot_command_count_s >= 0.0f ?
            config->min_motion_qdot_count_s : -config->min_motion_qdot_count_s;
    }

    output->qdot_ref_count_s = qdot_command_count_s;
    output->requested_pulse_hz = qdot_command_count_s;
    output->dimple_active =
        (output->dimple_active != 0U ||
         (fabsf(command_before_min_count_s) > 0.5f &&
          fabsf(command_before_min_count_s) < config->min_motion_qdot_count_s &&
          fabsf(qdot_command_count_s) >= config->min_motion_qdot_count_s)) ? 1U : 0U;
    output->phase = output->capture_active ? BALL_CASCADE_PHASE_CAPTURE :
                    (output->brake_active ? BALL_CASCADE_PHASE_BRAKE :
                                            BALL_CASCADE_PHASE_DRIVE);
}
