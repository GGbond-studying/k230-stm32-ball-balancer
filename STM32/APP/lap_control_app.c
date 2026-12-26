#include "lap_control_app.h"

#include "encoder_app.h"
#include "balance_app.h"
#include "heading_app.h"
#include "line_follow_app.h"
#include "line_sensor_app.h"
#include "pid_app.h"
#include "speed_console.h"
#include "swing_app.h"
#include "svc_vision.h"

#include <string.h>
#include <math.h>

#define LAP_TASK_PERIOD_MS                 5U
#define LAP_KEY_DEBOUNCE_MS                 20U
#define LAP_KEY_LONG_PRESS_MS             1000U
#define LAP_MAX_TIME_MS                    20000UL
#define LAP_LAUNCH_TIMEOUT_MS              1000UL
#define LAP_DEFAULT_CRUISE_CM_S            35.0f
#define LAP_DEFAULT_CURVE_CM_S             29.0f
#define LAP_DEFAULT_PARK_CM_S              11.0f
#define LAP_DEFAULT_LAUNCH_CM_S            10.0f
#define LAP_DEFAULT_BALANCE_CRUISE_CM_S    25.0f
#define LAP_DEFAULT_BALANCE_CURVE_CM_S     22.0f
#define LAP_DEFAULT_LAUNCH_RAMP_MS         2200U
#define LAP_SPEED_TRANSITION_MS            500U
#define LAP_CURVE_ERROR_THRESHOLD          1.2f
#define LAP_BALANCE_FINISH_STOP_MS         800U
/*
 * Formal track AB segment = 150.0 cm; calibrated wheel rev = 1471.95 avg counts
 * / (6.5 cm * pi) = 72.082 counts/cm -> 10812 counts for A -> B.
 */
#define LAP_DEFAULT_T4_AB_PULSES           10812U
#define LAP_TASK4_MAX_TIME_MS              10000UL
#define LAP_CAPTURE_TARGET_LIMIT_MM        80.0f
/*
 * Requirement-2 test-map baseline (40 cm semicircles):
 * D=41708 pulses at the A marker.  Begin a 35 -> 11 cm/s ramp roughly
 * 1200 pulses before it.  Task 2 does not use the launch ramp.
 */
#define LAP_DEFAULT_SLOWDOWN_PULSES     40507U
#define LAP_DEFAULT_DECEL_PULSES         1200U
/* The A transverse line is now deliberately recognised from four black channels. */
#define LAP_DEFAULT_MARKER_BLACK_COUNT     4U
#define LAP_DEFAULT_MARKER_CONFIRM_MS      30U
#define LAP_MARKER_GAP_TOLERANCE_MS        20U
#define LAP_LATE_MARKER_BLACK_COUNT         3U
#define LAP_LATE_MARKER_CONFIRM_MS          10U
#define LAP_STRONG_MARKER_BLACK_COUNT       6U
#define LAP_TASK2_FORCE_STOP_MS         19500UL
#define LAP_DEPARTURE_ARM_MS               100U
#define LAP_MIN_SPEED_CM_S                 1.0f
#define LAP_MAX_SPEED_CM_S                 50.0f
#define LAP_MAX_OFFSET_PULSES              1000000UL
#define LAP_MAX_MARKER_CONFIRM_MS          1000U
#define LAP_MAX_LAUNCH_RAMP_MS             5000U
#define LAP_BALANCE_LAP_MAX_TIME_MS        30000UL
/* Key3 profile runs every 5 ms.  Bound the differentiated command so a
   state transition cannot inject an unrealistic acceleration feedforward. */
#define LAP_BALANCE_PROFILE_DT_S              0.005f
#define LAP_BALANCE_ACCEL_LIMIT_CM_S2         120.0f

/* Reference gains are initialized once by BalanceApp. Buttons never overwrite
 * a stopped-session REF/VFB/MECH tuning command. Manual zero is still required. */
typedef enum
{
    LAP_PENDING_NONE = 0,
    LAP_PENDING_TASK3_PREP,
    LAP_PENDING_TASK3_CLOSED,
    LAP_PENDING_TASK4_AB,
    LAP_PENDING_BALANCE_LAP,
    LAP_PENDING_CAPTURE_HOLD,
    /* KEY4 second short press: run a balance lap at the frozen ball position. */
    LAP_PENDING_CAPTURE_BALANCE_LAP
} LapControl_PendingStart_t;

static LapControl_State_t lap_state;
static LapControl_RunMode_t lap_run_mode;
static float lap_cruise_cm_s;
static float lap_curve_cm_s;
static float lap_balance_cruise_cm_s;
static float lap_balance_curve_cm_s;
static float lap_park_cm_s;
static float lap_launch_cm_s;
static float lap_active_ball_target_mm;
static uint16_t lap_launch_ramp_ms;
static float lap_trans_src_cm_s;
static float lap_trans_dst_cm_s;
static float lap_smoothed_speed_cm_s;
static uint32_t lap_trans_start_ms;
static bool lap_trans_active;
static bool lap_trans_initialized;
static uint32_t lap_balance_stop_start_ms;
static float lap_balance_stop_start_cm_s;
static uint32_t lap_offset_pulses;
static uint8_t lap_marker_black_count;
static uint16_t lap_marker_confirm_ms;
static uint16_t lap_departure_normal_ms;
static uint16_t lap_marker_seen_ms;
static uint16_t lap_marker_gap_ms;
static uint32_t lap_start_tick_ms;
static uint32_t lap_end_tick_ms;
static int32_t lap_marker_left_count;
static int32_t lap_marker_right_count;
static uint32_t lap_park_progress_pulses;
static int32_t lap_departure_left_count;
static int32_t lap_departure_right_count;
static uint32_t lap_progress_pulses;
static uint32_t lap_slowdown_pulses;
static uint32_t lap_decel_pulses;
static uint32_t lap_t4_ab_pulses;
static uint32_t lap_b_split_ms;
static uint32_t lap_decel_start_pulses;
static uint32_t lap_follow_start_tick_ms;
static float lap_balance_commanded_speed_cm_s;
static float lap_balance_last_speed_cm_s;
static float lap_balance_accel_cm_s2;
static bool lap_balance_speed_profile_valid;
static bool lap_balance_enabled;
static bool lap_b_passed;
static bool lap_marker_armed;
static bool lap_marker_confirmed;
static bool lap_slowdown_active;
static const char *lap_fault_text;
static bool lap_key_stable_pressed;
static uint16_t lap_key_debounce_ms;
static uint16_t lap_key_hold_ms;
static bool lap_key_long_reported;
static bool lap_aux_key_stable_pressed[3];
static uint16_t lap_aux_key_debounce_ms[3];
static uint16_t lap_aux_key_hold_ms[3];
static bool lap_aux_key_long_reported[3];
static LapControl_PendingStart_t lap_pending_start;
/* KEY2 is deliberately two-step: manual level/zero first, vision-closed task second. */
static bool lap_task3_prepared;
/* KEY4 short press 1 freezes a valid K230 ball coordinate; press 2 holds it. */
static bool lap_key4_hold_target_valid;
static float lap_key4_hold_target_mm;

static void LapControl_UpdateLapProgress(void);
static uint8_t LapControl_BlackCount(void);
static void LapControl_ServicePendingStart(void);
static bool LapControl_StartBalanceRun(float target_mm, LapControl_RunMode_t mode);

static bool LapControl_ValidateBalanceConfig(void)
{
    return BallReference_ConfigIsValid(BalanceApp_GetReferenceConfig());
}

/*
 * KEY2/KEY3 are competition controls, not debug commands.  On the first
 * press after boot or KEY4, they wait for live encoder feedback and treat the
 * operator-set physical level as q=0.  KEY2 deliberately stops there on its
 * first press; its second press launches the timed task-3 profile.  This gives
 * the operator an unambiguous horizontal hold before the vision-closed ball sequence.
 */
static void LapControl_ServicePendingStart(void)
{
    LapControl_PendingStart_t pending = lap_pending_start;

    if (pending == LAP_PENDING_NONE)
    {
        return;
    }

    if (LapControl_IsActive() || Heading_IsRunning() || LineFollow_IsRunning())
    {
        lap_pending_start = LAP_PENDING_NONE;
        SpeedConsole_Printf("@ERR,KEY,BALANCE,OUTER_ACTIVE\r\n");
        return;
    }

    if (!SwingApp_IsArmedAndHomed())
    {
        (void)SwingApp_Arm();
        if (!SwingApp_SetManualHome())
        {
            /* Encoder may need several 5 ms samples after power-up. */
            return;
        }
        SpeedConsole_Printf("@OK,KEY,BALANCE,AUTO_HOME\r\n");
    }

    if (!LapControl_ValidateBalanceConfig())
    {
        lap_pending_start = LAP_PENDING_NONE;
        SpeedConsole_Printf("@ERR,KEY,BALANCE,CONFIG\r\n");
        return;
    }

    if (pending == LAP_PENDING_TASK3_PREP)
    {
        lap_pending_start = LAP_PENDING_NONE;
        (void)SwingApp_RequestReturnToZero();
        lap_task3_prepared = true;
        SpeedConsole_Printf("@OK,T3,READY,Q=0;PRESS_KEY2_TO_START\r\n");
        return;
    }

    if (pending == LAP_PENDING_TASK3_CLOSED)
    {
        if (BalanceApp_StartTask3())
        {
            lap_pending_start = LAP_PENDING_NONE;
            lap_task3_prepared = false;
            SpeedConsole_Printf("@OK,T3,CLOSED,KEY2\r\n");
        }
        else
        {
            lap_pending_start = LAP_PENDING_NONE;
            lap_task3_prepared = false;
            SpeedConsole_Printf("@ERR,T3,CLOSED,%s\r\n", BalanceApp_GetFaultText());
        }
        return;
    }

    if (pending == LAP_PENDING_CAPTURE_HOLD)
    {
        if (!lap_key4_hold_target_valid)
        {
            lap_pending_start = LAP_PENDING_NONE;
        }
        else if (BalanceApp_EnsureHoldTarget(lap_key4_hold_target_mm))
        {
            lap_pending_start = LAP_PENDING_NONE;
            SpeedConsole_Printf("@OK,LAP,CAPTURE,HOLDING,TG=%.1f\r\n",
                                lap_key4_hold_target_mm);
        }
        return;
    }

    if (pending == LAP_PENDING_CAPTURE_BALANCE_LAP)
    {
        if (!lap_key4_hold_target_valid)
        {
            lap_pending_start = LAP_PENDING_NONE;
            SpeedConsole_Printf("@ERR,LAP,CAPTURE,NO_TARGET\r\n");
        }
        /*
         * Do not discard KEY4's second press while the MSPM0 line frame is
         * still starting.  The later LapControl_StartBalanceRun call
         * needs a valid line frame, but it is safe to wait here with wheels
         * stopped; once a frame arrives the captured target launches exactly
         * once without requiring another human button press.
         */
        else if (!LineSensor_IsValid())
        {
            return;
        }
        else if (LapControl_StartBalanceRun(lap_key4_hold_target_mm,
                                            LAP_RUN_MODE_TASK6_LAP))
        {
            lap_pending_start = LAP_PENDING_NONE;
            lap_key4_hold_target_valid = false;
            SpeedConsole_Printf("@OK,LAP,CAPTURE_TARGET,KEY4,TG=%.1f\r\n",
                                lap_key4_hold_target_mm);
        }
        else
        {
            /* Encoder feedback can become valid one scan after AUTO_HOME.
               Preserve the second press and retry instead of silently
               returning the operator to the first-press state. */
            return;
        }
        return;
    }

    /* Keep the requested start pending until line, encoder AND usable camera
       data are ready. Wheels stay stopped during this preparation. */
    if (!LineSensor_IsValid())
    {
        return;
    }
    if (pending == LAP_PENDING_TASK4_AB)
    {
        if (LapControl_StartBalanceRun(0.0f, LAP_RUN_MODE_TASK4_AB))
        {
            lap_pending_start = LAP_PENDING_NONE;
            lap_task3_prepared = false;
            SpeedConsole_Printf("@OK,LAP,T4,AB,KEY2\r\n");
        }
        return;
    }
    if (LapControl_StartBalanceRun(0.0f, LAP_RUN_MODE_TASK5_LAP))
    {
        lap_pending_start = LAP_PENDING_NONE;
        lap_task3_prepared = false;
        SpeedConsole_Printf("@OK,LAP,BAL_LAP,KEY3\r\n");
    }
    else
    {
        return;
    }
}

static bool LapControl_UpdateMarkerEvidence(bool record_first_count)
{
    uint8_t black_count = LapControl_BlackCount();
    uint8_t required_black_count = lap_marker_black_count;
    uint16_t required_confirm_ms = lap_marker_confirm_ms;

    /*
     * Before the measured return zone, retain the strict four-channel A-line
     * rule so an ordinary curved-line frame cannot end a lap.  Once the
     * encoder has entered the final slowdown zone, the car is already at the
     * known A-point neighbourhood: accept the observed 3-channel edge of the
     * transverse line with a short confirmation.  A very wide (>=6) frame is
     * an unambiguous transverse marker and is accepted in one task period.
     */
    if (lap_slowdown_active &&
        required_black_count > LAP_LATE_MARKER_BLACK_COUNT)
    {
        required_black_count = LAP_LATE_MARKER_BLACK_COUNT;
        required_confirm_ms = LAP_LATE_MARKER_CONFIRM_MS;
    }

    if (black_count >= LAP_STRONG_MARKER_BLACK_COUNT)
    {
        if (lap_marker_seen_ms == 0U && record_first_count)
        {
            lap_marker_left_count = left_encoder.total_count;
            lap_marker_right_count = right_encoder.total_count;
        }
        lap_marker_seen_ms = required_confirm_ms;
        lap_marker_gap_ms = 0U;
        return true;
    }

    if (black_count >= required_black_count)
    {
        if (lap_marker_seen_ms == 0U && record_first_count)
        {
            lap_marker_left_count = left_encoder.total_count;
            lap_marker_right_count = right_encoder.total_count;
        }

        if (lap_marker_seen_ms <= (uint16_t)(UINT16_MAX - LAP_TASK_PERIOD_MS))
        {
            lap_marker_seen_ms += LAP_TASK_PERIOD_MS;
        }
        lap_marker_gap_ms = 0U;
    }
    else if (lap_marker_seen_ms != 0U)
    {
        /* A 4-channel A-line can briefly read as 3 channels at its edge. */
        if (lap_marker_gap_ms < LAP_MARKER_GAP_TOLERANCE_MS)
        {
            lap_marker_gap_ms += LAP_TASK_PERIOD_MS;
        }
        if (lap_marker_gap_ms >= LAP_MARKER_GAP_TOLERANCE_MS)
        {
            lap_marker_seen_ms = 0U;
            lap_marker_gap_ms = 0U;
        }
    }

    return lap_marker_seen_ms >= required_confirm_ms;
}

static uint32_t LapControl_AbsCountDelta(int32_t current, int32_t reference)
{
    int64_t delta = (int64_t)current - (int64_t)reference;

    return (uint32_t)((delta < 0) ? -delta : delta);
}

static uint8_t LapControl_BlackCount(void)
{
    return LineSensor_GetBlackCount();
}

static bool LapControl_IsNormalLine(void)
{
    uint8_t count = LapControl_BlackCount();

    /*
     * A transverse A marker is deliberately detected by lap_marker_black_count
     * later in FOLLOW, but it must not change the launch hand-over criterion.
     * Any non-white, non-full-black line frame is usable for the normal line PD.
     */
    return count > 0U && count < 8U;
}

static bool LapControl_IsDepartureLine(void)
{
    uint8_t count = LapControl_BlackCount();

    /*
     * Before a lap marker is armed, require the narrow ordinary track rather
     * than merely any non-white frame.  This prevents the wide A transverse
     * line from being treated as proof that the car has already left A.
     */
    return LapControl_IsNormalLine() && count < lap_marker_black_count;
}

static float LapControl_Constrain(float value, float minimum, float maximum)
{
    if (value < minimum)
    {
        return minimum;
    }
    if (value > maximum)
    {
        return maximum;
    }
    return value;
}

static bool LapControl_UsesLaunchRamp(void)
{
    /* Requirement 2 prioritises immediate, repeatable lap timing. */
    return lap_state == LAP_STATE_BALANCE_FOLLOW;
}

static float LapControl_SmoothTargetSpeed(uint32_t now_ms, float desired_speed)
{
    if (!lap_trans_initialized)
    {
        lap_smoothed_speed_cm_s = desired_speed;
        lap_trans_src_cm_s = desired_speed;
        lap_trans_dst_cm_s = desired_speed;
        lap_trans_start_ms = now_ms;
        lap_trans_active = false;
        lap_trans_initialized = true;
        return desired_speed;
    }

    if (fabsf(desired_speed - lap_trans_dst_cm_s) > 0.05f)
    {
        lap_trans_src_cm_s = lap_smoothed_speed_cm_s;
        lap_trans_dst_cm_s = desired_speed;
        lap_trans_start_ms = now_ms;
        lap_trans_active = true;
    }

    if (lap_trans_active)
    {
        uint32_t elapsed = now_ms - lap_trans_start_ms;
        if (elapsed >= LAP_SPEED_TRANSITION_MS)
        {
            lap_smoothed_speed_cm_s = lap_trans_dst_cm_s;
            lap_trans_active = false;
        }
        else
        {
            float ratio = (float)elapsed / (float)LAP_SPEED_TRANSITION_MS;
            lap_smoothed_speed_cm_s = lap_trans_src_cm_s +
                                      (lap_trans_dst_cm_s - lap_trans_src_cm_s) * ratio;
        }
    }
    return lap_smoothed_speed_cm_s;
}

static void LapControl_UpdateFollowSpeed(uint32_t now_ms)
{
    float base_speed;

    if (lap_state == LAP_STATE_BALANCE_STOPPING)
    {
        float ratio = (float)(now_ms - lap_balance_stop_start_ms) /
                      (float)LAP_BALANCE_FINISH_STOP_MS;
        ratio = LapControl_Constrain(ratio, 0.0f, 1.0f);
        base_speed = lap_balance_stop_start_cm_s * (1.0f - ratio);
        if (base_speed < 0.0f)
        {
            base_speed = 0.0f;
        }
        if (base_speed > 0.0f)
        {
            (void)LineFollow_SetBaseSpeed(base_speed);
        }
        if (!lap_balance_speed_profile_valid)
        {
            lap_balance_last_speed_cm_s = base_speed;
            lap_balance_accel_cm_s2 = 0.0f;
            lap_balance_speed_profile_valid = true;
        }
        else
        {
            lap_balance_accel_cm_s2 = LapControl_Constrain(
                (base_speed - lap_balance_last_speed_cm_s) / LAP_BALANCE_PROFILE_DT_S,
                -LAP_BALANCE_ACCEL_LIMIT_CM_S2,
                LAP_BALANCE_ACCEL_LIMIT_CM_S2);
            lap_balance_last_speed_cm_s = base_speed;
        }
        lap_balance_commanded_speed_cm_s = base_speed;
        return;
    }

    if (lap_state == LAP_STATE_BALANCE_FOLLOW)
    {
        bool ramping = false;

        base_speed = lap_balance_cruise_cm_s;
        if (LapControl_UsesLaunchRamp() && lap_launch_ramp_ms != 0U)
        {
            uint32_t elapsed = now_ms - lap_follow_start_tick_ms;
            if (elapsed < lap_launch_ramp_ms)
            {
                float ratio = (float)elapsed / (float)lap_launch_ramp_ms;
                ratio = LapControl_Constrain(ratio, 0.0f, 1.0f);
                base_speed = lap_launch_cm_s +
                             (lap_balance_cruise_cm_s - lap_launch_cm_s) * ratio;
                lap_smoothed_speed_cm_s = base_speed;
                lap_trans_src_cm_s = base_speed;
                lap_trans_dst_cm_s = base_speed;
                lap_trans_initialized = true;
                lap_trans_active = false;
                ramping = true;
            }
        }
        if (!ramping)
        {
            float desired = lap_balance_cruise_cm_s;
            if (lap_run_mode != LAP_RUN_MODE_TASK4_AB &&
                lap_balance_curve_cm_s > 0.0f &&
                LineFollow_GetAbsError() >= LAP_CURVE_ERROR_THRESHOLD)
            {
                desired = lap_balance_curve_cm_s;
            }
            base_speed = LapControl_SmoothTargetSpeed(now_ms, desired);
        }
        if (lap_slowdown_active && lap_run_mode != LAP_RUN_MODE_TASK4_AB)
        {
            float slow_target = lap_park_cm_s;
            if (lap_decel_pulses != 0U)
            {
                float ratio = (float)(lap_progress_pulses - lap_decel_start_pulses) /
                              (float)lap_decel_pulses;
                ratio = LapControl_Constrain(ratio, 0.0f, 1.0f);
                slow_target = lap_balance_cruise_cm_s +
                              (lap_park_cm_s - lap_balance_cruise_cm_s) * ratio;
            }
            if (slow_target < base_speed)
            {
                base_speed = slow_target;
            }
        }
    }
    else
    {
        float desired = lap_cruise_cm_s;
        if (lap_curve_cm_s > 0.0f &&
            LineFollow_GetAbsError() >= LAP_CURVE_ERROR_THRESHOLD)
        {
            desired = lap_curve_cm_s;
        }
        base_speed = LapControl_SmoothTargetSpeed(now_ms, desired);

        if (lap_slowdown_active)
        {
            if (lap_decel_pulses == 0U)
            {
                base_speed = lap_park_cm_s;
            }
            else
            {
                float ratio = (float)(lap_progress_pulses - lap_decel_start_pulses) /
                              (float)lap_decel_pulses;
                ratio = LapControl_Constrain(ratio, 0.0f, 1.0f);
                base_speed = lap_cruise_cm_s +
                             (lap_park_cm_s - lap_cruise_cm_s) * ratio;
            }
        }
    }

    (void)LineFollow_SetBaseSpeed(base_speed);

    if (lap_state == LAP_STATE_BALANCE_FOLLOW)
    {
        if (!lap_balance_speed_profile_valid)
        {
            lap_balance_last_speed_cm_s = base_speed;
            lap_balance_accel_cm_s2 = 0.0f;
            lap_balance_speed_profile_valid = true;
        }
        else
        {
            lap_balance_accel_cm_s2 = LapControl_Constrain(
                (base_speed - lap_balance_last_speed_cm_s) / LAP_BALANCE_PROFILE_DT_S,
                -LAP_BALANCE_ACCEL_LIMIT_CM_S2,
                LAP_BALANCE_ACCEL_LIMIT_CM_S2);
            lap_balance_last_speed_cm_s = base_speed;
        }
        lap_balance_commanded_speed_cm_s = base_speed;
    }
    else
    {
        lap_balance_commanded_speed_cm_s = 0.0f;
        lap_balance_accel_cm_s2 = 0.0f;
        lap_balance_speed_profile_valid = false;
    }
}

static void LapControl_StopChassisOnly(void)
{
    LineFollow_SetSmoothBallMode(false);
    LineFollow_SetMarkerStopEnabled(true);
    LineFollow_Stop();
    Heading_Stop();
    PID_SetEnabled(false);
    lap_balance_commanded_speed_cm_s = 0.0f;
    lap_balance_last_speed_cm_s = 0.0f;
    lap_balance_accel_cm_s2 = 0.0f;
    lap_balance_speed_profile_valid = false;
}

static void LapControl_StopMotion(void)
{
    LapControl_StopChassisOnly();
    if (lap_balance_enabled)
    {
        BalanceApp_Stop();
        lap_balance_enabled = false;
    }
}

static uint32_t LapControl_TimeLimitMs(void)
{
    if (lap_state == LAP_STATE_BALANCE_LAUNCH ||
        lap_state == LAP_STATE_BALANCE_FOLLOW ||
        lap_state == LAP_STATE_BALANCE_STOPPING)
    {
        if (lap_run_mode == LAP_RUN_MODE_TASK4_AB)
        {
            return LAP_TASK4_MAX_TIME_MS;
        }
        return LAP_BALANCE_LAP_MAX_TIME_MS;
    }
    return LAP_MAX_TIME_MS;
}

static void LapControl_Fault(const char *reason)
{
    LapControl_StopMotion();
    lap_state = LAP_STATE_FAULT;
    lap_end_tick_ms = HAL_GetTick();
    lap_fault_text = reason;
    SpeedConsole_Printf("@ERR,LAP,%s\r\n", reason);
}

static void LapControl_StartFollowing(LapControl_State_t follow_state)
{
    float initial_speed = (follow_state == LAP_STATE_FOLLOW) ?
                          lap_cruise_cm_s : lap_launch_cm_s;

    LineFollow_SetSmoothBallMode(follow_state == LAP_STATE_BALANCE_FOLLOW);
    if (!LineFollow_Start(initial_speed))
    {
        LapControl_Fault("LINE_START");
        return;
    }

    /* A full-black frame is the lap marker during this state, not a generic fault. */
    LineFollow_SetMarkerStopEnabled(false);
    lap_follow_start_tick_ms = HAL_GetTick();
    lap_trans_initialized = false;
    lap_trans_active = false;
    lap_balance_commanded_speed_cm_s = (follow_state == LAP_STATE_BALANCE_FOLLOW) ?
                                        initial_speed : 0.0f;
    lap_balance_last_speed_cm_s = lap_balance_commanded_speed_cm_s;
    lap_balance_accel_cm_s2 = 0.0f;
    lap_balance_speed_profile_valid = (follow_state == LAP_STATE_BALANCE_FOLLOW);
    lap_state = follow_state;
}

static void LapControl_ResetRunState(void)
{
    lap_start_tick_ms = HAL_GetTick();
    lap_end_tick_ms = 0U;
    lap_b_split_ms = 0U;
    lap_b_passed = false;
    lap_departure_normal_ms = 0U;
    lap_marker_seen_ms = 0U;
    lap_marker_gap_ms = 0U;
    lap_marker_left_count = 0;
    lap_marker_right_count = 0;
    lap_park_progress_pulses = 0U;
    lap_departure_left_count = left_encoder.total_count;
    lap_departure_right_count = right_encoder.total_count;
    lap_progress_pulses = 0U;
    lap_decel_start_pulses = 0U;
    lap_trans_src_cm_s = 0.0f;
    lap_trans_dst_cm_s = 0.0f;
    lap_smoothed_speed_cm_s = 0.0f;
    lap_trans_start_ms = 0U;
    lap_trans_active = false;
    lap_trans_initialized = false;
    lap_balance_stop_start_ms = 0U;
    lap_balance_stop_start_cm_s = 0.0f;
    lap_balance_commanded_speed_cm_s = 0.0f;
    lap_balance_last_speed_cm_s = 0.0f;
    lap_balance_accel_cm_s2 = 0.0f;
    lap_balance_speed_profile_valid = false;
    lap_marker_armed = false;
    lap_marker_confirmed = false;
    lap_slowdown_active = false;
    lap_fault_text = "NONE";
}

static bool LapControl_StartBalanceRun(float target_mm, LapControl_RunMode_t mode)
{
    SvcVision_Observation_t observation;
    /* Do not launch the chassis before a usable ball observation exists. */
    if (!SvcVision_GetFreshObservation(HAL_GetTick(), &observation) ||
        observation.confidence < 30U || !isfinite(observation.x_est_mm) ||
        !isfinite(observation.velocity_mm_s) || fabsf(observation.x_est_mm) > 120.0f ||
        fabsf(observation.velocity_mm_s) > 500.0f)
        return false;
    if (LapControl_IsActive() || Heading_IsRunning() || LineFollow_IsRunning() ||
        !LineSensor_IsValid())
    {
        return false;
    }
    if (PID_IsEnabled())
    {
        PID_SetEnabled(false);
    }
    if (!BalanceApp_EnsureHoldTarget(target_mm))
    {
        return false;
    }

    LapControl_ResetRunState();
    lap_run_mode = mode;
    lap_active_ball_target_mm = target_mm;
    lap_balance_enabled = true;
    lap_state = LAP_STATE_BALANCE_LAUNCH;
    lap_balance_commanded_speed_cm_s = lap_launch_cm_s;
    lap_balance_last_speed_cm_s = lap_launch_cm_s;
    lap_balance_accel_cm_s2 = 0.0f;
    lap_balance_speed_profile_valid = true;
    BalanceApp_NotifyCarLaunch();
    PID_SetTarget(PID_WHEEL_LEFT, lap_launch_cm_s);
    PID_SetTarget(PID_WHEEL_RIGHT, lap_launch_cm_s);
    PID_SetEnabled(true);
    return true;
}

bool LapControl_StartBalanceLap(void)
{
    return LapControl_StartBalanceRun(0.0f, LAP_RUN_MODE_TASK5_LAP);
}

bool LapControl_StartTask2(void)
{
    LapControl_OnKeyPress();
    return lap_state == LAP_STATE_LAUNCH;
}

bool LapControl_StartTask4AB(void)
{
    if (LapControl_IsActive() || Heading_IsRunning() || LineFollow_IsRunning())
    {
        return false;
    }
    lap_task3_prepared = false;
    if (SwingApp_IsArmedAndHomed() && LineSensor_IsValid())
    {
        return LapControl_StartBalanceRun(0.0f, LAP_RUN_MODE_TASK4_AB);
    }
    lap_pending_start = LAP_PENDING_TASK4_AB;
    return true;
}

bool LapControl_StartTask5Lap(void)
{
    if (LapControl_IsActive() || Heading_IsRunning() || LineFollow_IsRunning())
    {
        return false;
    }
    lap_task3_prepared = false;
    if (SwingApp_IsArmedAndHomed() && LineSensor_IsValid())
    {
        return LapControl_StartBalanceRun(0.0f, LAP_RUN_MODE_TASK5_LAP);
    }
    lap_pending_start = LAP_PENDING_BALANCE_LAP;
    return true;
}

bool LapControl_CaptureHoldTarget(float *captured_mm)
{
    SvcVision_Observation_t observation;

    if (LapControl_IsActive() || Heading_IsRunning() || LineFollow_IsRunning())
    {
        return false;
    }
    if (!SvcVision_GetFreshObservation(HAL_GetTick(), &observation) ||
        observation.confidence < 30U || !isfinite(observation.x_est_mm) ||
        fabsf(observation.x_est_mm) > LAP_CAPTURE_TARGET_LIMIT_MM)
    {
        return false;
    }
    BalanceApp_Stop();
    lap_task3_prepared = false;
    lap_key4_hold_target_mm = observation.x_est_mm;
    lap_key4_hold_target_valid = true;
    lap_pending_start = LAP_PENDING_CAPTURE_HOLD;
    if (captured_mm != NULL)
    {
        *captured_mm = lap_key4_hold_target_mm;
    }
    return true;
}

bool LapControl_StartTask6Lap(float target_mm)
{
    if (LapControl_IsActive() || Heading_IsRunning() || LineFollow_IsRunning() ||
        !isfinite(target_mm) || fabsf(target_mm) > LAP_CAPTURE_TARGET_LIMIT_MM)
    {
        return false;
    }
    lap_task3_prepared = false;
    lap_key4_hold_target_mm = target_mm;
    lap_key4_hold_target_valid = true;
    if (SwingApp_IsArmedAndHomed() && LineSensor_IsValid())
    {
        if (LapControl_StartBalanceRun(target_mm, LAP_RUN_MODE_TASK6_LAP))
        {
            lap_key4_hold_target_valid = false;
            return true;
        }
        return false;
    }
    lap_pending_start = LAP_PENDING_CAPTURE_BALANCE_LAP;
    return true;
}

static void LapControl_UpdateParkProgress(void)
{
    uint32_t left_delta = LapControl_AbsCountDelta(left_encoder.total_count,
                                                   lap_marker_left_count);
    uint32_t right_delta = LapControl_AbsCountDelta(right_encoder.total_count,
                                                    lap_marker_right_count);

    lap_park_progress_pulses = (left_delta + right_delta) / 2U;
}

static void LapControl_UpdateLapProgress(void)
{
    uint32_t left_delta = LapControl_AbsCountDelta(left_encoder.total_count,
                                                   lap_departure_left_count);
    uint32_t right_delta = LapControl_AbsCountDelta(right_encoder.total_count,
                                                    lap_departure_right_count);

    lap_progress_pulses = (left_delta + right_delta) / 2U;
}

static void LapControl_OnAuxKeyPress(uint8_t index)
{
    if (index == 0U)
    {
        if (LapControl_IsActive() || Heading_IsRunning() || LineFollow_IsRunning())
        {
            SpeedConsole_Printf("@ERR,T3,CLOSED,OUTER_ACTIVE\r\n");
        }
        else
        {
            if (!lap_task3_prepared)
            {
                /* Never inherit a previous hold/open-loop request while the
                   operator is aligning the rod by hand. */
                BalanceApp_Stop();
                lap_pending_start = LAP_PENDING_TASK3_PREP;
                SpeedConsole_Printf("@OK,T3,LEVEL,PREP\r\n");
            }
            else
            {
                lap_pending_start = LAP_PENDING_TASK3_CLOSED;
                SpeedConsole_Printf("@OK,T3,CLOSED,PREP\r\n");
            }
        }
    }
    else if (index == 1U)
    {
        if (LapControl_IsActive() || Heading_IsRunning() || LineFollow_IsRunning())
        {
            SpeedConsole_Printf("@ERR,LAP,BAL_LAP,OUTER_ACTIVE\r\n");
        }
        else
        {
            lap_pending_start = LAP_PENDING_BALANCE_LAP;
            lap_task3_prepared = false;
            SpeedConsole_Printf("@OK,LAP,BAL_LAP,PREP\r\n");
        }
    }
    /*
     * KEY4 is a two-stage arbitrary-position balance-lap shortcut:
     *   short press 1: freeze the latest valid camera coordinate;
     *   short press 2: manually home/arm then run the proven balance-lap
     *                  line-follow state machine while holding that coordinate.
     * Its long-press path remains the physical stop/disable function.
     */
    else
    {
        if (LapControl_IsActive() || Heading_IsRunning() || LineFollow_IsRunning())
        {
            SpeedConsole_Printf("@ERR,HOLD,OUTER_ACTIVE\r\n");
        }
        else if (!lap_key4_hold_target_valid)
        {
            float captured_mm = 0.0f;
            if (!LapControl_CaptureHoldTarget(&captured_mm))
            {
                SpeedConsole_Printf("@ERR,HOLD,VISION_INVALID\r\n");
            }
            else
            {
                SpeedConsole_Printf("@OK,LAP,CAPTURE,TG=%.1f;PRESS_KEY4_TO_RUN\r\n",
                                    captured_mm);
            }
        }
        else
        {
            lap_pending_start = LAP_PENDING_CAPTURE_BALANCE_LAP;
            lap_task3_prepared = false;
            SpeedConsole_Printf("@OK,LAP,CAPTURE_TARGET,PREP,TG=%.1f\r\n",
                                lap_key4_hold_target_mm);
        }
    }
}

static void LapControl_OnAuxKeyLongPress(uint8_t index)
{
    if (index == 0U)
    {
        if (LapControl_IsActive() || Heading_IsRunning() || LineFollow_IsRunning())
        {
            SpeedConsole_Printf("@ERR,LAP,T4,OUTER_ACTIVE\r\n");
            return;
        }
        lap_task3_prepared = false;
        lap_pending_start = LAP_PENDING_TASK4_AB;
        SpeedConsole_Printf("@OK,LAP,T4,PREP,KEY2_LONG\r\n");
        return;
    }

    if (index != 2U)
    {
        return;
    }

    lap_pending_start = LAP_PENDING_NONE;
    lap_task3_prepared = false;
    lap_key4_hold_target_valid = false;
    LapControl_EmergencyStop();
    SwingApp_Disable();
    SpeedConsole_Printf("@OK,LAP,KEY4,STOP\r\n");
}

static void LapControl_AuxKeyTask(uint8_t index, GPIO_TypeDef *port, uint16_t pin)
{
    bool raw_pressed = (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET);

    if (raw_pressed == lap_aux_key_stable_pressed[index])
    {
        lap_aux_key_debounce_ms[index] = 0U;
        if (raw_pressed && !lap_aux_key_long_reported[index])
        {
            if (lap_aux_key_hold_ms[index] < LAP_KEY_LONG_PRESS_MS)
            {
                lap_aux_key_hold_ms[index] += LAP_TASK_PERIOD_MS;
            }
            if (lap_aux_key_hold_ms[index] >= LAP_KEY_LONG_PRESS_MS)
            {
                lap_aux_key_long_reported[index] = true;
                LapControl_OnAuxKeyLongPress(index);
            }
        }
        return;
    }

    if (lap_aux_key_debounce_ms[index] < LAP_KEY_DEBOUNCE_MS)
    {
        lap_aux_key_debounce_ms[index] += LAP_TASK_PERIOD_MS;
        if (lap_aux_key_debounce_ms[index] > LAP_KEY_DEBOUNCE_MS)
        {
            lap_aux_key_debounce_ms[index] = LAP_KEY_DEBOUNCE_MS;
        }
    }
    if (lap_aux_key_debounce_ms[index] < LAP_KEY_DEBOUNCE_MS)
    {
        return;
    }

    lap_aux_key_stable_pressed[index] = raw_pressed;
    lap_aux_key_debounce_ms[index] = 0U;
    lap_aux_key_hold_ms[index] = 0U;
    lap_aux_key_long_reported[index] = false;
    if (raw_pressed)
    {
        LapControl_OnAuxKeyPress(index);
    }
}

void LapControl_Init(void)
{
    lap_state = LAP_STATE_IDLE;
    lap_run_mode = LAP_RUN_MODE_NONE;
    lap_cruise_cm_s = LAP_DEFAULT_CRUISE_CM_S;
    lap_curve_cm_s = LAP_DEFAULT_CURVE_CM_S;
    lap_balance_cruise_cm_s = LAP_DEFAULT_BALANCE_CRUISE_CM_S;
    lap_balance_curve_cm_s = LAP_DEFAULT_BALANCE_CURVE_CM_S;
    lap_park_cm_s = LAP_DEFAULT_PARK_CM_S;
    lap_launch_cm_s = LAP_DEFAULT_LAUNCH_CM_S;
    lap_active_ball_target_mm = 0.0f;
    lap_launch_ramp_ms = LAP_DEFAULT_LAUNCH_RAMP_MS;
    lap_trans_src_cm_s = 0.0f;
    lap_trans_dst_cm_s = 0.0f;
    lap_smoothed_speed_cm_s = 0.0f;
    lap_trans_start_ms = 0U;
    lap_trans_active = false;
    lap_trans_initialized = false;
    lap_balance_stop_start_ms = 0U;
    lap_balance_stop_start_cm_s = 0.0f;
    lap_offset_pulses = 0U;
    lap_marker_black_count = LAP_DEFAULT_MARKER_BLACK_COUNT;
    lap_marker_confirm_ms = LAP_DEFAULT_MARKER_CONFIRM_MS;
    lap_departure_normal_ms = 0U;
    lap_marker_seen_ms = 0U;
    lap_marker_gap_ms = 0U;
    lap_start_tick_ms = 0U;
    lap_end_tick_ms = 0U;
    lap_marker_left_count = 0;
    lap_marker_right_count = 0;
    lap_park_progress_pulses = 0U;
    lap_departure_left_count = 0;
    lap_departure_right_count = 0;
    lap_progress_pulses = 0U;
    lap_slowdown_pulses = LAP_DEFAULT_SLOWDOWN_PULSES;
    lap_decel_pulses = LAP_DEFAULT_DECEL_PULSES;
    lap_t4_ab_pulses = LAP_DEFAULT_T4_AB_PULSES;
    lap_b_split_ms = 0U;
    lap_decel_start_pulses = 0U;
    lap_follow_start_tick_ms = 0U;
    lap_balance_commanded_speed_cm_s = 0.0f;
    lap_balance_last_speed_cm_s = 0.0f;
    lap_balance_accel_cm_s2 = 0.0f;
    lap_balance_speed_profile_valid = false;
    lap_balance_enabled = false;
    lap_b_passed = false;
    lap_marker_armed = false;
    lap_marker_confirmed = false;
    lap_slowdown_active = false;
    lap_fault_text = "NONE";
    lap_key_stable_pressed = false;
    lap_key_debounce_ms = 0U;
    lap_key_hold_ms = 0U;
    lap_key_long_reported = false;
    memset(lap_aux_key_stable_pressed, 0, sizeof(lap_aux_key_stable_pressed));
    memset(lap_aux_key_debounce_ms, 0, sizeof(lap_aux_key_debounce_ms));
    memset(lap_aux_key_hold_ms, 0, sizeof(lap_aux_key_hold_ms));
    memset(lap_aux_key_long_reported, 0, sizeof(lap_aux_key_long_reported));
    lap_pending_start = LAP_PENDING_NONE;
    lap_task3_prepared = false;
    lap_key4_hold_target_valid = false;
    lap_key4_hold_target_mm = 0.0f;
}

void LapControl_KeyTask(void)
{
    bool raw_pressed = (HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_RESET);

    /*
     * KEY2/3/4 must be scanned independently of KEY1.  The KEY1 state
     * machine deliberately returns while it is debouncing; with an
     * electrically noisy/floating KEY1 input that used to starve every
     * auxiliary key forever.  Task 3 (KEY2), balance lap (KEY3), and
     * emergency stop (KEY4) therefore run before the KEY1 state machine.
     */
    LapControl_AuxKeyTask(0U, KEY2_GPIO_Port, KEY2_Pin);
    LapControl_AuxKeyTask(1U, KEY3_GPIO_Port, KEY3_Pin);
    LapControl_AuxKeyTask(2U, KEY4_GPIO_Port, KEY4_Pin);
    LapControl_ServicePendingStart();

    if (raw_pressed != lap_key_stable_pressed)
    {
        if (lap_key_debounce_ms < LAP_KEY_DEBOUNCE_MS)
        {
            lap_key_debounce_ms += LAP_TASK_PERIOD_MS;
            if (lap_key_debounce_ms > LAP_KEY_DEBOUNCE_MS)
            {
                lap_key_debounce_ms = LAP_KEY_DEBOUNCE_MS;
            }
        }
        if (lap_key_debounce_ms < LAP_KEY_DEBOUNCE_MS)
        {
            return;
        }

        lap_key_stable_pressed = raw_pressed;
        lap_key_debounce_ms = 0U;
        lap_key_hold_ms = 0U;
        lap_key_long_reported = false;
        if (lap_key_stable_pressed)
        {
            LapControl_OnKeyPress();
        }
        return;
    }

    lap_key_debounce_ms = 0U;
    if (lap_key_stable_pressed && !lap_key_long_reported)
    {
        if (lap_key_hold_ms < LAP_KEY_LONG_PRESS_MS)
        {
            lap_key_hold_ms += LAP_TASK_PERIOD_MS;
        }
        if (lap_key_hold_ms >= LAP_KEY_LONG_PRESS_MS)
        {
            lap_key_long_reported = true;
            LapControl_OnKeyLongPress();
        }
    }

}

void LapControl_OnKeyPress(void)
{
    if (LapControl_IsActive())
    {
        return;
    }

    if (Heading_IsRunning() || LineFollow_IsRunning() ||
        SwingApp_IsBenchActive() || SwingApp_IsVelocityBenchActive())
    {
        SpeedConsole_Printf("@ERR,LAP,OUTER_ACTIVE\r\n");
        return;
    }
    if (BalanceApp_IsHardwareSessionActive() || BalanceApp_IsSimulationEnabled())
    {
        if (lap_state == LAP_STATE_DONE && !BalanceApp_IsSimulationEnabled())
        {
            /* Allow direct Task 2 run after a completed balance lap. */
            BalanceApp_Stop();
            SwingApp_Disable();
        }
        else
        {
            SpeedConsole_Printf("@ERR,LAP,OUTER_ACTIVE\r\n");
            return;
        }
    }
    if (!LineSensor_IsValid())
    {
        SpeedConsole_Printf("@ERR,LAP,GRAY_INVALID\r\n");
        return;
    }

    LapControl_ResetRunState();
    LineFollow_SetSmoothBallMode(false);
    lap_balance_enabled = false;
    lap_run_mode = LAP_RUN_MODE_TASK2;
    lap_active_ball_target_mm = 0.0f;
    lap_state = LAP_STATE_LAUNCH;

    /* Requirement 2 starts at its timed cruise speed; it has no launch ramp. */
    PID_SetTarget(PID_WHEEL_LEFT, lap_cruise_cm_s);
    PID_SetTarget(PID_WHEEL_RIGHT, lap_cruise_cm_s);
    PID_SetEnabled(true);
    SpeedConsole_Printf("@OK,LAP,LAUNCH,V=%.2f\r\n", lap_cruise_cm_s);
}

void LapControl_OnKeyLongPress(void)
{
    if (LapControl_IsActive())
    {
        LapControl_Fault("KEY_ABORT");
    }
}

void LapControl_Stop(void)
{
    LapControl_StopMotion();
    lap_state = LAP_STATE_IDLE;
    lap_end_tick_ms = HAL_GetTick();
    lap_fault_text = "STOP";
}

void LapControl_EmergencyStop(void)
{
    lap_pending_start = LAP_PENDING_NONE;
    lap_task3_prepared = false;
    lap_key4_hold_target_valid = false;
    LapControl_Stop();
    BalanceApp_Stop();
}

void LapControl_Task(void)
{
    uint32_t now_ms;

    if (!LapControl_IsActive())
    {
        return;
    }

    now_ms = HAL_GetTick();
    /*
     * Requirement 2 has a hard 20 s limit.  A failed optical marker must not
     * let the car continue into another lap; stop 0.5 s before that absolute
     * limit even when both the marker and distance fallback were unavailable.
     */
    if (lap_state == LAP_STATE_FOLLOW && !lap_balance_enabled &&
        (uint32_t)(now_ms - lap_start_tick_ms) >= LAP_TASK2_FORCE_STOP_MS)
    {
        LapControl_StopMotion();
        lap_state = LAP_STATE_DONE;
        lap_end_tick_ms = now_ms;
        lap_fault_text = "TIME_FALLBACK";
        SpeedConsole_Printf("@OK,LAP,DONE,TIME_FALLBACK,T=%lu,D=%lu\r\n",
                            (unsigned long)LapControl_GetElapsedMs(),
                            (unsigned long)lap_progress_pulses);
        return;
    }
    if ((uint32_t)(now_ms - lap_start_tick_ms) > LapControl_TimeLimitMs())
    {
        LapControl_Fault("TIMEOUT");
        return;
    }
    if (!LineSensor_IsValid())
    {
        LapControl_Fault("GRAY_INVALID");
        return;
    }
    /*
     * Tasks 4/5 are only valid while their centre-hold loop remains healthy.
     * Do not let the chassis continue along the track after a vision/encoder
     * fault has stopped the swing controller.
     */
    if (lap_balance_enabled && !BalanceApp_IsHardwareSessionActive())
    {
        LapControl_Fault("BAL_FAULT");
        return;
    }

    if (lap_state == LAP_STATE_LAUNCH ||
        lap_state == LAP_STATE_BALANCE_LAUNCH)
    {
        if (LapControl_IsDepartureLine())
        {
            LapControl_State_t follow_state = LAP_STATE_FOLLOW;

            if (lap_state == LAP_STATE_BALANCE_LAUNCH)
            {
                follow_state = LAP_STATE_BALANCE_FOLLOW;
            }

            LapControl_StartFollowing(follow_state);
            if (lap_state == LAP_STATE_FAULT)
            {
                return;
            }
            /* Reproducible origin for a lap-distance slowdown. */
            lap_departure_left_count = left_encoder.total_count;
            lap_departure_right_count = right_encoder.total_count;
            lap_progress_pulses = 0U;
            lap_departure_normal_ms = LAP_TASK_PERIOD_MS;
        }
        else if ((uint32_t)(now_ms - lap_start_tick_ms) > LAP_LAUNCH_TIMEOUT_MS)
        {
            LapControl_Fault("LAUNCH_LINE");
        }
        return;
    }

    if (!LineFollow_IsRunning())
    {
        LapControl_Fault("LINE_STOP");
        return;
    }

    if (lap_state == LAP_STATE_FOLLOW)
    {
        LapControl_UpdateLapProgress();
        if (!lap_slowdown_active && lap_slowdown_pulses != 0U &&
            lap_progress_pulses >= lap_slowdown_pulses)
        {
            lap_slowdown_active = true;
            lap_decel_start_pulses = lap_progress_pulses;
            SpeedConsole_Printf("@OK,LAP,SLOW,D=%lu,R=%lu\r\n",
                                (unsigned long)lap_progress_pulses,
                                (unsigned long)lap_decel_pulses);
        }
        LapControl_UpdateFollowSpeed(now_ms);

        if (!lap_marker_armed)
        {
            if (LapControl_IsDepartureLine())
            {
                if (lap_departure_normal_ms < LAP_DEPARTURE_ARM_MS)
                {
                    lap_departure_normal_ms += LAP_TASK_PERIOD_MS;
                }
                if (lap_departure_normal_ms >= LAP_DEPARTURE_ARM_MS)
                {
                    lap_marker_armed = true;
                }
            }
            else
            {
                lap_departure_normal_ms = 0U;
            }
            lap_marker_seen_ms = 0U;
            return;
        }

        if (lap_marker_armed && LapControl_UpdateMarkerEvidence(true))
        {
            lap_marker_confirmed = true;
            if (!LineFollow_SetBaseSpeed(lap_park_cm_s))
            {
                LapControl_Fault("PARK_SPEED");
                return;
            }
            LapControl_UpdateParkProgress();
            SpeedConsole_Printf("@OK,LAP,MARK,L=%ld,R=%ld,D=%lu\r\n",
                                (long)lap_marker_left_count,
                                (long)lap_marker_right_count,
                                (unsigned long)lap_progress_pulses);
            if (lap_offset_pulses == 0U)
            {
                LapControl_StopMotion();
                lap_state = LAP_STATE_DONE;
                lap_end_tick_ms = now_ms;
                lap_fault_text = "NONE";
                SpeedConsole_Printf("@OK,LAP,DONE,T=%lu,P=0\r\n",
                                    (unsigned long)LapControl_GetElapsedMs());
            }
            else
            {
                lap_state = LAP_STATE_PARK;
            }
        }
        else if (lap_offset_pulses == 0U && lap_slowdown_pulses != 0U &&
                 lap_decel_pulses != 0U &&
                 lap_progress_pulses >= (lap_slowdown_pulses + lap_decel_pulses))
        {
            /*
             * Test-map fail-safe: a missed A-line must never let task 2 run
             * into a second lap.  The configured SLOW + DECEL distance is the
             * measured A-marker distance and is only used after normal marker
             * detection has failed.
             */
            LapControl_StopMotion();
            lap_state = LAP_STATE_DONE;
            lap_end_tick_ms = now_ms;
            lap_fault_text = "MARK_FALLBACK";
            SpeedConsole_Printf("@OK,LAP,DONE,FALLBACK,T=%lu,D=%lu\r\n",
                                (unsigned long)LapControl_GetElapsedMs(),
                                (unsigned long)lap_progress_pulses);
        }
        return;
    }

    if (lap_state == LAP_STATE_PARK)
    {
        LapControl_UpdateParkProgress();
        if (lap_park_progress_pulses >= lap_offset_pulses)
        {
            LapControl_StopMotion();
            lap_state = LAP_STATE_DONE;
            lap_end_tick_ms = now_ms;
            lap_fault_text = "NONE";
            SpeedConsole_Printf("@OK,LAP,DONE,T=%lu,P=%lu\r\n",
                                (unsigned long)LapControl_GetElapsedMs(),
                                (unsigned long)lap_park_progress_pulses);
        }
        return;
    }

    if (lap_state == LAP_STATE_BALANCE_FOLLOW)
    {
        LapControl_UpdateLapProgress();
        if (!lap_b_passed && lap_t4_ab_pulses != 0U &&
            lap_progress_pulses >= lap_t4_ab_pulses)
        {
            lap_b_passed = true;
            lap_b_split_ms = now_ms - lap_start_tick_ms;
            if (lap_run_mode == LAP_RUN_MODE_TASK4_AB)
            {
                lap_end_tick_ms = now_ms;
                lap_balance_stop_start_ms = now_ms;
                lap_balance_stop_start_cm_s = lap_balance_commanded_speed_cm_s;
                lap_state = LAP_STATE_BALANCE_STOPPING;
                SpeedConsole_Printf("@OK,LAP,T4,DONE,T=%lu,D=%lu\r\n",
                                    (unsigned long)lap_b_split_ms,
                                    (unsigned long)lap_progress_pulses);
                return;
            }
            SpeedConsole_Printf("@OK,LAP,PASS_B,T=%lu,D=%lu\r\n",
                                (unsigned long)lap_b_split_ms,
                                (unsigned long)lap_progress_pulses);
        }
        if (lap_run_mode != LAP_RUN_MODE_TASK4_AB &&
            !lap_slowdown_active && lap_slowdown_pulses != 0U &&
            lap_progress_pulses >= lap_slowdown_pulses)
        {
            lap_slowdown_active = true;
            lap_decel_start_pulses = lap_progress_pulses;
            SpeedConsole_Printf("@OK,LAP,BAL_LAP,SLOW,D=%lu,R=%lu\r\n",
                                (unsigned long)lap_progress_pulses,
                                (unsigned long)lap_decel_pulses);
        }
        LapControl_UpdateFollowSpeed(now_ms);

        if (!lap_marker_armed)
        {
            if (LapControl_IsDepartureLine())
            {
                if (lap_departure_normal_ms < LAP_DEPARTURE_ARM_MS)
                {
                    lap_departure_normal_ms += LAP_TASK_PERIOD_MS;
                }
                if (lap_departure_normal_ms >= LAP_DEPARTURE_ARM_MS)
                {
                    lap_marker_armed = true;
                }
            }
            else
            {
                lap_departure_normal_ms = 0U;
            }
            lap_marker_seen_ms = 0U;
            return;
        }

        /*
         * KEY3 must use the exact same A-point evidence filter as task 2.
         * The former balance-lap branch required uninterrupted four-channel
         * black for 30 ms, so the observed 4->3->4 edge at the transverse
         * line reset its evidence and let a balance run pass the finish.
         * UpdateMarkerEvidence keeps the strict far-zone gate, then uses the
         * proven slowdown-zone 3-channel/10-ms and 6-channel immediate rules.
         */
        if (lap_marker_armed && LapControl_UpdateMarkerEvidence(true))
        {
            lap_marker_confirmed = true;
            lap_end_tick_ms = now_ms;
            lap_balance_stop_start_ms = now_ms;
            lap_balance_stop_start_cm_s = lap_balance_commanded_speed_cm_s;
            lap_state = LAP_STATE_BALANCE_STOPPING;
            SpeedConsole_Printf("@OK,LAP,BAL_LAP,MARK,T=%lu,D=%lu\r\n",
                                (unsigned long)(lap_end_tick_ms - lap_start_tick_ms),
                                (unsigned long)lap_progress_pulses);
        }
        return;
    }

    if (lap_state == LAP_STATE_BALANCE_STOPPING)
    {
        LapControl_UpdateFollowSpeed(now_ms);
        if ((uint32_t)(now_ms - lap_balance_stop_start_ms) >= LAP_BALANCE_FINISH_STOP_MS)
        {
            /* Stop chassis smoothly while keeping BalanceApp actively holding the ball. */
            LapControl_StopChassisOnly();
            lap_balance_enabled = false;
            lap_state = LAP_STATE_DONE;
            lap_fault_text = "NONE";
            SpeedConsole_Printf("@OK,LAP,%s,DONE,T=%lu,TB=%lu,D=%lu,TG=%.1f\r\n",
                                (lap_run_mode == LAP_RUN_MODE_TASK4_AB) ? "T4" :
                                (lap_run_mode == LAP_RUN_MODE_TASK6_LAP) ? "T6" : "BAL_LAP",
                                (unsigned long)(lap_end_tick_ms - lap_start_tick_ms),
                                (unsigned long)lap_b_split_ms,
                                (unsigned long)lap_progress_pulses,
                                lap_active_ball_target_mm);
        }
    }
}

bool LapControl_IsActive(void)
{
    return lap_state == LAP_STATE_LAUNCH || lap_state == LAP_STATE_FOLLOW ||
           lap_state == LAP_STATE_PARK ||
           lap_state == LAP_STATE_BALANCE_LAUNCH ||
           lap_state == LAP_STATE_BALANCE_FOLLOW ||
           lap_state == LAP_STATE_BALANCE_STOPPING;
}

bool LapControl_SetSpeed(float cruise_cm_s, float park_cm_s)
{
    if (LapControl_IsActive() || cruise_cm_s < LAP_MIN_SPEED_CM_S ||
        cruise_cm_s > LAP_MAX_SPEED_CM_S || park_cm_s < LAP_MIN_SPEED_CM_S ||
        park_cm_s > cruise_cm_s)
    {
        return false;
    }

    lap_cruise_cm_s = cruise_cm_s;
    lap_park_cm_s = park_cm_s;
    return true;
}

bool LapControl_SetCurveSpeed(float curve_cm_s)
{
    if (LapControl_IsActive() || !isfinite(curve_cm_s) ||
        (curve_cm_s != 0.0f &&
         (curve_cm_s < LAP_MIN_SPEED_CM_S || curve_cm_s > lap_cruise_cm_s)))
    {
        return false;
    }

    lap_curve_cm_s = curve_cm_s;
    return true;
}

bool LapControl_SetBalanceSpeedProfile(float cruise_cm_s,
                                       float launch_cm_s,
                                       uint16_t ramp_ms)
{
    if (LapControl_IsActive() || !isfinite(cruise_cm_s) || !isfinite(launch_cm_s) ||
        cruise_cm_s < LAP_MIN_SPEED_CM_S || cruise_cm_s > LAP_MAX_SPEED_CM_S ||
        launch_cm_s < LAP_MIN_SPEED_CM_S || launch_cm_s > cruise_cm_s ||
        ramp_ms > LAP_MAX_LAUNCH_RAMP_MS)
    {
        return false;
    }

    lap_balance_cruise_cm_s = cruise_cm_s;
    lap_launch_cm_s = launch_cm_s;
    lap_launch_ramp_ms = ramp_ms;
    return true;
}

bool LapControl_SetOffsetPulses(uint32_t offset_pulses)
{
    if (LapControl_IsActive() || offset_pulses > LAP_MAX_OFFSET_PULSES)
    {
        return false;
    }
    lap_offset_pulses = offset_pulses;
    return true;
}

bool LapControl_SetSlowdownPulses(uint32_t slowdown_pulses)
{
    if (LapControl_IsActive() || slowdown_pulses > LAP_MAX_OFFSET_PULSES)
    {
        return false;
    }

    lap_slowdown_pulses = slowdown_pulses;
    return true;
}

bool LapControl_SetLaunchRamp(float launch_cm_s, uint16_t ramp_ms)
{
    if (LapControl_IsActive() || launch_cm_s < LAP_MIN_SPEED_CM_S ||
        launch_cm_s > lap_balance_cruise_cm_s || ramp_ms > LAP_MAX_LAUNCH_RAMP_MS)
    {
        return false;
    }

    lap_launch_cm_s = launch_cm_s;
    lap_launch_ramp_ms = ramp_ms;
    return true;
}

bool LapControl_SetDecelPulses(uint32_t decel_pulses)
{
    if (LapControl_IsActive() || decel_pulses > LAP_MAX_OFFSET_PULSES)
    {
        return false;
    }

    lap_decel_pulses = decel_pulses;
    return true;
}

bool LapControl_SetBalanceCurveSpeed(float curve_cm_s)
{
    if (LapControl_IsActive() || !isfinite(curve_cm_s) ||
        (curve_cm_s != 0.0f &&
         (curve_cm_s < LAP_MIN_SPEED_CM_S || curve_cm_s > lap_balance_cruise_cm_s)))
    {
        return false;
    }

    lap_balance_curve_cm_s = curve_cm_s;
    return true;
}

bool LapControl_SetTask4DistancePulses(uint32_t ab_pulses)
{
    if (LapControl_IsActive() || ab_pulses > LAP_MAX_OFFSET_PULSES)
    {
        return false;
    }

    lap_t4_ab_pulses = ab_pulses;
    return true;
}

bool LapControl_SetMarker(uint8_t black_count, uint16_t confirm_ms)
{
    if (LapControl_IsActive() || black_count == 0U || black_count > 8U ||
        confirm_ms < LAP_TASK_PERIOD_MS || confirm_ms > LAP_MAX_MARKER_CONFIRM_MS)
    {
        return false;
    }
    lap_marker_black_count = black_count;
    lap_marker_confirm_ms = confirm_ms;
    return true;
}

LapControl_State_t LapControl_GetState(void)
{
    return lap_state;
}

LapControl_RunMode_t LapControl_GetRunMode(void)
{
    return lap_run_mode;
}

const char *LapControl_GetStateText(void)
{
    static const char *const state_names[] = {
        "IDLE", "LAUNCH", "FOLLOW", "PARK",
        "BAL_LAUNCH", "BAL_FOLLOW", "BAL_STOP",
        "DONE", "FAULT"
    };

    return state_names[(uint8_t)lap_state];
}

uint32_t LapControl_GetElapsedMs(void)
{
    if (lap_state == LAP_STATE_IDLE)
    {
        return 0U;
    }
    if (LapControl_IsActive())
    {
        return HAL_GetTick() - lap_start_tick_ms;
    }
    return lap_end_tick_ms - lap_start_tick_ms;
}

uint32_t LapControl_GetParkProgressPulses(void)
{
    return lap_park_progress_pulses;
}

uint32_t LapControl_GetOffsetPulses(void)
{
    return lap_offset_pulses;
}

uint32_t LapControl_GetLapProgressPulses(void)
{
    return lap_progress_pulses;
}

uint32_t LapControl_GetSlowdownPulses(void)
{
    return lap_slowdown_pulses;
}

uint32_t LapControl_GetDecelPulses(void)
{
    return lap_decel_pulses;
}

uint32_t LapControl_GetTask4DistancePulses(void)
{
    return lap_t4_ab_pulses;
}

uint32_t LapControl_GetBSplitElapsedMs(void)
{
    return lap_b_split_ms;
}

float LapControl_GetCruiseSpeed(void)
{
    return lap_cruise_cm_s;
}

float LapControl_GetParkSpeed(void)
{
    return lap_park_cm_s;
}

float LapControl_GetLaunchSpeed(void)
{
    return lap_launch_cm_s;
}

float LapControl_GetBalanceCurveSpeed(void)
{
    return lap_balance_curve_cm_s;
}

bool LapControl_IsTask3Prepared(void)
{
    return lap_task3_prepared;
}

bool LapControl_GetCapturedTarget(float *target_mm)
{
    if (!lap_key4_hold_target_valid)
    {
        return false;
    }
    if (target_mm != NULL)
    {
        *target_mm = lap_key4_hold_target_mm;
    }
    return true;
}

float LapControl_GetBalanceCommandedSpeedCmS(void)
{
    return (lap_state == LAP_STATE_BALANCE_LAUNCH ||
            lap_state == LAP_STATE_BALANCE_FOLLOW ||
            lap_state == LAP_STATE_BALANCE_STOPPING) ?
           lap_balance_commanded_speed_cm_s : 0.0f;
}

float LapControl_GetBalanceLongitudinalAccelCmS2(void)
{
    return (lap_state == LAP_STATE_BALANCE_LAUNCH ||
            lap_state == LAP_STATE_BALANCE_FOLLOW ||
            lap_state == LAP_STATE_BALANCE_STOPPING) ?
           lap_balance_accel_cm_s2 : 0.0f;
}

uint16_t LapControl_GetLaunchRampMs(void)
{
    return lap_launch_ramp_ms;
}

uint8_t LapControl_GetMarkerCount(void)
{
    return lap_marker_black_count;
}

uint16_t LapControl_GetMarkerConfirmMs(void)
{
    return lap_marker_confirm_ms;
}

bool LapControl_MarkerArmed(void)
{
    return lap_marker_armed;
}

bool LapControl_MarkerConfirmed(void)
{
    return lap_marker_confirmed;
}

bool LapControl_SlowdownActive(void)
{
    return lap_slowdown_active;
}

const char *LapControl_GetFaultText(void)
{
    return lap_fault_text;
}

void LapControl_SendStatus(void)
{
    SpeedConsole_Printf("@LAP,S=%s,M=%u,T=%lu,TB=%lu,B=%u,ARM=%u,MARK=%u,SEEN=%u,D=%lu,SL=%lu,DR=%lu,T4D=%lu,SLOW=%u,P=%lu,OFF=%lu,BAL=%u,BC=%.2f,BCV=%.2f,CV=%.2f,LV=%.2f,LR=%u,V=%.2f,PV=%.2f,TG=%.1f,FLT=%s\r\n",
                        LapControl_GetStateText(),
                        (unsigned int)lap_run_mode,
                        (unsigned long)LapControl_GetElapsedMs(),
                        (unsigned long)lap_b_split_ms,
                        LapControl_BlackCount(),
                        lap_marker_armed ? 1U : 0U,
                        lap_marker_confirmed ? 1U : 0U,
                        lap_marker_seen_ms,
                        (unsigned long)lap_progress_pulses,
                        (unsigned long)lap_slowdown_pulses,
                        (unsigned long)lap_decel_pulses,
                        (unsigned long)lap_t4_ab_pulses,
                        lap_slowdown_active ? 1U : 0U,
                        (unsigned long)lap_park_progress_pulses,
                        (unsigned long)lap_offset_pulses,
                        lap_balance_enabled ? 1U : 0U,
                        lap_balance_cruise_cm_s,
                        lap_balance_curve_cm_s,
                        lap_curve_cm_s,
                        lap_launch_cm_s,
                        (unsigned int)lap_launch_ramp_ms,
                        lap_cruise_cm_s,
                        lap_park_cm_s,
                        lap_active_ball_target_mm,
                        lap_fault_text);
}

void LapControl_Telemetry_Task(void)
{
    LapControl_SendStatus();
}
