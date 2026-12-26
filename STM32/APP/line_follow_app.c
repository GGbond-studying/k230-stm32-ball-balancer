#include "line_follow_app.h"
#include "line_sensor_app.h"
#include "pid_app.h"
#include "speed_console.h"

#define LINE_FOLLOW_CONTROL_PERIOD_S       0.010f
#define LINE_FOLLOW_CONTROL_PERIOD_MS      10U
#define LINE_FOLLOW_MAX_BASE_SPEED_CM_S    50.0f
#define LINE_FOLLOW_MAX_TURN_CM_S          20.0f
#define LINE_FOLLOW_BALL_MAX_TURN_CM_S     15.0f
#define LINE_FOLLOW_BALL_TURN_SLEW_CM_S    2.5f
#define LINE_FOLLOW_BALL_DEADBAND          0.15f
#define LINE_FOLLOW_DERIVATIVE_IIR_ALPHA   0.40f
#define LINE_FOLLOW_DEFAULT_LOSS_HOLD_MS    600U
#define LINE_FOLLOW_MAX_LOSS_HOLD_MS       2000U
#define LINE_FOLLOW_LOSS_COAST_MS           200U
#define LINE_FOLLOW_LOSS_MIN_SPEED_RATIO   0.50f
#define LINE_FOLLOW_MARKER_STOP_CYCLES     10U

static float line_kp;
static float line_kd;
static float line_base_speed_cm_s;
static float line_error;
static float line_derivative;
static float line_turn_cm_s;
static float line_last_error;
static uint8_t line_black_bitmap;
static uint16_t line_lost_cycles;
static uint16_t line_loss_hold_ms;
static uint8_t line_marker_cycles;
static bool line_running;
static bool line_sensor_reverse;
static bool line_has_last_error;
static bool line_marker_stop_enabled;
static bool line_smooth_ball_mode;

static uint8_t LineFollow_ReverseBits(uint8_t value)
{
    uint8_t result = 0U;
    uint8_t index;

    for (index = 0U; index < 8U; ++index)
    {
        if ((value & (uint8_t)(1U << index)) != 0U)
        {
            result |= (uint8_t)(1U << (7U - index));
        }
    }
    return result;
}

static uint8_t LineFollow_CountBits(uint8_t value)
{
    uint8_t count = 0U;

    while (value != 0U)
    {
        count += (uint8_t)(value & 1U);
        value >>= 1U;
    }
    return count;
}

static float LineFollow_Constrain(float value, float minimum, float maximum)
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

static void LineFollow_ApplyLossRecovery(uint32_t loss_ms)
{
    float scale = 1.0f;
    float left_target;
    float right_target;

    /*
     * Preserve the last steering direction through a short white gap.  If the
     * gap persists, progressively reduce the blind running speed instead of
     * continuing at the full course speed until the final safety stop.
     */
    if (loss_ms > LINE_FOLLOW_LOSS_COAST_MS &&
        line_loss_hold_ms > LINE_FOLLOW_LOSS_COAST_MS)
    {
        float ratio = (float)(loss_ms - LINE_FOLLOW_LOSS_COAST_MS) /
                      (float)(line_loss_hold_ms - LINE_FOLLOW_LOSS_COAST_MS);

        ratio = LineFollow_Constrain(ratio, 0.0f, 1.0f);
        scale = 1.0f - (1.0f - LINE_FOLLOW_LOSS_MIN_SPEED_RATIO) * ratio;
    }

    left_target = (line_base_speed_cm_s + line_turn_cm_s) * scale;
    right_target = (line_base_speed_cm_s - line_turn_cm_s) * scale;
    PID_SetTarget(PID_WHEEL_LEFT, left_target);
    PID_SetTarget(PID_WHEEL_RIGHT, right_target);
}

void LineFollow_Init(void)
{
    line_kp = 4.0f;
    line_kd = 0.01f;
    line_base_speed_cm_s = 0.0f;
    line_error = 0.0f;
    line_derivative = 0.0f;
    line_turn_cm_s = 0.0f;
    line_last_error = 0.0f;
    line_black_bitmap = 0U;
    line_lost_cycles = 0U;
    line_loss_hold_ms = LINE_FOLLOW_DEFAULT_LOSS_HOLD_MS;
    line_marker_cycles = 0U;
    line_running = false;
    line_sensor_reverse = false;
    line_has_last_error = false;
    line_marker_stop_enabled = true;
}

bool LineFollow_Start(float base_speed_cm_s)
{
    uint8_t black_bitmap;

    if (!LineSensor_IsValid() || base_speed_cm_s <= 0.0f ||
        base_speed_cm_s > LINE_FOLLOW_MAX_BASE_SPEED_CM_S)
    {
        return false;
    }

    black_bitmap = LineSensor_GetBlackBitmap();
    /* Refuse to start with an unplugged/all-white or all-black sensor frame. */
    if (black_bitmap == 0U || black_bitmap == 0xFFU)
    {
        return false;
    }

    line_base_speed_cm_s = base_speed_cm_s;
    line_error = 0.0f;
    line_derivative = 0.0f;
    line_turn_cm_s = 0.0f;
    line_last_error = 0.0f;
    line_lost_cycles = 0U;
    line_marker_cycles = 0U;
    line_has_last_error = false;
    line_running = true;

    PID_SetTarget(PID_WHEEL_LEFT, base_speed_cm_s);
    PID_SetTarget(PID_WHEEL_RIGHT, base_speed_cm_s);
    PID_SetEnabled(true);
    return true;
}

void LineFollow_Stop(void)
{
    line_running = false;
    line_base_speed_cm_s = 0.0f;
    line_error = 0.0f;
    line_derivative = 0.0f;
    line_turn_cm_s = 0.0f;
    line_last_error = 0.0f;
    line_black_bitmap = 0U;
    line_lost_cycles = 0U;
    line_marker_cycles = 0U;
    line_has_last_error = false;
    PID_SetEnabled(false);
}

bool LineFollow_IsRunning(void)
{
    return line_running;
}

bool LineFollow_SetBaseSpeed(float base_speed_cm_s)
{
    if (!line_running || base_speed_cm_s <= 0.0f ||
        base_speed_cm_s > LINE_FOLLOW_MAX_BASE_SPEED_CM_S)
    {
        return false;
    }

    line_base_speed_cm_s = base_speed_cm_s;
    return true;
}

void LineFollow_SetMarkerStopEnabled(bool enabled)
{
    line_marker_stop_enabled = enabled;
    line_marker_cycles = 0U;
}

bool LineFollow_SetLossHoldMs(uint16_t hold_ms)
{
    if (line_running || hold_ms < LINE_FOLLOW_CONTROL_PERIOD_MS ||
        hold_ms > LINE_FOLLOW_MAX_LOSS_HOLD_MS)
    {
        return false;
    }

    line_loss_hold_ms = hold_ms;
    return true;
}

uint16_t LineFollow_GetLossHoldMs(void)
{
    return line_loss_hold_ms;
}

void LineFollow_SetGains(float kp, float kd)
{
    line_kp = kp;
    line_kd = kd;
    line_has_last_error = false;
}

void LineFollow_GetGains(float *kp, float *kd)
{
    if (kp != NULL)
    {
        *kp = line_kp;
    }
    if (kd != NULL)
    {
        *kd = line_kd;
    }
}

void LineFollow_SetSensorReverse(bool reverse)
{
    line_sensor_reverse = reverse;
    line_has_last_error = false;
}

bool LineFollow_SensorReverse(void)
{
    return line_sensor_reverse;
}

void LineFollow_SetSmoothBallMode(bool enabled)
{
    line_smooth_ball_mode = enabled;
}

bool LineFollow_IsSmoothBallMode(void)
{
    return line_smooth_ball_mode;
}

float LineFollow_GetAbsError(void)
{
    return line_running ? fabsf(line_error) : 0.0f;
}

void LineFollow_Task(void)
{
    float weighted_position = 0.0f;
    float raw_derivative = 0.0f;
    float turn_command;
    float turn_limit;
    float max_turn_cap;
    float turn_ratio;
    uint8_t count;
    uint8_t index;

    if (!line_running)
    {
        return;
    }

    if (!LineSensor_IsValid())
    {
        LineFollow_Stop();
        SpeedConsole_Printf("@ERR,LINE,GRAY_INVALID\r\n");
        return;
    }

    line_black_bitmap = LineSensor_GetBlackBitmap();
    if (line_sensor_reverse)
    {
        line_black_bitmap = LineFollow_ReverseBits(line_black_bitmap);
    }
    count = LineFollow_CountBits(line_black_bitmap);

    if (count == 0U)
    {
        uint32_t loss_ms;

        ++line_lost_cycles;
        loss_ms = (uint32_t)line_lost_cycles * LINE_FOLLOW_CONTROL_PERIOD_MS;
        /*
         * A short all-white frame is often caused by vibration or a gap while
         * crossing a curve.  Keep the last valid steering direction through a
         * bounded window, then cautiously reduce blind speed; a later black
         * frame resumes normal PD control.
         */
        LineFollow_ApplyLossRecovery(loss_ms);
        if (loss_ms >= line_loss_hold_ms)
        {
            LineFollow_Stop();
            SpeedConsole_Printf("@ERR,LINE,LOST,MS=%lu\r\n",
                                (unsigned long)loss_ms);
        }
        return;
    }
    if (line_lost_cycles != 0U)
    {
        /* Avoid a derivative kick when the line reappears after a white gap. */
        line_lost_cycles = 0U;
        line_has_last_error = false;
        line_derivative = 0.0f;
    }

    if (count == 8U)
    {
        if (line_marker_stop_enabled)
        {
            ++line_marker_cycles;
            if (line_marker_cycles >= LINE_FOLLOW_MARKER_STOP_CYCLES)
            {
                LineFollow_Stop();
                SpeedConsole_Printf("@ERR,LINE,MARKER_STUCK\r\n");
            }
        }
        return;
    }
    line_marker_cycles = 0U;

    for (index = 0U; index < 8U; ++index)
    {
        if ((line_black_bitmap & (uint8_t)(1U << index)) != 0U)
        {
            weighted_position += (float)index - 3.5f;
        }
    }
    line_error = weighted_position / (float)count;
    if (line_smooth_ball_mode && fabsf(line_error) <= LINE_FOLLOW_BALL_DEADBAND)
    {
        line_error = 0.0f;
    }

    if (line_has_last_error)
    {
        raw_derivative = (line_error - line_last_error) / LINE_FOLLOW_CONTROL_PERIOD_S;
        line_derivative += LINE_FOLLOW_DERIVATIVE_IIR_ALPHA * (raw_derivative - line_derivative);
    }
    else
    {
        line_derivative = 0.0f;
        line_has_last_error = true;
    }
    line_last_error = line_error;

    turn_command = line_kp * line_error + line_kd * line_derivative;
    turn_ratio = line_smooth_ball_mode ? 0.65f : 0.8f;
    max_turn_cap = line_smooth_ball_mode ? LINE_FOLLOW_BALL_MAX_TURN_CM_S : LINE_FOLLOW_MAX_TURN_CM_S;
    turn_limit = line_base_speed_cm_s * turn_ratio;
    turn_limit = LineFollow_Constrain(turn_limit, 0.0f, max_turn_cap);
    turn_command = LineFollow_Constrain(turn_command, -turn_limit, turn_limit);
    if (line_smooth_ball_mode)
    {
        float delta = turn_command - line_turn_cm_s;
        if (delta > LINE_FOLLOW_BALL_TURN_SLEW_CM_S)
        {
            turn_command = line_turn_cm_s + LINE_FOLLOW_BALL_TURN_SLEW_CM_S;
        }
        else if (delta < -LINE_FOLLOW_BALL_TURN_SLEW_CM_S)
        {
            turn_command = line_turn_cm_s - LINE_FOLLOW_BALL_TURN_SLEW_CM_S;
        }
    }
    line_turn_cm_s = turn_command;

    /* Positive error means the line is toward the right-hand sensor side. */
    PID_SetTarget(PID_WHEEL_LEFT, line_base_speed_cm_s + line_turn_cm_s);
    PID_SetTarget(PID_WHEEL_RIGHT, line_base_speed_cm_s - line_turn_cm_s);
}

void LineFollow_SendStatus(void)
{
    SpeedConsole_Printf("@LINE,B=0x%02X,E=%.3f,D=%.3f,U=%.3f,V=%.2f,KP=%.3f,KD=%.3f,LS=%u/%u,REV=%u,MS=%u,EN=%u\r\n",
                        line_black_bitmap,
                        line_error,
                        line_derivative,
                        line_turn_cm_s,
                        line_base_speed_cm_s,
                        line_kp,
                        line_kd,
                        (unsigned int)(line_lost_cycles * LINE_FOLLOW_CONTROL_PERIOD_MS),
                        (unsigned int)line_loss_hold_ms,
                        line_sensor_reverse ? 1U : 0U,
                        line_marker_stop_enabled ? 1U : 0U,
                        line_running ? 1U : 0U);
}
