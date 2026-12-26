#include "bsp_swing_actuator.h"

#include "halport_swing.h"

#include <math.h>
#include <string.h>

#define SWING_DIRECTION_GUARD_MS  2U
#define SWING_MAX_REQUEST_HZ      100000.0f

typedef struct
{
    BspSwingActuator_Status_t status;
    uint32_t reverse_started_ms;
} BspSwingActuator_Context_t;

static BspSwingActuator_Context_t actuator;

static bool BspSwingActuator_CommandDirection(float signed_hz)
{
    bool positive = signed_hz >= 0.0f;

    if (actuator.status.direction_reversed)
    {
        positive = !positive;
    }
    return positive;
}

static void BspSwingActuator_ApplyRun(float signed_hz)
{
    float absolute_hz = fabsf(signed_hz);

    if (absolute_hz < 1.0f)
    {
        HalportSwing_StopStep();
        actuator.status.applied_hz = 0.0f;
        actuator.status.state = BSP_SWING_ACTUATOR_HOLD;
        return;
    }

    if (HalportSwing_SetStepFrequencyHz(absolute_hz))
    {
        actuator.status.applied_hz = signed_hz;
        actuator.status.state = BSP_SWING_ACTUATOR_RUNNING;
    }
    else
    {
        HalportSwing_StopStep();
        actuator.status.applied_hz = 0.0f;
        actuator.status.state = BSP_SWING_ACTUATOR_HOLD;
    }
}

void BspSwingActuator_Init(void)
{
    (void)memset(&actuator, 0, sizeof(actuator));
    HalportSwing_Init();
    actuator.status.state = BSP_SWING_ACTUATOR_DISABLED;
}

bool BspSwingActuator_Arm(void)
{
    if (actuator.status.enabled)
    {
        return true;
    }

    HalportSwing_StopStep();
    HalportSwing_SetEnabled(true);
    actuator.status.enabled = true;
    actuator.status.state = BSP_SWING_ACTUATOR_HOLD;
    return true;
}

void BspSwingActuator_Disable(void)
{
    HalportSwing_StopStep();
    HalportSwing_SetEnabled(false);
    actuator.status.requested_hz = 0.0f;
    actuator.status.applied_hz = 0.0f;
    actuator.status.enabled = false;
    actuator.status.state = BSP_SWING_ACTUATOR_DISABLED;
}

void BspSwingActuator_Stop(void)
{
    HalportSwing_StopStep();
    actuator.status.requested_hz = 0.0f;
    actuator.status.applied_hz = 0.0f;
    actuator.status.state = actuator.status.enabled ?
                                BSP_SWING_ACTUATOR_HOLD : BSP_SWING_ACTUATOR_DISABLED;
}

bool BspSwingActuator_SetVelocityHz(float signed_hz)
{
    if (!actuator.status.enabled || !isfinite(signed_hz) ||
        fabsf(signed_hz) > SWING_MAX_REQUEST_HZ)
    {
        return false;
    }

    actuator.status.requested_hz = signed_hz;
    return true;
}

bool BspSwingActuator_SetDirectionReversed(bool reversed)
{
    if (actuator.status.state == BSP_SWING_ACTUATOR_RUNNING ||
        actuator.status.state == BSP_SWING_ACTUATOR_REVERSING)
    {
        return false;
    }
    actuator.status.direction_reversed = reversed;
    return true;
}

void BspSwingActuator_Task(uint32_t now_ms)
{
    bool requested_direction;

    if (!actuator.status.enabled)
    {
        return;
    }

    /* A stop request cancels a pending reversal before it can restart STEP. */
    if (fabsf(actuator.status.requested_hz) < 1.0f)
    {
        BspSwingActuator_ApplyRun(0.0f);
        return;
    }

    if (actuator.status.state == BSP_SWING_ACTUATOR_REVERSING)
    {
        if ((uint32_t)(now_ms - actuator.reverse_started_ms) >= SWING_DIRECTION_GUARD_MS)
        {
            /* Requests may change while STEP is stopped for the guard. */
            requested_direction = BspSwingActuator_CommandDirection(actuator.status.requested_hz);
            HalportSwing_SetDirection(requested_direction);
            actuator.status.direction_positive = requested_direction;
            BspSwingActuator_ApplyRun(actuator.status.requested_hz);
        }
        return;
    }

    requested_direction = BspSwingActuator_CommandDirection(actuator.status.requested_hz);
    if (requested_direction != actuator.status.direction_positive)
    {
        /* Never flip DIR while STEP is running. */
        HalportSwing_StopStep();
        actuator.status.applied_hz = 0.0f;
        actuator.reverse_started_ms = now_ms;
        actuator.status.state = BSP_SWING_ACTUATOR_REVERSING;
        return;
    }

    BspSwingActuator_ApplyRun(actuator.status.requested_hz);
}

const BspSwingActuator_Status_t *BspSwingActuator_GetStatus(void)
{
    return &actuator.status;
}

const char *BspSwingActuator_GetStateText(void)
{
    switch (actuator.status.state)
    {
    case BSP_SWING_ACTUATOR_DISABLED:  return "DISABLED";
    case BSP_SWING_ACTUATOR_HOLD:      return "HOLD";
    case BSP_SWING_ACTUATOR_REVERSING: return "REVERSING";
    case BSP_SWING_ACTUATOR_RUNNING:   return "RUNNING";
    default:                            return "UNKNOWN";
    }
}
