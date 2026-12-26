#include "led_app.h"
#include "svc_vision.h"

uint8_t led_buf[4] = {0, 0, 0, 0};

void Led_Init(void)
{
    memset(led_buf, 0, sizeof(led_buf));
    Led_Display(led_buf, 1);
}

void Led_Task(void)
{
    uint32_t now_ms = HAL_GetTick();
    bool blink_slow = ((now_ms / 250U) & 1U) != 0U;
    bool blink_fast = ((now_ms / 100U) & 1U) != 0U;
    bool blink_fault = ((now_ms / 50U) & 1U) != 0U;
    SvcVision_Observation_t vis;
    SvcVision_Status_t vis_status;
    LapControl_State_t lap_state = LapControl_GetState();
    BalanceApp_State_t bal_state = BalanceApp_GetState();
    float captured_tg = 0.0f;

    if (SvcVision_GetFreshObservation(now_ms, &vis))
    {
        led_buf[0] = 1U;
    }
    else
    {
        SvcVision_GetStatus(now_ms, &vis_status);
        led_buf[0] = (vis_status.frame_count > 0U && blink_slow) ? 1U : 0U;
    }

    if (LineSensor_IsValid())
    {
        uint8_t black_count = LineSensor_GetBlackCount();
        led_buf[1] = (black_count > 0U && black_count < 8U) ? 1U : (blink_slow ? 1U : 0U);
    }
    else
    {
        led_buf[1] = 0U;
    }

    if (BalanceApp_IsHardwareSessionActive())
    {
        led_buf[2] = 1U;
    }
    else if (LapControl_IsTask3Prepared() || LapControl_GetCapturedTarget(&captured_tg))
    {
        led_buf[2] = blink_fast ? 1U : 0U;
    }
    else
    {
        led_buf[2] = 0U;
    }

    if (lap_state == LAP_STATE_FAULT || bal_state == BALANCE_STATE_FAULT)
    {
        led_buf[3] = blink_fault ? 1U : 0U;
    }
    else if (LapControl_IsActive() ||
             (BalanceApp_IsTask3Mode() && bal_state != BALANCE_STATE_DONE))
    {
        led_buf[3] = 1U;
    }
    else if (lap_state == LAP_STATE_DONE ||
             (BalanceApp_IsTask3Mode() && bal_state == BALANCE_STATE_DONE))
    {
        led_buf[3] = blink_slow ? 1U : 0U;
    }
    else
    {
        led_buf[3] = 0U;
    }

    Led_Display(led_buf, 1);
}
