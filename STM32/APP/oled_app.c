#include "oled_app.h"

#include "balance_app.h"
#include "lap_control_app.h"
#include "line_sensor_app.h"
#include "main.h"
#include "ssd1306_async.h"
#include "svc_vision.h"
#include <stdio.h>

#define OLED_REFRESH_PERIOD_MS 100U

static uint32_t oled_last_refresh_ms;

static const char *OledApp_RunTag(LapControl_RunMode_t mode)
{
    switch (mode)
    {
    case LAP_RUN_MODE_TASK2:    return "T2";
    case LAP_RUN_MODE_TASK4_AB: return "T4";
    case LAP_RUN_MODE_TASK5_LAP: return "T5";
    case LAP_RUN_MODE_TASK6_LAP: return "T6";
    default:                    return "LAP";
    }
}

void OledApp_Init(void)
{
    oled_last_refresh_ms = 0U;
    SSD1306_Init();
}

void OledApp_Task(void)
{
    char header[22];
    char timer_text[8];
    char footer[22];
    SvcVision_Observation_t vis;
    bool vis_fresh;
    bool gray_valid;
    LapControl_State_t lap_state;
    float captured_tg = 0.0f;
    uint32_t elapsed_ms = 0U;
    uint32_t seconds;
    uint32_t centiseconds;
    uint32_t now_ms = HAL_GetTick();

    SSD1306_Task();
    if ((uint32_t)(now_ms - oled_last_refresh_ms) < OLED_REFRESH_PERIOD_MS)
    {
        return;
    }
    oled_last_refresh_ms = now_ms;

    vis_fresh = SvcVision_GetFreshObservation(now_ms, &vis);
    gray_valid = LineSensor_IsValid();
    lap_state = LapControl_GetState();

    if (lap_state != LAP_STATE_IDLE)
    {
        elapsed_ms = LapControl_GetElapsedMs();
    }
    else if (BalanceApp_IsTask3Mode())
    {
        elapsed_ms = BalanceApp_GetElapsedMs();
    }
    seconds = elapsed_ms / 1000U;
    centiseconds = (elapsed_ms % 1000U) / 10U;

    /* Note: SSD1306_Glyph supports A-Z, 0-9, space, ':', '.', '/', '-' only. */
    if (LapControl_IsTask3Prepared())
    {
        (void)snprintf(header, sizeof(header), "T3 READY PRESS KEY2");
    }
    else if (LapControl_GetCapturedTarget(&captured_tg))
    {
        (void)snprintf(header, sizeof(header), "T6 HOLD TG:%5.1f MM", captured_tg);
    }
    else if (lap_state != LAP_STATE_IDLE)
    {
        (void)snprintf(header, sizeof(header), "%s %s",
                       OledApp_RunTag(LapControl_GetRunMode()),
                       LapControl_GetStateText());
    }
    else if (BalanceApp_IsTask3Mode())
    {
        (void)snprintf(header, sizeof(header), "T3 %s",
                       BalanceApp_GetStateText());
    }
    else if (BalanceApp_IsHardwareSessionActive())
    {
        (void)snprintf(header, sizeof(header), "BAL HOLD ACTIVE");
    }
    else
    {
        (void)snprintf(header, sizeof(header), "IDLE V:%s G:%s",
                       vis_fresh ? "OK" : "--",
                       gray_valid ? "OK" : "--");
    }

    if (lap_state != LAP_STATE_IDLE && LapControl_GetBSplitElapsedMs() > 0U)
    {
        uint32_t tb_ms = LapControl_GetBSplitElapsedMs();
        (void)snprintf(footer, sizeof(footer), "X:%5.1f B:%02lu.%02lu",
                       vis_fresh ? vis.x_est_mm : BalanceApp_GetEstimator()->x_hat_mm,
                       (unsigned long)(tb_ms / 1000U),
                       (unsigned long)((tb_ms % 1000U) / 10U));
    }
    else if (vis_fresh)
    {
        (void)snprintf(footer, sizeof(footer), "X:%5.1f V:%5.0f",
                       vis.x_est_mm, vis.velocity_mm_s);
    }
    else
    {
        (void)snprintf(footer, sizeof(footer), "V:-- B:%u",
                       (unsigned int)LineSensor_GetBlackCount());
    }

    SSD1306_Clear();
    SSD1306_DrawString(0U, 0U, header);
    (void)snprintf(timer_text, sizeof(timer_text), "%02lu.%02lu",
                   (unsigned long)seconds, (unsigned long)centiseconds);
    SSD1306_DrawStringScaled(4U, 18U, timer_text, 4U);
    SSD1306_DrawString(7U, 0U, footer);
    SSD1306_RequestRefresh();
}
