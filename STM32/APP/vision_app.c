#include "vision_app.h"

#include "halport_vision_uart.h"
#include "balance_app.h"
#include "main.h"
#include "speed_console.h"
#include "svc_vision.h"

static uint32_t last_forwarded_capture_tick_ms;
static bool last_forwarded_valid;
static uint32_t balance_forward_count;
static uint32_t balance_accept_count;
static uint32_t balance_reject_count;
static BallEstimator_Result_t balance_last_result;

void VisionApp_Init(void)
{
    last_forwarded_capture_tick_ms = 0U;
    last_forwarded_valid = false;
    balance_forward_count = 0U;
    balance_accept_count = 0U;
    balance_reject_count = 0U;
    balance_last_result = BALL_ESTIMATOR_REJECT_TIME;
    SvcVision_Init();
    HalportVisionUart_Init();
}

void VisionApp_Task(void)
{
    uint32_t now_ms = HAL_GetTick();
    SvcVision_Observation_t observation;
    bool session_active;
    bool auto_recover;

    HalportVisionUart_EnsureArmed();
    SvcVision_Task(now_ms);
    session_active = BalanceApp_IsHardwareSessionActive();
    auto_recover = !session_active && BalanceApp_CanAutoRecoverVision();
    if (!session_active && !auto_recover)
    {
        return;
    }
    if (!SvcVision_GetFreshObservation(now_ms, &observation))
    {
        if (session_active)
        {
            BalanceApp_InvalidateVision();
        }
        return;
    }
    if (!last_forwarded_valid ||
        observation.capture_tick_ms != last_forwarded_capture_tick_ms ||
        BalanceApp_NeedsVisionSeed() ||
        auto_recover)
    {
        BallVisionSample_t sample;

        sample.sequence = observation.sequence;
        sample.capture_tick_ms = observation.capture_tick_ms;
        sample.x_mm = observation.x_est_mm;
        sample.quality = observation.confidence;
        sample.flags = 0x07U;
        /*
         * SvcVision has already checked increasing camera capture time.
         * Different images can arrive during the same HAL millisecond, so
         * receive_tick_ms cannot identify a new observation.  Preserve the
         * camera's estimated position and velocity as one coherent sample.
         */
        balance_last_result = BalanceApp_VisionInputWithVelocity_Push(
            &sample, observation.velocity_mm_s, observation.receive_tick_ms,
            observation.source_age_ms);
        ++balance_forward_count;
        if (balance_last_result == BALL_ESTIMATOR_ACCEPTED)
        {
            ++balance_accept_count;
        }
        else
        {
            ++balance_reject_count;
            BalanceApp_InvalidateVision();
        }
        last_forwarded_capture_tick_ms = observation.capture_tick_ms;
        last_forwarded_valid = true;
    }
}

void VisionApp_Telemetry_Task(void)
{
    VisionApp_SendStatus();
}

void VisionApp_Reset(void)
{
    HalportVisionUart_Reset();
    SvcVision_Reset();
    last_forwarded_valid = false;
    last_forwarded_capture_tick_ms = 0U;
    balance_forward_count = 0U;
    balance_accept_count = 0U;
    balance_reject_count = 0U;
    balance_last_result = BALL_ESTIMATOR_REJECT_TIME;
}

void VisionApp_SendStatus(void)
{
    SvcVision_Status_t status;

    SvcVision_GetStatus(HAL_GetTick(), &status);
    (void)SpeedConsole_Printf(
        "@VIS,OK=%lu,GOOD=%lu,INV=%lu,CS=%lu,FMT=%lu,SEQ=%lu,DROP=%lu,RST=%lu,OVF=%lu,AGE=%lu,VAL=%u,FR=%u,X=%.1f,V=%.1f,Q=%u,ERR=%lu,RXB=%lu,RXD=%lu,FWD=%lu,BOK=%lu,BRJ=%lu,BR=%s\r\n",
        (unsigned long)status.frame_count,
        (unsigned long)status.reliable_count,
        (unsigned long)status.invalid_count,
        (unsigned long)status.checksum_error_count,
        (unsigned long)status.format_error_count,
        (unsigned long)status.sequence_error_count,
        (unsigned long)status.dropped_frame_count,
        (unsigned long)status.restart_count,
        (unsigned long)status.rx_overflow_count,
        (unsigned long)status.last_reliable_age_ms,
        status.last_frame_valid ? 1U : 0U,
        status.reliable_fresh ? 1U : 0U,
        status.latest.x_est_mm,
        status.latest.velocity_mm_s,
        (unsigned int)status.latest.confidence,
        (unsigned long)HalportVisionUart_GetErrorCount(),
        (unsigned long)HalportVisionUart_GetReceivedByteCount(),
        (unsigned long)HalportVisionUart_GetDroppedByteCount(),
        (unsigned long)balance_forward_count,
        (unsigned long)balance_accept_count,
        (unsigned long)balance_reject_count,
        BallEstimator_ResultText(balance_last_result));
}
