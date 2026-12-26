#include "svc_vision.h"

#include "halport_vision_uart.h"
#include "mw_k230_protocol.h"

#include <string.h>

#define SVC_VISION_VALID_TIMEOUT_MS 100U

typedef struct
{
    uint8_t line[MW_K230_PROTOCOL_MAX_LINE_LENGTH];
    uint16_t line_length;
    bool collecting;
    bool line_overflow;
    bool sequence_initialized;
    uint32_t last_sequence;
    uint32_t last_capture_tick_ms;
    uint32_t last_accepted_rx_ms;
    bool last_frame_valid;
    bool have_reliable;
    uint32_t last_reliable_tick_ms;
    bool backup_initialized;
    uint32_t backup_last_capture_ms;
    float backup_x_mm;
    float backup_v_mm_s;
    SvcVision_Observation_t latest;
    SvcVision_Status_t counters;
} SvcVision_Context_t;

static SvcVision_Context_t vision;

static void SvcVision_ResetLine(void)
{
    vision.line_length = 0U;
    vision.collecting = false;
    vision.line_overflow = false;
}

static float SvcVision_ClampFloat(float value, float min_value, float max_value)
{
    if (value < min_value)
    {
        return min_value;
    }
    if (value > max_value)
    {
        return max_value;
    }
    return value;
}

static void SvcVision_UpdateBackupFilter(const MwK230Protocol_Frame_t *frame)
{
    float raw_mm = SvcVision_ClampFloat((float)frame->x_raw_dmm * 0.1f, -120.0f, 120.0f);

    if (!vision.backup_initialized)
    {
        vision.backup_initialized = true;
        vision.backup_x_mm = raw_mm;
        vision.backup_v_mm_s = 0.0f;
    }
    else
    {
        uint32_t dt_ms = frame->capture_tick_ms - vision.backup_last_capture_ms;

        if (dt_ms == 0U || dt_ms > 220U)
        {
            vision.backup_x_mm = raw_mm;
            vision.backup_v_mm_s = 0.0f;
        }
        else
        {
            float dt_s = (float)dt_ms * 0.001f;
            float predicted_x = vision.backup_x_mm + vision.backup_v_mm_s * dt_s;
            float residual = raw_mm - predicted_x;

            vision.backup_x_mm = SvcVision_ClampFloat(predicted_x + 0.72f * residual,
                                                      -120.0f, 120.0f);
            vision.backup_v_mm_s = SvcVision_ClampFloat(
                vision.backup_v_mm_s + (0.16f / dt_s) * residual, -480.0f, 480.0f);
        }
    }
    vision.backup_last_capture_ms = frame->capture_tick_ms;
}

static void SvcVision_AcceptFrame(const MwK230Protocol_Frame_t *frame, uint32_t now_ms)
{
    uint32_t delta;
    int32_t time_delta;

    ++vision.counters.frame_count;
    /* A reported loss must revoke the previous observation immediately,
       including an invalid frame carrying a repeated capture timestamp. */
    if (frame->valid == 0U)
    {
        vision.last_frame_valid = false;
        ++vision.counters.invalid_count;
    }
    if (vision.sequence_initialized)
    {
        delta = frame->sequence - vision.last_sequence;
        time_delta = (int32_t)(frame->capture_tick_ms - vision.last_capture_tick_ms);
        /*
         * The K230 capture time, not the transport sequence number, defines
         * the age of a camera measurement.  Wireless serial delivery has
         * shown sequence restarts/skips; accepting only strictly increasing
         * sequence values made all newer images stale at the balance layer.
         */
        if (time_delta <= 0)
        {
            if ((uint32_t)(now_ms - vision.last_accepted_rx_ms) > 250U ||
                time_delta < -2000)
            {
                ++vision.counters.restart_count;
                vision.backup_initialized = false;
            }
            else
            {
                ++vision.counters.sequence_error_count;
                return;
            }
        }
        else if (delta == 0U || delta > 0x7FFFFFFFUL)
        {
            /* Keep this as transport diagnostics only; the image is newer. */
            ++vision.counters.sequence_error_count;
        }
        else if (delta > 1U)
        {
            vision.counters.dropped_frame_count += (uint32_t)(delta - 1U);
        }
    }

    vision.sequence_initialized = true;
    vision.last_sequence = frame->sequence;
    vision.last_capture_tick_ms = frame->capture_tick_ms;
    vision.last_accepted_rx_ms = now_ms;
    vision.last_frame_valid = (frame->valid != 0U);
    if (frame->valid == 0U)
    {
        return;
    }

    vision.latest.sequence = frame->sequence;
    vision.latest.capture_tick_ms = frame->capture_tick_ms;
    vision.latest.receive_tick_ms = now_ms;
    vision.latest.x_raw_dmm = frame->x_raw_dmm;
    SvcVision_UpdateBackupFilter(frame);
    if (frame->x_raw_dmm >= -1200 && frame->x_raw_dmm <= 1200 &&
        (frame->x_est_dmm > frame->x_raw_dmm + 180 ||
         frame->x_est_dmm < frame->x_raw_dmm - 180 ||
         frame->velocity_mm_s > 480 ||
         frame->velocity_mm_s < -480))
    {
        vision.latest.x_est_mm = vision.backup_x_mm;
        vision.latest.velocity_mm_s = vision.backup_v_mm_s;
    }
    else
    {
        vision.latest.x_est_mm = (float)frame->x_est_dmm * 0.1f;
        vision.latest.velocity_mm_s = (float)frame->velocity_mm_s;
    }
    vision.latest.confidence = frame->confidence;
    vision.latest.source_age_ms = frame->age_ms;
    vision.have_reliable = true;
    vision.last_reliable_tick_ms = now_ms;
    ++vision.counters.reliable_count;
}

static void SvcVision_ProcessLine(uint32_t now_ms)
{
    MwK230Protocol_Frame_t frame;
    MwK230Protocol_Result_t result;

    result = MwK230Protocol_ParseLine(vision.line, vision.line_length, &frame);
    if (result == MW_K230_PROTOCOL_OK)
    {
        SvcVision_AcceptFrame(&frame, now_ms);
    }
    else if (result == MW_K230_PROTOCOL_ERR_CHECKSUM)
    {
        ++vision.counters.checksum_error_count;
    }
    else
    {
        ++vision.counters.format_error_count;
    }
}

void SvcVision_Init(void)
{
    (void)memset(&vision, 0, sizeof(vision));
}

void SvcVision_Reset(void)
{
    SvcVision_Init();
}

void SvcVision_Task(uint32_t now_ms)
{
    uint8_t byte;

    if (HalportVisionUart_TakeOverflow())
    {
        ++vision.counters.rx_overflow_count;
        SvcVision_ResetLine();
    }
    while (HalportVisionUart_ReadByte(&byte))
    {
        if (byte == '$')
        {
            vision.line[0] = byte;
            vision.line_length = 1U;
            vision.collecting = true;
            vision.line_overflow = false;
        }
        else if (vision.collecting)
        {
            if (vision.line_length < MW_K230_PROTOCOL_MAX_LINE_LENGTH)
            {
                vision.line[vision.line_length++] = byte;
            }
            else
            {
                vision.line_overflow = true;
            }
            if (byte == '\n')
            {
                if (!vision.line_overflow)
                {
                    SvcVision_ProcessLine(now_ms);
                }
                else
                {
                    ++vision.counters.format_error_count;
                }
                SvcVision_ResetLine();
            }
        }
    }
}

bool SvcVision_GetFreshObservation(uint32_t now_ms, SvcVision_Observation_t *observation)
{
    uint32_t receive_age_ms;

    if (observation == 0 || !vision.have_reliable || !vision.last_frame_valid ||
        vision.latest.source_age_ms > SVC_VISION_VALID_TIMEOUT_MS)
    {
        return false;
    }
    receive_age_ms = now_ms - vision.last_reliable_tick_ms;
    /* Subtract only after bounding source age; addition could wrap at UINT32_MAX. */
    if (receive_age_ms > SVC_VISION_VALID_TIMEOUT_MS - vision.latest.source_age_ms)
    {
        return false;
    }
    *observation = vision.latest;
    return true;
}

void SvcVision_GetStatus(uint32_t now_ms, SvcVision_Status_t *status)
{
    if (status == 0)
    {
        return;
    }
    *status = vision.counters;
    status->last_frame_valid = vision.last_frame_valid;
    status->last_reliable_age_ms = vision.have_reliable ?
                                   (now_ms - vision.last_reliable_tick_ms) : 0xFFFFFFFFUL;
    status->latest = vision.latest;
    status->reliable_fresh = SvcVision_GetFreshObservation(now_ms, &status->latest);
}
