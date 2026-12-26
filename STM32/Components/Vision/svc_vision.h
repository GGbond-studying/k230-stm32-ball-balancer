#ifndef SVC_VISION_H
#define SVC_VISION_H

/* L5 Service: validated K230 observations and freshness supervision. */

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    uint32_t sequence;
    uint32_t capture_tick_ms;
    uint32_t receive_tick_ms;
    int32_t x_raw_dmm;
    float x_est_mm;
    float velocity_mm_s;
    uint8_t confidence;
    uint32_t source_age_ms;
} SvcVision_Observation_t;

typedef struct
{
    uint32_t frame_count;
    uint32_t reliable_count;
    uint32_t invalid_count;
    uint32_t checksum_error_count;
    uint32_t format_error_count;
    uint32_t sequence_error_count;
    uint32_t dropped_frame_count;
    uint32_t restart_count;
    uint32_t rx_overflow_count;
    uint32_t last_reliable_age_ms;
    bool last_frame_valid;
    bool reliable_fresh;
    SvcVision_Observation_t latest;
} SvcVision_Status_t;

void SvcVision_Init(void);
void SvcVision_Task(uint32_t now_ms);
void SvcVision_Reset(void);
bool SvcVision_GetFreshObservation(uint32_t now_ms, SvcVision_Observation_t *observation);
void SvcVision_GetStatus(uint32_t now_ms, SvcVision_Status_t *status);

#endif
