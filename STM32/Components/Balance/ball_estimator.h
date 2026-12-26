#ifndef __BALL_ESTIMATOR_H__
#define __BALL_ESTIMATOR_H__

#include <stdbool.h>
#include <stdint.h>

/* Vision flags shared with the future K230 receive adapter. */
#define BALL_VISION_FLAG_BALL_VALID       0x01U
#define BALL_VISION_FLAG_CAMERA_OK        0x02U
#define BALL_VISION_FLAG_CALIBRATED       0x04U

typedef struct
{
    uint32_t sequence;
    float x_mm;                /* Ball position relative to O, unit: mm. */
    uint8_t quality;           /* Detection confidence, range: 0..100. */
    uint8_t flags;
    uint32_t capture_tick_ms;  /* Producer capture timestamp, used to reject stale frames. */
} BallVisionSample_t;

typedef enum
{
    BALL_ESTIMATOR_ACCEPTED = 0,
    BALL_ESTIMATOR_REJECT_FLAG,
    BALL_ESTIMATOR_REJECT_QUALITY,
    BALL_ESTIMATOR_REJECT_SEQUENCE,
    BALL_ESTIMATOR_REJECT_TIME,
    BALL_ESTIMATOR_REJECT_RANGE,
    BALL_ESTIMATOR_REJECT_JUMP
} BallEstimator_Result_t;

typedef struct
{
    float alpha;
    float beta;
    uint8_t min_quality;
    float max_abs_position_mm;
    float max_position_jump_mm;
    float max_abs_speed_mm_s;
} BallEstimator_Config_t;

typedef struct
{
    bool initialized;
    bool valid;
    uint32_t last_sequence;
    uint32_t last_capture_tick_ms;
    uint32_t last_receive_ms;
    uint8_t last_quality;
    uint8_t last_flags;
    float x_hat_mm;
    float v_hat_mm_s;
} BallEstimator_t;

void BallEstimator_DefaultConfig(BallEstimator_Config_t *config);
void BallEstimator_Init(BallEstimator_t *estimator);
void BallEstimator_Reset(BallEstimator_t *estimator);
BallEstimator_Result_t BallEstimator_Push(BallEstimator_t *estimator,
                                          const BallEstimator_Config_t *config,
                                          const BallVisionSample_t *sample,
                                          uint32_t receive_tick_ms);
uint32_t BallEstimator_AgeMs(const BallEstimator_t *estimator, uint32_t now_ms);
const char *BallEstimator_ResultText(BallEstimator_Result_t result);

#endif
