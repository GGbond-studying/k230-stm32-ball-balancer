#include "bsp_swing_encoder.h"

#include "halport_swing.h"
#include "main.h"

#include <string.h>

/*
 * The encoder produces about one count per microstep at 16x subdivision.
 * A 5 ms difference therefore reports mostly 0 or one edge (0/200 count/s),
 * which is not suitable as a speed-loop feedback signal.  Use a 100 ms window
 * and a light IIR filter; q_count itself remains the unfiltered AB total.
 */
#define SWING_ENCODER_SPEED_WINDOW_MS   100U
#define SWING_ENCODER_SPEED_FILTER_GAIN 0.35f

/* Index = (old AB << 2) | new AB.  Values other than a one-bit change are invalid. */
static const int8_t s_quadrature_delta[16] =
{
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

typedef struct
{
    BspSwingEncoder_Status_t status;
    uint8_t previous_ab;
    int32_t last_speed_count;
    uint32_t last_speed_ms;
    uint32_t pwm_rise_cycles;
    uint32_t pwm_period_cycles;
    uint32_t pwm_high_cycles;
    uint32_t previous_pwm_rise_cycles;
    bool previous_pwm_level;
    bool seen_a_edge;
    bool seen_b_edge;
    uint8_t consecutive_legal_count;
    uint8_t consecutive_illegal_count;
} BspSwingEncoder_Context_t;

static BspSwingEncoder_Context_t encoder;

void BspSwingEncoder_Init(void)
{
    (void)memset(&encoder, 0, sizeof(encoder));
    encoder.previous_ab = HalportSwing_ReadEncoderAB();
    encoder.previous_pwm_level = HalportSwing_ReadEncoderPwm();
    encoder.last_speed_ms = 0U;
    /* A static logic level cannot prove that A/B wiring is functional. */
    encoder.status.valid = false;
}

void BspSwingEncoder_SetZero(void)
{
    encoder.status.q_count = 0;
    encoder.last_speed_count = 0;
}

void BspSwingEncoder_SetCountReversed(bool reversed)
{
    encoder.status.count_reversed = reversed;
}

uint8_t BspSwingEncoder_GetRawAB(void)
{
    return HalportSwing_ReadEncoderAB();
}

bool BspSwingEncoder_HasSeenAEdge(void)
{
    return encoder.seen_a_edge;
}

bool BspSwingEncoder_HasSeenBEdge(void)
{
    return encoder.seen_b_edge;
}

void BspSwingEncoder_OnEdgeFromISR(uint16_t gpio_pin)
{
    uint8_t ab;
    uint8_t transition;
    int8_t delta;
    bool pwm_level;
    uint32_t cycles;

    if (gpio_pin == SWING_ENC_A_Pin || gpio_pin == SWING_ENC_B_Pin)
    {
        ab = HalportSwing_ReadEncoderAB();
        transition = (uint8_t)((encoder.previous_ab << 2) | ab);
        delta = s_quadrature_delta[transition];
        if (delta != 0)
        {
            if (gpio_pin == SWING_ENC_A_Pin)
            {
                encoder.seen_a_edge = true;
            }
            else
            {
                encoder.seen_b_edge = true;
            }
            encoder.status.q_count += encoder.status.count_reversed ? -delta : delta;
            ++encoder.status.legal_transition_count;
            encoder.consecutive_illegal_count = 0U;
            if (encoder.consecutive_legal_count < 32U)
            {
                ++encoder.consecutive_legal_count;
            }
            if (encoder.status.fault_latched &&
                encoder.consecutive_legal_count >= 16U &&
                encoder.seen_a_edge && encoder.seen_b_edge)
            {
                encoder.status.fault_latched = false;
            }
            if (!encoder.status.fault_latched &&
                encoder.status.legal_transition_count >= 4U &&
                encoder.seen_a_edge && encoder.seen_b_edge)
            {
                encoder.status.valid = true;
            }
        }
        else if (ab != encoder.previous_ab)
        {
            encoder.consecutive_legal_count = 0U;
            ++encoder.status.illegal_transition_count;
            if (encoder.consecutive_illegal_count < 16U)
            {
                ++encoder.consecutive_illegal_count;
            }
            if (!encoder.status.valid || encoder.consecutive_illegal_count >= 4U)
            {
                encoder.status.fault_latched = true;
                encoder.status.valid = false;
            }
        }
        encoder.previous_ab = ab;
        return;
    }

    if (gpio_pin == SWING_ENC_Z_Pin)
    {
        if (HalportSwing_ReadEncoderZ())
        {
            ++encoder.status.z_event_count;
            encoder.status.q_count_at_last_z = encoder.status.q_count;
        }
        return;
    }

    if (gpio_pin != SWING_ENC_PWM_Pin)
    {
        return;
    }

    cycles = HalportSwing_CycleCount();
    pwm_level = HalportSwing_ReadEncoderPwm();
    if (pwm_level && !encoder.previous_pwm_level)
    {
        encoder.pwm_period_cycles = cycles - encoder.previous_pwm_rise_cycles;
        encoder.previous_pwm_rise_cycles = cycles;
        encoder.pwm_rise_cycles = cycles;
    }
    else if (!pwm_level && encoder.previous_pwm_level)
    {
        encoder.pwm_high_cycles = cycles - encoder.pwm_rise_cycles;
    }
    encoder.previous_pwm_level = pwm_level;
}

void BspSwingEncoder_Task(uint32_t now_ms)
{
    uint32_t elapsed_ms;

    if (encoder.last_speed_ms == 0U)
    {
        encoder.last_speed_ms = now_ms;
        encoder.last_speed_count = encoder.status.q_count;
        return;
    }

    elapsed_ms = now_ms - encoder.last_speed_ms;
    if (elapsed_ms >= SWING_ENCODER_SPEED_WINDOW_MS)
    {
        float raw_qdot_count_s =
            ((float)(encoder.status.q_count - encoder.last_speed_count) * 1000.0f) /
            (float)elapsed_ms;

        encoder.status.qdot_count_s += SWING_ENCODER_SPEED_FILTER_GAIN *
                                       (raw_qdot_count_s - encoder.status.qdot_count_s);
        encoder.last_speed_count = encoder.status.q_count;
        encoder.last_speed_ms = now_ms;
    }

    if (encoder.pwm_period_cycles != 0U &&
        encoder.pwm_high_cycles <= encoder.pwm_period_cycles)
    {
        encoder.status.pwm_duty = (float)encoder.pwm_high_cycles /
                                  (float)encoder.pwm_period_cycles;
        encoder.status.pwm_valid = true;
    }
}

const BspSwingEncoder_Status_t *BspSwingEncoder_GetStatus(void)
{
    return &encoder.status;
}
