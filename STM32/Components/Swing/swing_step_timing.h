#ifndef SWING_STEP_TIMING_H
#define SWING_STEP_TIMING_H

#include <stdbool.h>
#include <stdint.h>

/* TIM9 is a 16-bit timer.  Its APB2 timer input is 168 MHz in this project. */
#define SWING_STEP_TIMER_INPUT_HZ 168000000UL
#define SWING_STEP_MIN_HZ         1.0f
#define SWING_STEP_MAX_HZ         100000.0f

typedef struct
{
    uint16_t prescaler;
    uint16_t autoreload;
    uint16_t compare;
} SwingStepTiming_t;

/* Pure conversion: no HAL, register access, clock changes, or output pulses.
 * Choose the smallest divider which fits the period into 16 bits, then round
 * the period to the nearest timer tick.  The high phase is half the period.
 * Both comparisons intentionally reject NaN as well as out-of-range values.
 */
static inline bool SwingStepTiming_Calculate(float frequency_hz,
                                             SwingStepTiming_t *timing)
{
    float input_ticks;
    uint32_t divider;
    uint32_t period;

    if (timing == 0 || !(frequency_hz >= SWING_STEP_MIN_HZ) ||
        !(frequency_hz <= SWING_STEP_MAX_HZ))
    {
        return false;
    }

    input_ticks = (float)SWING_STEP_TIMER_INPUT_HZ / frequency_hz;
    divider = (uint32_t)(input_ticks / 65536.0f);
    if (divider < 1U)
    {
        divider = 1U;
    }
    if ((float)divider * 65536.0f < input_ticks)
    {
        ++divider;
    }
    period = (uint32_t)(input_ticks / (float)divider + 0.5f);
    if (divider > 65536U || period < 2U || period > 65536U)
    {
        return false;
    }

    timing->prescaler = (uint16_t)(divider - 1U);
    timing->autoreload = (uint16_t)(period - 1U);
    timing->compare = (uint16_t)(period / 2U);
    return true;
}

#endif
