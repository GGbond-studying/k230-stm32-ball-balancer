#ifndef BSP_SWING_ENCODER_H
#define BSP_SWING_ENCODER_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    int32_t q_count;
    float qdot_count_s;
    uint32_t legal_transition_count;
    uint32_t illegal_transition_count;
    uint32_t z_event_count;
    int32_t q_count_at_last_z;
    bool valid;
    bool count_reversed;
    bool fault_latched;
    bool pwm_valid;
    float pwm_duty;
} BspSwingEncoder_Status_t;

void BspSwingEncoder_Init(void);
void BspSwingEncoder_Task(uint32_t now_ms);
/* Called only by HAL_GPIO_EXTI_Callback for PC0...PC3. */
void BspSwingEncoder_OnEdgeFromISR(uint16_t gpio_pin);
const BspSwingEncoder_Status_t *BspSwingEncoder_GetStatus(void);
void BspSwingEncoder_SetZero(void);
void BspSwingEncoder_SetCountReversed(bool reversed);
uint8_t BspSwingEncoder_GetRawAB(void);
bool BspSwingEncoder_HasSeenAEdge(void);
bool BspSwingEncoder_HasSeenBEdge(void);

#endif
