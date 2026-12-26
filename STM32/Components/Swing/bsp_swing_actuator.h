#ifndef BSP_SWING_ACTUATOR_H
#define BSP_SWING_ACTUATOR_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    BSP_SWING_ACTUATOR_DISABLED = 0,
    BSP_SWING_ACTUATOR_HOLD,
    BSP_SWING_ACTUATOR_REVERSING,
    BSP_SWING_ACTUATOR_RUNNING
} BspSwingActuator_State_t;

typedef struct
{
    BspSwingActuator_State_t state;
    float requested_hz;
    float applied_hz;
    bool enabled;
    bool direction_positive;
    bool direction_reversed;
} BspSwingActuator_Status_t;

void BspSwingActuator_Init(void);
void BspSwingActuator_Task(uint32_t now_ms);
bool BspSwingActuator_Arm(void);
void BspSwingActuator_Disable(void);
void BspSwingActuator_Stop(void);
bool BspSwingActuator_SetVelocityHz(float signed_hz);
bool BspSwingActuator_SetDirectionReversed(bool reversed);
const BspSwingActuator_Status_t *BspSwingActuator_GetStatus(void);
const char *BspSwingActuator_GetStateText(void);

#endif
