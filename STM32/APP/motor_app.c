#include "motor_app.h"

Motor_t right_motor;
Motor_t left_motor; 

void Motor_Init(void)
{
  /* 2026-07-30 实测：原正命令使右轮后退，因此翻转右电机软件方向。 */
  Motor_Create(&right_motor, &htim1, TIM_CHANNEL_2, GPIOE, GPIO_PIN_9, 0); 
  /* 2026-07-30 实测：原正命令使左轮后退，因此翻转左电机软件方向。 */
  Motor_Create(&left_motor, &htim1, TIM_CHANNEL_4, GPIOE, GPIO_PIN_13, 1);
}
