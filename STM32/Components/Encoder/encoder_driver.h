#ifndef __ENCODER_DRIVER_H__
#define __ENCODER_DRIVER_H__

#include "MyDefine.h"

/*
 * 车轮实际每圈的计数值（TIM 编码器模式下的计数）。
 * 2026-07-30：断开速度环，手动转动车轮 10 圈得到：
 * 左轮 14768 / 10 = 1476.8；右轮 14671 / 10 = 1467.1。
 * 该值为实测标定值，不使用原理图/电机铭牌推算值。
 */
#define LEFT_ENCODER_COUNTS_PER_WHEEL_REV   1476.8f
#define RIGHT_ENCODER_COUNTS_PER_WHEEL_REV  1467.1f
// 车轮直径 (单位: 厘米)
#define WHEEL_DIAMETER_CM 6.5f

// 自动计算周长和采样时间
#define PI 3.14159265f
#define WHEEL_CIRCUMFERENCE_CM (WHEEL_DIAMETER_CM * PI)
#define SAMPLING_TIME_S 0.01f // 采样时间, 与 Scheduler 中的任务周期一致 (10ms)

/**
 * @brief 编码器数据结构体
 */
typedef struct
{
  TIM_HandleTypeDef *htim; // 定时器
  unsigned char reverse; // 编码器的方向是否反转。0-正常，1-反转
  int16_t count;          // 当前采样周期内的原始计数值
  int32_t total_count;    // 累计总计数值
  float counts_per_wheel_rev; // 该侧车轮每转一圈的实测计数值
  float speed_cm_s;     // 计算出的速度 (cm/s)
} Encoder;

void Encoder_Driver_Init(Encoder* encoder, TIM_HandleTypeDef *htim,
                         unsigned char reverse, float counts_per_wheel_rev);
void Encoder_Driver_Update(Encoder* encoder);

extern Encoder left_encoder;
extern Encoder right_encoder;

#endif
