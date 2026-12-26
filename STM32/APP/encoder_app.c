#include "encoder_app.h"
#include "balance_app.h"

// 左右编码器电机
Encoder left_encoder;
Encoder right_encoder;

/**
 * @brief 初始化编码器应用
 */
void Encoder_Init(void)
{
  /* 与左电机方向同步翻转，使“正速度”严格表示小车前进。 */
  Encoder_Driver_Init(&left_encoder, &htim4, 0,
                      LEFT_ENCODER_COUNTS_PER_WHEEL_REV);
  /* 与右电机方向同步翻转，使“正速度”严格表示小车前进。 */
  Encoder_Driver_Init(&right_encoder, &htim3, 0,
                      RIGHT_ENCODER_COUNTS_PER_WHEEL_REV);
}

/**
 * @brief 编码器应用运行任务 (应由调度器周期性调用)
 */
void Encoder_Task(void)
{
  Encoder_Driver_Update(&left_encoder);
  Encoder_Driver_Update(&right_encoder);
  BalanceApp_ChassisEncoder_Update(left_encoder.speed_cm_s,
                                   right_encoder.speed_cm_s,
                                   SAMPLING_TIME_S);
//	my_printf(&huart1,"Left:%.2f Right:%.2f\r\n",left_encoder.speed_cm_s,right_encoder.speed_cm_s);
}
