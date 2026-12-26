#include "scheduler.h"
#include "speed_console.h"

// 任务结构体
typedef struct {
  void (*task_func)(void);  // 任务函数指针
  uint32_t rate_ms;         // 执行周期（毫秒）
  uint32_t last_run;        // 上次执行时间（初始化为 0，每次运行时刷新）
} scheduler_task_t;

// 全局变量，用于存储任务数量
uint8_t task_num;

/**
 * @brief 用户初始化函数
 * 非HAL库硬件初始化函数
 */
void System_Init()
{
	// 初始化电机
	Motor_Init();
	
	// 初始化编码器
	Encoder_Init();
  
  Led_Init();
  Key_Init();
  SpeedConsole_Init();
  LineSensor_Init();
  LineFollow_Init();
  Heading_Init();
  PID_Init();
  LapControl_Init();
  BalanceApp_Init();
  SwingApp_Init();
  VisionApp_Init();
  OledApp_Init();
}

// 静态任务数组，每个任务包含任务函数、执行周期（毫秒）和上次运行时间（毫秒）
static scheduler_task_t scheduler_task[] =
{
  {Led_Task, 1, 0},
  {Encoder_Task, 10, 0}, 
  {Key_Task,1, 0},
  /* LapControl key debounce/hold counters advance in 5 ms units. */
  {LapControl_KeyTask, 5, 0},
  {LineSensor_Task, 5, 0},
  {LapControl_Task, 5, 0},
  /* UART5 ISR only moves bytes into a FIFO.  Run parsing and the outer
     balance hand-off every millisecond so a complete $KB frame changes the
     actuator command on the next main-loop pass, without floating-point
     control work inside the UART interrupt. */
  {VisionApp_Task, 1, 0},
  {BalanceApp_Task, 1, 0},
  /* Balance diagnostics are deliberately slow: 10 Hz is readable at 115200
     and does not compete with camera updates / the 1 ms actuator task. The task itself
     emits nothing while BAL is disabled or faulted. */
  {BalanceApp_Telemetry_Task, 100, 0},
  {SwingApp_Task, 1, 0},
  {OledApp_Task, 5, 0},
  {Heading_Task, 5, 0},
  {LineFollow_Task, 10, 0},
  {PID_Task, 10, 0},
  {SpeedConsole_Task, 10, 0},
};


/**
 * @brief 调度器初始化函数
 * 计算任务数组的元素个数，并将结果存储在 task_num 中
 */
void Scheduler_Init(void)
{
  System_Init();
  // 计算任务数组的元素个数，并将结果存储在 task_num 中
  task_num = sizeof(scheduler_task) / sizeof(scheduler_task_t); // 数组大小 / 数组成员大小 = 数组元素个数
}

/**
 * @brief 调度器运行函数
 * 遍历任务数组，检查是否有任务需要执行。如果当前时间已经超过任务的执行周期，则执行该任务并更新上次运行时间
 */
void Scheduler_Run(void)
{
  // 遍历任务数组中的所有任务
  for (uint8_t i = 0; i < task_num; i++)
  {
    // 获取当前的系统时间（毫秒）
    uint32_t now_time = HAL_GetTick();

    // 检查当前时间是否达到任务的执行时间
    if ((uint32_t)(now_time - scheduler_task[i].last_run) >= scheduler_task[i].rate_ms)
    {
      // 更新任务的上次运行时间为当前时间
      scheduler_task[i].last_run = now_time;

      // 执行任务函数
      scheduler_task[i].task_func();
    }
  }
}
