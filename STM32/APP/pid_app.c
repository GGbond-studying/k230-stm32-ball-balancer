#include "pid_app.h"
#include "speed_console.h"

/*
 * 速度环单位：
 * - 目标和反馈：cm/s（依赖 ENCODER_PPR 与轮径标定）
 * - 输出：-100 ~ +100，对应电机 PWM 百分比命令
 *
 * 当前采用离散增量式 PI；参数已包含 10 ms 控制周期的影响。
 */

PID_T pid_speed_left;
PID_T pid_speed_right;

/* 用户提供的速度环 PI 初值；速度环不使用 D 项。 */
PidParams_t pid_params_left = {
    .kp = 4.0f,
    .ki = 0.02f,
    .kd = 0.0f,
    .out_min = -100.0f,
    .out_max = 100.0f,
};

PidParams_t pid_params_right = {
    .kp = 3.0f,
    .ki = 0.05f,
    .kd = 0.0f,	
    .out_min = -100.0f,
    .out_max = 100.0f,
};

/* 上电默认不使能闭环；设定目标与启动闭环必须使用两条独立命令。 */
static bool pid_running = false;

static int8_t PID_OutputToMotorCommand(float output)
{
    output = pid_constrain(output, MOTOR_SPEED_MIN, MOTOR_SPEED_MAX);
    return (int8_t)((output >= 0.0f) ? (output + 0.5f) : (output - 0.5f));
}

static void PID_ResetWheel(PID_Wheel_t wheel)
{
    if (wheel == PID_WHEEL_LEFT || wheel == PID_WHEEL_BOTH)
    {
        pid_reset(&pid_speed_left);
    }

    if (wheel == PID_WHEEL_RIGHT || wheel == PID_WHEEL_BOTH)
    {
        pid_reset(&pid_speed_right);
    }
}

void PID_Init(void)
{
    pid_init(&pid_speed_left,
             pid_params_left.kp, pid_params_left.ki, pid_params_left.kd,
             0.0f, pid_params_left.out_max);
    pid_init(&pid_speed_right,
             pid_params_right.kp, pid_params_right.ki, pid_params_right.kd,
             0.0f, pid_params_right.out_max);

    Motor_Stop(&left_motor);
    Motor_Stop(&right_motor);
}

void PID_SetEnabled(bool enabled)
{
    pid_running = enabled;

    if (!enabled)
    {
        pid_set_target(&pid_speed_left, 0.0f);
        pid_set_target(&pid_speed_right, 0.0f);
        PID_ResetWheel(PID_WHEEL_BOTH);
        Motor_Stop(&left_motor);
        Motor_Stop(&right_motor);
    }
}

bool PID_IsEnabled(void)
{
    return pid_running;
}

void PID_SetTarget(PID_Wheel_t wheel, float target_cm_s)
{
    if (wheel == PID_WHEEL_LEFT || wheel == PID_WHEEL_BOTH)
    {
        pid_set_target(&pid_speed_left, target_cm_s);
        if (target_cm_s == 0.0f)
        {
            pid_reset(&pid_speed_left);
            Motor_Stop(&left_motor);
        }
    }

    if (wheel == PID_WHEEL_RIGHT || wheel == PID_WHEEL_BOTH)
    {
        pid_set_target(&pid_speed_right, target_cm_s);
        if (target_cm_s == 0.0f)
        {
            pid_reset(&pid_speed_right);
            Motor_Stop(&right_motor);
        }
    }
}

void PID_SetGains(PID_Wheel_t wheel, float kp, float ki, float kd)
{
    if (wheel == PID_WHEEL_LEFT || wheel == PID_WHEEL_BOTH)
    {
        pid_params_left.kp = kp;
        pid_params_left.ki = ki;
        pid_params_left.kd = kd;
        pid_set_params(&pid_speed_left, kp, ki, kd);
        pid_reset(&pid_speed_left);
    }

    if (wheel == PID_WHEEL_RIGHT || wheel == PID_WHEEL_BOTH)
    {
        pid_params_right.kp = kp;
        pid_params_right.ki = ki;
        pid_params_right.kd = kd;
        pid_set_params(&pid_speed_right, kp, ki, kd);
        pid_reset(&pid_speed_right);
    }
}

void PID_Task(void)
{
    float output_left;
    float output_right;

    if (!pid_running)
    {
        return;
    }

    /* 调 PI 时直接使用编码器速度，避免隐藏滤波器引入额外相位滞后。 */
    output_left = pid_calculate_incremental(&pid_speed_left,
                                            left_encoder.speed_cm_s);
    output_right = pid_calculate_incremental(&pid_speed_right,
                                              right_encoder.speed_cm_s);

    output_left = pid_constrain(output_left,
                                pid_params_left.out_min,
                                pid_params_left.out_max);
    output_right = pid_constrain(output_right,
                                 pid_params_right.out_min,
                                 pid_params_right.out_max);
    Motor_SetSpeed(&left_motor, PID_OutputToMotorCommand(output_left));
    Motor_SetSpeed(&right_motor, PID_OutputToMotorCommand(output_right));
}

/* 由 100 ms 调度任务调用；USART1 使用中断发送，不阻塞 10 ms 控制任务。 */
void PID_Telemetry_Task(void)
{
    SpeedConsole_Printf("@ENC,L,T=%.2f,M=%.2f,C=%d,N=%ld,O=%.1f,R,T=%.2f,M=%.2f,C=%d,N=%ld,O=%.1f,EN=%u\r\n",
                        pid_speed_left.target,
                        left_encoder.speed_cm_s,
                        left_encoder.count,
                        (long)left_encoder.total_count,
                        pid_speed_left.out,
                        pid_speed_right.target,
                        right_encoder.speed_cm_s,
                        right_encoder.count,
                        (long)right_encoder.total_count,
                        pid_speed_right.out,
                        pid_running ? 1U : 0U);
}

void PID_SendStatus(void)
{
    SpeedConsole_Printf("@PID,L,KP=%.3f,KI=%.4f,KD=%.3f,T=%.2f\r\n",
                        pid_params_left.kp,
                        pid_params_left.ki,
                        pid_params_left.kd,
                        pid_speed_left.target);
    SpeedConsole_Printf("@PID,R,KP=%.3f,KI=%.4f,KD=%.3f,T=%.2f,EN=%u\r\n",
                        pid_params_right.kp,
                        pid_params_right.ki,
                        pid_params_right.kd,
                        pid_speed_right.target,
                        pid_running ? 1U : 0U);
}
