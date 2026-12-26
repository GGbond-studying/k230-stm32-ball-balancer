#include "speed_console.h"
#include "pid_app.h"
#include "line_follow_app.h"
#include "line_sensor_app.h"
#include "lap_control_app.h"
#include "heading_app.h"
#include "balance_app.h"
#include "swing_app.h"
#include "svc_vision.h"
#include "vision_app.h"
#include "halport_vision_uart.h"
#include "usart.h"
#include <ctype.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SPEED_CONSOLE_RX_FIFO_SIZE       128U
#define SPEED_CONSOLE_COMMAND_MAX_LENGTH 64U
#define SPEED_CONSOLE_TX_QUEUE_DEPTH     8U
#define SPEED_CONSOLE_VISION_FRAME_MAX_LENGTH 127U
/* Seven-digit accumulated encoder counts make a complete @ENC line exceed 128 bytes. */
#define SPEED_CONSOLE_TX_MESSAGE_LENGTH  384U

#define SPEED_TARGET_LIMIT_CM_S 100.0f
#define PID_KP_LIMIT            100.0f
#define PID_KI_LIMIT            20.0f
#define PID_KD_LIMIT            100.0f
#define LINE_KP_LIMIT           20.0f
#define LINE_KD_LIMIT           10.0f
#define HEADING_KP_LIMIT        10.0f
#define HEADING_KD_LIMIT        10.0f

static uint8_t console_rx_byte;
static volatile uint8_t rx_fifo[SPEED_CONSOLE_RX_FIFO_SIZE];
static volatile uint8_t rx_write_index;
static volatile uint8_t rx_read_index;
static volatile uint8_t rx_overflow;
/*
 * Temporary K230/ZigBee diagnostic route: if PA10 receives a '$KB...\r\n'
 * frame, send it to the vision FIFO instead of interpreting it as a console
 * command. Normal console commands remain available whenever PA10 is driven
 * by the USB-TTL adapter.
 */
static volatile bool usart1_vision_frame_active;
static volatile uint8_t usart1_vision_frame_length;

static char command_line[SPEED_CONSOLE_COMMAND_MAX_LENGTH];
static uint8_t command_length;

static char tx_queue[SPEED_CONSOLE_TX_QUEUE_DEPTH][SPEED_CONSOLE_TX_MESSAGE_LENGTH];
static uint16_t tx_length[SPEED_CONSOLE_TX_QUEUE_DEPTH];
static volatile uint8_t tx_head;
static volatile uint8_t tx_tail;
static volatile uint8_t tx_count;

static bool SpeedConsole_ParseBoolean(const char *text, bool *value);

static uint8_t SpeedConsole_NextRxIndex(uint8_t index)
{
    ++index;
    return (index >= SPEED_CONSOLE_RX_FIFO_SIZE) ? 0U : index;
}

static bool SpeedConsole_TokenEquals(const char *lhs, const char *rhs)
{
    while (*lhs != '\0' && *rhs != '\0')
    {
        if (toupper((unsigned char)*lhs) != toupper((unsigned char)*rhs))
        {
            return false;
        }
        ++lhs;
        ++rhs;
    }
    return *lhs == '\0' && *rhs == '\0';
}

static bool SpeedConsole_ParseFloat(const char *text, float *value)
{
    char *end;
    float parsed;

    if (text == NULL || value == NULL)
    {
        return false;
    }

    parsed = strtof(text, &end);
    if (end == text || *end != '\0' ||
        parsed != parsed || parsed > 1.0e30f || parsed < -1.0e30f)
    {
        return false;
    }

    *value = parsed;
    return true;
}

static bool SpeedConsole_ParseUint32(const char *text, uint32_t *value)
{
    char *end;
    unsigned long parsed;

    if (text == NULL || value == NULL || *text == '-')
    {
        return false;
    }

    parsed = strtoul(text, &end, 10);
    if (end == text || *end != '\0' || parsed > 0xFFFFFFFFUL)
    {
        return false;
    }

    *value = (uint32_t)parsed;
    return true;
}

static bool SpeedConsole_ParseInt32(const char *text, int32_t *value)
{
    char *end;
    long parsed;

    if (text == NULL || value == NULL)
    {
        return false;
    }

    parsed = strtol(text, &end, 10);
    if (end == text || *end != '\0' || parsed > 2147483647L || parsed < (-2147483647L - 1L))
    {
        return false;
    }

    *value = (int32_t)parsed;
    return true;
}

static bool SpeedConsole_ParseWheel(const char *text, PID_Wheel_t *wheel)
{
    if (text == NULL || wheel == NULL)
    {
        return false;
    }
    if (SpeedConsole_TokenEquals(text, "L"))
    {
        *wheel = PID_WHEEL_LEFT;
        return true;
    }
    if (SpeedConsole_TokenEquals(text, "R"))
    {
        *wheel = PID_WHEEL_RIGHT;
        return true;
    }
    if (SpeedConsole_TokenEquals(text, "ALL"))
    {
        *wheel = PID_WHEEL_BOTH;
        return true;
    }
    return false;
}

static void SpeedConsole_StartNextTxFromISR(void)
{
    if (tx_count != 0U)
    {
        (void)HAL_UART_Transmit_IT(&huart1,
                                   (uint8_t *)tx_queue[tx_tail],
                                   tx_length[tx_tail]);
    }
}

bool SpeedConsole_Printf(const char *format, ...)
{
    va_list args;
    int length;
    uint8_t write_index;
    bool start_transmit;

    __disable_irq();
    if (tx_count >= SPEED_CONSOLE_TX_QUEUE_DEPTH)
    {
        __enable_irq();
        return false;
    }
    write_index = tx_head;
    __enable_irq();

    va_start(args, format);
    length = vsnprintf(tx_queue[write_index],
                       SPEED_CONSOLE_TX_MESSAGE_LENGTH,
                       format,
                       args);
    va_end(args);

    if (length < 0)
    {
        return false;
    }
    if ((uint32_t)length >= SPEED_CONSOLE_TX_MESSAGE_LENGTH)
    {
        length = SPEED_CONSOLE_TX_MESSAGE_LENGTH - 1U;
    }

    __disable_irq();
    tx_length[write_index] = (uint16_t)length;
    tx_head = (uint8_t)((tx_head + 1U) % SPEED_CONSOLE_TX_QUEUE_DEPTH);
    start_transmit = (tx_count == 0U);
    ++tx_count;
    if (start_transmit)
    {
        SpeedConsole_StartNextTxFromISR();
    }
    __enable_irq();
    return true;
}

static void SpeedConsole_SendHelp(void)
{
    SpeedConsole_Printf("@HELP,SPD L|R|ALL <cm_s>; SPD STOP; SPD RUN; PID L|R|ALL <kp> <ki> [kd]\r\n");
    SpeedConsole_Printf("@HELP,GRAY STAT|INV <0|1>; LINE RUN <cm_s>|STOP|PD <kp> <kd>|LOSS <ms>|REV <0|1>|STAT\r\n");
    SpeedConsole_Printf("@HELP,IMU INIT|STAT|ZERO|REV <0|1>; HDG RUN <cm_s>|STOP|PD <kp> <kd>|STAT\r\n");
    SpeedConsole_Printf("@HELP,LAP SPEED <cruise> <park>|CURVE <cm_s>|BALSPD <cruise> <launch> <ramp_ms>|BALCURVE <cm_s>|RAMP <launch> <ms>|SLOW <start_pulses>|DECEL <pulses>|OFFSET <pulses>|T4DIST <pulses>|MARK <count> <confirm_ms>\r\n");
    SpeedConsole_Printf("@HELP,LAP START|T2 START|T4 START|T5 START|T6 CAPTURE|T6 START [tg_mm]|STAT|STOP\r\n");
    SpeedConsole_Printf("@HELP,BAL SIM ON|OFF; V <seq> <x_mm> <quality> <flags>; Q <q_count> <qdot_count_s>; HOLD <x_mm>|REV <0|1>|T3 START|STOP|RESET|STAT\r\n");
    SpeedConsole_Printf("@HELP,BAL OPEN CFG <qpos> <pos_ms> <qneg> <neg_ms> <qfinish>; OPEN START|STOP|STAT\r\n");
    SpeedConsole_Printf("@HELP,BAL CFG REF <kp> <ki> <kd>; VFB <kff> <kff2>; MECH <cpr> <axis_deg_max> <step_hz_max<=6400>; ASYM <pos> <neg>; TRK <start> <stop> <slow> <med> <fast>; PRE <ang> <delay_ms> <hold_ms> [accel_ff]; STAT; DEFAULT\r\n");
    SpeedConsole_Printf("@HELP,BAL CFG JUDGE <x_tol> <v_tol> <dwell_ms> [fault_ms]; BAL HOLD <mm>; BAL T3 START; KEY2=closed T3; BAL OPEN START=legacy diagnostic\r\n");
    SpeedConsole_Printf("@HELP,SWING ARM|DISABLE|STOP|ZERO|BENCH <signed_hz>|VEL <qdot_count_s>|VCFG <kp> <ki> <min> <max> or <kp> <ki> <kd> <ilim> <min> <max>|DIRREV <0|1>|ENCREV <0|1>|STAT\r\n");
    SpeedConsole_Printf("@HELP,VISION STAT|RESET (K230 UART telemetry only; no K230 downlink)\r\n");
}

static void SpeedConsole_HandleSwing(char *subcommand,
                                     char *value_token,
                                     char *argument_token,
                                     char *third_token,
                                     char *fourth_token)
{
    float value;
    float argument;
    float third;
    float fourth;
    float fifth;
    float sixth;
    char *fifth_token;
    char *sixth_token;
    bool reversed;

    if (subcommand == NULL)
    {
        SpeedConsole_Printf("@ERR,SWING,ARG\r\n");
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "ARM"))
    {
        if (SwingApp_Arm())
        {
            SpeedConsole_Printf("@OK,SWING,ARM,EN=1\r\n");
        }
        else
        {
            SpeedConsole_Printf("@ERR,SWING,ARM\r\n");
        }
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "DISABLE"))
    {
        BalanceApp_Stop();
        SwingApp_Disable();
        SpeedConsole_Printf("@OK,SWING,DISABLE,EN=0\r\n");
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "STOP"))
    {
        BalanceApp_Stop();
        SwingApp_Stop();
        SpeedConsole_Printf("@OK,SWING,STOP\r\n");
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "ZERO"))
    {
        if (SwingApp_SetManualHome())
        {
            SpeedConsole_Printf("@OK,SWING,ZERO,Q=0\r\n");
        }
        else
        {
            SpeedConsole_Printf("@ERR,SWING,ZERO,ARM_ENCODER_OR_OUTER\r\n");
        }
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "BENCH") &&
        SpeedConsole_ParseFloat(value_token, &value))
    {
        if (SwingApp_SetBenchVelocityHz(value))
        {
            SpeedConsole_Printf("@OK,SWING,BENCH,HZ=%.1f\r\n", value);
        }
        else
        {
            SpeedConsole_Printf("@ERR,SWING,BENCH,HOME_OUTER_OR_LIMIT\r\n");
        }
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "VEL") &&
        SpeedConsole_ParseFloat(value_token, &value))
    {
        if (SwingApp_SetVelocityTargetCountPerSecond(value))
        {
            SpeedConsole_Printf("@OK,SWING,VEL,QDREF=%.1f\r\n", value);
        }
        else
        {
            SpeedConsole_Printf("@ERR,SWING,VEL,HOME_OR_OUTER\r\n");
        }
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "VCFG") &&
        SpeedConsole_ParseFloat(value_token, &value) &&
        SpeedConsole_ParseFloat(argument_token, &argument) &&
        SpeedConsole_ParseFloat(third_token, &third) &&
        SpeedConsole_ParseFloat(fourth_token, &fourth))
    {
        fifth_token = strtok(NULL, " ,\t");
        sixth_token = strtok(NULL, " ,\t");
        if (fifth_token == NULL && sixth_token == NULL &&
            SwingApp_SetVelocityConfig(value, argument, third, fourth))
        {
            SpeedConsole_Printf("@OK,SWING,VCFG,LEGACY\r\n");
            SwingApp_SendStatus();
        }
        else if (fifth_token != NULL && sixth_token != NULL &&
                 SpeedConsole_ParseFloat(fifth_token, &fifth) &&
                 SpeedConsole_ParseFloat(sixth_token, &sixth) &&
                 SwingApp_SetVelocityPidConfig(value, argument, third, fourth,
                                               fifth, sixth))
        {
            SpeedConsole_Printf("@OK,SWING,VCFG,PID\r\n");
            SwingApp_SendStatus();
        }
        else
        {
            SpeedConsole_Printf("@ERR,SWING,VCFG,RANGE_OR_STATE\r\n");
        }
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "DIRREV") &&
        SpeedConsole_ParseBoolean(value_token, &reversed))
    {
        if (SwingApp_SetDirectionReversed(reversed))
        {
            SpeedConsole_Printf("@OK,SWING,DIRREV=%u\r\n", reversed ? 1U : 0U);
        }
        else
        {
            SpeedConsole_Printf("@ERR,SWING,DIRREV,DISABLE_FIRST\r\n");
        }
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "ENCREV") &&
        SpeedConsole_ParseBoolean(value_token, &reversed))
    {
        if (SwingApp_SetEncoderReversed(reversed))
        {
            SpeedConsole_Printf("@OK,SWING,ENCREV=%u\r\n", reversed ? 1U : 0U);
        }
        else
        {
            SpeedConsole_Printf("@ERR,SWING,ENCREV,DISABLE_FIRST\r\n");
        }
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "STAT"))
    {
        SwingApp_SendStatus();
        return;
    }
    SpeedConsole_Printf("@ERR,SWING,VALUE\r\n");
}

static void SpeedConsole_HandleVision(char *subcommand)
{
    if (subcommand != NULL && SpeedConsole_TokenEquals(subcommand, "STAT"))
    {
        VisionApp_SendStatus();
        return;
    }
    if (subcommand != NULL && SpeedConsole_TokenEquals(subcommand, "RESET"))
    {
        VisionApp_Reset();
        SpeedConsole_Printf("@OK,VISION,RESET\r\n");
        return;
    }
    SpeedConsole_Printf("@ERR,VISION,VALUE\r\n");
}

static void SpeedConsole_HandleSpeed(char *wheel_token, char *value_token)
{
    PID_Wheel_t wheel;
    float target;

    if (wheel_token == NULL)
    {
        SpeedConsole_Printf("@ERR,SPD,ARG\r\n");
        return;
    }
    if (SpeedConsole_TokenEquals(wheel_token, "STOP"))
    {
        LapControl_Stop();
        LineFollow_Stop();
        Heading_Stop();
        SpeedConsole_Printf("@OK,SPD,STOP\r\n");
        return;
    }
    if (SpeedConsole_TokenEquals(wheel_token, "RUN"))
    {
        if (LapControl_IsActive() || LineFollow_IsRunning() || Heading_IsRunning())
        {
            SpeedConsole_Printf("@ERR,SPD,OUTER_ACTIVE\r\n");
            return;
        }
        PID_SetEnabled(true);
        SpeedConsole_Printf("@OK,SPD,RUN\r\n");
        return;
    }
    if (LapControl_IsActive() || LineFollow_IsRunning() || Heading_IsRunning())
    {
        SpeedConsole_Printf("@ERR,SPD,OUTER_ACTIVE\r\n");
        return;
    }
    if (!SpeedConsole_ParseWheel(wheel_token, &wheel) ||
        !SpeedConsole_ParseFloat(value_token, &target) ||
        target > SPEED_TARGET_LIMIT_CM_S || target < -SPEED_TARGET_LIMIT_CM_S)
    {
        SpeedConsole_Printf("@ERR,SPD,VALUE\r\n");
        return;
    }

    PID_SetTarget(wheel, target);
    SpeedConsole_Printf("@OK,SPD,%s,T=%.2f,EN=%u\r\n", wheel_token, target,
                        PID_IsEnabled() ? 1U : 0U);
}

static void SpeedConsole_HandlePid(char *wheel_token,
                                   char *kp_token,
                                   char *ki_token,
                                   char *kd_token)
{
    PID_Wheel_t wheel;
    float kp;
    float ki;
    float kd = 0.0f;

    if (!SpeedConsole_ParseWheel(wheel_token, &wheel) ||
        !SpeedConsole_ParseFloat(kp_token, &kp) ||
        !SpeedConsole_ParseFloat(ki_token, &ki) ||
        (kd_token != NULL && !SpeedConsole_ParseFloat(kd_token, &kd)) ||
        kp < 0.0f || kp > PID_KP_LIMIT ||
        ki < 0.0f || ki > PID_KI_LIMIT ||
        kd < 0.0f || kd > PID_KD_LIMIT)
    {
        SpeedConsole_Printf("@ERR,PID,VALUE\r\n");
        return;
    }

    PID_SetGains(wheel, kp, ki, kd);
    SpeedConsole_Printf("@OK,PID,%s,KP=%.3f,KI=%.4f,KD=%.3f\r\n",
                        wheel_token, kp, ki, kd);
}

static bool SpeedConsole_ParseBoolean(const char *text, bool *value)
{
    float parsed;

    if (!SpeedConsole_ParseFloat(text, &parsed) || value == NULL ||
        (parsed != 0.0f && parsed != 1.0f))
    {
        return false;
    }
    *value = (parsed != 0.0f);
    return true;
}

static void SpeedConsole_HandleGray(char *subcommand, char *value_token)
{
    bool black_is_one;

    if (subcommand == NULL)
    {
        SpeedConsole_Printf("@ERR,GRAY,ARG\r\n");
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "STAT"))
    {
        LineSensor_SendStatus();
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "INV") &&
        SpeedConsole_ParseBoolean(value_token, &black_is_one))
    {
        LineSensor_SetBlackIsOne(black_is_one);
        SpeedConsole_Printf("@OK,GRAY,INV=%u\r\n", black_is_one ? 1U : 0U);
        return;
    }
    SpeedConsole_Printf("@ERR,GRAY,VALUE\r\n");
}

static void SpeedConsole_HandleLine(char *subcommand,
                                    char *value_token,
                                    char *argument_token)
{
    float value;
    float kd;
    uint32_t hold_ms;
    bool reverse;

    if (subcommand == NULL)
    {
        SpeedConsole_Printf("@ERR,LINE,ARG\r\n");
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "STOP"))
    {
        LapControl_Stop();
        LineFollow_Stop();
        SpeedConsole_Printf("@OK,LINE,STOP\r\n");
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "RUN"))
    {
        if (LapControl_IsActive() || Heading_IsRunning() || !SpeedConsole_ParseFloat(value_token, &value) ||
            !LineFollow_Start(value))
        {
            SpeedConsole_Printf("@ERR,LINE,RUN\r\n");
            return;
        }
        SpeedConsole_Printf("@OK,LINE,RUN,V=%.2f\r\n", value);
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "PD") &&
        SpeedConsole_ParseFloat(value_token, &value) &&
        SpeedConsole_ParseFloat(argument_token, &kd) &&
        value >= 0.0f && value <= LINE_KP_LIMIT &&
        kd >= 0.0f && kd <= LINE_KD_LIMIT)
    {
        LineFollow_SetGains(value, kd);
        SpeedConsole_Printf("@OK,LINE,KP=%.3f,KD=%.3f\r\n", value, kd);
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "REV") &&
        SpeedConsole_ParseBoolean(value_token, &reverse))
    {
        LineFollow_SetSensorReverse(reverse);
        SpeedConsole_Printf("@OK,LINE,REV=%u\r\n", reverse ? 1U : 0U);
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "LOSS") &&
        SpeedConsole_ParseUint32(value_token, &hold_ms) && hold_ms <= 65535U &&
        LineFollow_SetLossHoldMs((uint16_t)hold_ms))
    {
        SpeedConsole_Printf("@OK,LINE,LOSS,MS=%lu\r\n", (unsigned long)hold_ms);
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "STAT"))
    {
        LineSensor_SendStatus();
        LineFollow_SendStatus();
        return;
    }
    SpeedConsole_Printf("@ERR,LINE,VALUE\r\n");
}

static void SpeedConsole_HandleImu(char *subcommand, char *value_token)
{
    bool reverse;

    if (subcommand == NULL)
    {
        SpeedConsole_Printf("@ERR,IMU,ARG\r\n");
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "INIT"))
    {
        if (LapControl_IsActive() || LineFollow_IsRunning() || Heading_IsRunning())
        {
            SpeedConsole_Printf("@ERR,IMU,OUTER_ACTIVE\r\n");
            return;
        }
        if (Heading_ImuInitialize())
        {
            SpeedConsole_Printf("@OK,IMU,INIT,ADDR=0x%02X\r\n", Heading_ImuAddress());
        }
        else
        {
            SpeedConsole_Printf("@ERR,IMU,INIT,ACK=0x%02X,STAGE=%u\r\n",
                                Heading_ImuProbeAckMask(),
                                Heading_ImuInitStage());
        }
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "STAT"))
    {
        Heading_SendStatus();
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "ZERO"))
    {
        if (Heading_SetReferenceNow())
        {
            SpeedConsole_Printf("@OK,IMU,ZERO\r\n");
        }
        else
        {
            SpeedConsole_Printf("@ERR,IMU,NO_DATA\r\n");
        }
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "REV") &&
        SpeedConsole_ParseBoolean(value_token, &reverse))
    {
        Heading_SetReverse(reverse);
        SpeedConsole_Printf("@OK,IMU,REV=%u\r\n", reverse ? 1U : 0U);
        return;
    }
    SpeedConsole_Printf("@ERR,IMU,VALUE\r\n");
}

static void SpeedConsole_HandleHeading(char *subcommand,
                                       char *value_token,
                                       char *argument_token)
{
    float kp;
    float kd;

    if (subcommand == NULL)
    {
        SpeedConsole_Printf("@ERR,HDG,ARG\r\n");
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "STOP"))
    {
        Heading_Stop();
        SpeedConsole_Printf("@OK,HDG,STOP\r\n");
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "RUN"))
    {
        if (LapControl_IsActive() || !SpeedConsole_ParseFloat(value_token, &kp) || !Heading_Start(kp))
        {
            SpeedConsole_Printf("@ERR,HDG,RUN\r\n");
            return;
        }
        SpeedConsole_Printf("@OK,HDG,RUN,V=%.2f\r\n", kp);
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "PD") &&
        SpeedConsole_ParseFloat(value_token, &kp) &&
        SpeedConsole_ParseFloat(argument_token, &kd) &&
        kp >= 0.0f && kp <= HEADING_KP_LIMIT &&
        kd >= 0.0f && kd <= HEADING_KD_LIMIT)
    {
        Heading_SetGains(kp, kd);
        SpeedConsole_Printf("@OK,HDG,KP=%.3f,KD=%.3f\r\n", kp, kd);
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "STAT"))
    {
        Heading_SendStatus();
        return;
    }
    SpeedConsole_Printf("@ERR,HDG,VALUE\r\n");
}

static void SpeedConsole_HandleLap(char *subcommand,
                                   char *value_token,
                                   char *argument_token)
{
    float cruise_speed;
    float park_speed;
    uint32_t value;
    uint32_t argument;
    bool enabled;

    if (subcommand == NULL)
    {
        SpeedConsole_Printf("@ERR,LAP,ARG\r\n");
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "SPEED") &&
        SpeedConsole_ParseFloat(value_token, &cruise_speed) &&
        SpeedConsole_ParseFloat(argument_token, &park_speed) &&
        LapControl_SetSpeed(cruise_speed, park_speed))
    {
        SpeedConsole_Printf("@OK,LAP,SPEED,V=%.2f,PV=%.2f\r\n", cruise_speed, park_speed);
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "CURVE") &&
        SpeedConsole_ParseFloat(value_token, &cruise_speed) &&
        LapControl_SetCurveSpeed(cruise_speed))
    {
        SpeedConsole_Printf("@OK,LAP,CURVE=%.2f\r\n", cruise_speed);
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "BALCURVE") &&
        SpeedConsole_ParseFloat(value_token, &cruise_speed) &&
        LapControl_SetBalanceCurveSpeed(cruise_speed))
    {
        SpeedConsole_Printf("@OK,LAP,BALCURVE=%.2f\r\n", cruise_speed);
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "BALSPD"))
    {
        char *ramp_token = strtok(NULL, " \t");
        if (SpeedConsole_ParseFloat(value_token, &cruise_speed) &&
            SpeedConsole_ParseFloat(argument_token, &park_speed) &&
            SpeedConsole_ParseUint32(ramp_token, &argument) && argument <= 65535U &&
            LapControl_SetBalanceSpeedProfile(cruise_speed, park_speed, (uint16_t)argument))
        {
            SpeedConsole_Printf("@OK,LAP,BALSPD,BC=%.2f,LV=%.2f,LR=%lu\r\n",
                                cruise_speed, park_speed, (unsigned long)argument);
            return;
        }
    }
    if (SpeedConsole_TokenEquals(subcommand, "OFFSET") &&
        SpeedConsole_ParseUint32(value_token, &value) &&
        LapControl_SetOffsetPulses(value))
    {
        SpeedConsole_Printf("@OK,LAP,OFFSET=%lu\r\n", (unsigned long)value);
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "SLOW") &&
        SpeedConsole_ParseUint32(value_token, &value) &&
        LapControl_SetSlowdownPulses(value))
    {
        SpeedConsole_Printf("@OK,LAP,SLOW=%lu\r\n", (unsigned long)value);
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "RAMP") &&
        SpeedConsole_ParseFloat(value_token, &cruise_speed) &&
        SpeedConsole_ParseUint32(argument_token, &argument) && argument <= 65535U &&
        LapControl_SetLaunchRamp(cruise_speed, (uint16_t)argument))
    {
        SpeedConsole_Printf("@OK,LAP,RAMP,LV=%.2f,MS=%lu\r\n",
                            cruise_speed, (unsigned long)argument);
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "DECEL") &&
        SpeedConsole_ParseUint32(value_token, &value) &&
        LapControl_SetDecelPulses(value))
    {
        SpeedConsole_Printf("@OK,LAP,DECEL=%lu\r\n", (unsigned long)value);
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "T4DIST") &&
        SpeedConsole_ParseUint32(value_token, &value) &&
        LapControl_SetTask4DistancePulses(value))
    {
        SpeedConsole_Printf("@OK,LAP,T4DIST=%lu\r\n", (unsigned long)value);
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "START"))
    {
        SpeedConsole_Printf(LapControl_StartTask2() ? "@OK,LAP,T2,START\r\n" : "@ERR,LAP,T2,START\r\n");
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "T2") &&
        value_token != NULL && SpeedConsole_TokenEquals(value_token, "START"))
    {
        SpeedConsole_Printf(LapControl_StartTask2() ? "@OK,LAP,T2,START\r\n" : "@ERR,LAP,T2,START\r\n");
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "T4") &&
        value_token != NULL && SpeedConsole_TokenEquals(value_token, "START"))
    {
        SpeedConsole_Printf(LapControl_StartTask4AB() ? "@OK,LAP,T4,START\r\n" : "@ERR,LAP,T4,START\r\n");
        return;
    }
    if ((SpeedConsole_TokenEquals(subcommand, "T5") ||
         SpeedConsole_TokenEquals(subcommand, "BAL")) &&
        value_token != NULL && SpeedConsole_TokenEquals(value_token, "START"))
    {
        SpeedConsole_Printf(LapControl_StartTask5Lap() ? "@OK,LAP,T5,START\r\n" : "@ERR,LAP,T5,START\r\n");
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "T6") && value_token != NULL)
    {
        if (SpeedConsole_TokenEquals(value_token, "CAPTURE"))
        {
            float captured = 0.0f;
            if (LapControl_CaptureHoldTarget(&captured))
            {
                SpeedConsole_Printf("@OK,LAP,T6,CAPTURE,TG=%.1f\r\n", captured);
            }
            else
            {
                SpeedConsole_Printf("@ERR,LAP,T6,CAPTURE\r\n");
            }
            return;
        }
        if (SpeedConsole_TokenEquals(value_token, "START"))
        {
            float target_mm = 0.0f;
            SvcVision_Observation_t observation;
            bool have_target = false;
            if (argument_token != NULL)
            {
                have_target = SpeedConsole_ParseFloat(argument_token, &target_mm);
            }
            else if (LapControl_GetCapturedTarget(&target_mm))
            {
                have_target = true;
            }
            else if (SvcVision_GetFreshObservation(HAL_GetTick(), &observation))
            {
                target_mm = observation.x_est_mm;
                have_target = true;
            }
            if (have_target && LapControl_StartTask6Lap(target_mm))
            {
                SpeedConsole_Printf("@OK,LAP,T6,START,TG=%.1f\r\n", target_mm);
            }
            else
            {
                SpeedConsole_Printf("@ERR,LAP,T6,START\r\n");
            }
            return;
        }
    }
    if (SpeedConsole_TokenEquals(subcommand, "MARK") &&
        SpeedConsole_ParseUint32(value_token, &value) &&
        SpeedConsole_ParseUint32(argument_token, &argument) && value <= 255U &&
        argument <= 65535U &&
        LapControl_SetMarker((uint8_t)value, (uint16_t)argument))
    {
        SpeedConsole_Printf("@OK,LAP,MARK,N=%lu,MS=%lu\r\n",
                            (unsigned long)value, (unsigned long)argument);
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "STAT"))
    {
        LapControl_SendStatus();
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "STOP"))
    {
        LapControl_Stop();
        SpeedConsole_Printf("@OK,LAP,STOP\r\n");
        return;
    }
    SpeedConsole_Printf("@ERR,LAP,VALUE\r\n");
}

static void SpeedConsole_HandleBalance(char *subcommand,
                                       char *value_token,
                                       char *argument_token,
                                       char *third_token,
                                       char *fourth_token)
{
    BallVisionSample_t sample;
    BallEstimator_Result_t vision_result;
    float value;
    float argument;
    float third;
    uint32_t sequence;
    uint32_t quality;
    uint32_t flags;
    uint32_t dwell_ms;
    uint32_t vision_timeout_ms = 500U;
    int32_t q_count;
    int32_t q_positive_count;
    int32_t q_negative_count;
    int32_t q_finish_count;
    uint32_t positive_hold_ms;
    uint32_t negative_hold_ms;

    if (subcommand == NULL)
    {
        SpeedConsole_Printf("@ERR,BAL,ARG\r\n");
        return;
    }

    if (SpeedConsole_TokenEquals(subcommand, "SIM"))
    {
        if (value_token != NULL && SpeedConsole_TokenEquals(value_token, "ON"))
        {
            (void)BalanceApp_SetSimulationEnabled(true);
            SpeedConsole_Printf("@OK,BAL,SIM=1\r\n");
            return;
        }
        if (value_token != NULL && SpeedConsole_TokenEquals(value_token, "OFF"))
        {
            (void)BalanceApp_SetSimulationEnabled(false);
            SpeedConsole_Printf("@OK,BAL,SIM=0\r\n");
            return;
        }
        SpeedConsole_Printf("@ERR,BAL,SIM\r\n");
        return;
    }

    if (SpeedConsole_TokenEquals(subcommand, "V"))
    {
        if (!BalanceApp_IsSimulationEnabled() ||
            !SpeedConsole_ParseUint32(value_token, &sequence) ||
            !SpeedConsole_ParseFloat(argument_token, &value) ||
            !SpeedConsole_ParseUint32(third_token, &quality) || quality > 100U ||
            !SpeedConsole_ParseUint32(fourth_token, &flags) || flags > 0xFFU)
        {
            SpeedConsole_Printf("@ERR,BAL,V,VALUE\r\n");
            return;
        }
        sample.sequence = sequence;
        sample.x_mm = value;
        sample.quality = (uint8_t)quality;
        sample.flags = (uint8_t)flags;
        sample.capture_tick_ms = 0U;
        vision_result = BalanceApp_VisionInput_Push(&sample);
        if (vision_result == BALL_ESTIMATOR_ACCEPTED)
        {
            SpeedConsole_Printf("@OK,BAL,V,SEQ=%lu\r\n", (unsigned long)sequence);
        }
        else
        {
            SpeedConsole_Printf("@ERR,BAL,V,%s\r\n", BallEstimator_ResultText(vision_result));
        }
        return;
    }

    if (SpeedConsole_TokenEquals(subcommand, "Q"))
    {
        if (!BalanceApp_IsSimulationEnabled() ||
            !SpeedConsole_ParseInt32(value_token, &q_count) ||
            !SpeedConsole_ParseFloat(argument_token, &value))
        {
            SpeedConsole_Printf("@ERR,BAL,Q,VALUE\r\n");
            return;
        }
        BalanceApp_SwingEncoder_SetFeedback(q_count, value, true);
        SpeedConsole_Printf("@OK,BAL,Q,C=%ld,V=%.2f\r\n", (long)q_count, value);
        return;
    }

    if (SpeedConsole_TokenEquals(subcommand, "T3"))
    {
        if (value_token != NULL && SpeedConsole_TokenEquals(value_token, "START"))
        {
            if (BalanceApp_StartTask3())
            {
                SpeedConsole_Printf("@OK,BAL,T3,START,SIM=%u\r\n",
                                    BalanceApp_IsSimulationEnabled() ? 1U : 0U);
            }
            else
            {
                SpeedConsole_Printf("@ERR,BAL,T3,%s\r\n", BalanceApp_GetFaultText());
            }
            return;
        }
        if (value_token != NULL && SpeedConsole_TokenEquals(value_token, "STOP"))
        {
            BalanceApp_Stop();
            SpeedConsole_Printf("@OK,BAL,STOP\r\n");
            return;
        }
        if (value_token != NULL && SpeedConsole_TokenEquals(value_token, "RESET"))
        {
            BalanceApp_Reset();
            SpeedConsole_Printf("@OK,BAL,RESET,SIM=%u\r\n", BalanceApp_IsSimulationEnabled() ? 1U : 0U);
            return;
        }
        if (value_token != NULL && SpeedConsole_TokenEquals(value_token, "STAT"))
        {
            BalanceApp_SendStatus();
            return;
        }
        SpeedConsole_Printf("@ERR,BAL,T3\r\n");
        return;
    }

    if (SpeedConsole_TokenEquals(subcommand, "OPEN"))
    {
        if (value_token != NULL && SpeedConsole_TokenEquals(value_token, "START"))
        {
            if (BalanceApp_StartOpenTask3())
            {
                SpeedConsole_Printf("@OK,BAL,OPEN,START,SIM=%u\r\n",
                                    BalanceApp_IsSimulationEnabled() ? 1U : 0U);
            }
            else
            {
                SpeedConsole_Printf("@ERR,BAL,OPEN,%s\r\n", BalanceApp_GetFaultText());
            }
            return;
        }
        if (value_token != NULL && SpeedConsole_TokenEquals(value_token, "STOP"))
        {
            BalanceApp_Stop();
            SpeedConsole_Printf("@OK,BAL,STOP\r\n");
            return;
        }
        if (value_token != NULL && SpeedConsole_TokenEquals(value_token, "STAT"))
        {
            BalanceApp_SendStatus();
            return;
        }
        if (value_token != NULL && SpeedConsole_TokenEquals(value_token, "CFG"))
        {
            char *negative_hold_token = strtok(NULL, " \t");
            char *finish_token = strtok(NULL, " \t");
            if (SpeedConsole_ParseInt32(argument_token, &q_positive_count) &&
                SpeedConsole_ParseUint32(third_token, &positive_hold_ms) && positive_hold_ms <= 65535U &&
                SpeedConsole_ParseInt32(fourth_token, &q_negative_count) &&
                SpeedConsole_ParseUint32(negative_hold_token, &negative_hold_ms) && negative_hold_ms <= 65535U &&
                SpeedConsole_ParseInt32(finish_token, &q_finish_count) &&
                BalanceApp_SetOpenTask3Config(q_positive_count, (uint16_t)positive_hold_ms,
                                              q_negative_count, (uint16_t)negative_hold_ms,
                                              q_finish_count))
            {
                SpeedConsole_Printf("@OK,BAL,OPEN,CFG,Q=%ld:%lu:%ld:%lu:%ld\r\n",
                                    (long)q_positive_count, (unsigned long)positive_hold_ms,
                                    (long)q_negative_count, (unsigned long)negative_hold_ms,
                                    (long)q_finish_count);
                return;
            }
        }
        SpeedConsole_Printf("@ERR,BAL,OPEN,CFG\r\n");
        return;
    }

    if (SpeedConsole_TokenEquals(subcommand, "HOLD"))
    {
        if (SpeedConsole_ParseFloat(value_token, &value) &&
            BalanceApp_StartHoldTarget(value))
        {
            SpeedConsole_Printf("@OK,BAL,HOLD,TG=%.1f,SIM=%u\r\n", value,
                                BalanceApp_IsSimulationEnabled() ? 1U : 0U);
        }
        else
        {
            SpeedConsole_Printf("@ERR,BAL,HOLD,%s\r\n", BalanceApp_GetFaultText());
        }
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "REV"))
    {
        if (SpeedConsole_ParseUint32(value_token, &flags) && flags <= 1U)
        {
            (void)BalanceApp_SetControlReversed(flags != 0U);
            SpeedConsole_Printf("@OK,BAL,REV=%lu\r\n", (unsigned long)flags);
        }
        else
        {
            SpeedConsole_Printf("@ERR,BAL,REV\r\n");
        }
        return;
    }

    if (SpeedConsole_TokenEquals(subcommand, "STOP"))
    {
        BalanceApp_Stop();
        SpeedConsole_Printf("@OK,BAL,STOP\r\n");
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "RESET"))
    {
        BalanceApp_Reset();
        SpeedConsole_Printf("@OK,BAL,RESET,SIM=%u\r\n", BalanceApp_IsSimulationEnabled() ? 1U : 0U);
        return;
    }
    if (SpeedConsole_TokenEquals(subcommand, "STAT"))
    {
        BalanceApp_SendStatus();
        return;
    }

    if (!SpeedConsole_TokenEquals(subcommand, "CFG") || value_token == NULL)
    {
        SpeedConsole_Printf("@ERR,BAL,VALUE\r\n");
        return;
    }
    if (SpeedConsole_TokenEquals(value_token, "STAT"))
    {
        BalanceApp_SendReferenceConfig();
        return;
    }
    if (SpeedConsole_TokenEquals(value_token, "DEFAULT"))
    {
        if (BalanceApp_ResetReferenceConfig())
        {
            BalanceApp_SendReferenceConfig();
            SpeedConsole_Printf("@OK,BAL,CFG,DEFAULT\r\n");
        }
        else SpeedConsole_Printf("@ERR,BAL,CFG,STOP_FIRST\r\n");
        return;
    }
    if (SpeedConsole_TokenEquals(value_token, "REF") &&
        SpeedConsole_ParseFloat(argument_token, &value) &&
        SpeedConsole_ParseFloat(third_token, &argument) &&
        SpeedConsole_ParseFloat(fourth_token, &third) &&
        BalanceApp_SetReferencePid(value, argument, third))
    {
        SpeedConsole_Printf("@OK,BAL,CFG,REF,KP=%.4f,KI=%.4f,KD=%.4f\r\n", value, argument, third);
        return;
    }
    if (SpeedConsole_TokenEquals(value_token, "VFB") &&
        SpeedConsole_ParseFloat(argument_token, &value) &&
        SpeedConsole_ParseFloat(third_token, &argument) &&
        BalanceApp_SetReferenceVelocity(value, argument))
    {
        SpeedConsole_Printf("@OK,BAL,CFG,VFB,KFF=%.4f,KFF2=%.4f\r\n", value, argument);
        return;
    }
    if (SpeedConsole_TokenEquals(value_token, "MECH") &&
        SpeedConsole_ParseFloat(argument_token, &value) &&
        SpeedConsole_ParseFloat(third_token, &argument) &&
        SpeedConsole_ParseFloat(fourth_token, &third) &&
        BalanceApp_SetReferenceMechanics(value, argument, third))
    {
        SpeedConsole_Printf("@OK,BAL,CFG,MECH,CPR=%.1f,ANG=%.1f,HZMAX=%.1f\r\n", value, argument, third);
        return;
    }
    if (SpeedConsole_TokenEquals(value_token, "ASYM") &&
        SpeedConsole_ParseFloat(argument_token, &value) &&
        SpeedConsole_ParseFloat(third_token, &argument) &&
        BalanceApp_SetReferenceAsymmetry(value, argument))
    {
        SpeedConsole_Printf("@OK,BAL,CFG,ASYM,POS=%.2f,NEG=%.2f\r\n", value, argument);
        return;
    }
    if (SpeedConsole_TokenEquals(value_token, "TRK"))
    {
        char *med_hz_token = strtok(NULL, " \t");
        char *fast_hz_token = strtok(NULL, " \t");
        float med_hz;
        float fast_hz;
        if (SpeedConsole_ParseFloat(argument_token, &value) &&
            SpeedConsole_ParseFloat(third_token, &argument) &&
            SpeedConsole_ParseFloat(fourth_token, &third) &&
            SpeedConsole_ParseFloat(med_hz_token, &med_hz) &&
            SpeedConsole_ParseFloat(fast_hz_token, &fast_hz) &&
            BalanceApp_SetReferenceTracker(value, argument, third, med_hz, fast_hz))
        {
            SpeedConsole_Printf("@OK,BAL,CFG,TRK,ST=%.2f,SP=%.2f,HZ=%.0f/%.0f/%.0f\r\n",
                                value, argument, third, med_hz, fast_hz);
            return;
        }
    }
    if (SpeedConsole_TokenEquals(value_token, "PRE"))
    {
        char *accel_token = strtok(NULL, " \t");
        uint32_t delay_ms;
        uint32_t hold_ms;
        float accel_ff = BalanceApp_GetPreActionConfig()->accel_ff_deg_per_cm_s2;
        if (SpeedConsole_ParseFloat(argument_token, &value) &&
            SpeedConsole_ParseUint32(third_token, &delay_ms) && delay_ms <= 65535U &&
            SpeedConsole_ParseUint32(fourth_token, &hold_ms) && hold_ms <= 65535U &&
            (accel_token == NULL || SpeedConsole_ParseFloat(accel_token, &accel_ff)) &&
            BalanceApp_SetPreActionConfig(value, (uint16_t)delay_ms, (uint16_t)hold_ms, accel_ff))
        {
            SpeedConsole_Printf("@OK,BAL,CFG,PRE,ANG=%.1f,D=%lu,H=%lu,AFF=%.3f\r\n",
                                value, (unsigned long)delay_ms, (unsigned long)hold_ms, accel_ff);
            return;
        }
    }
    if (SpeedConsole_TokenEquals(value_token, "POS") ||
        SpeedConsole_TokenEquals(value_token, "VEL") ||
        SpeedConsole_TokenEquals(value_token, "BIAS") ||
        SpeedConsole_TokenEquals(value_token, "FF") ||
        SpeedConsole_TokenEquals(value_token, "DAMP") ||
        SpeedConsole_TokenEquals(value_token, "BRAKE") ||
        SpeedConsole_TokenEquals(value_token, "SAFE") ||
        SpeedConsole_TokenEquals(value_token, "ACT"))
    {
        SpeedConsole_Printf("@ERR,BAL,CFG,LEGACY_USE_REF_VFB_MECH\r\n");
        return;
    }
    if (SpeedConsole_TokenEquals(value_token, "JUDGE") &&
        SpeedConsole_ParseFloat(argument_token, &value) &&
        SpeedConsole_ParseFloat(third_token, &argument) &&
        SpeedConsole_ParseUint32(fourth_token, &dwell_ms) && dwell_ms <= 65535U)
    {
        char *timeout_token = strtok(NULL, " \t");
        if (timeout_token != NULL &&
            (!SpeedConsole_ParseUint32(timeout_token, &vision_timeout_ms) || vision_timeout_ms > 65535U))
        {
            SpeedConsole_Printf("@ERR,BAL,CFG,JUDGE\r\n");
            return;
        }
        if (BalanceApp_SetJudgeConfig(value, argument, (uint16_t)dwell_ms, (uint16_t)vision_timeout_ms))
        {
            SpeedConsole_Printf("@OK,BAL,CFG,JUDGE,XT=%.2f,VT=%.2f,DW=%lu,TO=%lu\r\n",
                                value, argument, (unsigned long)dwell_ms,
                                (unsigned long)vision_timeout_ms);
            return;
        }
    }
    SpeedConsole_Printf("@ERR,BAL,CFG\r\n");
}

static void SpeedConsole_HandleCommand(char *line)
{
    char *command = strtok(line, " \t");
    char *wheel_token;
    char *value_token;
    char *kp_token;
    char *ki_token;
    char *kd_token;
    char *argument_token;
    char *third_token;
    char *fourth_token;

    if (command == NULL)
    {
        return;
    }

    if (SpeedConsole_TokenEquals(command, "SPD"))
    {
        wheel_token = strtok(NULL, " \t");
        value_token = strtok(NULL, " \t");
        SpeedConsole_HandleSpeed(wheel_token, value_token);
    }
    else if (SpeedConsole_TokenEquals(command, "PID"))
    {
        wheel_token = strtok(NULL, " \t");
        kp_token = strtok(NULL, " \t");
        ki_token = strtok(NULL, " \t");
        kd_token = strtok(NULL, " \t");
        SpeedConsole_HandlePid(wheel_token, kp_token, ki_token, kd_token);
    }
    else if (SpeedConsole_TokenEquals(command, "GRAY"))
    {
        wheel_token = strtok(NULL, " \t");
        value_token = strtok(NULL, " \t");
        SpeedConsole_HandleGray(wheel_token, value_token);
    }
    else if (SpeedConsole_TokenEquals(command, "LINE"))
    {
        wheel_token = strtok(NULL, " \t");
        value_token = strtok(NULL, " \t");
        argument_token = strtok(NULL, " \t");
        SpeedConsole_HandleLine(wheel_token, value_token, argument_token);
    }
    else if (SpeedConsole_TokenEquals(command, "IMU"))
    {
        wheel_token = strtok(NULL, " \t");
        value_token = strtok(NULL, " \t");
        SpeedConsole_HandleImu(wheel_token, value_token);
    }
    else if (SpeedConsole_TokenEquals(command, "HDG"))
    {
        wheel_token = strtok(NULL, " \t");
        value_token = strtok(NULL, " \t");
        argument_token = strtok(NULL, " \t");
        SpeedConsole_HandleHeading(wheel_token, value_token, argument_token);
    }
    else if (SpeedConsole_TokenEquals(command, "LAP"))
    {
        wheel_token = strtok(NULL, " \t");
        value_token = strtok(NULL, " \t");
        argument_token = strtok(NULL, " \t");
        SpeedConsole_HandleLap(wheel_token, value_token, argument_token);
    }
    else if (SpeedConsole_TokenEquals(command, "BAL"))
    {
        wheel_token = strtok(NULL, " \t");
        value_token = strtok(NULL, " \t");
        argument_token = strtok(NULL, " \t");
        third_token = strtok(NULL, " \t");
        fourth_token = strtok(NULL, " \t");
        SpeedConsole_HandleBalance(wheel_token,
                                   value_token,
                                   argument_token,
                                   third_token,
                                    fourth_token);
    }
    else if (SpeedConsole_TokenEquals(command, "VISION"))
    {
        wheel_token = strtok(NULL, " \t");
        SpeedConsole_HandleVision(wheel_token);
    }
    else if (SpeedConsole_TokenEquals(command, "SWING"))
    {
        wheel_token = strtok(NULL, " \t");
        value_token = strtok(NULL, " \t");
        argument_token = strtok(NULL, " \t");
        third_token = strtok(NULL, " \t");
        fourth_token = strtok(NULL, " \t");
        SpeedConsole_HandleSwing(wheel_token,
                                 value_token,
                                 argument_token,
                                 third_token,
                                 fourth_token);
    }
    else if (SpeedConsole_TokenEquals(command, "STAT"))
    {
        PID_SendStatus();
        LineSensor_SendStatus();
        LineFollow_SendStatus();
        Heading_SendStatus();
        LapControl_SendStatus();
        BalanceApp_SendStatus();
        SwingApp_SendStatus();
        VisionApp_SendStatus();
    }
    else if (SpeedConsole_TokenEquals(command, "HELP"))
    {
        SpeedConsole_SendHelp();
    }
    else
    {
        SpeedConsole_Printf("@ERR,CMD\r\n");
    }
}

void SpeedConsole_Init(void)
{
    rx_write_index = 0U;
    rx_read_index = 0U;
    rx_overflow = 0U;
    command_length = 0U;
    tx_head = 0U;
    tx_tail = 0U;
    tx_count = 0U;

    (void)HAL_UART_Receive_IT(&huart1, &console_rx_byte, 1U);
    SpeedConsole_Printf("@SYS,USART1,READY\r\n");
}

void SpeedConsole_Task(void)
{
    uint8_t byte;

    __disable_irq();
    if (tx_count != 0U && huart1.gState == HAL_UART_STATE_READY)
    {
        __HAL_UNLOCK(&huart1);
        SpeedConsole_StartNextTxFromISR();
    }
    __enable_irq();

    if (rx_overflow != 0U)
    {
        rx_overflow = 0U;
        command_length = 0U;
        SpeedConsole_Printf("@ERR,RX,OVERFLOW\r\n");
    }

    while (rx_read_index != rx_write_index)
    {
        byte = rx_fifo[rx_read_index];
        rx_read_index = SpeedConsole_NextRxIndex(rx_read_index);

        if (byte == '\r' || byte == '\n')
        {
            if (command_length != 0U)
            {
                command_line[command_length] = '\0';
                SpeedConsole_HandleCommand(command_line);
                command_length = 0U;
            }
        }
        else if (byte == '\b' || byte == 0x7FU)
        {
            if (command_length != 0U)
            {
                --command_length;
            }
        }
        else if (byte >= 0x20U && byte <= 0x7EU)
        {
            if (command_length < (SPEED_CONSOLE_COMMAND_MAX_LENGTH - 1U))
            {
                command_line[command_length++] = (char)byte;
            }
            else
            {
                command_length = 0U;
                SpeedConsole_Printf("@ERR,CMD,TOO_LONG\r\n");
            }
        }
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    uint8_t next_index;

    if (huart->Instance == USART1)
    {
        if (console_rx_byte == '$')
        {
            usart1_vision_frame_active = true;
            usart1_vision_frame_length = 1U;
            HalportVisionUart_PushByteFromISR(console_rx_byte);
        }
        else if (usart1_vision_frame_active)
        {
            HalportVisionUart_PushByteFromISR(console_rx_byte);
            ++usart1_vision_frame_length;

            if (console_rx_byte == '\n' ||
                usart1_vision_frame_length >= SPEED_CONSOLE_VISION_FRAME_MAX_LENGTH)
            {
                usart1_vision_frame_active = false;
                usart1_vision_frame_length = 0U;
            }
        }
        else
        {
            next_index = SpeedConsole_NextRxIndex(rx_write_index);
            if (next_index == rx_read_index)
            {
                rx_overflow = 1U;
            }
            else
            {
                rx_fifo[rx_write_index] = console_rx_byte;
                rx_write_index = next_index;
            }
        }
        (void)HAL_UART_Receive_IT(&huart1, &console_rx_byte, 1U);
    }
    else if (huart->Instance == UART5)
    {
        HalportVisionUart_OnRxByteFromISR();
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1 && tx_count != 0U)
    {
        tx_tail = (uint8_t)((tx_tail + 1U) % SPEED_CONSOLE_TX_QUEUE_DEPTH);
        --tx_count;
        SpeedConsole_StartNextTxFromISR();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        usart1_vision_frame_active = false;
        usart1_vision_frame_length = 0U;
        (void)HAL_UART_AbortReceive(huart);
        (void)HAL_UART_Receive_IT(&huart1, &console_rx_byte, 1U);
    }
    else if (huart->Instance == UART5)
    {
        HalportVisionUart_OnErrorFromISR();
    }
}
