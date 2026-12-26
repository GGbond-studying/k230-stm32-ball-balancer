#include "heading_app.h"
#include "bno080_driver.h"
#include "i2c.h"
#include "line_follow_app.h"
#include "pid_app.h"
#include "speed_console.h"

#define HEADING_REPORT_INTERVAL_US        10000UL
#define HEADING_FRESH_TIMEOUT_MS          100U
#define HEADING_INIT_WAIT_MS              300U
#define HEADING_MAX_BASE_SPEED_CM_S        50.0f
#define HEADING_MAX_TURN_CM_S              15.0f

static BNO080_t heading_imu;
static float heading_kp;
static float heading_kd;
static float heading_reference_deg;
static float heading_error_deg;
static float heading_turn_cm_s;
static float heading_base_speed_cm_s;
static bool heading_imu_ready;
static bool heading_running;
static bool heading_reverse;
static uint8_t heading_probe_ack_mask;
static uint8_t heading_init_stage;

static float Heading_WrapDeg(float angle_deg)
{
    while (angle_deg > 180.0f)
    {
        angle_deg -= 360.0f;
    }
    while (angle_deg <= -180.0f)
    {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

static float Heading_Constrain(float value, float minimum, float maximum)
{
    if (value < minimum)
    {
        return minimum;
    }
    if (value > maximum)
    {
        return maximum;
    }
    return value;
}

static bool Heading_DataFresh(void)
{
    return BNO080_RotationFresh(&heading_imu, HEADING_FRESH_TIMEOUT_MS) &&
           BNO080_GyroFresh(&heading_imu, HEADING_FRESH_TIMEOUT_MS);
}

void Heading_Init(void)
{
    BNO080_Create(&heading_imu, &hi2c2, BNO080_I2C_ADDRESS_SA0_LOW);
    heading_kp = 0.50f;
    heading_kd = 0.05f;
    heading_reference_deg = 0.0f;
    heading_error_deg = 0.0f;
    heading_turn_cm_s = 0.0f;
    heading_base_speed_cm_s = 0.0f;
    heading_imu_ready = false;
    heading_running = false;
    heading_reverse = false;
    heading_probe_ack_mask = 0U;
    heading_init_stage = 1U;

}

bool Heading_ImuInitialize(void)
{
    static const uint8_t addresses[] = {
        BNO080_I2C_ADDRESS_SA0_LOW,
        BNO080_I2C_ADDRESS_SA0_HIGH
    };
    uint8_t address_index;
    uint32_t start_ms;

    Heading_Stop();
    heading_imu_ready = false;
    heading_probe_ack_mask = 0U;
    heading_init_stage = 1U;
    for (address_index = 0U; address_index < (uint8_t)(sizeof(addresses) / sizeof(addresses[0])); ++address_index)
    {
        if (HAL_I2C_IsDeviceReady(&hi2c2,
                                  (uint16_t)(addresses[address_index] << 1),
                                  2U,
                                  10U) != HAL_OK)
        {
            continue;
        }
        heading_probe_ack_mask |= (uint8_t)(1U << address_index);
        BNO080_Create(&heading_imu, &hi2c2, addresses[address_index]);
        /*
         * RST is not wired in this hardware revision.  Do not issue the SHTP
         * software-reset command here: if an interrupted reset leaves a module
         * clone silent, it can only be recovered by removing sensor power.
         * Read and discard any boot advertisements, then request product ID.
         */
        HAL_Delay(20U);
        for (uint8_t index = 0U; index < 16U; ++index)
        {
            (void)BNO080_ReadAndProcess(&heading_imu);
            HAL_Delay(2U);
        }

        heading_init_stage = 3U;
        if (BNO080_RequestProductId(&heading_imu) != BNO080_STATUS_OK)
        {
            continue;
        }

        heading_init_stage = 4U;
        start_ms = HAL_GetTick();
        while ((uint32_t)(HAL_GetTick() - start_ms) < HEADING_INIT_WAIT_MS)
        {
            (void)BNO080_ReadAndProcess(&heading_imu);
            if (heading_imu.product_id_received)
            {
                break;
            }
            HAL_Delay(2U);
        }
        if (heading_imu.product_id_received)
        {
            break;
        }
    }

    if (!heading_imu.product_id_received)
    {
        return false;
    }

    if (BNO080_EnableFeature(&heading_imu,
                             BNO080_REPORT_GAME_ROTATION,
                             HEADING_REPORT_INTERVAL_US) != BNO080_STATUS_OK ||
        BNO080_EnableFeature(&heading_imu,
                             BNO080_REPORT_GYROSCOPE,
                             HEADING_REPORT_INTERVAL_US) != BNO080_STATUS_OK)
    {
        heading_init_stage = 5U;
        return false;
    }

    heading_imu_ready = true;
    heading_init_stage = 0U;
    return true;
}

bool Heading_ImuIsReady(void)
{
    return heading_imu_ready;
}

uint8_t Heading_ImuAddress(void)
{
    return heading_imu.address_7bit;
}

uint8_t Heading_ImuProbeAckMask(void)
{
    return heading_probe_ack_mask;
}

uint8_t Heading_ImuInitStage(void)
{
    return heading_init_stage;
}

bool Heading_SetReferenceNow(void)
{
    if (!Heading_DataFresh())
    {
        return false;
    }
    heading_reference_deg = heading_imu.yaw_deg;
    heading_error_deg = 0.0f;
    return true;
}

void Heading_SetReverse(bool reverse)
{
    heading_reverse = reverse;
}

bool Heading_IsReverse(void)
{
    return heading_reverse;
}

void Heading_SetGains(float kp, float kd)
{
    heading_kp = kp;
    heading_kd = kd;
}

void Heading_GetGains(float *kp, float *kd)
{
    if (kp != NULL)
    {
        *kp = heading_kp;
    }
    if (kd != NULL)
    {
        *kd = heading_kd;
    }
}

bool Heading_Start(float base_speed_cm_s)
{
    if (LineFollow_IsRunning() || !Heading_DataFresh() || base_speed_cm_s <= 0.0f ||
        base_speed_cm_s > HEADING_MAX_BASE_SPEED_CM_S)
    {
        return false;
    }

    heading_reference_deg = heading_imu.yaw_deg;
    heading_error_deg = 0.0f;
    heading_turn_cm_s = 0.0f;
    heading_base_speed_cm_s = base_speed_cm_s;
    heading_running = true;

    PID_SetTarget(PID_WHEEL_LEFT, base_speed_cm_s);
    PID_SetTarget(PID_WHEEL_RIGHT, base_speed_cm_s);
    PID_SetEnabled(true);
    return true;
}

void Heading_Stop(void)
{
    heading_running = false;
    heading_error_deg = 0.0f;
    heading_turn_cm_s = 0.0f;
    heading_base_speed_cm_s = 0.0f;
    PID_SetEnabled(false);
}

bool Heading_IsRunning(void)
{
    return heading_running;
}

void Heading_Task(void)
{
    float turn_limit;

    if (!heading_imu_ready)
    {
        return;
    }

    /* INT is optional in this build; read one bounded SHTP frame every 5 ms. */
    (void)BNO080_ReadAndProcess(&heading_imu);

    if (!heading_running)
    {
        return;
    }

    if (!Heading_DataFresh())
    {
        Heading_Stop();
        SpeedConsole_Printf("@ERR,HDG,IMU_STALE\r\n");
        return;
    }

    heading_error_deg = Heading_WrapDeg(heading_reference_deg - heading_imu.yaw_deg);
    heading_turn_cm_s = heading_kp * heading_error_deg -
                          heading_kd * heading_imu.gyro_z_deg_s;
    if (heading_reverse)
    {
        heading_turn_cm_s = -heading_turn_cm_s;
    }

    turn_limit = heading_base_speed_cm_s * 0.6f;
    turn_limit = Heading_Constrain(turn_limit, 0.0f, HEADING_MAX_TURN_CM_S);
    heading_turn_cm_s = Heading_Constrain(heading_turn_cm_s, -turn_limit, turn_limit);

    /* Positive heading correction requests a counter-clockwise vehicle turn. */
    PID_SetTarget(PID_WHEEL_LEFT, heading_base_speed_cm_s - heading_turn_cm_s);
    PID_SetTarget(PID_WHEEL_RIGHT, heading_base_speed_cm_s + heading_turn_cm_s);
}

void Heading_Telemetry_Task(void)
{
    if (heading_imu_ready)
    {
        Heading_SendStatus();
    }
}

void Heading_SendStatus(void)
{
    SpeedConsole_Printf("@IMU,READY=%u,ADDR=0x%02X,YAW=%.2f,GZ=%.2f,RA=%u,GA=%u,AGE=%lu,ERR=%.2f,U=%.2f,KP=%.3f,KD=%.3f,REV=%u,EN=%u,EIO=%lu,EPK=%lu\r\n",
                        heading_imu_ready ? 1U : 0U,
                        Heading_ImuAddress(),
                        heading_imu.yaw_deg,
                        heading_imu.gyro_z_deg_s,
                        heading_imu.rotation_accuracy,
                        heading_imu.gyro_accuracy,
                        (unsigned long)(HAL_GetTick() - heading_imu.last_rotation_ms),
                        heading_error_deg,
                        heading_turn_cm_s,
                        heading_kp,
                        heading_kd,
                        heading_reverse ? 1U : 0U,
                        heading_running ? 1U : 0U,
                        (unsigned long)heading_imu.i2c_error_count,
                        (unsigned long)heading_imu.packet_error_count);
    SpeedConsole_Printf("@IMURX,H=%02X%02X%02X%02X,CH=%u,SEQ=%u,LEN=%u,P0=0x%02X,P1=0x%02X\r\n",
                        heading_imu.last_header[0],
                        heading_imu.last_header[1],
                        heading_imu.last_header[2],
                        heading_imu.last_header[3],
                        heading_imu.last_channel,
                        heading_imu.last_sequence,
                        heading_imu.last_packet_length,
                        heading_imu.last_payload_byte0,
                        heading_imu.last_payload_byte1);
}
