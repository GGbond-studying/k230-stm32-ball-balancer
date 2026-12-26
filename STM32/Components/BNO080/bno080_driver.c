#include "bno080_driver.h"
#include <math.h>
#include <string.h>

#define BNO080_I2C_TIMEOUT_MS            3U
#define BNO080_MAX_PAYLOAD                64U
#define BNO080_I2C_READ_CHUNK             28U
#define BNO080_MAX_PACKET_LENGTH        1024U
#define BNO080_QUATERNION_Q_POINT         14U
#define BNO080_GYRO_Q_POINT               9U
#define BNO080_RAD_TO_DEG                 57.2957795f

static int16_t BNO080_ReadInt16LE(const uint8_t *data)
{
    return (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static float BNO080_QToFloat(int16_t value, uint8_t q_point)
{
    return (float)value / (float)(1UL << q_point);
}

static BNO080_Status_t BNO080_SendPacket(BNO080_t *device,
                                          uint8_t channel,
                                          const uint8_t *payload,
                                          uint8_t payload_length)
{
    uint8_t packet[4U + 17U];
    uint16_t packet_length;

    if (device == NULL || device->i2c == NULL || payload == NULL ||
        channel >= (uint8_t)(sizeof(device->sequence) / sizeof(device->sequence[0])) ||
        payload_length > 17U)
    {
        return BNO080_STATUS_ARGUMENT;
    }

    packet_length = (uint16_t)payload_length + 4U;
    packet[0] = (uint8_t)(packet_length & 0xFFU);
    packet[1] = (uint8_t)(packet_length >> 8);
    packet[2] = channel;
    packet[3] = device->sequence[channel]++;
    memcpy(&packet[4], payload, payload_length);

    if (HAL_I2C_Master_Transmit(device->i2c,
                                (uint16_t)(device->address_7bit << 1),
                                packet,
                                packet_length,
                                BNO080_I2C_TIMEOUT_MS) != HAL_OK)
    {
        ++device->i2c_error_count;
        return BNO080_STATUS_I2C;
    }

    return BNO080_STATUS_OK;
}

static void BNO080_ProcessReport(BNO080_t *device,
                                  uint8_t channel,
                                  const uint8_t *payload,
                                  uint16_t payload_length)
{
    uint8_t report_id;

    if (channel == BNO080_CHANNEL_CONTROL && payload_length != 0U &&
        payload[0] == BNO080_REPORT_PRODUCT_ID_RESPONSE)
    {
        device->product_id_received = true;
        return;
    }

    if ((channel != BNO080_CHANNEL_REPORTS && channel != BNO080_CHANNEL_WAKE_REPORTS) ||
        payload_length < 6U || payload[0] != BNO080_REPORT_BASE_TIMESTAMP)
    {
        return;
    }

    report_id = payload[5];
    if ((report_id == BNO080_REPORT_ROTATION_VECTOR ||
         report_id == BNO080_REPORT_GAME_ROTATION) && payload_length >= 17U)
    {
        float qx = BNO080_QToFloat(BNO080_ReadInt16LE(&payload[9]), BNO080_QUATERNION_Q_POINT);
        float qy = BNO080_QToFloat(BNO080_ReadInt16LE(&payload[11]), BNO080_QUATERNION_Q_POINT);
        float qz = BNO080_QToFloat(BNO080_ReadInt16LE(&payload[13]), BNO080_QUATERNION_Q_POINT);
        float qw = BNO080_QToFloat(BNO080_ReadInt16LE(&payload[15]), BNO080_QUATERNION_Q_POINT);
        float numerator = 2.0f * (qw * qz + qx * qy);
        float denominator = 1.0f - 2.0f * (qy * qy + qz * qz);

        device->yaw_deg = atan2f(numerator, denominator) * BNO080_RAD_TO_DEG;
        device->rotation_accuracy = (uint8_t)(payload[7] & 0x03U);
        device->last_rotation_ms = HAL_GetTick();
        device->rotation_valid = true;
    }
    else if (report_id == BNO080_REPORT_GYROSCOPE && payload_length >= 15U)
    {
        device->gyro_z_deg_s = BNO080_QToFloat(BNO080_ReadInt16LE(&payload[13]),
                                                 BNO080_GYRO_Q_POINT) * BNO080_RAD_TO_DEG;
        device->gyro_accuracy = (uint8_t)(payload[7] & 0x03U);
        device->last_gyro_ms = HAL_GetTick();
        device->gyro_valid = true;
    }
}

void BNO080_Create(BNO080_t *device,
                   I2C_HandleTypeDef *i2c,
                   uint8_t address_7bit)
{
    if (device == NULL)
    {
        return;
    }

    memset(device, 0, sizeof(*device));
    device->i2c = i2c;
    device->address_7bit = address_7bit;
}

BNO080_Status_t BNO080_SoftReset(BNO080_t *device)
{
    const uint8_t payload[] = {1U};

    return BNO080_SendPacket(device, BNO080_CHANNEL_EXECUTABLE, payload, sizeof(payload));
}

BNO080_Status_t BNO080_RequestProductId(BNO080_t *device)
{
    const uint8_t payload[] = {BNO080_REPORT_PRODUCT_ID_REQUEST, 0U};

    if (device != NULL)
    {
        device->product_id_received = false;
    }
    return BNO080_SendPacket(device, BNO080_CHANNEL_CONTROL, payload, sizeof(payload));
}

BNO080_Status_t BNO080_EnableFeature(BNO080_t *device,
                                      uint8_t report_id,
                                      uint32_t interval_us)
{
    uint8_t payload[17] = {0};

    payload[0] = BNO080_REPORT_SET_FEATURE;
    payload[1] = report_id;
    payload[5] = (uint8_t)(interval_us & 0xFFUL);
    payload[6] = (uint8_t)((interval_us >> 8) & 0xFFUL);
    payload[7] = (uint8_t)((interval_us >> 16) & 0xFFUL);
    payload[8] = (uint8_t)((interval_us >> 24) & 0xFFUL);

    return BNO080_SendPacket(device, BNO080_CHANNEL_CONTROL, payload, sizeof(payload));
}

BNO080_Status_t BNO080_ReadAndProcess(BNO080_t *device)
{
    uint8_t header[4];
    uint8_t payload[BNO080_MAX_PAYLOAD];
    uint8_t read_frame[BNO080_I2C_READ_CHUNK + 4U];
    uint16_t total_length;
    uint16_t payload_length;
    uint16_t bytes_remaining;
    uint16_t read_length;
    uint16_t stored_length;
    uint8_t channel;

    if (device == NULL || device->i2c == NULL)
    {
        return BNO080_STATUS_ARGUMENT;
    }

    if (HAL_I2C_Master_Receive(device->i2c,
                               (uint16_t)(device->address_7bit << 1),
                               header,
                               sizeof(header),
                               BNO080_I2C_TIMEOUT_MS) != HAL_OK)
    {
        ++device->i2c_error_count;
        return BNO080_STATUS_I2C;
    }

    memcpy(device->last_header, header, sizeof(header));
    total_length = (uint16_t)header[0] | ((uint16_t)header[1] << 8);
    total_length &= 0x7FFFU;
    /* An idle BNO080 I2C read can return a released-high header. */
    if (header[0] == 0xFFU && header[1] == 0xFFU &&
        header[2] == 0xFFU && header[3] == 0xFFU)
    {
        return BNO080_STATUS_NO_DATA;
    }
    if (total_length == 0U)
    {
        return BNO080_STATUS_NO_DATA;
    }
    if (total_length < 4U || total_length > BNO080_MAX_PACKET_LENGTH)
    {
        ++device->packet_error_count;
        return BNO080_STATUS_PACKET;
    }

    payload_length = total_length - 4U;
    bytes_remaining = payload_length;
    stored_length = 0U;
    while (bytes_remaining != 0U)
    {
        read_length = (bytes_remaining > BNO080_I2C_READ_CHUNK) ?
                      BNO080_I2C_READ_CHUNK : bytes_remaining;
        if (HAL_I2C_Master_Receive(device->i2c,
                                   (uint16_t)(device->address_7bit << 1),
                                   read_frame,
                                   (uint16_t)(read_length + 4U),
                                   BNO080_I2C_TIMEOUT_MS) != HAL_OK)
        {
            ++device->i2c_error_count;
            return BNO080_STATUS_I2C;
        }

        if (stored_length < BNO080_MAX_PAYLOAD)
        {
            uint16_t copy_length = read_length;
            if ((uint16_t)(stored_length + copy_length) > BNO080_MAX_PAYLOAD)
            {
                copy_length = (uint16_t)(BNO080_MAX_PAYLOAD - stored_length);
            }
            memcpy(&payload[stored_length], &read_frame[4], copy_length);
            stored_length += copy_length;
        }
        bytes_remaining -= read_length;
    }

    channel = header[2];
    device->last_packet_length = total_length;
    device->last_channel = channel;
    device->last_sequence = header[3];
    device->last_payload_byte0 = (stored_length >= 1U) ? payload[0] : 0U;
    device->last_payload_byte1 = (stored_length >= 2U) ? payload[1] : 0U;

    /* Large boot advertisements are valid but intentionally not decoded. */
    if (payload_length <= BNO080_MAX_PAYLOAD)
    {
        BNO080_ProcessReport(device, channel, payload, payload_length);
    }
    return BNO080_STATUS_OK;
}

bool BNO080_RotationFresh(const BNO080_t *device, uint32_t max_age_ms)
{
    return device != NULL && device->rotation_valid &&
           (uint32_t)(HAL_GetTick() - device->last_rotation_ms) <= max_age_ms;
}

bool BNO080_GyroFresh(const BNO080_t *device, uint32_t max_age_ms)
{
    return device != NULL && device->gyro_valid &&
           (uint32_t)(HAL_GetTick() - device->last_gyro_ms) <= max_age_ms;
}
