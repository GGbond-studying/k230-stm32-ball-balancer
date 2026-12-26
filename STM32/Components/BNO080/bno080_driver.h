#ifndef __BNO080_DRIVER_H__
#define __BNO080_DRIVER_H__

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* BNO080 host I2C addresses; SA0 low selects 0x4A, high selects 0x4B. */
#define BNO080_I2C_ADDRESS_SA0_LOW       0x4AU
#define BNO080_I2C_ADDRESS_SA0_HIGH      0x4BU

#define BNO080_CHANNEL_EXECUTABLE        1U
#define BNO080_CHANNEL_CONTROL           2U
#define BNO080_CHANNEL_REPORTS           3U
#define BNO080_CHANNEL_WAKE_REPORTS      4U

#define BNO080_REPORT_PRODUCT_ID_REQUEST 0xF9U
#define BNO080_REPORT_PRODUCT_ID_RESPONSE 0xF8U
#define BNO080_REPORT_BASE_TIMESTAMP     0xFBU
#define BNO080_REPORT_SET_FEATURE        0xFDU

#define BNO080_REPORT_GYROSCOPE          0x02U
#define BNO080_REPORT_ROTATION_VECTOR    0x05U
#define BNO080_REPORT_GAME_ROTATION      0x08U

typedef enum
{
    BNO080_STATUS_OK = 0,
    BNO080_STATUS_NO_DATA,
    BNO080_STATUS_ARGUMENT,
    BNO080_STATUS_I2C,
    BNO080_STATUS_PACKET
} BNO080_Status_t;

typedef struct
{
    I2C_HandleTypeDef *i2c;
    uint8_t address_7bit;
    uint8_t sequence[6];
    float yaw_deg;
    float gyro_z_deg_s;
    uint8_t rotation_accuracy;
    uint8_t gyro_accuracy;
    uint32_t last_rotation_ms;
    uint32_t last_gyro_ms;
    uint32_t i2c_error_count;
    uint32_t packet_error_count;
    uint16_t last_packet_length;
    uint8_t last_header[4];
    uint8_t last_channel;
    uint8_t last_sequence;
    uint8_t last_payload_byte0;
    uint8_t last_payload_byte1;
    bool product_id_received;
    bool rotation_valid;
    bool gyro_valid;
} BNO080_t;

void BNO080_Create(BNO080_t *device,
                   I2C_HandleTypeDef *i2c,
                   uint8_t address_7bit);
BNO080_Status_t BNO080_SoftReset(BNO080_t *device);
BNO080_Status_t BNO080_RequestProductId(BNO080_t *device);
BNO080_Status_t BNO080_EnableFeature(BNO080_t *device,
                                      uint8_t report_id,
                                      uint32_t interval_us);
BNO080_Status_t BNO080_ReadAndProcess(BNO080_t *device);
bool BNO080_RotationFresh(const BNO080_t *device, uint32_t max_age_ms);
bool BNO080_GyroFresh(const BNO080_t *device, uint32_t max_age_ms);

#endif
