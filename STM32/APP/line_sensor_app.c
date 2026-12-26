#include "line_sensor_app.h"
#include "speed_console.h"

#define LINE_SENSOR_CHANNELS              8U
#define LINE_SENSOR_HALF_BIT_DELAY_LOOPS  500U

static uint8_t line_sensor_raw_bitmap;
static uint32_t line_sensor_frame_count;
static bool line_sensor_valid;

/*
 * The MSPM0 reference firmware reports a white channel as logic 1.  Keep this
 * runtime-selectable until the installed sensor is checked over black/white.
 */
static bool line_sensor_black_is_one;

static void LineSensor_HalfBitDelay(void)
{
    volatile uint32_t loop;

    for (loop = 0U; loop < LINE_SENSOR_HALF_BIT_DELAY_LOOPS; ++loop)
    {
        __NOP();
    }
}

static uint8_t LineSensor_ClockAndRead(void)
{
    uint8_t bit;

    HAL_GPIO_WritePin(GRAY_CLK_GPIO_Port, GRAY_CLK_Pin, GPIO_PIN_SET);
    LineSensor_HalfBitDelay();
    bit = (HAL_GPIO_ReadPin(GRAY_DAT_GPIO_Port, GRAY_DAT_Pin) == GPIO_PIN_SET) ? 1U : 0U;
    HAL_GPIO_WritePin(GRAY_CLK_GPIO_Port, GRAY_CLK_Pin, GPIO_PIN_RESET);
    LineSensor_HalfBitDelay();

    return bit;
}

static uint8_t LineSensor_ReadFrame(void)
{
    uint8_t bit_index;
    uint8_t bitmap = 0U;

    for (bit_index = 0U; bit_index < LINE_SENSOR_CHANNELS; ++bit_index)
    {
        if (LineSensor_ClockAndRead() != 0U)
        {
            bitmap |= (uint8_t)(1U << bit_index);
        }
    }

    return bitmap;
}

static uint8_t LineSensor_CountBits(uint8_t value)
{
    uint8_t count = 0U;

    while (value != 0U)
    {
        count += (uint8_t)(value & 1U);
        value >>= 1U;
    }
    return count;
}

void LineSensor_Init(void)
{
    line_sensor_raw_bitmap = 0U;
    line_sensor_frame_count = 0U;
    line_sensor_valid = false;
    line_sensor_black_is_one = false;

    HAL_GPIO_WritePin(GRAY_CLK_GPIO_Port, GRAY_CLK_Pin, GPIO_PIN_RESET);

    /* The MSPM0 serial example starts at channel index -1; discard its sync bit. */
    (void)LineSensor_ClockAndRead();
}

void LineSensor_Task(void)
{
    line_sensor_raw_bitmap = LineSensor_ReadFrame();
    ++line_sensor_frame_count;
    line_sensor_valid = true;
}

bool LineSensor_IsValid(void)
{
    return line_sensor_valid;
}

uint8_t LineSensor_GetRawBitmap(void)
{
    return line_sensor_raw_bitmap;
}

uint8_t LineSensor_GetBlackBitmap(void)
{
    return line_sensor_black_is_one ? line_sensor_raw_bitmap
                                    : (uint8_t)(~line_sensor_raw_bitmap);
}

uint8_t LineSensor_GetBlackCount(void)
{
    return LineSensor_CountBits(LineSensor_GetBlackBitmap());
}

void LineSensor_SetBlackIsOne(bool black_is_one)
{
    line_sensor_black_is_one = black_is_one;
}

bool LineSensor_BlackIsOne(void)
{
    return line_sensor_black_is_one;
}

void LineSensor_SendStatus(void)
{
    SpeedConsole_Printf("@GRAY,RAW=0x%02X,BLACK=0x%02X,N=%u,INV=%u,VALID=%u,F=%lu\r\n",
                        line_sensor_raw_bitmap,
                        LineSensor_GetBlackBitmap(),
                        LineSensor_GetBlackCount(),
                        line_sensor_black_is_one ? 1U : 0U,
                        line_sensor_valid ? 1U : 0U,
                        (unsigned long)line_sensor_frame_count);
}
