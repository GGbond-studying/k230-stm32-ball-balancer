#include "ssd1306_async.h"

#include "i2c.h"
#include <string.h>

#define SSD1306_WIDTH                 128U
#define SSD1306_PAGES                   8U
#define SSD1306_I2C_TIMEOUT_MS          1U
#define SSD1306_PROBE_PERIOD_MS      1000U

typedef enum
{
    SSD1306_STATE_OFFLINE = 0,
    SSD1306_STATE_INIT_COMMAND,
    SSD1306_STATE_INIT_WAIT,
    SSD1306_STATE_READY,
    SSD1306_STATE_PAGE_COMMAND,
    SSD1306_STATE_PAGE_COMMAND_WAIT,
    SSD1306_STATE_PAGE_DATA,
    SSD1306_STATE_PAGE_DATA_WAIT
} SSD1306_State_t;

static const uint8_t ssd1306_addresses[] = {0x3CU, 0x3DU};
static const uint8_t ssd1306_init_sequence[] = {
    0x00U, 0xAEU, 0x20U, 0x02U, 0x40U, 0x81U, 0xCFU, 0xA1U,
    0xC8U, 0xA6U, 0xA8U, 0x3FU, 0xD3U, 0x00U, 0xD5U, 0x80U,
    0xD9U, 0xF1U, 0xDAU, 0x12U, 0xDBU, 0x40U, 0x8DU, 0x14U,
    0xA4U, 0xAFU
};

/* Compact 5x7 glyphs: digits, upper-case English, and display punctuation. */
static const uint8_t glyph_space[5] = {0, 0, 0, 0, 0};
static const uint8_t glyph_unknown[5] = {0x02, 0x01, 0x59, 0x09, 0x06};
static const uint8_t glyph_digits[10][5] = {
    {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},
    {0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},
    {0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E}
};
static const uint8_t glyph_letters[26][5] = {
    {0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},
    {0x3E,0x41,0x41,0x41,0x22},{0x7F,0x41,0x41,0x22,0x1C},
    {0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},
    {0x3E,0x41,0x49,0x49,0x7A},{0x7F,0x08,0x08,0x08,0x7F},
    {0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},
    {0x7F,0x08,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},
    {0x3E,0x41,0x41,0x41,0x3E},{0x7F,0x09,0x09,0x09,0x06},
    {0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31},{0x01,0x01,0x7F,0x01,0x01},
    {0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},
    {0x7F,0x20,0x18,0x20,0x7F},{0x63,0x14,0x08,0x14,0x63},
    {0x03,0x04,0x78,0x04,0x03},{0x61,0x51,0x49,0x45,0x43}
};
static const uint8_t glyph_colon[5] = {0x00,0x36,0x36,0x00,0x00};
static const uint8_t glyph_dot[5] = {0x00,0x60,0x60,0x00,0x00};
static const uint8_t glyph_slash[5] = {0x20,0x10,0x08,0x04,0x02};
static const uint8_t glyph_minus[5] = {0x08,0x08,0x08,0x08,0x08};

static uint8_t ssd1306_framebuffer[SSD1306_WIDTH * SSD1306_PAGES];
static uint8_t ssd1306_tx_buffer[SSD1306_WIDTH + 1U];
static SSD1306_State_t ssd1306_state;
static uint8_t ssd1306_address;
static uint8_t ssd1306_page;
static uint32_t ssd1306_last_probe_ms;
static bool ssd1306_refresh_pending;

static const uint8_t *SSD1306_Glyph(char character)
{
    if (character >= '0' && character <= '9')
    {
        return glyph_digits[(uint8_t)(character - '0')];
    }
    if (character >= 'A' && character <= 'Z')
    {
        return glyph_letters[(uint8_t)(character - 'A')];
    }
    if (character == ' ')
    {
        return glyph_space;
    }
    if (character == ':')
    {
        return glyph_colon;
    }
    if (character == '.')
    {
        return glyph_dot;
    }
    if (character == '/')
    {
        return glyph_slash;
    }
    if (character == '-')
    {
        return glyph_minus;
    }
    return glyph_unknown;
}

static void SSD1306_SetPixel(uint8_t x, uint8_t y)
{
    if (x < SSD1306_WIDTH && y < (SSD1306_PAGES * 8U))
    {
        ssd1306_framebuffer[(uint16_t)(y / 8U) * SSD1306_WIDTH + x] |=
            (uint8_t)(1U << (y % 8U));
    }
}

static bool SSD1306_StartTransmit(const uint8_t *buffer, uint16_t length)
{
    return HAL_I2C_Master_Transmit_IT(&hi2c1,
                                      (uint16_t)(ssd1306_address << 1U),
                                      (uint8_t *)buffer,
                                      length) == HAL_OK;
}

static void SSD1306_SetOffline(void)
{
    ssd1306_state = SSD1306_STATE_OFFLINE;
    ssd1306_address = 0U;
    ssd1306_page = 0U;
}

void SSD1306_Init(void)
{
    memset(ssd1306_framebuffer, 0, sizeof(ssd1306_framebuffer));
    ssd1306_state = SSD1306_STATE_OFFLINE;
    ssd1306_address = 0U;
    ssd1306_page = 0U;
    ssd1306_last_probe_ms = 0U;
    ssd1306_refresh_pending = true;
}

void SSD1306_Task(void)
{
    uint8_t index;
    uint32_t now_ms = HAL_GetTick();

    if (ssd1306_state == SSD1306_STATE_OFFLINE)
    {
        if ((uint32_t)(now_ms - ssd1306_last_probe_ms) < SSD1306_PROBE_PERIOD_MS)
        {
            return;
        }
        ssd1306_last_probe_ms = now_ms;
        for (index = 0U; index < (uint8_t)(sizeof(ssd1306_addresses)); ++index)
        {
            if (HAL_I2C_IsDeviceReady(&hi2c1,
                                      (uint16_t)(ssd1306_addresses[index] << 1U),
                                      1U, SSD1306_I2C_TIMEOUT_MS) == HAL_OK)
            {
                ssd1306_address = ssd1306_addresses[index];
                ssd1306_state = SSD1306_STATE_INIT_COMMAND;
                break;
            }
        }
        return;
    }

    if (ssd1306_state == SSD1306_STATE_INIT_COMMAND)
    {
        if (SSD1306_StartTransmit(ssd1306_init_sequence,
                                  (uint16_t)sizeof(ssd1306_init_sequence)))
        {
            ssd1306_state = SSD1306_STATE_INIT_WAIT;
        }
        else
        {
            SSD1306_SetOffline();
        }
        return;
    }

    if (ssd1306_state == SSD1306_STATE_READY && ssd1306_refresh_pending)
    {
        ssd1306_refresh_pending = false;
        ssd1306_page = 0U;
        ssd1306_state = SSD1306_STATE_PAGE_COMMAND;
    }

    if (ssd1306_state == SSD1306_STATE_PAGE_COMMAND)
    {
        ssd1306_tx_buffer[0] = 0x00U;
        ssd1306_tx_buffer[1] = (uint8_t)(0xB0U | ssd1306_page);
        ssd1306_tx_buffer[2] = 0x00U;
        ssd1306_tx_buffer[3] = 0x10U;
        if (SSD1306_StartTransmit(ssd1306_tx_buffer, 4U))
        {
            ssd1306_state = SSD1306_STATE_PAGE_COMMAND_WAIT;
        }
        else
        {
            SSD1306_SetOffline();
        }
        return;
    }

    if (ssd1306_state == SSD1306_STATE_PAGE_DATA)
    {
        ssd1306_tx_buffer[0] = 0x40U;
        memcpy(&ssd1306_tx_buffer[1],
               &ssd1306_framebuffer[(uint16_t)ssd1306_page * SSD1306_WIDTH],
               SSD1306_WIDTH);
        if (SSD1306_StartTransmit(ssd1306_tx_buffer, SSD1306_WIDTH + 1U))
        {
            ssd1306_state = SSD1306_STATE_PAGE_DATA_WAIT;
        }
        else
        {
            SSD1306_SetOffline();
        }
    }
}

bool SSD1306_IsOnline(void)
{
    return ssd1306_state != SSD1306_STATE_OFFLINE;
}

uint8_t SSD1306_Address(void)
{
    return ssd1306_address;
}

void SSD1306_Clear(void)
{
    memset(ssd1306_framebuffer, 0, sizeof(ssd1306_framebuffer));
}

void SSD1306_DrawString(uint8_t page, uint8_t column, const char *text)
{
    const uint8_t *glyph;
    uint8_t glyph_column;

    if (page >= SSD1306_PAGES || text == NULL)
    {
        return;
    }

    while (*text != '\0' && column < SSD1306_WIDTH)
    {
        glyph = SSD1306_Glyph(*text++);
        for (glyph_column = 0U; glyph_column < 5U && column < SSD1306_WIDTH; ++glyph_column)
        {
            ssd1306_framebuffer[(uint16_t)page * SSD1306_WIDTH + column++] = glyph[glyph_column];
        }
        if (column < SSD1306_WIDTH)
        {
            ssd1306_framebuffer[(uint16_t)page * SSD1306_WIDTH + column++] = 0U;
        }
    }
}

void SSD1306_DrawStringScaled(uint8_t x, uint8_t y, const char *text, uint8_t scale)
{
    const uint8_t *glyph;
    uint8_t glyph_column;
    uint8_t glyph_row;
    uint8_t dx;
    uint8_t dy;

    if (text == NULL || scale == 0U)
    {
        return;
    }

    while (*text != '\0' && x < SSD1306_WIDTH)
    {
        glyph = SSD1306_Glyph(*text++);
        for (glyph_column = 0U; glyph_column < 5U; ++glyph_column)
        {
            for (glyph_row = 0U; glyph_row < 7U; ++glyph_row)
            {
                if ((glyph[glyph_column] & (uint8_t)(1U << glyph_row)) == 0U)
                {
                    continue;
                }
                for (dx = 0U; dx < scale; ++dx)
                {
                    for (dy = 0U; dy < scale; ++dy)
                    {
                        SSD1306_SetPixel((uint8_t)(x + glyph_column * scale + dx),
                                         (uint8_t)(y + glyph_row * scale + dy));
                    }
                }
            }
        }
        x = (uint8_t)(x + 6U * scale);
    }
}

void SSD1306_RequestRefresh(void)
{
    ssd1306_refresh_pending = true;
}

void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c != &hi2c1)
    {
        return;
    }

    if (ssd1306_state == SSD1306_STATE_INIT_WAIT)
    {
        ssd1306_state = SSD1306_STATE_READY;
    }
    else if (ssd1306_state == SSD1306_STATE_PAGE_COMMAND_WAIT)
    {
        ssd1306_state = SSD1306_STATE_PAGE_DATA;
    }
    else if (ssd1306_state == SSD1306_STATE_PAGE_DATA_WAIT)
    {
        ++ssd1306_page;
        ssd1306_state = (ssd1306_page >= SSD1306_PAGES) ?
                        SSD1306_STATE_READY : SSD1306_STATE_PAGE_COMMAND;
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == &hi2c1)
    {
        SSD1306_SetOffline();
    }
}
