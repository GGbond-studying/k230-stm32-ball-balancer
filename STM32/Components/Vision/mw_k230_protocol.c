#include "mw_k230_protocol.h"

#include <stdbool.h>
#include <string.h>

static bool MwK230Protocol_ParseUnsigned(const char *text, uint32_t maximum, uint32_t *value)
{
    uint32_t parsed = 0U;
    uint8_t digit;

    if (text == 0 || value == 0 || *text == '\0')
    {
        return false;
    }
    while (*text != '\0')
    {
        if (*text < '0' || *text > '9')
        {
            return false;
        }
        digit = (uint8_t)(*text - '0');
        if (parsed > (maximum - digit) / 10U)
        {
            return false;
        }
        parsed = parsed * 10U + digit;
        ++text;
    }
    *value = parsed;
    return true;
}

static bool MwK230Protocol_ParseSigned(const char *text, int32_t *value)
{
    bool negative = false;
    uint32_t maximum;
    uint32_t magnitude;

    if (text == 0 || value == 0 || *text == '\0')
    {
        return false;
    }
    if (*text == '-')
    {
        negative = true;
        ++text;
    }
    else if (*text == '+')
    {
        ++text;
    }
    maximum = negative ? 2147483648UL : 2147483647UL;
    if (!MwK230Protocol_ParseUnsigned(text, maximum, &magnitude))
    {
        return false;
    }
    if (negative)
    {
        *value = (magnitude == 2147483648UL) ? (-2147483647L - 1L) : -(int32_t)magnitude;
    }
    else
    {
        *value = (int32_t)magnitude;
    }
    return true;
}

static bool MwK230Protocol_ParseSignedSaturated(const char *text,
                                                int32_t min_value,
                                                int32_t max_value,
                                                int32_t *value)
{
    bool negative = false;
    uint32_t limit;
    uint32_t parsed = 0U;
    bool saturated = false;

    if (text == 0 || value == 0 || *text == '\0')
    {
        return false;
    }
    if (*text == '-')
    {
        negative = true;
        ++text;
    }
    else if (*text == '+')
    {
        ++text;
    }
    if (*text == '\0')
    {
        return false;
    }
    limit = negative ? (uint32_t)(-min_value) : (uint32_t)max_value;
    while (*text != '\0')
    {
        uint8_t digit;

        if (*text < '0' || *text > '9')
        {
            return false;
        }
        digit = (uint8_t)(*text - '0');
        if (!saturated)
        {
            if (parsed > (limit - digit) / 10U)
            {
                parsed = limit;
                saturated = true;
            }
            else
            {
                parsed = parsed * 10U + digit;
            }
        }
        ++text;
    }
    if (negative)
    {
        *value = saturated ? min_value : -(int32_t)parsed;
    }
    else
    {
        *value = saturated ? max_value : (int32_t)parsed;
    }
    return true;
}

static bool MwK230Protocol_ParseHexUpper(uint8_t text, uint8_t *value)
{
    if (text >= '0' && text <= '9')
    {
        *value = (uint8_t)(text - '0');
        return true;
    }
    if (text >= 'A' && text <= 'F')
    {
        *value = (uint8_t)(text - 'A' + 10U);
        return true;
    }
    return false;
}

MwK230Protocol_Result_t MwK230Protocol_ParseLine(const uint8_t *line,
                                                  uint16_t length,
                                                  MwK230Protocol_Frame_t *frame)
{
    char body[MW_K230_PROTOCOL_MAX_LINE_LENGTH];
    char *fields[9];
    char *cursor;
    uint16_t index;
    uint16_t star_index = 0U;
    uint8_t star_count = 0U;
    uint8_t checksum = 0U;
    uint8_t high;
    uint8_t low;
    uint8_t field_count = 0U;
    uint32_t value;

    if (line == 0 || frame == 0 || length < 12U || length > MW_K230_PROTOCOL_MAX_LINE_LENGTH ||
        line[0] != '$' || line[length - 2U] != '\r' || line[length - 1U] != '\n')
    {
        return MW_K230_PROTOCOL_ERR_LENGTH;
    }
    for (index = 1U; index < (length - 2U); ++index)
    {
        if (line[index] == '*')
        {
            star_index = index;
            ++star_count;
        }
    }
    if (star_count != 1U || star_index < 4U || star_index + 3U != length - 2U ||
        !MwK230Protocol_ParseHexUpper(line[star_index + 1U], &high) ||
        !MwK230Protocol_ParseHexUpper(line[star_index + 2U], &low))
    {
        return MW_K230_PROTOCOL_ERR_FORMAT;
    }
    for (index = 1U; index < star_index; ++index)
    {
        checksum ^= line[index];
    }
    if (checksum != (uint8_t)((high << 4U) | low))
    {
        return MW_K230_PROTOCOL_ERR_CHECKSUM;
    }

    (void)memcpy(body, &line[1], star_index - 1U);
    body[star_index - 1U] = '\0';
    cursor = body;
    while (cursor != 0 && field_count < 9U)
    {
        fields[field_count++] = cursor;
        cursor = strchr(cursor, ',');
        if (cursor != 0)
        {
            *cursor = '\0';
            ++cursor;
        }
    }
    if (cursor != 0 || field_count != 9U || strcmp(fields[0], "KB") != 0)
    {
        return MW_K230_PROTOCOL_ERR_FIELD;
    }
    if (!MwK230Protocol_ParseUnsigned(fields[1], 0xFFFFFFFFUL, &value))
    {
        return MW_K230_PROTOCOL_ERR_FIELD;
    }
    frame->sequence = value;
    if (!MwK230Protocol_ParseUnsigned(fields[2], 0xFFFFFFFFUL, &frame->capture_tick_ms) ||
        !MwK230Protocol_ParseUnsigned(fields[3], 1U, &value))
    {
        return MW_K230_PROTOCOL_ERR_FIELD;
    }
    frame->valid = (uint8_t)value;
    if (!MwK230Protocol_ParseSigned(fields[4], &frame->x_raw_dmm) ||
        !MwK230Protocol_ParseSignedSaturated(fields[5], -50000L, 50000L, &frame->x_est_dmm) ||
        !MwK230Protocol_ParseSignedSaturated(fields[6], -50000L, 50000L, &frame->velocity_mm_s) ||
        !MwK230Protocol_ParseUnsigned(fields[7], 100U, &value))
    {
        return MW_K230_PROTOCOL_ERR_FIELD;
    }
    frame->confidence = (uint8_t)value;
    if (!MwK230Protocol_ParseUnsigned(fields[8], 0xFFFFFFFFUL, &frame->age_ms))
    {
        return MW_K230_PROTOCOL_ERR_FIELD;
    }
    return MW_K230_PROTOCOL_OK;
}

const char *MwK230Protocol_ResultText(MwK230Protocol_Result_t result)
{
    switch (result)
    {
    case MW_K230_PROTOCOL_OK:           return "OK";
    case MW_K230_PROTOCOL_ERR_LENGTH:   return "LENGTH";
    case MW_K230_PROTOCOL_ERR_FORMAT:   return "FORMAT";
    case MW_K230_PROTOCOL_ERR_CHECKSUM: return "CHECKSUM";
    case MW_K230_PROTOCOL_ERR_FIELD:    return "FIELD";
    default:                            return "UNKNOWN";
    }
}
