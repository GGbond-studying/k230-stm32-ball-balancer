#ifndef MW_K230_PROTOCOL_H
#define MW_K230_PROTOCOL_H

/* L4 Middleware: pure K230 $KB ASCII frame validation and decoding. */

#include <stdint.h>

#define MW_K230_PROTOCOL_MAX_LINE_LENGTH 96U

typedef struct
{
    uint32_t sequence;
    uint32_t capture_tick_ms;
    uint8_t valid;
    int32_t x_raw_dmm;
    int32_t x_est_dmm;
    int32_t velocity_mm_s;
    uint8_t confidence;
    uint32_t age_ms;
} MwK230Protocol_Frame_t;

typedef enum
{
    MW_K230_PROTOCOL_OK = 0,
    MW_K230_PROTOCOL_ERR_LENGTH,
    MW_K230_PROTOCOL_ERR_FORMAT,
    MW_K230_PROTOCOL_ERR_CHECKSUM,
    MW_K230_PROTOCOL_ERR_FIELD
} MwK230Protocol_Result_t;

MwK230Protocol_Result_t MwK230Protocol_ParseLine(const uint8_t *line,
                                                  uint16_t length,
                                                  MwK230Protocol_Frame_t *frame);
const char *MwK230Protocol_ResultText(MwK230Protocol_Result_t result);

#endif
