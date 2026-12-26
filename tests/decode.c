#include "mw_k230_protocol.h"
#include <inttypes.h>
#include <stdio.h>

int main(void)
{
    uint8_t packet[MW_K230_PROTOCOL_MAX_LINE_LENGTH];
    size_t len = fread(packet, 1, sizeof packet, stdin);
    MwK230Protocol_Frame_t frame = {0};
    MwK230Protocol_Result_t status = MwK230Protocol_ParseLine(packet, (uint16_t)len, &frame);
    if (status != MW_K230_PROTOCOL_OK) {
        puts(MwK230Protocol_ResultText(status));
        return 0;
    }
    printf("%" PRIu32 " %" PRIu32 " %u %" PRId32 " %" PRId32 " %" PRId32 " %u %" PRIu32 "\n",
           frame.sequence, frame.capture_tick_ms, (unsigned)frame.valid,
           frame.x_raw_dmm, frame.x_est_dmm, frame.velocity_mm_s,
           (unsigned)frame.confidence, frame.age_ms);
    return 0;
}
