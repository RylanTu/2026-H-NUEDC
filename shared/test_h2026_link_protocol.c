#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "h2026_link_protocol.h"

int main(void)
{
    uint8_t payload[H2026_MOTION_PAYLOAD_SIZE];
    uint8_t encoded[H2026_LINK_MAX_FRAME];
    uint16_t length;
    uint16_t index;
    h2026_link_parser_t parser;
    h2026_link_frame_t decoded;
    bool ready = false;

    memset(payload, 0, sizeof(payload));
    H2026_PutU32(&payload[0], 123456U);
    payload[4] = 6U;
    H2026_PutU16(&payload[6], H2026_MOTION_FLAG_ACTIVE);
    H2026_PutI16(&payload[12], -850);
    length = H2026_LinkEncode(H2026_LINK_TYPE_MOTION,
                             77U,
                             payload,
                             sizeof(payload),
                             encoded,
                             sizeof(encoded));
    assert(length == H2026_MOTION_PAYLOAD_SIZE + H2026_LINK_OVERHEAD);

    H2026_LinkParserInit(&parser);
    (void)H2026_LinkParserFeed(&parser, 0x00U, &decoded);
    (void)H2026_LinkParserFeed(&parser, H2026_LINK_SOF0, &decoded);
    for (index = 0U; index < length; ++index)
    {
        if (H2026_LinkParserFeed(&parser, encoded[index], &decoded))
        {
            ready = true;
        }
    }
    assert(ready);
    assert(decoded.type == H2026_LINK_TYPE_MOTION);
    assert(decoded.sequence == 77U);
    assert(decoded.payload[4] == 6U);
    assert(H2026_GetI16(&decoded.payload[12]) == -850);

    encoded[8] ^= 0x40U;
    ready = false;
    for (index = 0U; index < length; ++index)
    {
        if (H2026_LinkParserFeed(&parser, encoded[index], &decoded))
        {
            ready = true;
        }
    }
    assert(!ready);
    assert(parser.crc_errors == 1U);
    puts("H2026 link protocol tests passed");
    return 0;
}
