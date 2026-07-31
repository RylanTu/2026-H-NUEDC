#include "h2026_link_protocol.h"

#include <string.h>

uint16_t H2026_LinkCrc16(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    uint16_t index;
    uint8_t bit;

    for (index = 0U; index < length; ++index)
    {
        crc ^= (uint16_t)data[index] << 8;
        for (bit = 0U; bit < 8U; ++bit)
        {
            if ((crc & 0x8000U) != 0U)
            {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            }
            else
            {
                crc <<= 1;
            }
        }
    }
    return crc;
}

uint16_t H2026_LinkEncode(uint8_t type,
                         uint16_t sequence,
                         const uint8_t *payload,
                         uint8_t payload_length,
                         uint8_t *output,
                         uint16_t output_capacity)
{
    uint16_t frame_length;
    uint16_t crc;

    if ((output == 0) ||
        (payload_length > H2026_LINK_MAX_PAYLOAD) ||
        ((payload_length > 0U) && (payload == 0)))
    {
        return 0U;
    }

    frame_length = (uint16_t)payload_length + H2026_LINK_OVERHEAD;
    if (output_capacity < frame_length)
    {
        return 0U;
    }

    output[0] = H2026_LINK_SOF0;
    output[1] = H2026_LINK_SOF1;
    output[2] = H2026_LINK_VERSION;
    output[3] = type;
    output[4] = payload_length;
    H2026_PutU16(&output[5], sequence);
    if (payload_length > 0U)
    {
        memcpy(&output[7], payload, payload_length);
    }
    crc = H2026_LinkCrc16(output, (uint16_t)(7U + payload_length));
    H2026_PutU16(&output[7U + payload_length], crc);
    return frame_length;
}

void H2026_LinkParserInit(h2026_link_parser_t *parser)
{
    if (parser != 0)
    {
        memset(parser, 0, sizeof(*parser));
    }
}

static void H2026_LinkParserRestart(h2026_link_parser_t *parser, uint8_t byte)
{
    if (byte == H2026_LINK_SOF0)
    {
        parser->bytes[0] = byte;
        parser->length = 1U;
    }
    else
    {
        parser->length = 0U;
    }
}

bool H2026_LinkParserFeed(h2026_link_parser_t *parser,
                         uint8_t byte,
                         h2026_link_frame_t *frame)
{
    uint16_t expected_length;
    uint16_t expected_crc;
    uint16_t actual_crc;

    if ((parser == 0) || (frame == 0))
    {
        return false;
    }

    if (parser->length == 0U)
    {
        H2026_LinkParserRestart(parser, byte);
        return false;
    }

    if (parser->length == 1U)
    {
        if (byte != H2026_LINK_SOF1)
        {
            H2026_LinkParserRestart(parser, byte);
            return false;
        }
        parser->bytes[parser->length++] = byte;
        return false;
    }

    if (parser->length >= H2026_LINK_MAX_FRAME)
    {
        ++parser->format_errors;
        H2026_LinkParserRestart(parser, byte);
        return false;
    }
    parser->bytes[parser->length++] = byte;

    if ((parser->length == 3U) && (byte != H2026_LINK_VERSION))
    {
        ++parser->format_errors;
        H2026_LinkParserRestart(parser, byte);
        return false;
    }

    if (parser->length == 5U)
    {
        if (parser->bytes[4] > H2026_LINK_MAX_PAYLOAD)
        {
            ++parser->format_errors;
            H2026_LinkParserRestart(parser, byte);
        }
        return false;
    }

    if (parser->length < 7U)
    {
        return false;
    }

    expected_length = (uint16_t)parser->bytes[4] + H2026_LINK_OVERHEAD;
    if (parser->length < expected_length)
    {
        return false;
    }
    if (parser->length > expected_length)
    {
        ++parser->format_errors;
        H2026_LinkParserRestart(parser, byte);
        return false;
    }

    expected_crc = H2026_GetU16(&parser->bytes[expected_length - 2U]);
    actual_crc = H2026_LinkCrc16(parser->bytes,
                                (uint16_t)(expected_length - 2U));
    if (expected_crc != actual_crc)
    {
        ++parser->crc_errors;
        H2026_LinkParserRestart(parser, byte);
        return false;
    }

    frame->type = parser->bytes[3];
    frame->payload_length = parser->bytes[4];
    frame->sequence = H2026_GetU16(&parser->bytes[5]);
    if (frame->payload_length > 0U)
    {
        memcpy(frame->payload, &parser->bytes[7], frame->payload_length);
    }
    parser->length = 0U;
    ++parser->good_frames;
    return true;
}

void H2026_PutU16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)(value >> 8);
}

void H2026_PutI16(uint8_t *data, int16_t value)
{
    H2026_PutU16(data, (uint16_t)value);
}

void H2026_PutU32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)((value >> 8) & 0xFFU);
    data[2] = (uint8_t)((value >> 16) & 0xFFU);
    data[3] = (uint8_t)(value >> 24);
}

void H2026_PutF32(uint8_t *data, float value)
{
    union
    {
        float f;
        uint32_t u;
    } convert;

    convert.f = value;
    H2026_PutU32(data, convert.u);
}

uint16_t H2026_GetU16(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

int16_t H2026_GetI16(const uint8_t *data)
{
    return (int16_t)H2026_GetU16(data);
}

uint32_t H2026_GetU32(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) |
           ((uint32_t)data[3] << 24);
}

float H2026_GetF32(const uint8_t *data)
{
    union
    {
        float f;
        uint32_t u;
    } convert;

    convert.u = H2026_GetU32(data);
    return convert.f;
}
