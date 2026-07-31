#include "vision_protocol.h"


static uint16_t read_u16_le(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}


static int16_t read_i16_le(const uint8_t *data)
{
    return (int16_t)read_u16_le(data);
}


static void write_u16_le(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value & 0xFFu);
    data[1] = (uint8_t)((value >> 8) & 0xFFu);
}


uint16_t vision_crc16_ccitt(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFu;
    size_t index;
    uint8_t bit;

    for (index = 0u; index < length; ++index) {
        crc ^= (uint16_t)data[index] << 8;
        for (bit = 0u; bit < 8u; ++bit) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}


void vision_parser_init(vision_parser_t *parser)
{
    parser->count = 0u;
    parser->setpoint_request_ready = false;
    parser->setpoint_request_sequence = 0u;
    parser->requested_setpoint_x10_mm = 0;
}


static void parser_resync(vision_parser_t *parser)
{
    uint8_t index;
    for (index = 1u; index + 1u < parser->count; ++index) {
        if (parser->buffer[index] == VISION_SOF0 &&
            parser->buffer[index + 1u] == VISION_SOF1) {
            uint8_t remaining = (uint8_t)(parser->count - index);
            uint8_t target;
            for (target = 0u; target < remaining; ++target) {
                parser->buffer[target] = parser->buffer[index + target];
            }
            parser->count = remaining;
            return;
        }
    }
    if (parser->count > 0u &&
        parser->buffer[parser->count - 1u] == VISION_SOF0) {
        parser->buffer[0] = VISION_SOF0;
        parser->count = 1u;
    } else {
        parser->count = 0u;
    }
}


bool vision_parser_push_byte(
    vision_parser_t *parser,
    uint8_t byte,
    vision_result_t *result
)
{
    uint8_t expected_size;
    uint16_t received_crc;
    uint16_t calculated_crc;

    if (parser->count == 0u) {
        if (byte == VISION_SOF0) {
            parser->buffer[0] = byte;
            parser->count = 1u;
        }
        return false;
    }
    if (parser->count == 1u) {
        if (byte == VISION_SOF1) {
            parser->buffer[1] = byte;
            parser->count = 2u;
        } else if (byte != VISION_SOF0) {
            parser->count = 0u;
        }
        return false;
    }

    parser->buffer[parser->count++] = byte;
    if (parser->count < 4u) {
        return false;
    }
    if (parser->buffer[2] != VISION_VERSION) {
        parser_resync(parser);
        return false;
    }
    if (parser->buffer[3] == VISION_TYPE_RESULT) {
        expected_size = VISION_RESULT_FRAME_SIZE;
    } else if (parser->buffer[3] == VISION_TYPE_SETPOINT_REQUEST) {
        expected_size = VISION_SETPOINT_REQUEST_SIZE;
    } else {
        parser_resync(parser);
        return false;
    }
    if (parser->count < expected_size) {
        return false;
    }

    received_crc = read_u16_le(&parser->buffer[expected_size - 2u]);
    calculated_crc = vision_crc16_ccitt(
        parser->buffer,
        expected_size - 2u
    );
    if (received_crc != calculated_crc) {
        parser_resync(parser);
        return false;
    }

    if (parser->buffer[3] == VISION_TYPE_SETPOINT_REQUEST) {
        parser->setpoint_request_sequence = read_u16_le(&parser->buffer[4]);
        parser->requested_setpoint_x10_mm = read_i16_le(&parser->buffer[6]);
        parser->setpoint_request_ready = true;
        parser->count = 0u;
        return false;
    }

    result->sequence = read_u16_le(&parser->buffer[4]);
    result->flags = parser->buffer[6];
    result->position_x10_mm = read_i16_le(&parser->buffer[7]);
    result->error_x10_mm = read_i16_le(&parser->buffer[9]);
    result->velocity_x10_mm_s = read_i16_le(&parser->buffer[11]);
    result->confidence_percent = parser->buffer[13];
    result->fps_x10 = read_u16_le(&parser->buffer[14]);
    parser->count = 0u;
    return true;
}

bool vision_parser_take_setpoint_request(
    vision_parser_t *parser,
    uint16_t *sequence,
    int16_t *setpoint_x10_mm
)
{
    if (parser == NULL || !parser->setpoint_request_ready) {
        return false;
    }
    if (sequence != NULL) {
        *sequence = parser->setpoint_request_sequence;
    }
    if (setpoint_x10_mm != NULL) {
        *setpoint_x10_mm = parser->requested_setpoint_x10_mm;
    }
    parser->setpoint_request_ready = false;
    return true;
}


size_t vision_build_setpoint_frame(
    uint16_t sequence,
    int16_t setpoint_x10_mm,
    uint8_t output[VISION_SETPOINT_SIZE]
)
{
    uint16_t crc;
    output[0] = VISION_SOF0;
    output[1] = VISION_SOF1;
    output[2] = VISION_VERSION;
    output[3] = VISION_TYPE_SETPOINT;
    write_u16_le(&output[4], sequence);
    write_u16_le(&output[6], (uint16_t)setpoint_x10_mm);
    crc = vision_crc16_ccitt(output, VISION_SETPOINT_SIZE - 2u);
    write_u16_le(&output[8], crc);
    return VISION_SETPOINT_SIZE;
}

size_t vision_build_setpoint_request_frame(
    uint16_t sequence,
    int16_t setpoint_x10_mm,
    uint8_t output[VISION_SETPOINT_REQUEST_SIZE]
)
{
    uint16_t crc;
    output[0] = VISION_SOF0;
    output[1] = VISION_SOF1;
    output[2] = VISION_VERSION;
    output[3] = VISION_TYPE_SETPOINT_REQUEST;
    write_u16_le(&output[4], sequence);
    write_u16_le(&output[6], (uint16_t)setpoint_x10_mm);
    crc = vision_crc16_ccitt(output, VISION_SETPOINT_REQUEST_SIZE - 2u);
    write_u16_le(&output[8], crc);
    return VISION_SETPOINT_REQUEST_SIZE;
}
