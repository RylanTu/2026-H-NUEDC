#include <assert.h>
#include <stdio.h>

#include "vision_protocol.h"

int main(void)
{
    vision_parser_t parser;
    vision_result_t result;
    uint8_t frame[VISION_SETPOINT_REQUEST_SIZE];
    uint16_t sequence = 0U;
    int16_t target = 0;
    size_t length;
    size_t index;

    vision_parser_init(&parser);
    length = vision_build_setpoint_request_frame(12U, -475, frame);
    assert(length == VISION_SETPOINT_REQUEST_SIZE);
    for (index = 0U; index < length; ++index)
    {
        assert(!vision_parser_push_byte(&parser, frame[index], &result));
    }
    assert(vision_parser_take_setpoint_request(&parser,
                                               &sequence,
                                               &target));
    assert(sequence == 12U);
    assert(target == -475);
    assert(!vision_parser_take_setpoint_request(&parser, 0, 0));
    puts("vision protocol tests passed");
    return 0;
}
