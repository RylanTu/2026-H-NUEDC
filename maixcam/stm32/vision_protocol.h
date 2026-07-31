#ifndef VISION_PROTOCOL_H
#define VISION_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VISION_SOF0              0xAAu
#define VISION_SOF1              0x55u
#define VISION_VERSION           0x01u
#define VISION_TYPE_RESULT       0x01u
#define VISION_TYPE_SETPOINT     0x10u
#define VISION_TYPE_SETPOINT_REQUEST 0x11u
#define VISION_RESULT_FRAME_SIZE 18u
#define VISION_SETPOINT_SIZE     10u
#define VISION_SETPOINT_REQUEST_SIZE 10u

#define VISION_FLAG_VALID        (1u << 0)
#define VISION_FLAG_TRACKING     (1u << 1)
#define VISION_FLAG_MENU_OPEN    (1u << 2)
#define VISION_FLAG_RTSP_OK      (1u << 3)
#define VISION_FLAG_ISP_LOCKED   (1u << 4)
#define VISION_FLAG_CONFIG_DIRTY (1u << 5)

typedef struct {
    uint16_t sequence;
    uint8_t flags;
    int16_t position_x10_mm;
    int16_t error_x10_mm;
    int16_t velocity_x10_mm_s;
    uint8_t confidence_percent;
    uint16_t fps_x10;
} vision_result_t;

typedef struct {
    uint8_t buffer[VISION_RESULT_FRAME_SIZE];
    uint8_t count;
    bool setpoint_request_ready;
    uint16_t setpoint_request_sequence;
    int16_t requested_setpoint_x10_mm;
} vision_parser_t;

void vision_parser_init(vision_parser_t *parser);

bool vision_parser_push_byte(
    vision_parser_t *parser,
    uint8_t byte,
    vision_result_t *result
);

bool vision_parser_take_setpoint_request(
    vision_parser_t *parser,
    uint16_t *sequence,
    int16_t *setpoint_x10_mm
);

uint16_t vision_crc16_ccitt(const uint8_t *data, size_t length);

size_t vision_build_setpoint_frame(
    uint16_t sequence,
    int16_t setpoint_x10_mm,
    uint8_t output[VISION_SETPOINT_SIZE]
);

size_t vision_build_setpoint_request_frame(
    uint16_t sequence,
    int16_t setpoint_x10_mm,
    uint8_t output[VISION_SETPOINT_REQUEST_SIZE]
);

static inline bool vision_result_is_valid(const vision_result_t *result)
{
    return (result->flags & VISION_FLAG_VALID) != 0u;
}

static inline float vision_position_mm(const vision_result_t *result)
{
    return (float)result->position_x10_mm * 0.1f;
}

static inline float vision_error_mm(const vision_result_t *result)
{
    return (float)result->error_x10_mm * 0.1f;
}

static inline float vision_velocity_mm_s(const vision_result_t *result)
{
    return (float)result->velocity_x10_mm_s * 0.1f;
}

#ifdef __cplusplus
}
#endif

#endif
