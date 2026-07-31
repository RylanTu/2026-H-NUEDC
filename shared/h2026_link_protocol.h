#ifndef H2026_LINK_PROTOCOL_H
#define H2026_LINK_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#define H2026_LINK_SOF0                 0xA5U
#define H2026_LINK_SOF1                 0x5AU
#define H2026_LINK_VERSION              0x01U
#define H2026_LINK_MAX_PAYLOAD          64U
#define H2026_LINK_OVERHEAD              9U
#define H2026_LINK_MAX_FRAME            (H2026_LINK_MAX_PAYLOAD + H2026_LINK_OVERHEAD)

#define H2026_LINK_TYPE_MOTION          0x01U
#define H2026_LINK_TYPE_BALANCE_STATUS  0x02U
#define H2026_LINK_TYPE_TUNING          0x03U
#define H2026_LINK_TYPE_ACTION          0x04U

#define H2026_MOTION_PAYLOAD_SIZE       20U
#define H2026_STATUS_PAYLOAD_SIZE       28U
#define H2026_TUNING_PAYLOAD_SIZE        6U
#define H2026_ACTION_PAYLOAD_SIZE        2U

#define H2026_MOTION_FLAG_ACTIVE        (1U << 0)
#define H2026_MOTION_FLAG_LINE_VALID    (1U << 1)
#define H2026_MOTION_FLAG_IMU_VALID     (1U << 2)

#define H2026_BALANCE_FLAG_HOME_READY   (1U << 0)
#define H2026_BALANCE_FLAG_IMU_VALID    (1U << 1)
#define H2026_BALANCE_FLAG_VISION_VALID (1U << 2)
#define H2026_BALANCE_FLAG_M0_LINK      (1U << 3)
#define H2026_BALANCE_FLAG_ACTIVE       (1U << 4)
#define H2026_BALANCE_FLAG_DEGRADED     (1U << 5)
#define H2026_BALANCE_FLAG_STEPPER_FAULT (1U << 6)
#define H2026_BALANCE_FLAG_TASK3_DONE   (1U << 7)
#define H2026_BALANCE_FLAG_DIRECTION_OK (1U << 8)
#define H2026_BALANCE_FLAG_MECH_LIMIT   (1U << 9)

#define H2026_ACTION_RESET_CONTROLLER   1U
#define H2026_ACTION_ZERO_BEAM          2U
#define H2026_ACTION_CLEAR_STATS        3U

typedef enum
{
    H2026_PARAM_POS_KP = 1,
    H2026_PARAM_POS_KI,
    H2026_PARAM_VEL_KD,
    H2026_PARAM_ANGLE_KP,
    H2026_PARAM_RATE_KD,
    H2026_PARAM_VEHICLE_FF,
    H2026_PARAM_MAX_ACCEL,
    H2026_PARAM_MAX_ANGLE,
    H2026_PARAM_MAX_RPM,
    H2026_PARAM_ANGLE_DEADBAND,
    H2026_PARAM_TARGET_MM,
    H2026_PARAM_MOTOR_SIGN,
    H2026_PARAM_ANGLE_KI
} h2026_parameter_id_t;

typedef struct
{
    uint8_t type;
    uint16_t sequence;
    uint8_t payload_length;
    uint8_t payload[H2026_LINK_MAX_PAYLOAD];
} h2026_link_frame_t;

typedef struct
{
    uint8_t bytes[H2026_LINK_MAX_FRAME];
    uint8_t length;
    uint16_t good_frames;
    uint16_t crc_errors;
    uint16_t format_errors;
} h2026_link_parser_t;

uint16_t H2026_LinkCrc16(const uint8_t *data, uint16_t length);
uint16_t H2026_LinkEncode(uint8_t type,
                         uint16_t sequence,
                         const uint8_t *payload,
                         uint8_t payload_length,
                         uint8_t *output,
                         uint16_t output_capacity);
void H2026_LinkParserInit(h2026_link_parser_t *parser);
bool H2026_LinkParserFeed(h2026_link_parser_t *parser,
                         uint8_t byte,
                         h2026_link_frame_t *frame);

void H2026_PutU16(uint8_t *data, uint16_t value);
void H2026_PutI16(uint8_t *data, int16_t value);
void H2026_PutU32(uint8_t *data, uint32_t value);
void H2026_PutF32(uint8_t *data, float value);
uint16_t H2026_GetU16(const uint8_t *data);
int16_t H2026_GetI16(const uint8_t *data);
uint32_t H2026_GetU32(const uint8_t *data);
float H2026_GetF32(const uint8_t *data);

#endif
