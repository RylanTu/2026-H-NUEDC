#include "h2026_balance_link.h"

#include <string.h>

#include "h2026_app.h"
#include "h2026_config.h"
#include "h2026_link_protocol.h"
#include "huidu12.h"
#include "imu_yaw_control.h"
#include "motor.h"

#define BALANCE_RX_FIFO_SIZE          256U
#define BALANCE_LINK_TIMEOUT_MS      1000U
#define BALANCE_ACCEL_LIMIT_MM_S2     3000.0f

volatile h2026_balance_status_t h2026_balance_status;

static volatile uint8_t s_rx_fifo[BALANCE_RX_FIFO_SIZE];
static volatile uint16_t s_rx_head;
static volatile uint16_t s_rx_tail;
static volatile uint16_t s_rx_overflow;
static h2026_link_parser_t s_parser;
static uint16_t s_tx_sequence;
static uint32_t s_last_send_ms;
static float s_command_speed;
static float s_measured_speed;
static float s_command_accel;
static float s_measured_accel;
static float s_previous_command_speed;
static float s_previous_measured_speed;
static uint8_t s_task3_done_latched;

static float Clamp(float value, float low, float high)
{
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

static int16_t ScaleToI16(float value, float scale)
{
    float scaled = value * scale;
    if (scaled > 32767.0f) return 32767;
    if (scaled < -32768.0f) return -32768;
    return (int16_t)(scaled + ((scaled >= 0.0f) ? 0.5f : -0.5f));
}

static void BalanceUartCallback(uint32_t event, void *ptr)
{
    uint8_t byte;
    uint16_t next;

    (void)ptr;
    if ((event & UART_INTERRUPT_STATE_RX) == 0U) return;

    while (uart_query_byte(H2026_BALANCE_UART_INDEX, &byte) != 0U)
    {
        next = (uint16_t)(s_rx_head + 1U);
        if (next >= BALANCE_RX_FIFO_SIZE) next = 0U;
        if (next == s_rx_tail)
        {
            ++s_rx_overflow;
        }
        else
        {
            s_rx_fifo[s_rx_head] = byte;
            s_rx_head = next;
        }
    }
}

static uint8_t BalanceRxPop(uint8_t *byte)
{
    uint16_t next;

    if ((byte == NULL) || (s_rx_head == s_rx_tail)) return 0U;
    *byte = s_rx_fifo[s_rx_tail];
    next = (uint16_t)(s_rx_tail + 1U);
    if (next >= BALANCE_RX_FIFO_SIZE) next = 0U;
    s_rx_tail = next;
    return 1U;
}

static void DecodeStatus(const h2026_link_frame_t *frame,
                         uint32_t uptime_ms)
{
    uint16_t flags;

    if (frame->payload_length != H2026_STATUS_PAYLOAD_SIZE) return;
    h2026_balance_status.remote_uptime_ms =
        H2026_GetU32(&frame->payload[0]);
    flags = H2026_GetU16(&frame->payload[4]);
    h2026_balance_status.flags = flags;
    h2026_balance_status.task = frame->payload[6];
    h2026_balance_status.task_state = frame->payload[7];
    h2026_balance_status.ball_position_mm =
        (float)H2026_GetI16(&frame->payload[8]) * 0.1f;
    h2026_balance_status.ball_velocity_mm_s =
        (float)H2026_GetI16(&frame->payload[10]) * 0.1f;
    h2026_balance_status.target_mm =
        (float)H2026_GetI16(&frame->payload[12]) * 0.1f;
    h2026_balance_status.roll_deg =
        (float)H2026_GetI16(&frame->payload[14]) * 0.01f;
    h2026_balance_status.roll_command_deg =
        (float)H2026_GetI16(&frame->payload[16]) * 0.01f;
    h2026_balance_status.motor_rpm =
        (float)H2026_GetI16(&frame->payload[18]) * 0.1f;
    h2026_balance_status.vehicle_accel_mm_s2 =
        (float)H2026_GetI16(&frame->payload[20]);
    h2026_balance_status.vision_age_ms =
        H2026_GetU16(&frame->payload[22]);
    h2026_balance_status.protocol_errors =
        H2026_GetU16(&frame->payload[24]);
    h2026_balance_status.serial_errors =
        H2026_GetU16(&frame->payload[26]);
    h2026_balance_status.last_rx_ms = uptime_ms;

    if ((flags & H2026_BALANCE_FLAG_TASK3_DONE) != 0U)
    {
        if (s_task3_done_latched == 0U)
        {
            s_task3_done_latched = 1U;
            h2026_app_notify_task3_done();
        }
    }
    else
    {
        s_task3_done_latched = 0U;
    }
}

static void SendMotion(uint32_t uptime_ms)
{
    uint8_t payload[H2026_MOTION_PAYLOAD_SIZE];
    uint8_t frame[H2026_LINK_MAX_FRAME];
    uint16_t flags = 0U;
    uint16_t length;

    if (h2026_app_is_active() != 0U)
        flags |= H2026_MOTION_FLAG_ACTIVE;
    if (huidu12_line_valid != 0U)
        flags |= H2026_MOTION_FLAG_LINE_VALID;
    if (imu_yaw_control_is_ready() != 0U)
        flags |= H2026_MOTION_FLAG_IMU_VALID;

    memset(payload, 0, sizeof(payload));
    H2026_PutU32(&payload[0], uptime_ms);
    payload[4] = (uint8_t)h2026_app_get_selected_task();
    payload[5] = 0U;
    H2026_PutU16(&payload[6], flags);
    H2026_PutI16(&payload[8], ScaleToI16(s_command_speed, 10.0f));
    H2026_PutI16(&payload[10], ScaleToI16(s_measured_speed, 10.0f));
    H2026_PutI16(&payload[12], ScaleToI16(s_command_accel, 1.0f));
    H2026_PutI16(&payload[14], ScaleToI16(s_measured_accel, 1.0f));
    H2026_PutI16(&payload[16], ScaleToI16(imu_yaw_rate_dps, 10.0f));
    H2026_PutI16(&payload[18], 0);

    length = H2026_LinkEncode(H2026_LINK_TYPE_MOTION,
                             s_tx_sequence++,
                             payload,
                             sizeof(payload),
                             frame,
                             sizeof(frame));
    if (length > 0U)
    {
        uart_write_buffer(H2026_BALANCE_UART_INDEX, frame, length);
    }
}

void h2026_balance_link_init(void)
{
    memset((void *)&h2026_balance_status, 0,
           sizeof(h2026_balance_status));
    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_rx_overflow = 0U;
    s_tx_sequence = 0U;
    s_last_send_ms = 0U;
    s_command_speed = 0.0f;
    s_measured_speed = 0.0f;
    s_command_accel = 0.0f;
    s_measured_accel = 0.0f;
    s_previous_command_speed = 0.0f;
    s_previous_measured_speed = 0.0f;
    s_task3_done_latched = 0U;
    H2026_LinkParserInit(&s_parser);

    uart_init(H2026_BALANCE_UART_INDEX,
              H2026_BALANCE_UART_BAUDRATE,
              H2026_BALANCE_UART_TX_PIN,
              H2026_BALANCE_UART_RX_PIN);
    uart_set_callback(H2026_BALANCE_UART_INDEX,
                      BalanceUartCallback,
                      NULL);
    uart_set_interrupt_config(H2026_BALANCE_UART_INDEX,
                              UART_INTERRUPT_CONFIG_TX_DISABLE);
    uart_set_interrupt_config(H2026_BALANCE_UART_INDEX,
                              UART_INTERRUPT_CONFIG_RX_ENABLE);
    interrupt_set_priority(H2026_BALANCE_UART_IRQ, 2U);
}

void h2026_balance_link_control_tick_10ms(void)
{
    float command_accel_raw;
    float measured_accel_raw;

    s_command_speed = (target_speed_1 + target_speed_2) * 0.5f;
    s_measured_speed = (speed_1 + speed_2) * 0.5f;
    command_accel_raw =
        (s_command_speed - s_previous_command_speed) * 100.0f;
    measured_accel_raw =
        (s_measured_speed - s_previous_measured_speed) * 100.0f;
    s_previous_command_speed = s_command_speed;
    s_previous_measured_speed = s_measured_speed;

    command_accel_raw = Clamp(command_accel_raw,
                              -BALANCE_ACCEL_LIMIT_MM_S2,
                              BALANCE_ACCEL_LIMIT_MM_S2);
    measured_accel_raw = Clamp(measured_accel_raw,
                               -BALANCE_ACCEL_LIMIT_MM_S2,
                               BALANCE_ACCEL_LIMIT_MM_S2);
    s_command_accel += 0.35f * (command_accel_raw - s_command_accel);
    s_measured_accel += 0.15f * (measured_accel_raw - s_measured_accel);
}

void h2026_balance_link_service(uint32_t uptime_ms)
{
    uint8_t byte;
    h2026_link_frame_t frame;

    while (BalanceRxPop(&byte) != 0U)
    {
        if (H2026_LinkParserFeed(&s_parser, byte, &frame) &&
            (frame.type == H2026_LINK_TYPE_BALANCE_STATUS))
        {
            DecodeStatus(&frame, uptime_ms);
        }
    }

    if ((uint32_t)(uptime_ms - s_last_send_ms) >=
        H2026_BALANCE_SEND_PERIOD_MS)
    {
        s_last_send_ms = uptime_ms;
        SendMotion(uptime_ms);
    }
}

uint8_t h2026_balance_link_is_online(uint32_t uptime_ms)
{
    if (h2026_balance_status.last_rx_ms == 0U) return 0U;
    return ((uint32_t)(uptime_ms -
                       h2026_balance_status.last_rx_ms) <=
            BALANCE_LINK_TIMEOUT_MS) ? 1U : 0U;
}

uint8_t h2026_balance_link_send_parameter(uint8_t parameter_id,
                                          float value)
{
    uint8_t payload[H2026_TUNING_PAYLOAD_SIZE];
    uint8_t frame[H2026_LINK_MAX_FRAME];
    uint16_t length;

    payload[0] = parameter_id;
    payload[1] = 0U;
    H2026_PutF32(&payload[2], value);
    length = H2026_LinkEncode(H2026_LINK_TYPE_TUNING,
                             s_tx_sequence++,
                             payload,
                             sizeof(payload),
                             frame,
                             sizeof(frame));
    if (length == 0U) return 0U;
    uart_write_buffer(H2026_BALANCE_UART_INDEX, frame, length);
    return 1U;
}

uint8_t h2026_balance_link_send_action(uint8_t action)
{
    uint8_t payload[H2026_ACTION_PAYLOAD_SIZE] = {action, 0U};
    uint8_t frame[H2026_LINK_MAX_FRAME];
    uint16_t length = H2026_LinkEncode(H2026_LINK_TYPE_ACTION,
                                      s_tx_sequence++,
                                      payload,
                                      sizeof(payload),
                                      frame,
                                      sizeof(frame));
    if (length == 0U) return 0U;
    uart_write_buffer(H2026_BALANCE_UART_INDEX, frame, length);
    return 1U;
}
