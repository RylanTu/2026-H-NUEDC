#ifndef H2026_BALANCE_LINK_H
#define H2026_BALANCE_LINK_H

#include "zf_common_headfile.h"

typedef struct
{
    uint32_t remote_uptime_ms;
    uint16_t flags;
    uint8_t task;
    uint8_t task_state;
    float ball_position_mm;
    float ball_velocity_mm_s;
    float target_mm;
    float roll_deg;
    float roll_command_deg;
    float motor_rpm;
    float vehicle_accel_mm_s2;
    uint16_t vision_age_ms;
    uint16_t protocol_errors;
    uint16_t serial_errors;
    uint32_t last_rx_ms;
} h2026_balance_status_t;

extern volatile h2026_balance_status_t h2026_balance_status;

void h2026_balance_link_init(void);
void h2026_balance_link_control_tick_10ms(void);
void h2026_balance_link_service(uint32_t uptime_ms);
uint8_t h2026_balance_link_is_online(uint32_t uptime_ms);
uint8_t h2026_balance_link_send_parameter(uint8_t parameter_id,
                                          float value);
uint8_t h2026_balance_link_send_action(uint8_t action);

#endif
