#include "h2026_vofa.h"

#include <string.h>

#include "h2026_app.h"
#include "h2026_balance_link.h"
#include "h2026_buzzer.h"
#include "h2026_config.h"
#include "h2026_link_protocol.h"
#include "h2026_params_store.h"
#include "h2026_tuning.h"
#include "huidu12.h"
#include "imu_yaw_control.h"
#include "line_follow.h"
#include "motor.h"
#include "vofa_core.h"

#define H2026_VOFA_CHANNEL_COUNT 29U

static vofa_core_t vofa_context;
static uint8_t stream_enabled = 1U;
static uint32_t send_period_ms = H2026_VOFA_SEND_PERIOD_MS;
static uint32_t last_send_ms = 0U;

static void vofa_set_balance_parameter(uint8_t parameter_id, float value)
{
    if (h2026_params_store_set_balance_parameter(
            parameter_id, value) != 0U) {
        (void)h2026_balance_link_send_parameter(parameter_id, value);
    }
}

static void vofa_flush_tx(void *user_context)
{
    uint8_t byte;

    (void)user_context;

    /*
     * Flush one complete JustFloat frame from the main loop. The 10 ms motor
     * controller is interrupt-driven, so this deterministic UART transfer
     * cannot delay control. Avoiding TX interrupts also removes re-arm and
     * FIFO-threshold differences between MSPM0 driver-library revisions.
     */
    while (vofa_core_tx_read_byte(&vofa_context, &byte)) {
        uart_write_byte(H2026_VOFA_UART_INDEX, byte);
    }
}

static void vofa_uart_callback(uint32_t event, void *ptr)
{
    uint8_t byte;

    (void)ptr;

    if ((event & UART_INTERRUPT_STATE_RX) != 0U) {
        while (uart_query_byte(H2026_VOFA_UART_INDEX, &byte) != 0U) {
            vofa_core_rx_byte(&vofa_context, byte);
        }
    }

}

static void vofa_process_command(
    const char *name, float value, void *user_context)
{
    uint32_t integer_value;

    (void)user_context;

    if (strcmp(name, "BPKP") == 0) {
        vofa_set_balance_parameter(H2026_PARAM_POS_KP, value);
        return;
    }
    if (strcmp(name, "BPKI") == 0) {
        vofa_set_balance_parameter(H2026_PARAM_POS_KI, value);
        return;
    }
    if (strcmp(name, "BVKD") == 0) {
        vofa_set_balance_parameter(H2026_PARAM_VEL_KD, value);
        return;
    }
    if (strcmp(name, "BAKP") == 0) {
        vofa_set_balance_parameter(H2026_PARAM_ANGLE_KP, value);
        return;
    }
    if (strcmp(name, "BAKI") == 0) {
        vofa_set_balance_parameter(H2026_PARAM_ANGLE_KI, value);
        return;
    }
    if (strcmp(name, "BRKD") == 0) {
        vofa_set_balance_parameter(H2026_PARAM_RATE_KD, value);
        return;
    }
    if (strcmp(name, "BFF") == 0) {
        vofa_set_balance_parameter(H2026_PARAM_VEHICLE_FF, value);
        return;
    }
    if (strcmp(name, "BMAXA") == 0) {
        vofa_set_balance_parameter(H2026_PARAM_MAX_ACCEL, value);
        return;
    }
    if (strcmp(name, "BMAXANG") == 0) {
        vofa_set_balance_parameter(H2026_PARAM_MAX_ANGLE, value);
        return;
    }
    if (strcmp(name, "BMAXRPM") == 0) {
        vofa_set_balance_parameter(H2026_PARAM_MAX_RPM, value);
        return;
    }
    if (strcmp(name, "BDEAD") == 0) {
        vofa_set_balance_parameter(H2026_PARAM_ANGLE_DEADBAND, value);
        return;
    }
    if (strcmp(name, "BSET") == 0) {
        (void)h2026_balance_link_send_parameter(H2026_PARAM_TARGET_MM, value);
        return;
    }
    if (strcmp(name, "BSIGN") == 0) {
        (void)h2026_balance_link_send_parameter(
            H2026_PARAM_MOTOR_SIGN, value);
        return;
    }
    if (strcmp(name, "BRESET") == 0) {
        if (value != 0.0f) {
            (void)h2026_balance_link_send_action(
                H2026_ACTION_RESET_CONTROLLER);
        }
        return;
    }
    if (strcmp(name, "BZERO") == 0) {
        if (value != 0.0f) {
            (void)h2026_balance_link_send_action(H2026_ACTION_ZERO_BEAM);
        }
        return;
    }

    if (strcmp(name, "TASK") == 0) {
        integer_value = (uint32_t)value;
        if ((value == (float)integer_value) &&
            (integer_value >= 2U) && (integer_value <= 6U)) {
            h2026_app_request_select_task((uint8_t)integer_value);
        }
        return;
    }
    if (strcmp(name, "RUN") == 0) {
        if (value != 0.0f) {
            h2026_app_request_start();
        } else {
            h2026_app_request_stop();
        }
        return;
    }
    if (strcmp(name, "ZERO") == 0) {
        if (value != 0.0f) {
            h2026_app_request_controller_reset();
        }
        return;
    }
    if (strcmp(name, "DEFAULT") == 0) {
        if ((value != 0.0f) && (h2026_app_is_active() == 0U)) {
            h2026_params_store_restore_defaults();
            h2026_app_request_controller_reset();
            (void)h2026_balance_link_send_action(
                H2026_ACTION_RESET_CONTROLLER);
        }
        return;
    }
    if (strcmp(name, "SAVE") == 0) {
        if ((value != 0.0f) &&
            (h2026_app_is_active() == 0U) &&
            (h2026_params_store_save() != 0U)) {
            h2026_buzzer_beep_once();
        }
        return;
    }
    if (strcmp(name, "LOAD") == 0) {
        if ((value != 0.0f) &&
            (h2026_app_is_active() == 0U) &&
            (h2026_params_store_load() != 0U)) {
            h2026_app_request_controller_reset();
            (void)h2026_balance_link_send_action(
                H2026_ACTION_RESET_CONTROLLER);
            h2026_buzzer_beep_once();
        }
        return;
    }
    if (strcmp(name, "STREAM") == 0) {
        stream_enabled = (value != 0.0f) ? 1U : 0U;
        return;
    }
    if (strcmp(name, "PERIOD") == 0) {
        if ((value >= 20.0f) && (value <= 1000.0f)) {
            integer_value = (uint32_t)value;
            if (value == (float)integer_value) {
                send_period_ms = integer_value;
            }
        }
        return;
    }
    if (strcmp(name, "STATSCLR") == 0) {
        if (value != 0.0f) {
            vofa_core_reset_stats(&vofa_context);
        }
        return;
    }

    if (h2026_tuning_set_parameter(name, value) != 0U) {
        h2026_params_store_mark_dirty();
    }
}

static void vofa_send_telemetry(void)
{
    float channels[H2026_VOFA_CHANNEL_COUNT];

    channels[0] = huidu12_raw_error;
    channels[1] = line_follow_error;
    channels[2] = h2026_tuning.line_kp * line_follow_error;
    channels[3] = h2026_tuning.line_ki * line_follow_integral;
    channels[4] = line_follow_derivative;
    channels[5] = line_follow_d_output;
    channels[6] = line_follow_pid_correction;
    channels[7] = imu_yaw_correction;
    channels[8] = line_follow_correction;
    channels[9] = target_speed_1;
    channels[10] = speed_1;
    channels[11] = target_speed_2;
    channels[12] = speed_2;
    channels[13] = (float)huidu12_line_valid;
    channels[14] = (float)h2026_balance_link_is_online(
        h2026_app_get_uptime_ms());
    channels[15] = (float)h2026_balance_status.flags;
    channels[16] = h2026_balance_status.ball_position_mm;
    channels[17] = h2026_balance_status.target_mm;
    channels[18] = h2026_balance_status.ball_velocity_mm_s;
    channels[19] = h2026_balance_status.roll_deg;
    channels[20] = h2026_balance_status.roll_command_deg;
    channels[21] = h2026_balance_status.motor_rpm;
    channels[22] = h2026_balance_status.vehicle_accel_mm_s2;
    channels[23] = (float)h2026_balance_status.vision_age_ms;
    channels[24] = (float)h2026_balance_status.task_state;
    channels[25] = (float)h2026_balance_status.protocol_errors;
    channels[26] = (float)h2026_balance_status.serial_errors;
    channels[27] = (float)(h2026_app_get_uptime_ms() -
                           h2026_balance_status.last_rx_ms);
    channels[28] =
        (float)h2026_balance_status.remote_uptime_ms;

    (void)vofa_core_send_justfloat(
        &vofa_context, channels, H2026_VOFA_CHANNEL_COUNT);
}

void h2026_vofa_init(void)
{
    stream_enabled = 1U;
    send_period_ms = H2026_VOFA_SEND_PERIOD_MS;
    last_send_ms = 0U;

    vofa_core_init(
        &vofa_context, vofa_process_command, vofa_flush_tx, NULL);
    uart_init(H2026_VOFA_UART_INDEX,
              H2026_VOFA_BAUDRATE,
              H2026_VOFA_UART_TX_PIN,
              H2026_VOFA_UART_RX_PIN);
    uart_set_callback(
        H2026_VOFA_UART_INDEX, vofa_uart_callback, NULL);
    uart_set_interrupt_config(
        H2026_VOFA_UART_INDEX, UART_INTERRUPT_CONFIG_TX_DISABLE);
    uart_set_interrupt_config(
        H2026_VOFA_UART_INDEX, UART_INTERRUPT_CONFIG_RX_ENABLE);
    interrupt_set_priority(H2026_VOFA_UART_IRQ, 3U);
}

void h2026_vofa_service(uint32_t uptime_ms)
{
    vofa_core_process(&vofa_context);

    if ((stream_enabled != 0U) &&
        ((uint32_t)(uptime_ms - last_send_ms) >= send_period_ms)) {
        last_send_ms = uptime_ms;
        vofa_send_telemetry();
    }
}
