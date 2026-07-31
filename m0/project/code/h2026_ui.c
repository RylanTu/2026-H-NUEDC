#include "h2026_ui.h"

#include "h2026_app.h"
#include "h2026_balance_link.h"
#include "h2026_config.h"
#include "h2026_params_store.h"
#include "h2026_task2.h"
#include "h2026_task4.h"
#include "h2026_task56.h"
#include "huidu12.h"
#include "imu_yaw_control.h"
#include "line_follow.h"
#include "motor.h"
#include "oled.h"

static uint32_t abs_signed_value(int32_t value)
{
    if (value < 0) {
        return (uint32_t)(-value);
    }
    return (uint32_t)value;
}

static void show_signed_number(u8 x,
                               u8 y,
                               int32_t value,
                               u8 digits)
{
    OLED_ShowChar(x, y, (value < 0) ? '-' : '+', 12);
    OLED_ShowNum((u8)(x + 6U),
                 y,
                 abs_signed_value(value),
                 digits,
                 12);
}

static void show_sensor_bits(u8 x, u8 y, uint8_t first_index)
{
    uint8_t index;

    for (index = 0U; index < 6U; index++) {
        OLED_ShowChar((u8)(x + index * 6U),
                      y,
                      (huidu12_value[first_index + index] != 0U) ? '1' : '0',
                      12);
    }
}

static void show_time(u8 x, u8 y, uint32_t time_ms)
{
    uint32_t seconds;
    uint32_t hundredths;

    seconds = time_ms / 1000U;
    hundredths = (time_ms % 1000U) / 10U;

    OLED_ShowNum(x, y, seconds, 2U, 12);
    OLED_ShowChar((u8)(x + 12U), y, '.', 12);
    OLED_ShowNum((u8)(x + 18U), y, hundredths, 2U, 12);
}

static const char *task2_state_text(h2026_task2_state_t state)
{
    switch (state) {
        case H2026_TASK2_READY:
            return "READY ";
        case H2026_TASK2_START_IGNORE:
            return "LEAVE ";
        case H2026_TASK2_RUNNING:
            return "RUN   ";
        case H2026_TASK2_FINISH_ARMED:
            return "ARMED ";
        case H2026_TASK2_FINISH_OVERRUN:
            return "OFFSET";
        case H2026_TASK2_DONE:
            return "DONE  ";
        case H2026_TASK2_FAULT:
            return "FAULT ";
        default:
            return "UNKNOW";
    }
}

static const char *task4_state_text(h2026_task4_state_t state)
{
    switch (state) {
        case H2026_TASK4_READY:
            return "READY ";
        case H2026_TASK4_START_IGNORE:
            return "LEAVE ";
        case H2026_TASK4_RUN_TO_B:
            return "TO-B  ";
        case H2026_TASK4_AFTER_B_RUN:
            return "B-RUN ";
        case H2026_TASK4_SOFT_STOP:
            return "BRAKE ";
        case H2026_TASK4_DONE:
            return "DONE  ";
        case H2026_TASK4_FAULT:
            return "FAULT ";
        default:
            return "UNKNOW";
    }
}

static const char *task56_state_text(h2026_task56_state_t state)
{
    switch (state) {
        case H2026_TASK56_READY:
            return "READY ";
        case H2026_TASK56_START_IGNORE:
            return "LEAVE ";
        case H2026_TASK56_RUNNING:
            return "RUN   ";
        case H2026_TASK56_FINISH_ARMED:
            return "ARMED ";
        case H2026_TASK56_AFTER_A_RUN:
            return "A-RUN ";
        case H2026_TASK56_SOFT_STOP:
            return "BRAKE ";
        case H2026_TASK56_DONE:
            return "DONE  ";
        case H2026_TASK56_FAULT:
            return "FAULT ";
        default:
            return "UNKNOW";
    }
}

static const char *imu_status_text(void)
{
    switch (imu_yaw_control_get_status()) {
        case IMU_YAW_STATUS_READY:
            return "I:OK";
        case IMU_YAW_STATUS_ERROR:
            return "I:ER";
        case IMU_YAW_STATUS_DISABLED:
        default:
            return "I:OF";
    }
}

static void draw_debug_page(void)
{
    char parameter_state;

    if ((h2026_params_store_get_status() ==
         H2026_PARAMS_STATUS_LOAD_FAILED) ||
        (h2026_params_store_get_status() ==
         H2026_PARAMS_STATUS_SAVE_FAILED)) {
        parameter_state = 'E';
    } else if (h2026_params_store_is_dirty() != 0U) {
        parameter_state = '*';
    } else if (h2026_params_store_has_saved_profile() != 0U) {
        parameter_state = 'S';
    } else {
        parameter_state = 'D';
    }

    OLED_ClearBuffer();
    OLED_ShowString(0, 0, (u8 *)"HUIDU12 DEBUG", 12);
    OLED_ShowString(96, 0, (u8 *)"P:", 12);
    OLED_ShowChar(108, 0, parameter_state, 12);

    OLED_ShowString(0, 16, (u8 *)"S1-6 :", 12);
    show_sensor_bits(42U, 16U, 0U);

    OLED_ShowString(0, 32, (u8 *)"S7-12:", 12);
    show_sensor_bits(42U, 32U, 6U);

    OLED_ShowString(0, 48, (u8 *)"E:", 12);
    show_signed_number(12U, 48U, (int32_t)huidu12_raw_error, 3U);
    OLED_ShowString(42, 48, (u8 *)" B:", 12);
    OLED_ShowNum(60, 48, huidu12_black_count, 2, 12);
    OLED_ShowString(72, 48, (u8 *)" R:", 12);
    OLED_ShowNum(90, 48, huidu12_max_black_run, 2, 12);
    OLED_Refresh();
}

static void draw_task2_page(void)
{
    uint32_t distance_mm;

    distance_mm = (uint32_t)motor_get_average_distance_mm();

    OLED_ClearBuffer();
    OLED_ShowString(0, 0, (u8 *)"T2 ", 12);
    OLED_ShowString(18,
                    0,
                    (u8 *)task2_state_text(h2026_task2_get_state()),
                    12);
    OLED_ShowString(84, 0, (u8 *)imu_status_text(), 12);

    OLED_ShowString(0, 16, (u8 *)"T:", 12);
    show_time(12U, 16U, h2026_task2_get_elapsed_ms());
    OLED_ShowString(42, 16, (u8 *)" D:", 12);
    OLED_ShowNum(60, 16, distance_mm, 4, 12);

    OLED_ShowString(0, 32, (u8 *)"E:", 12);
    show_signed_number(12U, 32U, (int32_t)line_follow_error, 3U);
    OLED_ShowString(42, 32, (u8 *)" G:", 12);
    show_signed_number(60U, 32U, (int32_t)imu_yaw_rate_dps, 3U);
    OLED_ShowString(90, 32, (u8 *)" B:", 12);
    OLED_ShowNum(108, 32, huidu12_black_count, 2, 12);

    OLED_ShowString(0, 48, (u8 *)"L:", 12);
    OLED_ShowNum(12, 48, (uint32_t)speed_1, 3, 12);
    OLED_ShowString(30, 48, (u8 *)" R:", 12);
    OLED_ShowNum(48, 48, (uint32_t)speed_2, 3, 12);
    OLED_ShowString(72, 48, (u8 *)" U:", 12);
    show_signed_number(90U, 48U, (int32_t)imu_yaw_correction, 2U);
    OLED_Refresh();
}

static void draw_task3_page(void)
{
    uint8_t online = h2026_balance_link_is_online(
        h2026_app_get_uptime_ms());

    OLED_ClearBuffer();
    OLED_ShowString(0, 0, (u8 *)"T3 BAL ", 12);
    OLED_ShowString(42, 0,
                    (u8 *)(online ? "LINK:OK" : "LINK:ER"), 12);
    OLED_ShowString(0, 16, (u8 *)"P:", 12);
    show_signed_number(12U, 16U,
                       (int32_t)h2026_balance_status.ball_position_mm,
                       3U);
    OLED_ShowString(42, 16, (u8 *)" S:", 12);
    show_signed_number(60U, 16U,
                       (int32_t)h2026_balance_status.target_mm,
                       3U);
    OLED_ShowString(0, 32, (u8 *)"R:", 12);
    show_signed_number(12U, 32U,
                       (int32_t)(h2026_balance_status.roll_deg * 10.0f),
                       3U);
    OLED_ShowString(42, 32, (u8 *)" M:", 12);
    show_signed_number(60U, 32U,
                       (int32_t)h2026_balance_status.motor_rpm,
                       3U);
    if (h2026_app_task3_is_done() != 0U) {
        OLED_ShowString(0, 48, (u8 *)"DONE  0 -> +50 -> -50", 12);
    } else if (h2026_app_is_active() != 0U) {
        OLED_ShowString(0, 48, (u8 *)"RUNNING", 12);
    } else {
        OLED_ShowString(0, 48, (u8 *)"K3 START", 12);
    }
    OLED_Refresh();
}

static void draw_task4_page(void)
{
    uint32_t distance_mm;

    distance_mm = (uint32_t)motor_get_average_distance_mm();

    OLED_ClearBuffer();
    OLED_ShowString(0, 0, (u8 *)"T4 ", 12);
    OLED_ShowString(18,
                    0,
                    (u8 *)task4_state_text(h2026_task4_get_state()),
                    12);
    OLED_ShowString(84, 0, (u8 *)imu_status_text(), 12);

    OLED_ShowString(0, 16, (u8 *)"T:", 12);
    show_time(12U, 16U, h2026_task4_get_elapsed_ms());
    OLED_ShowString(42, 16, (u8 *)" B:", 12);
    if (h2026_task4_get_b_passed() != 0U) {
        show_time(60U, 16U, h2026_task4_get_b_pass_time_ms());
    } else {
        OLED_ShowString(60, 16, (u8 *)"--.--", 12);
    }

    OLED_ShowString(0, 32, (u8 *)"CMD:", 12);
    OLED_ShowNum(24,
                 32,
                 (uint32_t)h2026_task4_get_command_speed(),
                 3,
                 12);
    OLED_ShowString(42, 32, (u8 *)" D:", 12);
    OLED_ShowNum(60, 32, distance_mm, 4, 12);

    OLED_ShowString(0, 48, (u8 *)"G:", 12);
    show_signed_number(12U, 48U, (int32_t)imu_yaw_rate_dps, 3U);
    OLED_ShowString(42, 48, (u8 *)" L:", 12);
    OLED_ShowNum(60, 48, (uint32_t)speed_1, 3, 12);
    OLED_ShowString(78, 48, (u8 *)" R:", 12);
    OLED_ShowNum(96, 48, (uint32_t)speed_2, 3, 12);
    OLED_Refresh();
}

static void draw_task56_page(uint8_t task_number)
{
    uint32_t distance_mm;
    uint32_t after_a_distance_mm;

    distance_mm = (uint32_t)motor_get_average_distance_mm();
    after_a_distance_mm =
        (uint32_t)h2026_task56_get_after_a_distance_mm();

    OLED_ClearBuffer();
    OLED_ShowChar(0, 0, 'T', 12);
    OLED_ShowNum(6, 0, task_number, 1, 12);
    OLED_ShowString(18,
                    0,
                    (u8 *)task56_state_text(
                        h2026_task56_get_state()),
                    12);
    OLED_ShowString(84, 0, (u8 *)imu_status_text(), 12);

    OLED_ShowString(0, 16, (u8 *)"T:", 12);
    show_time(12U, 16U, h2026_task56_get_elapsed_ms());
    OLED_ShowString(42, 16, (u8 *)" A:", 12);
    if (h2026_task56_get_a_passed() != 0U) {
        show_time(60U,
                  16U,
                  h2026_task56_get_a_pass_time_ms());
    } else {
        OLED_ShowString(60, 16, (u8 *)"--.--", 12);
    }

    OLED_ShowString(0, 32, (u8 *)"C:", 12);
    OLED_ShowNum(12,
                 32,
                 (uint32_t)h2026_task56_get_command_speed(),
                 3,
                 12);
    OLED_ShowString(36, 32, (u8 *)" D:", 12);
    OLED_ShowNum(54, 32, distance_mm, 4, 12);
    OLED_ShowString(84, 32, (u8 *)" P:", 12);
    OLED_ShowNum(102, 32, after_a_distance_mm, 3, 12);

    OLED_ShowString(0, 48, (u8 *)"E:", 12);
    show_signed_number(12U,
                       48U,
                       (int32_t)line_follow_error,
                       3U);
    OLED_ShowString(42, 48, (u8 *)" G:", 12);
    show_signed_number(60U,
                       48U,
                       (int32_t)imu_yaw_rate_dps,
                       3U);
    OLED_ShowString(90, 48, (u8 *)" B:", 12);
    OLED_ShowNum(108, 48, huidu12_max_black_run, 2, 12);
    OLED_Refresh();
}

void h2026_ui_init(void)
{
    OLED_Init();
#if H2026_OLED_FLIP
    OLED_DisplayTurn(1U);
#endif

    /*
     * OLED_Init已经清屏。这里直接在显存中构造完整首帧，再一次性发送，
     * 不向屏幕插入空白帧。
     */
    OLED_ClearBuffer();
    OLED_ShowString(0, 0, (u8 *)"IMU CALIBRATE", 12);
    OLED_ShowString(0, 20, (u8 *)"KEEP CAR STILL", 12);
    OLED_Refresh();
}

void h2026_ui_service(void)
{
    if (h2026_app_take_ui_request() == 0U) {
        return;
    }

#if H2026_APP_MODE == H2026_MODE_HUIDU12_DEBUG
    draw_debug_page();
#else
    switch (h2026_app_get_selected_task()) {
        case H2026_MENU_TASK2:
            draw_task2_page();
            break;

        case H2026_MENU_TASK3:
            draw_task3_page();
            break;

        case H2026_MENU_TASK4:
            draw_task4_page();
            break;

        case H2026_MENU_TASK5:
            draw_task56_page(5U);
            break;

        case H2026_MENU_TASK6:
            draw_task56_page(6U);
            break;

        default:
            draw_task3_page();
            break;
    }
#endif
}
