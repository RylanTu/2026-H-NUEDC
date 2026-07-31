#include "h2026_task56.h"

#include "h2026_buzzer.h"
#include "h2026_config.h"
#include "h2026_tuning.h"
#include "huidu12.h"
#include "line_follow.h"
#include "motor.h"

static volatile h2026_task56_state_t task56_state =
    H2026_TASK56_READY;
static volatile uint8_t task56_number = 5U;
static volatile uint32_t task56_elapsed_ms = 0U;
static volatile float task56_command_speed_mm_s = 0.0f;
static volatile uint8_t task56_a_passed = 0U;
static volatile uint32_t task56_a_pass_time_ms = 0U;

static uint8_t start_line_release_ticks = 0U;
static uint8_t finish_line_confirm_ticks = 0U;
static uint32_t soft_stop_elapsed_ms = 0U;
static float a_pass_distance_mm = 0.0f;
static float soft_stop_start_distance_mm = 0.0f;

static float clamp_float(float value, float minimum, float maximum)
{
    if (value < minimum) {
        return minimum;
    }
    if (value > maximum) {
        return maximum;
    }
    return value;
}

static float task56_get_cruise_speed(void)
{
    if (task56_number == 6U) {
        return h2026_tuning.task6_cruise_speed;
    }
    return h2026_tuning.task5_cruise_speed;
}

static float task56_get_after_a_target(void)
{
    if (task56_number == 6U) {
        return h2026_tuning.task6_after_a_distance_mm;
    }
    return h2026_tuning.task5_after_a_distance_mm;
}

static float task56_calculate_start_speed(void)
{
    float cruise_speed;

    cruise_speed = task56_get_cruise_speed();
    if ((h2026_tuning.task56_soft_start_ms > 0U) &&
        (task56_elapsed_ms < h2026_tuning.task56_soft_start_ms)) {
        return cruise_speed *
               (float)task56_elapsed_ms /
               (float)h2026_tuning.task56_soft_start_ms;
    }
    return cruise_speed;
}

static float task56_get_after_a_distance(void)
{
    float distance_mm;

    if (task56_a_passed == 0U) {
        return 0.0f;
    }

    distance_mm =
        motor_get_average_distance_mm() - a_pass_distance_mm;
    return (distance_mm > 0.0f) ? distance_mm : 0.0f;
}

static float task56_get_soft_stop_distance(void)
{
    float distance_mm;

    distance_mm =
        motor_get_average_distance_mm() - soft_stop_start_distance_mm;
    return (distance_mm > 0.0f) ? distance_mm : 0.0f;
}

static float task56_calculate_stop_speed(void)
{
    float time_progress = 0.0f;
    float distance_progress;
    float stop_progress;

    if (h2026_tuning.task56_soft_stop_ms > 0U) {
        time_progress =
            (float)soft_stop_elapsed_ms /
            (float)h2026_tuning.task56_soft_stop_ms;
    }

    distance_progress =
        task56_get_soft_stop_distance() /
        h2026_tuning.task56_soft_stop_distance_mm;
    stop_progress =
        (time_progress > distance_progress) ?
        time_progress : distance_progress;
    stop_progress = clamp_float(stop_progress, 0.0f, 1.0f);

    return task56_get_cruise_speed() * (1.0f - stop_progress);
}

static void task56_follow_at_speed(float command_speed_mm_s)
{
    task56_command_speed_mm_s =
        clamp_float(command_speed_mm_s,
                    0.0f,
                    h2026_tuning.max_wheel_speed);
    line_follow_step_with_base_speed(task56_command_speed_mm_s);
}

static void task56_drive_straight_at_speed(float command_speed_mm_s)
{
    task56_command_speed_mm_s =
        clamp_float(command_speed_mm_s,
                    0.0f,
                    h2026_tuning.max_wheel_speed);
    line_follow_drive_straight_with_speed(task56_command_speed_mm_s);
}

static void task56_finish(void)
{
    task56_command_speed_mm_s = 0.0f;
    line_follow_stop();
    task56_state = H2026_TASK56_DONE;
    h2026_buzzer_beep_once();
}

static void task56_enter_fault(void)
{
    task56_command_speed_mm_s = 0.0f;
    line_follow_stop();
    task56_state = H2026_TASK56_FAULT;
    h2026_buzzer_beep_once();
}

static void task56_enter_soft_stop(void)
{
    soft_stop_elapsed_ms = 0U;
    soft_stop_start_distance_mm =
        motor_get_average_distance_mm();
    task56_state = H2026_TASK56_SOFT_STOP;
}

uint8_t h2026_task56_is_active(void)
{
    if ((task56_state == H2026_TASK56_START_IGNORE) ||
        (task56_state == H2026_TASK56_RUNNING) ||
        (task56_state == H2026_TASK56_FINISH_ARMED) ||
        (task56_state == H2026_TASK56_AFTER_A_RUN) ||
        (task56_state == H2026_TASK56_SOFT_STOP)) {
        return 1U;
    }
    return 0U;
}

void h2026_task56_reset(void)
{
    task56_state = H2026_TASK56_READY;
    task56_number = 5U;
    task56_elapsed_ms = 0U;
    task56_command_speed_mm_s = 0.0f;
    task56_a_passed = 0U;
    task56_a_pass_time_ms = 0U;

    start_line_release_ticks = 0U;
    finish_line_confirm_ticks = 0U;
    soft_stop_elapsed_ms = 0U;
    a_pass_distance_mm = 0.0f;
    soft_stop_start_distance_mm = 0.0f;

    line_follow_reset();
    line_follow_stop();
    motor_reset_distance();
}

void h2026_task56_init(void)
{
    h2026_task56_reset();
}

void h2026_task56_start(uint8_t task_number)
{
    if (h2026_task56_is_active() != 0U) {
        return;
    }
    if ((task_number != 5U) && (task_number != 6U)) {
        return;
    }

    task56_number = task_number;
    task56_elapsed_ms = 0U;
    task56_command_speed_mm_s = 0.0f;
    task56_a_passed = 0U;
    task56_a_pass_time_ms = 0U;

    start_line_release_ticks = 0U;
    finish_line_confirm_ticks = 0U;
    soft_stop_elapsed_ms = 0U;
    a_pass_distance_mm = 0.0f;
    soft_stop_start_distance_mm = 0.0f;

    line_follow_reset();
    line_follow_stop();
    motor_reset_distance();
    task56_drive_straight_at_speed(0.0f);

    /*
     * 起步时探头可能压在A点横向启停线上，先直行释放A线，
     * 连续识别到普通轨迹后再进入完整循迹。
     */
    task56_state = H2026_TASK56_START_IGNORE;
}

static void handle_start_ignore_state(void)
{
    float command_speed;

    command_speed = task56_calculate_start_speed();

    if (huidu12_is_start_line() != 0U) {
        start_line_release_ticks = 0U;
        task56_drive_straight_at_speed(command_speed);
        return;
    }

    if (start_line_release_ticks < H2026_START_LINE_RELEASE_TICKS) {
        start_line_release_ticks++;
    }

    task56_follow_at_speed(command_speed);
    if (start_line_release_ticks >= H2026_START_LINE_RELEASE_TICKS) {
        task56_state = H2026_TASK56_RUNNING;
    }
}

static void handle_running_state(void)
{
    task56_follow_at_speed(task56_calculate_start_speed());

    /*
     * 理论周长约6142 mm。先行驶至少5500 mm再允许识别A横线，
     * 防止起点附近重复触发，也避免单靠时间受速度调节影响。
     */
    if (motor_get_average_distance_mm() >=
        h2026_tuning.task56_finish_arm_distance_mm) {
        finish_line_confirm_ticks = 0U;
        task56_state = H2026_TASK56_FINISH_ARMED;
    }
}

static void handle_finish_armed_state(void)
{
    float command_speed;

    command_speed = task56_get_cruise_speed();

    /*
     * A线应同时覆盖多路连续探头。使用最长连续黑色数量，
     * 比只统计黑色总数更不容易把DA半圆弯道误判为A线。
     */
    if (huidu12_max_black_run <
        H2026_TASK56_A_LINE_MIN_BLACK_RUN) {
        finish_line_confirm_ticks = 0U;
        task56_follow_at_speed(command_speed);
        return;
    }

    task56_drive_straight_at_speed(command_speed);
    if (finish_line_confirm_ticks <
        H2026_TASK56_A_LINE_CONFIRM_TICKS) {
        finish_line_confirm_ticks++;
    }

    if (finish_line_confirm_ticks <
        H2026_TASK56_A_LINE_CONFIRM_TICKS) {
        return;
    }

    task56_a_passed = 1U;
    task56_a_pass_time_ms = task56_elapsed_ms;
    a_pass_distance_mm = motor_get_average_distance_mm();
    task56_state = H2026_TASK56_AFTER_A_RUN;
}

static void handle_after_a_run_state(void)
{
    float command_speed;

    if (task56_get_after_a_distance() >=
        task56_get_after_a_target()) {
        task56_enter_soft_stop();
        return;
    }

    command_speed = task56_get_cruise_speed();

    /*
     * 探头仍压在A横线时维持两轮同速，完全驶过A线后恢复循迹。
     * 停车距离从A线确认位置开始累计，可分别为第五、六问调节。
     */
    if (huidu12_max_black_run >=
        H2026_TASK56_A_LINE_MIN_BLACK_RUN) {
        task56_drive_straight_at_speed(command_speed);
    } else {
        task56_follow_at_speed(command_speed);
    }
}

static void handle_soft_stop_state(void)
{
    float command_speed;

    if ((soft_stop_elapsed_ms >=
         h2026_tuning.task56_soft_stop_ms) ||
        (task56_get_soft_stop_distance() >=
         h2026_tuning.task56_soft_stop_distance_mm)) {
        task56_finish();
        return;
    }

    command_speed = task56_calculate_stop_speed();
    if (huidu12_max_black_run >=
        H2026_TASK56_A_LINE_MIN_BLACK_RUN) {
        task56_drive_straight_at_speed(command_speed);
    } else {
        task56_follow_at_speed(command_speed);
    }
    soft_stop_elapsed_ms += H2026_CONTROL_PERIOD_MS;
}

void h2026_task56_tick_10ms(void)
{
    if (h2026_task56_is_active() != 0U) {
        task56_elapsed_ms += H2026_CONTROL_PERIOD_MS;
        if (task56_elapsed_ms >=
            (H2026_TASK56_A_PASS_TIMEOUT_MS +
             h2026_tuning.task56_soft_stop_ms +
             10000U)) {
            task56_enter_fault();
            return;
        }
    }

    switch (task56_state) {
        case H2026_TASK56_READY:
        case H2026_TASK56_DONE:
        case H2026_TASK56_FAULT:
            motor_stop_all();
            break;

        case H2026_TASK56_START_IGNORE:
            handle_start_ignore_state();
            break;

        case H2026_TASK56_RUNNING:
            handle_running_state();
            break;

        case H2026_TASK56_FINISH_ARMED:
            handle_finish_armed_state();
            break;

        case H2026_TASK56_AFTER_A_RUN:
            handle_after_a_run_state();
            break;

        case H2026_TASK56_SOFT_STOP:
            handle_soft_stop_state();
            break;

        default:
            task56_enter_fault();
            break;
    }

    /*
     * 30 s只限制“通过A”的整圈时间；通过A后允许完成可调前移和
     * 软停车。若30 s仍未确认A线，则本次循迹任务失败并停车。
     */
    if ((h2026_task56_is_active() != 0U) &&
        (task56_a_passed == 0U) &&
        (task56_elapsed_ms >=
         H2026_TASK56_A_PASS_TIMEOUT_MS)) {
        task56_enter_fault();
        return;
    }

    if ((h2026_task56_is_active() != 0U) &&
        (line_follow_faulted != 0U)) {
        task56_enter_fault();
    }
}

h2026_task56_state_t h2026_task56_get_state(void)
{
    return task56_state;
}

uint8_t h2026_task56_get_task_number(void)
{
    return task56_number;
}

uint32_t h2026_task56_get_elapsed_ms(void)
{
    return task56_elapsed_ms;
}

float h2026_task56_get_command_speed(void)
{
    return task56_command_speed_mm_s;
}

uint8_t h2026_task56_get_a_passed(void)
{
    return task56_a_passed;
}

uint32_t h2026_task56_get_a_pass_time_ms(void)
{
    return task56_a_pass_time_ms;
}

float h2026_task56_get_after_a_distance_mm(void)
{
    return task56_get_after_a_distance();
}

float h2026_task56_get_after_a_target_mm(void)
{
    return task56_get_after_a_target();
}
