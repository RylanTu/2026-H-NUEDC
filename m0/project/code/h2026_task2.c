#include "h2026_task2.h"

#include "h2026_buzzer.h"
#include "h2026_config.h"
#include "h2026_tuning.h"
#include "huidu12.h"
#include "line_follow.h"
#include "motor.h"

static volatile h2026_task2_state_t task2_state = H2026_TASK2_READY;
static volatile uint32_t task2_elapsed_ms = 0U;

static uint8_t start_line_release_ticks = 0U;
static uint8_t finish_line_confirm_ticks = 0U;
static uint16_t finish_overrun_ticks = 0U;

uint8_t h2026_task2_is_active(void)
{
    if ((task2_state == H2026_TASK2_START_IGNORE) ||
        (task2_state == H2026_TASK2_RUNNING) ||
        (task2_state == H2026_TASK2_FINISH_ARMED) ||
        (task2_state == H2026_TASK2_FINISH_OVERRUN)) {
        return 1U;
    }
    return 0U;
}

void h2026_task2_reset(void)
{
    task2_state = H2026_TASK2_READY;
    task2_elapsed_ms = 0U;
    start_line_release_ticks = 0U;
    finish_line_confirm_ticks = 0U;
    finish_overrun_ticks = 0U;

    line_follow_reset();
    motor_stop_all();
    motor_reset_distance();
}

void h2026_task2_init(void)
{
    h2026_task2_reset();
}

void h2026_task2_start(void)
{
    if (h2026_task2_is_active() != 0U) {
        return;
    }

    task2_elapsed_ms = 0U;
    start_line_release_ticks = 0U;
    finish_line_confirm_ticks = 0U;
    finish_overrun_ticks = 0U;

    line_follow_reset();
    motor_stop_all();
    motor_reset_distance();

    /*
     * 启动时12路探头可能正压在A点横向启停线上，先进入释放状态，
     * 防止把起点立即误判为终点。
     */
    task2_state = H2026_TASK2_START_IGNORE;
}

static void task2_finish(void)
{
    motor_stop_all();
    task2_state = H2026_TASK2_DONE;
    h2026_buzzer_beep_once();
}

static void task2_enter_fault(void)
{
    motor_stop_all();
    task2_state = H2026_TASK2_FAULT;
    h2026_buzzer_beep_once();
}

static void handle_start_ignore_state(void)
{
    if (huidu12_is_start_line() != 0U) {
        start_line_release_ticks = 0U;
        line_follow_drive_straight();
        return;
    }

    if (start_line_release_ticks < H2026_START_LINE_RELEASE_TICKS) {
        start_line_release_ticks++;
    }

    line_follow_step();

    if (start_line_release_ticks >= H2026_START_LINE_RELEASE_TICKS) {
        task2_state = H2026_TASK2_RUNNING;
    }
}

static void handle_running_state(void)
{
    line_follow_step();

    /*
     * 运行满17 s后才打开终点线识别窗口。
     * 状态切换发生在17.00 s这一拍，实际检测从下一拍开始，
     * 因此只有时间已经大于17 s时才可能停车。
     */
    if (task2_elapsed_ms >= h2026_tuning.task2_finish_arm_ms) {
        task2_state = H2026_TASK2_FINISH_ARMED;
        finish_line_confirm_ticks = 0U;
    }
}

static void handle_finish_armed_state(void)
{
    /*
     * 终点判断使用黑色探头总数，不再要求6路连续黑色。
     * 满足3路及以上即认为检测到A点终点线。
     */
    if (huidu12_black_count < H2026_FINISH_LINE_MIN_BLACK) {
        finish_line_confirm_ticks = 0U;
        line_follow_step();
        return;
    }

    /*
     * 横向A线不适合计算普通加权误差，确认期间维持两轮同速。
     * 连续确认可以过滤单个探头或弯道上的偶发误判。
     */
    line_follow_drive_straight();
    if (finish_line_confirm_ticks < H2026_FINISH_LINE_CONFIRM_TICKS) {
        finish_line_confirm_ticks++;
    }

    if (finish_line_confirm_ticks < H2026_FINISH_LINE_CONFIRM_TICKS) {
        return;
    }

    if (H2026_FINISH_OVERRUN_TICKS == 0U) {
        task2_finish();
    } else {
        finish_overrun_ticks = 0U;
        task2_state = H2026_TASK2_FINISH_OVERRUN;
    }
}

static void handle_finish_overrun_state(void)
{
#if H2026_FINISH_OVERRUN_TICKS == 0U
    task2_finish();
#else
    line_follow_drive_straight();

    if (finish_overrun_ticks < H2026_FINISH_OVERRUN_TICKS) {
        finish_overrun_ticks++;
    }

    if (finish_overrun_ticks >= H2026_FINISH_OVERRUN_TICKS) {
        task2_finish();
    }
#endif
}

void h2026_task2_tick_10ms(void)
{
    if (h2026_task2_is_active() != 0U) {
        task2_elapsed_ms += H2026_CONTROL_PERIOD_MS;
        if (task2_elapsed_ms >= H2026_TASK2_SAFETY_TIMEOUT_MS) {
            task2_enter_fault();
            return;
        }
    }

    switch (task2_state) {
        case H2026_TASK2_READY:
        case H2026_TASK2_DONE:
        case H2026_TASK2_FAULT:
            motor_stop_all();
            break;

        case H2026_TASK2_START_IGNORE:
            handle_start_ignore_state();
            break;

        case H2026_TASK2_RUNNING:
            handle_running_state();
            break;

        case H2026_TASK2_FINISH_ARMED:
            handle_finish_armed_state();
            break;

        case H2026_TASK2_FINISH_OVERRUN:
            handle_finish_overrun_state();
            break;

        default:
            task2_enter_fault();
            break;
    }

    if ((h2026_task2_is_active() != 0U) &&
        (line_follow_faulted != 0U)) {
        task2_enter_fault();
    }
}

h2026_task2_state_t h2026_task2_get_state(void)
{
    return task2_state;
}

uint32_t h2026_task2_get_elapsed_ms(void)
{
    return task2_elapsed_ms;
}
