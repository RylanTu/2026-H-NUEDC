#include "h2026_task4.h"

#include "h2026_buzzer.h"
#include "h2026_config.h"
#include "h2026_tuning.h"
#include "huidu12.h"
#include "imu_yaw_control.h"
#include "line_follow.h"
#include "motor.h"

static volatile h2026_task4_state_t task4_state = H2026_TASK4_READY;
static volatile uint32_t task4_elapsed_ms = 0U;
static volatile float task4_command_speed_mm_s = 0.0f;
static volatile uint8_t task4_b_passed = 0U;
static volatile uint32_t task4_b_pass_time_ms = 0U;

static uint8_t start_line_release_ticks = 0U;
static uint8_t b_confirm_ticks = 0U;
static uint32_t after_b_run_elapsed_ms = 0U;
static uint32_t soft_stop_elapsed_ms = 0U;
static float b_pass_distance_mm = 0.0f;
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

static float task4_calculate_start_speed(uint32_t elapsed_ms)
{
    if ((h2026_tuning.task4_soft_start_ms > 0U) &&
        (elapsed_ms < h2026_tuning.task4_soft_start_ms)) {
        return h2026_tuning.task4_cruise_speed *
               (float)elapsed_ms /
               (float)h2026_tuning.task4_soft_start_ms;
    }
    return h2026_tuning.task4_cruise_speed;
}

static float task4_get_after_b_distance(void)
{
    float distance_mm;

    if (task4_b_passed == 0U) {
        return 0.0f;
    }

    distance_mm =
        motor_get_average_distance_mm() - b_pass_distance_mm;
    return (distance_mm > 0.0f) ? distance_mm : 0.0f;
}

static float task4_get_soft_stop_distance(void)
{
    float distance_mm;

    distance_mm =
        motor_get_average_distance_mm() - soft_stop_start_distance_mm;
    return (distance_mm > 0.0f) ? distance_mm : 0.0f;
}

static float task4_calculate_stop_speed(void)
{
    float time_progress = 0.0f;
    float distance_progress = 0.0f;
    float stop_progress;

    if (h2026_tuning.task4_soft_stop_ms > 0U) {
        time_progress =
            (float)soft_stop_elapsed_ms /
            (float)h2026_tuning.task4_soft_stop_ms;
    }

    distance_progress =
        task4_get_soft_stop_distance() /
        h2026_tuning.task4_soft_stop_distance_mm;

    /*
     * 时间进度与距离进度取较大值：
     * 从开始减速的位置起约50~60 mm平顺降速；打滑或编码器异常
     * 时，500 ms时间条件仍能保证车辆最终停车。
     */
    stop_progress =
        (time_progress > distance_progress) ?
        time_progress : distance_progress;
    stop_progress = clamp_float(stop_progress, 0.0f, 1.0f);

    return h2026_tuning.task4_cruise_speed * (1.0f - stop_progress);
}

static void task4_follow_at_speed(float command_speed_mm_s)
{
    task4_command_speed_mm_s =
        clamp_float(command_speed_mm_s,
                    0.0f,
                    h2026_tuning.max_wheel_speed);
    line_follow_step_with_base_speed(task4_command_speed_mm_s);
}

static void task4_drive_straight_at_speed(float command_speed_mm_s)
{
    task4_command_speed_mm_s =
        clamp_float(command_speed_mm_s,
                    0.0f,
                    h2026_tuning.max_wheel_speed);
    line_follow_drive_straight_with_speed(task4_command_speed_mm_s);
}

static void task4_finish(void)
{
    task4_command_speed_mm_s = 0.0f;
    line_follow_stop();
    task4_state = H2026_TASK4_DONE;
    h2026_buzzer_beep_once();
}

static void task4_enter_fault(void)
{
    task4_command_speed_mm_s = 0.0f;
    line_follow_stop();
    task4_state = H2026_TASK4_FAULT;
    h2026_buzzer_beep_once();
}

static void task4_enter_soft_stop_state(void)
{
    soft_stop_elapsed_ms = 0U;
    soft_stop_start_distance_mm =
        motor_get_average_distance_mm();
    task4_state = H2026_TASK4_SOFT_STOP;
}

void h2026_task4_reset(void)
{
    task4_state = H2026_TASK4_READY;
    task4_elapsed_ms = 0U;
    task4_command_speed_mm_s = 0.0f;
    task4_b_passed = 0U;
    task4_b_pass_time_ms = 0U;
    start_line_release_ticks = 0U;
    b_confirm_ticks = 0U;
    after_b_run_elapsed_ms = 0U;
    soft_stop_elapsed_ms = 0U;
    b_pass_distance_mm = 0.0f;
    soft_stop_start_distance_mm = 0.0f;

    line_follow_reset();
    line_follow_stop();
    motor_reset_distance();
}

void h2026_task4_init(void)
{
    h2026_task4_reset();
}

void h2026_task4_start(void)
{
    if (h2026_task4_is_active() != 0U) {
        return;
    }

    task4_elapsed_ms = 0U;
    task4_command_speed_mm_s = 0.0f;
    task4_b_passed = 0U;
    task4_b_pass_time_ms = 0U;
    start_line_release_ticks = 0U;
    b_confirm_ticks = 0U;
    after_b_run_elapsed_ms = 0U;
    soft_stop_elapsed_ms = 0U;
    b_pass_distance_mm = 0.0f;
    soft_stop_start_distance_mm = 0.0f;

    line_follow_reset();
    line_follow_stop();
    motor_reset_distance();
    task4_drive_straight_at_speed(0.0f);

    /*
     * 启动时探头可能压在A点横线上。先直行离开A线，连续确认普通
     * 轨迹恢复后，再接入完整灰度差速循迹。
     */
    task4_state = H2026_TASK4_START_IGNORE;
}

static void handle_start_ignore_state(void)
{
    float command_speed;

    command_speed = task4_calculate_start_speed(task4_elapsed_ms);

    if (huidu12_is_start_line() != 0U) {
        start_line_release_ticks = 0U;
        task4_drive_straight_at_speed(command_speed);
        return;
    }

    if (start_line_release_ticks < H2026_START_LINE_RELEASE_TICKS) {
        start_line_release_ticks++;
    }

    task4_follow_at_speed(command_speed);

    if (start_line_release_ticks >= H2026_START_LINE_RELEASE_TICKS) {
        task4_state = H2026_TASK4_RUN_TO_B;
    }
}

static void handle_run_to_b_state(void)
{
    float distance_mm;
    uint8_t b_condition_valid;

    task4_follow_at_speed(
        task4_calculate_start_speed(task4_elapsed_ms));
    distance_mm = motor_get_average_distance_mm();

    b_condition_valid = 0U;
    if (distance_mm >= h2026_tuning.task4_b_distance_mm) {
        if (imu_yaw_control_is_ready() == 0U) {
            /*
             * IMU故障时保留可运行能力：平均编码器距离连续满足3拍
             * 后确认B点，但OLED会显示I:ER便于赛前发现问题。
             */
            b_condition_valid = 1U;
        } else if (imu_yaw_rate_dps >=
                   h2026_tuning.task4_b_yaw_rate_dps) {
            b_condition_valid = 1U;
        }
    }

    if (b_condition_valid != 0U) {
        if (b_confirm_ticks < H2026_TASK4_B_CONFIRM_TICKS) {
            b_confirm_ticks++;
        }
    } else {
        b_confirm_ticks = 0U;
    }

    if (b_confirm_ticks >= H2026_TASK4_B_CONFIRM_TICKS) {
        task4_b_passed = 1U;
        task4_b_pass_time_ms = task4_elapsed_ms;
        b_pass_distance_mm = distance_mm;
        after_b_run_elapsed_ms = 0U;
        if (h2026_tuning.task4_after_b_ms > 0U) {
            task4_state = H2026_TASK4_AFTER_B_RUN;
        } else {
            task4_enter_soft_stop_state();
        }
        return;
    }

    /*
     * 8 s仍未满足“距离+右转”条件，说明未在规定时间通过B，
     * 立即短刹，避免继续冲出赛道。
     */
    if (task4_elapsed_ms >= H2026_TASK4_B_PASS_TIMEOUT_MS) {
        task4_enter_fault();
    }
}

static void handle_after_b_run_state(void)
{
    /*
     * 已确认通过B，先按设定时间保持巡航速度继续循迹。
     * 该阶段和软停车阶段完全分开，因此修改RUN_TIME_MS不会改变
     * 软停车斜坡本身。
     */
    task4_follow_at_speed(h2026_tuning.task4_cruise_speed);
    after_b_run_elapsed_ms += H2026_CONTROL_PERIOD_MS;

    if (after_b_run_elapsed_ms >=
        h2026_tuning.task4_after_b_ms) {
        task4_enter_soft_stop_state();
    }
}

static void handle_soft_stop_state(void)
{
    float soft_stop_distance_mm;

    soft_stop_distance_mm = task4_get_soft_stop_distance();

    if ((soft_stop_elapsed_ms >= h2026_tuning.task4_soft_stop_ms) ||
        (soft_stop_distance_mm >=
         h2026_tuning.task4_soft_stop_distance_mm)) {
        task4_finish();
        return;
    }

    /*
     * 软停车期间仍继续调用灰度+IMU循迹，基础速度按时间和距离
     * 逐步下降，不会在进入该状态时突然短刹。
     */
    task4_follow_at_speed(task4_calculate_stop_speed());
    soft_stop_elapsed_ms += H2026_CONTROL_PERIOD_MS;
}

void h2026_task4_tick_10ms(void)
{
    if (h2026_task4_is_active() != 0U) {
        task4_elapsed_ms += H2026_CONTROL_PERIOD_MS;
        if (task4_elapsed_ms >=
            (H2026_TASK4_B_PASS_TIMEOUT_MS +
             h2026_tuning.task4_after_b_ms +
             h2026_tuning.task4_soft_stop_ms +
             H2026_TASK4_SAFETY_MARGIN_MS)) {
            task4_enter_fault();
            return;
        }
    }

    switch (task4_state) {
        case H2026_TASK4_READY:
        case H2026_TASK4_DONE:
        case H2026_TASK4_FAULT:
            motor_stop_all();
            break;

        case H2026_TASK4_START_IGNORE:
            handle_start_ignore_state();
            break;

        case H2026_TASK4_RUN_TO_B:
            handle_run_to_b_state();
            break;

        case H2026_TASK4_AFTER_B_RUN:
            handle_after_b_run_state();
            break;

        case H2026_TASK4_SOFT_STOP:
            handle_soft_stop_state();
            break;

        default:
            task4_enter_fault();
            break;
    }

    if ((h2026_task4_is_active() != 0U) &&
        (line_follow_faulted != 0U)) {
        task4_enter_fault();
    }
}

uint8_t h2026_task4_is_active(void)
{
    if ((task4_state == H2026_TASK4_START_IGNORE) ||
        (task4_state == H2026_TASK4_RUN_TO_B) ||
        (task4_state == H2026_TASK4_AFTER_B_RUN) ||
        (task4_state == H2026_TASK4_SOFT_STOP)) {
        return 1U;
    }
    return 0U;
}

h2026_task4_state_t h2026_task4_get_state(void)
{
    return task4_state;
}

uint32_t h2026_task4_get_elapsed_ms(void)
{
    return task4_elapsed_ms;
}

float h2026_task4_get_command_speed(void)
{
    return task4_command_speed_mm_s;
}

uint8_t h2026_task4_get_b_passed(void)
{
    return task4_b_passed;
}

uint32_t h2026_task4_get_b_pass_time_ms(void)
{
    return task4_b_pass_time_ms;
}

float h2026_task4_get_after_b_distance_mm(void)
{
    return task4_get_after_b_distance();
}
