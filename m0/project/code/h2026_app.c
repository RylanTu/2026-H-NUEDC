#include "h2026_app.h"

#include "h2026_buzzer.h"
#include "h2026_balance_link.h"
#include "h2026_config.h"
#include "h2026_task2.h"
#include "h2026_task4.h"
#include "h2026_task56.h"
#include "huidu12.h"
#include "imu_yaw_control.h"
#include "key.h"
#include "line_follow.h"
#include "motor.h"

static volatile h2026_menu_task_t selected_task = H2026_MENU_TASK2;
static volatile uint8_t ui_request = 1U;
static volatile uint32_t uptime_ms = 0U;
static volatile uint8_t remote_select_pending = 0U;
static volatile uint8_t remote_selected_task = H2026_MENU_TASK2;
static volatile uint8_t remote_start_pending = 0U;
static volatile uint8_t remote_stop_pending = 0U;
static volatile uint8_t remote_reset_pending = 0U;
static volatile uint8_t task3_done_pending = 0U;
static volatile uint8_t task3_active = 0U;
static volatile uint8_t task3_done = 0U;
static uint8_t ui_divider = 0U;

static uint8_t any_task_is_active(void)
{
    if (task3_active != 0U) {
        return 1U;
    }
    if (h2026_task2_is_active() != 0U) {
        return 1U;
    }
    if (h2026_task4_is_active() != 0U) {
        return 1U;
    }
    if (h2026_task56_is_active() != 0U) {
        return 1U;
    }
    return 0U;
}

static void reset_all_tasks(void)
{
    task3_active = 0U;
    task3_done = 0U;
    task3_done_pending = 0U;
    h2026_task2_reset();
    h2026_task4_reset();
    h2026_task56_reset();
    motor_stop_all();
    ui_request = 1U;
}

static void select_previous_task(void)
{
    if (selected_task == H2026_MENU_TASK2) {
        selected_task = H2026_MENU_TASK6;
    } else {
        selected_task = (h2026_menu_task_t)((uint8_t)selected_task - 1U);
    }
    ui_request = 1U;
}

static void select_next_task(void)
{
    if (selected_task == H2026_MENU_TASK6) {
        selected_task = H2026_MENU_TASK2;
    } else {
        selected_task = (h2026_menu_task_t)((uint8_t)selected_task + 1U);
    }
    ui_request = 1U;
}

static void start_selected_task(void)
{
    if (selected_task == H2026_MENU_TASK2) {
        h2026_task2_start();
    } else if (selected_task == H2026_MENU_TASK4) {
        h2026_task4_start();
    } else if ((selected_task == H2026_MENU_TASK5) ||
               (selected_task == H2026_MENU_TASK6)) {
        h2026_task56_start((uint8_t)selected_task);
    } else {
        task3_active = 1U;
        task3_done = 0U;
        /*
         * 第三题只保留界面，不初始化电机或其它执行机构。
         * 即使按下K3，小车也必须保持停止。
         */
        motor_stop_all();
    }

    /*
     * K3被接受后统一鸣响一次。
     * 第三题虽然只保留界面，按K3时也会给出启动按键反馈。
     */
    h2026_buzzer_beep_once();
    ui_request = 1U;
}

static void dispatch_selected_task(void)
{
    if (selected_task == H2026_MENU_TASK2) {
        h2026_task2_tick_10ms();
    } else if (selected_task == H2026_MENU_TASK4) {
        h2026_task4_tick_10ms();
    } else if ((selected_task == H2026_MENU_TASK5) ||
               (selected_task == H2026_MENU_TASK6)) {
        h2026_task56_tick_10ms();
    } else {
        /* 第三题占位页面没有控制功能。 */
        motor_stop_all();
    }
}

static void handle_menu_keys(uint8_t key_event)
{
    if ((key_event & BOARD_KEY_EVENT_RESET) != 0U) {
        reset_all_tasks();
        /* K4代表立即停车；无论当前页面都只鸣响一次。 */
        h2026_buzzer_beep_once();
        return;
    }

    /*
     * 任务运行期间锁定K1/K2，防止误触切换页面后停止当前控制器。
     * K4在任何时刻都可以立即停车。
     */
    if (any_task_is_active() == 0U) {
        if ((key_event & BOARD_KEY_EVENT_PREVIOUS) != 0U) {
            select_previous_task();
        } else if ((key_event & BOARD_KEY_EVENT_NEXT) != 0U) {
            select_next_task();
        }
    }

    if (((key_event & BOARD_KEY_EVENT_START) != 0U) &&
        (any_task_is_active() == 0U)) {
        start_selected_task();
    }
}

static void handle_remote_requests(void)
{
    if (remote_stop_pending != 0U) {
        remote_stop_pending = 0U;
        remote_start_pending = 0U;
        reset_all_tasks();
        h2026_buzzer_beep_once();
    }

    if (remote_select_pending != 0U) {
        remote_select_pending = 0U;
        if ((any_task_is_active() == 0U) &&
            (remote_selected_task >= H2026_MENU_TASK2) &&
            (remote_selected_task <= H2026_MENU_TASK6)) {
            selected_task =
                (h2026_menu_task_t)remote_selected_task;
            ui_request = 1U;
        }
    }

    if (remote_reset_pending != 0U) {
        remote_reset_pending = 0U;
        line_follow_reset();
    }

    if (remote_start_pending != 0U) {
        remote_start_pending = 0U;
        if (any_task_is_active() == 0U) {
            start_selected_task();
        }
    }
}

static void h2026_control_tick(uint32_t flag, void *ptr)
{
    uint8_t key_event;

    (void)flag;
    (void)ptr;

    uptime_ms += H2026_CONTROL_PERIOD_MS;

    if (task3_done_pending != 0U) {
        task3_done_pending = 0U;
        task3_active = 0U;
        task3_done = 1U;
        h2026_buzzer_beep_once();
        ui_request = 1U;
    }

    /* 非阻塞蜂鸣器计时必须每10 ms推进一次。 */
    h2026_buzzer_tick_10ms();
    key_event = board_key_scan_10ms();
    huidu12_update();
    /*
     * IMU只在现有10 ms控制任务中采样，不创建额外5 ms定时中断。
     * 编码器GPIO中断优先级高于本任务，采样期间仍可正常计数。
     */
    imu_yaw_control_sample_10ms();

#if H2026_APP_MODE == H2026_MODE_HUIDU12_DEBUG
    (void)key_event;
    motor_stop_all();
    h2026_balance_link_control_tick_10ms();
    motor_speed_control_update();
#else
    handle_remote_requests();
    handle_menu_keys(key_event);
    dispatch_selected_task();
    h2026_balance_link_control_tick_10ms();

    /*
     * 任务层先设置左右轮目标速度，随后统一测速并执行双轮速度PI。
     * OLED刷新仍放在main循环，不在10 ms中断中执行软件I2C。
     */
    motor_speed_control_update();
#endif

    ui_divider++;
    if (ui_divider >= H2026_UI_REFRESH_TICKS) {
        ui_divider = 0U;
        ui_request = 1U;
    }
}

void h2026_app_init(void)
{
    selected_task = H2026_MENU_TASK2;
    uptime_ms = 0U;
    remote_select_pending = 0U;
    remote_selected_task = H2026_MENU_TASK2;
    remote_start_pending = 0U;
    remote_stop_pending = 0U;
    remote_reset_pending = 0U;
    task3_done_pending = 0U;
    task3_active = 0U;
    task3_done = 0U;
    ui_divider = 0U;
    ui_request = 1U;

    h2026_task2_init();
    h2026_task4_init();
    h2026_task56_init();
}

void h2026_app_start_scheduler(void)
{
    pit_ms_init(H2026_CONTROL_PIT,
                H2026_CONTROL_PERIOD_MS,
                h2026_control_tick,
                NULL);

    /*
     * GPIO编码器中断保持默认较高优先级，10 ms任务设为较低优先级。
     */
    interrupt_set_priority(TIMG6_INT_IRQn, 2U);
}

h2026_menu_task_t h2026_app_get_selected_task(void)
{
    return selected_task;
}

uint8_t h2026_app_take_ui_request(void)
{
    uint8_t requested;

    requested = ui_request;
    ui_request = 0U;
    return requested;
}

uint8_t h2026_app_is_active(void)
{
    return any_task_is_active();
}

uint32_t h2026_app_get_uptime_ms(void)
{
    return uptime_ms;
}

void h2026_app_request_select_task(uint8_t task_number)
{
    remote_selected_task = task_number;
    remote_select_pending = 1U;
}

void h2026_app_request_start(void)
{
    remote_start_pending = 1U;
}

void h2026_app_request_stop(void)
{
    remote_start_pending = 0U;
    remote_stop_pending = 1U;
}

void h2026_app_request_controller_reset(void)
{
    remote_reset_pending = 1U;
}

void h2026_app_notify_task3_done(void)
{
    task3_done_pending = 1U;
}

uint8_t h2026_app_task3_is_done(void)
{
    return task3_done;
}
