#include "zf_common_headfile.h"

#include "h2026_app.h"
#include "h2026_buzzer.h"
#include "h2026_balance_link.h"
#include "h2026_params_store.h"
#include "h2026_tuning.h"
#include "h2026_ui.h"
#include "h2026_vofa.h"
#include "huidu12.h"
#include "imu_yaw_control.h"
#include "key.h"
#include "line_follow.h"
#include "motor.h"

/*
 * 2026 H题第二至第六题底盘菜单版主程序。
 *
 * main.c只负责初始化和非实时OLED刷新：
 *   1. 第二题12路灰度 + IMU660RA角速度内环循迹一圈停车；
 *   2. 第三题菜单占位；
 *   3. 第四题通过B后可调前移并软停车；
 *   4. 第五/六题低速循迹一圈，通过A后可调距离并软停车；
 * 均由h2026_app.c中的10 ms周期任务统一调度。
 */
int main(void)
{
    clock_init(SYSTEM_CLOCK_80M);
    debug_init();
    SYSCFG_DL_init();

    h2026_tuning_init();
    h2026_params_store_init();
    motor_init();
    huidu12_init();
    board_key_init();
    h2026_buzzer_init();
    h2026_ui_init();

    /*
     * IMU在控制定时器启动前完成初始化与静态零偏标定。
     * 上电后的约1 s内必须保持小车静止。
     */
    (void)imu_yaw_control_init();

    line_follow_init();
    h2026_app_init();
    h2026_balance_link_init();
    h2026_vofa_init();
    h2026_app_start_scheduler();

    while (true) {
        /*
         * OLED I2C刷新不放在10 ms中断内，避免阻塞编码器计数。
         * 所有实时控制仍由定时中断独立运行。
         */
        h2026_balance_link_service(h2026_app_get_uptime_ms());
        h2026_params_store_service(h2026_app_get_uptime_ms());
        h2026_vofa_service(h2026_app_get_uptime_ms());
        h2026_ui_service();
        system_delay_ms(2U);
    }
}
