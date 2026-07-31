#ifndef H2026_TASK4_H
#define H2026_TASK4_H

#include "zf_common_headfile.h"

/*
 * 第四题状态机：
 * A点软起动循迹 -> 编码器到达B附近 -> IMU右转确认通过B ->
 * 按可调时间继续巡航循迹 -> 软停车。
 */
typedef enum {
    H2026_TASK4_READY = 0,
    H2026_TASK4_START_IGNORE,
    H2026_TASK4_RUN_TO_B,
    H2026_TASK4_AFTER_B_RUN,
    H2026_TASK4_SOFT_STOP,
    H2026_TASK4_DONE,
    H2026_TASK4_FAULT
} h2026_task4_state_t;

void h2026_task4_init(void);
void h2026_task4_reset(void);
void h2026_task4_start(void);
void h2026_task4_tick_10ms(void);

uint8_t h2026_task4_is_active(void);
h2026_task4_state_t h2026_task4_get_state(void);
uint32_t h2026_task4_get_elapsed_ms(void);
float h2026_task4_get_command_speed(void);
uint8_t h2026_task4_get_b_passed(void);
uint32_t h2026_task4_get_b_pass_time_ms(void);
float h2026_task4_get_after_b_distance_mm(void);

#endif
