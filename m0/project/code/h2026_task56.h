#ifndef H2026_TASK56_H
#define H2026_TASK56_H

#include "zf_common_headfile.h"

/*
 * 第五、六问共用底盘状态机。
 *
 * 两题的循迹路线完全相同，仅钢球目标位置不同，因此底盘控制共用
 * 一套实现，通过task_number区分OLED页面和独立速度/停车距离参数。
 */
typedef enum {
    H2026_TASK56_READY = 0,
    H2026_TASK56_START_IGNORE,
    H2026_TASK56_RUNNING,
    H2026_TASK56_FINISH_ARMED,
    H2026_TASK56_AFTER_A_RUN,
    H2026_TASK56_SOFT_STOP,
    H2026_TASK56_DONE,
    H2026_TASK56_FAULT
} h2026_task56_state_t;

void h2026_task56_init(void);
void h2026_task56_reset(void);
void h2026_task56_start(uint8_t task_number);
void h2026_task56_tick_10ms(void);

uint8_t h2026_task56_is_active(void);
h2026_task56_state_t h2026_task56_get_state(void);
uint8_t h2026_task56_get_task_number(void);
uint32_t h2026_task56_get_elapsed_ms(void);
float h2026_task56_get_command_speed(void);

uint8_t h2026_task56_get_a_passed(void);
uint32_t h2026_task56_get_a_pass_time_ms(void);
float h2026_task56_get_after_a_distance_mm(void);
float h2026_task56_get_after_a_target_mm(void);

#endif
