#ifndef H2026_TASK2_H
#define H2026_TASK2_H

#include "zf_common_headfile.h"

/*
 * 第二题状态机：
 * A点启动，12路红外循迹顺时针行驶一圈，再次检测A线后停车。
 */
typedef enum {
    H2026_TASK2_READY = 0,
    H2026_TASK2_START_IGNORE,
    H2026_TASK2_RUNNING,
    H2026_TASK2_FINISH_ARMED,
    H2026_TASK2_FINISH_OVERRUN,
    H2026_TASK2_DONE,
    H2026_TASK2_FAULT
} h2026_task2_state_t;

void h2026_task2_init(void);
void h2026_task2_reset(void);
void h2026_task2_start(void);
void h2026_task2_tick_10ms(void);

uint8_t h2026_task2_is_active(void);
h2026_task2_state_t h2026_task2_get_state(void);
uint32_t h2026_task2_get_elapsed_ms(void);

#endif
