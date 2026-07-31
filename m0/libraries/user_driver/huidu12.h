#ifndef HUIDU12_H
#define HUIDU12_H

#include "zf_common_headfile.h"
#include "h2026_config.h"

/*
 * 12路灰度采集层。
 *
 * 本模块只负责GPIO采集、黑白归一化和加权位置计算，
 * 不直接控制电机，便于单独调试传感器和复用任务状态机。
 */

extern volatile uint8_t huidu12_value[H2026_HUIDU12_SENSOR_COUNT];
extern volatile uint8_t huidu12_black_count;
extern volatile uint8_t huidu12_max_black_run;
extern volatile uint8_t huidu12_line_valid;
extern volatile float huidu12_raw_error;

void huidu12_init(void);
void huidu12_update(void);
uint8_t huidu12_is_start_line(void);

#endif
