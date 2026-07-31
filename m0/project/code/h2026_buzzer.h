#ifndef H2026_BUZZER_H
#define H2026_BUZZER_H

#include "zf_common_headfile.h"

/*
 * 2026 H题蜂鸣器提示模块。
 *
 * 蜂鸣器采用非阻塞计时：
 * - h2026_buzzer_beep_once()只启动一次鸣响，不调用延时函数；
 * - h2026_buzzer_tick_10ms()由现有10 ms控制任务推进计时；
 * - 不会阻塞灰度、IMU、编码器速度环或OLED刷新。
 */

void h2026_buzzer_init(void);
void h2026_buzzer_beep_once(void);
void h2026_buzzer_tick_10ms(void);
void h2026_buzzer_stop(void);
uint8_t h2026_buzzer_is_active(void);

#endif
