#ifndef __TIMEBASE_H
#define __TIMEBASE_H

#include <stdint.h>

/*
 * 使用 TIM2 产生独立的 1 ms 系统时基。
 * 这样不会和原工程 Delay.c 使用的 SysTick 轮询延时发生冲突。
 */
void Timebase_Init(void);
void Timebase_TickISR(void);
uint32_t Timebase_Millis(void);

#endif
