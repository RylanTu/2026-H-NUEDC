#include "Timebase.h"

#include "misc.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_tim.h"

static volatile uint32_t s_timebase_ms = 0U;

void Timebase_Init(void)
{
	RCC_ClocksTypeDef clocks;
	TIM_TimeBaseInitTypeDef timer;
	NVIC_InitTypeDef nvic;
	uint32_t timer_clock_hz;

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
	RCC_GetClocksFreq(&clocks);

	/*
	 * APB1 分频不为 1 时，STM32F1 的定时器时钟为 PCLK1 的 2 倍。
	 * 标准 72 MHz 配置下，PCLK1=36 MHz，而 TIM2 时钟仍为 72 MHz。
	 */
	timer_clock_hz = clocks.PCLK1_Frequency;
	if (clocks.PCLK1_Frequency != clocks.HCLK_Frequency)
	{
		timer_clock_hz *= 2U;
	}

	TIM_TimeBaseStructInit(&timer);
	timer.TIM_Prescaler = (uint16_t)(timer_clock_hz / 1000000U - 1U);
	timer.TIM_Period = 1000U - 1U;
	timer.TIM_CounterMode = TIM_CounterMode_Up;
	timer.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInit(TIM2, &timer);
	TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
	TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);

	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	nvic.NVIC_IRQChannel = TIM2_IRQn;
	nvic.NVIC_IRQChannelPreemptionPriority = 2U;
	nvic.NVIC_IRQChannelSubPriority = 0U;
	nvic.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&nvic);

	s_timebase_ms = 0U;
	TIM_Cmd(TIM2, ENABLE);
}

void Timebase_TickISR(void)
{
	++s_timebase_ms;
}

uint32_t Timebase_Millis(void)
{
	return s_timebase_ms;
}
