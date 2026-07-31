#include "zdt_uart2.h"

#include "Timebase.h"
#include "misc.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_usart.h"
#include "zdt_config.h"

#define ZDT_RX_FIFO_SIZE 32U

static volatile uint8_t s_rx_fifo[ZDT_RX_FIFO_SIZE];
static volatile uint8_t s_rx_head = 0U;
static volatile uint8_t s_rx_tail = 0U;
static volatile uint16_t s_rx_overflow = 0U;

static bool ZDT_UART2_WaitFlag(uint16_t flag)
{
	uint32_t started_ms = Timebase_Millis();

	while (USART_GetFlagStatus(USART2, flag) == RESET)
	{
		if ((uint32_t)(Timebase_Millis() - started_ms) >=
			ZDT_UART_TX_TIMEOUT_MS)
		{
			return false;
		}
	}
	return true;
}

void ZDT_UART2_Init(void)
{
	GPIO_InitTypeDef gpio;
	USART_InitTypeDef usart;
	NVIC_InitTypeDef nvic;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
						  RCC_APB2Periph_AFIO, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

	gpio.GPIO_Pin = GPIO_Pin_2;
	gpio.GPIO_Speed = GPIO_Speed_50MHz;
	gpio.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_Init(GPIOA, &gpio);

	gpio.GPIO_Pin = GPIO_Pin_3;
	gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	GPIO_Init(GPIOA, &gpio);

	USART_StructInit(&usart);
	usart.USART_BaudRate = ZDT_UART_BAUDRATE;
	usart.USART_WordLength = USART_WordLength_8b;
	usart.USART_StopBits = USART_StopBits_1;
	usart.USART_Parity = USART_Parity_No;
	usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	usart.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
	USART_Init(USART2, &usart);
	s_rx_head = 0U;
	s_rx_tail = 0U;
	s_rx_overflow = 0U;
	USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
	USART_Cmd(USART2, ENABLE);

	nvic.NVIC_IRQChannel = USART2_IRQn;
	nvic.NVIC_IRQChannelPreemptionPriority = 1U;
	nvic.NVIC_IRQChannelSubPriority = 0U;
	nvic.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&nvic);
}

bool ZDT_UART2_Send(const uint8_t *data, uint16_t length)
{
	uint16_t index;

	if ((data == 0) && (length != 0U))
	{
		return false;
	}

	for (index = 0U; index < length; ++index)
	{
		if (!ZDT_UART2_WaitFlag(USART_FLAG_TXE))
		{
			return false;
		}
		USART_SendData(USART2, data[index]);
	}

	return ZDT_UART2_WaitFlag(USART_FLAG_TC);
}

bool ZDT_UART2_ReadByte(uint8_t *byte)
{
	uint8_t next;

	if ((byte == 0) || (s_rx_head == s_rx_tail))
	{
		return false;
	}
	*byte = s_rx_fifo[s_rx_tail];
	next = (uint8_t)(s_rx_tail + 1U);
	if (next >= ZDT_RX_FIFO_SIZE)
	{
		next = 0U;
	}
	s_rx_tail = next;
	return true;
}

void ZDT_UART2_IRQHandler(void)
{
	uint8_t byte;
	uint8_t next;

	if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
	{
		byte = (uint8_t)USART_ReceiveData(USART2);
		next = (uint8_t)(s_rx_head + 1U);
		if (next >= ZDT_RX_FIFO_SIZE)
		{
			next = 0U;
		}
		if (next == s_rx_tail)
		{
			++s_rx_overflow;
		}
		else
		{
			s_rx_fifo[s_rx_head] = byte;
			s_rx_head = next;
		}
	}
}

uint16_t ZDT_UART2_GetRxOverflow(void)
{
	return s_rx_overflow;
}
