#ifndef __ZDT_UART2_H
#define __ZDT_UART2_H

#include <stdbool.h>
#include <stdint.h>

/*
 * X42S TTL link:
 *   PA2 / USART2_TX -> driver RX
 *   PA3 / USART2_RX <- driver TX
 * USART1 PA9/PA10 is used separately by MaixCAM.
 */
void ZDT_UART2_Init(void);
bool ZDT_UART2_Send(const uint8_t *data, uint16_t length);
bool ZDT_UART2_ReadByte(uint8_t *byte);
void ZDT_UART2_IRQHandler(void);
uint16_t ZDT_UART2_GetRxOverflow(void);

#endif
