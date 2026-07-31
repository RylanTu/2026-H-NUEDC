#ifndef SERIAL_LINKS_H
#define SERIAL_LINKS_H

#include <stdbool.h>
#include <stdint.h>

/*
 * USART1 PA9/PA10  : F103 <-> MaixCAM
 * USART2 PA2/PA3   : F103 <-> X42S (owned by zdt_uart2)
 * USART3 PB10/PB11 : F103 <-> MSPM0G3507
 */
void SerialLinks_Init(void);

bool SerialLinks_CameraReadByte(uint8_t *byte);
bool SerialLinks_M0ReadByte(uint8_t *byte);
bool SerialLinks_CameraWrite(const uint8_t *data, uint16_t length);
bool SerialLinks_M0Write(const uint8_t *data, uint16_t length);

void SerialLinks_USART1_IRQHandler(void);
void SerialLinks_USART3_IRQHandler(void);

uint16_t SerialLinks_GetCameraRxOverflow(void);
uint16_t SerialLinks_GetM0RxOverflow(void);
uint16_t SerialLinks_GetTxOverflow(void);

#endif
