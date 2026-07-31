#ifndef UART_H
#define UART_H

#include "zf_common_headfile.h"



void UART_send_string(UART_Regs *uart, const char *str);
void UART_send_char(UART_Regs *uart, const uint8_t chr);

#endif