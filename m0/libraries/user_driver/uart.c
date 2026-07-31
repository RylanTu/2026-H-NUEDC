#include "uart.h"

void UART_send_char(UART_Regs *uart, const uint8_t chr)
{
    (void)uart;
    uart_write_byte(DEBUG_UART_INDEX, chr);
}

void UART_send_string(UART_Regs *uart, const char *str)
{
    (void)uart;
    uart_write_string(DEBUG_UART_INDEX, str);
}