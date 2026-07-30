#ifndef DEBUG_UART_H
#define DEBUG_UART_H

#include <stdint.h>

void debug_uart_init(uint32_t baud);
void debug_uart_task(uint32_t now);

#endif
