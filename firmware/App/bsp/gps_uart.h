// GEP-M10DI GPS on UART4 (PC10 TX -> GPS RX, PC11 RX <- GPS TX; connector J8), 115200 8N1 (board_h7.c).
// RX by circular DMA (DMA1_Stream2), polled by task_slow.
#pragma once

#include <stddef.h>
#include <stdint.h>

void gps_uart_start(void);                        // task_slow
size_t gps_uart_read(void *dst, size_t max_len);  // task_slow only
// Blocking (~0.09 ms per byte): only for the short configuration frames, while disarmed.
void gps_uart_write(const void *data, size_t len);
