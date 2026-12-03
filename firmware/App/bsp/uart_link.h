// Ground-station radio link on USART2 (PD5 TX, PD6 RX; header J11): HC-05 Bluetooth. Same text protocol as USB.
#pragma once

#include <stddef.h>
#include <stdint.h>

// 115200 baud = the HC-05 setting (AT+UART=115200,0,0): ~11.5 KB/s, so task_telem sends the radio a reduced
// stream (T lines at ~17 Hz, R at 2 Hz, DUMP/CAPTURE slower); USB keeps the full rate.
#define UART_LINK_BAUD 115200u

void   uart_link_init(void);  // before the scheduler, after board_init(): sets the baud rate, starts RX

// TX side: write from any task; flush only from task_telem (the single UART transmitter).
size_t uart_link_write(const void *data, size_t len);  // returns bytes queued; excess is dropped
void   uart_link_flush(void);                          // never blocks; starts one DMA chunk if idle
size_t uart_link_tx_free(void);

size_t uart_link_read(void *dst, size_t max_len);
