// GEP-M10DI GPS on UART4, see gps_uart.h. HAL circular RX DMA; overrun detection is off (board_h7.c), so the
// stream only stops on a DMA error, and is then restarted on the next read.
#include "bsp/gps_uart.h"

#include "bsp/board_h7.h"

#define RX_BUF_SIZE 512u  // ~44 ms at 115200 baud; a NAV-PVT frame is 100 bytes, task_slow polls every ~10 ms

static uint8_t rx_buf[RX_BUF_SIZE];  // DMA target: AXI SRAM (D-cache off)
static uint32_t rx_tail;

void gps_uart_start(void)
{
    rx_tail = 0u;
    (void)HAL_UART_Receive_DMA(&huart_gps, rx_buf, RX_BUF_SIZE);
}

size_t gps_uart_read(void *dst, size_t max_len)
{
    if (huart_gps.RxState != HAL_UART_STATE_BUSY_RX) {
        (void)HAL_UART_AbortReceive(&huart_gps);
        gps_uart_start();
        return 0u;
    }
    uint8_t *out = dst;
    uint32_t head = RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(huart_gps.hdmarx);  // NDTR counts down, reloads at 0
    if (head >= RX_BUF_SIZE) {
        head = 0u;
    }
    size_t n = 0;
    while (rx_tail != head && n < max_len) {
        out[n++] = rx_buf[rx_tail];
        rx_tail = (rx_tail + 1u) % RX_BUF_SIZE;
    }
    return n;
}

void gps_uart_write(const void *data, size_t len)
{
    (void)HAL_UART_Transmit(&huart_gps, (const uint8_t *)data, (uint16_t)len, 20u);
}
