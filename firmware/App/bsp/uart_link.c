// Ground-station radio link on USART2 (HC-05), see uart_link.h. Same text protocol as USB.
// TX: ring -> HAL DMA chunk (DMA1_Stream4). RX: HAL circular DMA (DMA1_Stream3), no receive interrupt
// callback, polled by task_telem; overrun detection off (board_h7.c).
#include "bsp/uart_link.h"

#include "bsp/board_h7.h"

#define TX_RING_SIZE 4096u  // power of two
#define RX_BUF_SIZE  512u   // DMA ring: > 20 ms of line rate, the task_telem polling period
// ~17 ms at 115200 baud: done before the next 20 ms flush (a longer chunk would make every other flush find
// the DMA busy and halve the rate). ~10 KB/s.
#define TX_CHUNK_MAX 200u

// Indices are free-running; (head - tail) is the fill level even after wrap-around.
static uint8_t tx_ring[TX_RING_SIZE];
static uint32_t tx_head;
static uint32_t tx_tail;
static uint8_t tx_chunk[TX_CHUNK_MAX];  // read by DMA until gState returns to READY (AXI SRAM, D-cache off)

static uint8_t rx_buf[RX_BUF_SIZE];  // written by DMA
static uint32_t rx_tail;             // next index to read; only the reader task

static void rx_start(void)
{
    rx_tail = 0u;
    (void)HAL_UART_Receive_DMA(&huart_link, rx_buf, RX_BUF_SIZE);
}

void uart_link_init(void)
{
    if (huart_link.Init.BaudRate != UART_LINK_BAUD) {
        huart_link.Init.BaudRate = UART_LINK_BAUD;
        if (HAL_UART_Init(&huart_link) != HAL_OK) {
            return;  // link stays silent; USB still works
        }
    }
    rx_start();
}

size_t uart_link_tx_free(void)
{
    return TX_RING_SIZE - (tx_head - tx_tail);
}

// Same locking as usb_cdc_port_write: several tasks may write, PRIMASK also works before the scheduler.
size_t uart_link_write(const void *data, size_t len)
{
    const uint8_t *src = data;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t space = TX_RING_SIZE - (tx_head - tx_tail);
    if (len > space) {
        len = space;
    }
    for (size_t i = 0; i < len; i++) {
        tx_ring[(tx_head + i) & (TX_RING_SIZE - 1u)] = src[i];
    }
    tx_head += (uint32_t)len;
    __set_PRIMASK(primask);
    return len;
}

void uart_link_flush(void)
{
    if (huart_link.gState != HAL_UART_STATE_READY) {
        return;  // previous chunk still in flight
    }
    uint32_t n = tx_head - tx_tail;
    if (n == 0u) {
        return;
    }
    if (n > TX_CHUNK_MAX) {
        n = TX_CHUNK_MAX;
    }
    for (uint32_t i = 0; i < n; i++) {
        tx_chunk[i] = tx_ring[(tx_tail + i) & (TX_RING_SIZE - 1u)];
    }
    if (HAL_UART_Transmit_DMA(&huart_link, tx_chunk, (uint16_t)n) == HAL_OK) {
        tx_tail += n;
    }
}

size_t uart_link_read(void *dst, size_t max_len)
{
    if (huart_link.RxState != HAL_UART_STATE_BUSY_RX) {
        (void)HAL_UART_AbortReceive(&huart_link);
        rx_start();
        return 0u;
    }
    uint8_t *out = dst;
    uint32_t head = RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(huart_link.hdmarx);  // counts down, reloads at 0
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
