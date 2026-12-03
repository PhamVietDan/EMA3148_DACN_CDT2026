// WS2812B / SK6812 RGB LED on PB0 (TIM1_CH2N + DMA2 Stream2, set up in board_h7.c). Task context only.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define WS2812_COUNT 1u  // LEDs on the chain (one 5050 LED on the carrier)

// Sends one colour to every LED. Returns false (nothing sent) while the previous frame is still going out
// (~40 us per LED).
bool ws2812_set_all(uint8_t r, uint8_t g, uint8_t b);

// Register snapshot for bring-up (LEDDIAG command).
typedef struct {
    uint32_t frames;        // frames started
    uint32_t dma_lisr;      // DMA2 LISR (stream 2 flags = bits 16..21) of the last finished frame
    uint32_t dma_ndtr;      // words left in the current frame (0 = done)
    uint32_t dma_cr;        // DMA2_Stream2->CR
    uint32_t dmamux;        // DMAMUX1_Channel10->CCR (request id, 15 = TIM1_UP)
    uint32_t tim_cr1, tim_dier, tim_ccer, tim_ccmr1, tim_bdtr, tim_arr, tim_ccr2;
    uint32_t pb0_mode, pb0_af;  // MODER bits (2 = AF), AFRL bits (1 = TIM1)
} ws2812_diag_t;
void ws2812_get_diag(ws2812_diag_t *d);
