// WS2812B / SK6812 RGB LED: one 800 kHz PWM slot per bit, the duty set per slot by DMA (TIM1 update -> CCR2).
// Bit timing (WS2812B datasheet): T0H 0.4 us, T1H 0.8 us (+-150 ns), period 1.25 us; reset low >= 280 us
// (newer WS2812B parts; 50 us on old ones). Byte order G, R, B, MSB first.
#include "bsp/ws2812.h"

#include "bsp/board_h7.h"

#define T0H_COUNTS  80u   // 0.40 us at 200 MHz
#define T1H_COUNTS  160u  // 0.80 us
#define LEAD_SLOTS  1u    // first DMA word may land mid-slot: keep it low
#define TAIL_SLOTS  2u    // CCR2 ends at 0: the line then stays low (reset) until the next frame
#define FRAME_SLOTS (LEAD_SLOTS + 24u * WS2812_COUNT + TAIL_SLOTS)

// AXI SRAM (.bss): reachable by DMA2; D-cache is off, so no cache maintenance.
static uint32_t slots[FRAME_SLOTS];
static uint32_t frames;
static uint32_t last_lisr;

static void put_byte(uint32_t *dst, uint8_t v)
{
    for (int i = 0; i < 8; i++) {
        dst[i] = (v & (0x80u >> i)) ? T1H_COUNTS : T0H_COUNTS;
    }
}

bool ws2812_set_all(uint8_t r, uint8_t g, uint8_t b)
{
    DMA_Stream_TypeDef *s = DMA2_Stream2;
    if (s->CR & DMA_SxCR_EN) {
        return false;  // previous frame still streaming
    }
    for (uint32_t n = 0; n < WS2812_COUNT; n++) {
        uint32_t *d = &slots[LEAD_SLOTS + 24u * n];
        put_byte(&d[0], g);
        put_byte(&d[8], r);
        put_byte(&d[16], b);
    }
    // LEAD and TAIL slots stay 0 (.bss). Clear stream 2 flags (TC, HT, TE, DME, FE), then restart.
    last_lisr = DMA2->LISR;
    frames++;
    DMA2->LIFCR = DMA_LIFCR_CTCIF2 | DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTEIF2 | DMA_LIFCR_CDMEIF2 | DMA_LIFCR_CFEIF2;
    s->PAR = (uint32_t)&TIM1->CCR2;
    s->M0AR = (uint32_t)slots;
    s->NDTR = FRAME_SLOTS;
    s->CR |= DMA_SxCR_EN;
    return true;
}

void ws2812_get_diag(ws2812_diag_t *d)
{
    d->frames = frames;
    d->dma_lisr = (DMA2_Stream2->CR & DMA_SxCR_EN) ? last_lisr : DMA2->LISR;
    d->dma_ndtr = DMA2_Stream2->NDTR;
    d->dma_cr = DMA2_Stream2->CR;
    d->dmamux = DMAMUX1_Channel10->CCR;
    d->tim_cr1 = TIM1->CR1;
    d->tim_dier = TIM1->DIER;
    d->tim_ccer = TIM1->CCER;
    d->tim_ccmr1 = TIM1->CCMR1;
    d->tim_bdtr = TIM1->BDTR;
    d->tim_arr = TIM1->ARR;
    d->tim_ccr2 = TIM1->CCR2;
    d->pb0_mode = GPIOB->MODER & 3u;
    d->pb0_af = GPIOB->AFR[0] & 0xFu;
}
