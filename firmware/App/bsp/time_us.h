// Cycle-accurate time from DWT->CYCCNT (CPU clock, 400 MHz on the H743). Wraps every ~10.7 s: only use uint32
// differences.
#pragma once

#include <stdint.h>
#include "main.h"

#define TIME_CYCLES_PER_US 400u  // SYSCLK 400 MHz, D1CPRE /1 (main.c SystemClock_Config)

void time_init(void);

static inline uint32_t time_cycles(void)
{
    return DWT->CYCCNT;
}

static inline uint32_t time_cycles_to_us(uint32_t cycles)
{
    return cycles / TIME_CYCLES_PER_US;
}
