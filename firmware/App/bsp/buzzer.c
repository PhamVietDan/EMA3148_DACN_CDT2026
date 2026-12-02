// Buzzer on PE5: TIM15 runs at a 1 MHz tick; ARR sets the pitch, CCR1 the duty. ARR/CCR preload: a change
// takes effect at the end of the current period (no glitch).
#include "bsp/buzzer.h"

#include "bsp/board_h7.h"

#define TICK_HZ 1000000u

static uint32_t duty_pct = 50u;  // 50 %: strongest fundamental; lower = quieter, thinner tone

void buzzer_set_duty(uint32_t pct)
{
    duty_pct = (pct < 5u) ? 5u : (pct > 50u) ? 50u : pct;
}

void buzzer_tone(uint32_t hz)
{
    if (hz == 0u) {
        TIM15->CCR1 = 0u;
        return;
    }
    if (hz == BUZZER_STEADY) {
        TIM15->CCR1 = TIM15->ARR + 1u;  // above ARR: always high in PWM mode 1
        return;
    }
    if (hz < 100u) {
        hz = 100u;
    } else if (hz > 10000u) {
        hz = 10000u;
    }
    uint32_t period = TICK_HZ / hz;
    TIM15->ARR = period - 1u;
    TIM15->CCR1 = period * duty_pct / 100u;
}
