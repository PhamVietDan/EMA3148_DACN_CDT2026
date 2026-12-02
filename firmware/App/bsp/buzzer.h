// Buzzer on PE5 (TIM15_CH1 PWM, set up in board_h7.c). Task context only.
#pragma once

#include <stdint.h>

// hz = 0: silent. hz = BUZZER_STEADY: output held high (an active buzzer sounds its own pitch).
// Otherwise a 50 % square wave at hz (clamped to 100..10000 Hz).
#define BUZZER_STEADY 0xFFFFFFFFu
void buzzer_tone(uint32_t hz);
// Square-wave duty for tones, 5..50 % (default 50). Takes effect from the next buzzer_tone().
void buzzer_set_duty(uint32_t pct);
