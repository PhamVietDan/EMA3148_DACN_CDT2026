// Battery voltage ADC (ADC1 channel 16 on PA0, set up and started in board_h7.c). Any context.
#pragma once

#include <stdint.h>

#define BATTERY_ADC_FULL_SCALE 65535u  // 16-bit result (16x oversampled, >> 4)

// Latest conversion result, 0..BATTERY_ADC_FULL_SCALE (input 0..VREF+).
uint32_t battery_adc_raw(void);
