// ADC1 runs in continuous mode with overrun = overwrite, so DR always holds the latest oversampled result.
#include "bsp/battery_adc.h"

#include "bsp/board_h7.h"

uint32_t battery_adc_raw(void)
{
    return ADC1->DR & 0xFFFFu;
}
