// Cycle-accurate time from DWT->CYCCNT (400 MHz).
#include "bsp/time_us.h"

void time_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    // Cortex-M7: the DWT registers are write-locked until the CoreSight lock access key is written
    // (ARM CoreSight LAR, key 0xC5ACCE55); without it CYCCNT stays at 0 when no debugger is attached.
    DWT->LAR = 0xC5ACCE55u;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}
