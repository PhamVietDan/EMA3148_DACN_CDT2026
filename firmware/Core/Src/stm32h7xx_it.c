// Core exception handlers and the interrupts owned by Core/ (HAL time base, USB). Written by hand for the H743
// port (2026-11-20). SVC/PendSV/SysTick belong to FreeRTOS (FreeRTOSConfig.h maps them); peripheral IRQ
// handlers live next to their driver in App/bsp/board_h7.c.
#include "main.h"
#include "stm32h7xx_it.h"

#include "bsp/pwm_esc.h"

extern PCD_HandleTypeDef hpcd_USB_OTG_FS;
extern TIM_HandleTypeDef htim6;

// Faults: motors to the stop pulse first (no MCU watchdog in this design), then halt for the debugger.
static void fault_halt(void)
{
    esc_emergency_stop();
    __disable_irq();
    for (;;) {
    }
}

void NMI_Handler(void)
{
    fault_halt();
}

void HardFault_Handler(void)
{
    fault_halt();
}

void MemManage_Handler(void)
{
    fault_halt();
}

void BusFault_Handler(void)
{
    fault_halt();
}

void UsageFault_Handler(void)
{
    fault_halt();
}

void DebugMon_Handler(void)
{
}

void TIM6_DAC_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim6);
}

void OTG_FS_IRQHandler(void)
{
    HAL_PCD_IRQHandler(&hpcd_USB_OTG_FS);
}
