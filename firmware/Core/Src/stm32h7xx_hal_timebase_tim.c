// HAL time base on TIM6 (FreeRTOS owns SysTick). 1 kHz update interrupt -> HAL_IncTick() and the ESC watchdog
// (HAL_TIM_PeriodElapsedCallback in main.c). Written by hand for the H743 port (2026-11-20), after the CubeMX
// template used on the F405 (TIM7 there).
#include "stm32h7xx_hal.h"

TIM_HandleTypeDef htim6;

HAL_StatusTypeDef HAL_InitTick(uint32_t TickPriority)
{
    if (TickPriority >= (1UL << __NVIC_PRIO_BITS)) {
        return HAL_ERROR;
    }
    __HAL_RCC_TIM6_CLK_ENABLE();
    // TIM6 sits on APB1 (D2PPRE1): its kernel clock is PCLK1, x2 when the APB1 prescaler is not 1.
    RCC_ClkInitTypeDef clk;
    uint32_t latency;
    HAL_RCC_GetClockConfig(&clk, &latency);
    uint32_t tim_clk = HAL_RCC_GetPCLK1Freq();
    if (clk.APB1CLKDivider != RCC_APB1_DIV1) {
        tim_clk *= 2u;
    }
    htim6.Instance = TIM6;
    htim6.Init.Prescaler = tim_clk / 1000000u - 1u;  // 1 MHz
    htim6.Init.Period = 1000u - 1u;                  // 1 kHz
    htim6.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim6) != HAL_OK) {
        return HAL_ERROR;
    }
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, TickPriority, 0u);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
    uwTickPrio = TickPriority;
    return HAL_TIM_Base_Start_IT(&htim6);
}

void HAL_SuspendTick(void)
{
    __HAL_TIM_DISABLE_IT(&htim6, TIM_IT_UPDATE);
}

void HAL_ResumeTick(void)
{
    __HAL_TIM_ENABLE_IT(&htim6, TIM_IT_UPDATE);
}
