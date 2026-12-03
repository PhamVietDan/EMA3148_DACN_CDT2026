// STM32H743 board layer, see board_h7.h. HAL init calls, written by hand (no CubeMX peripheral code).
// Clocks seen by the peripherals (main.c SystemClock_Config, reset-default kernel clock muxes):
//   SPI1 kernel = PLL1Q 100 MHz; USART1 = PCLK2 100 MHz; USART2/3, UART4, I2C1 = PCLK1 100 MHz;
//   TIM3 = 2 x PCLK1 = 200 MHz.
// D-cache is off (main.c), so DMA buffers in AXI SRAM (.bss, RAM_D1) need no cache maintenance. DMA1/DMA2
// reach AXI SRAM through the D2->D1 bus bridge; they cannot reach DTCM, which the linker script does not use.
//
// NVIC priorities (FreeRTOS: API calls allowed at >= 5): IMU EXTI + SPI DMA 5 (as the F405), SBUS 6,
// flow / GPS / radio 7. HAL tick TIM6 is at 0 (main.c, ESC watchdog).
#include "bsp/board_h7.h"

#include <stdbool.h>

SPI_HandleTypeDef hspi1;
I2C_HandleTypeDef hi2c1;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim15;
UART_HandleTypeDef huart_rc;
UART_HandleTypeDef huart_flow;
UART_HandleTypeDef huart_gps;
UART_HandleTypeDef huart_link;

static DMA_HandleTypeDef hdma_rc_rx;
static DMA_HandleTypeDef hdma_flow_rx;
static DMA_HandleTypeDef hdma_gps_rx;
static DMA_HandleTypeDef hdma_link_rx;
static DMA_HandleTypeDef hdma_link_tx;
static DMA_HandleTypeDef hdma_spi1_rx;
static DMA_HandleTypeDef hdma_spi1_tx;

static void pin_af(GPIO_TypeDef *port, uint32_t pins, uint32_t mode, uint32_t pull, uint32_t speed, uint32_t af)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = pins;
    g.Mode = mode;
    g.Pull = pull;
    g.Speed = speed;
    g.Alternate = af;
    HAL_GPIO_Init(port, &g);
}

static void gpio_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();  // HSE pins

    // Output levels before the pins become outputs: IMU deselected, buzzer off.
    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
    GPIO_InitTypeDef g = {0};
    g.Pin = IMU_CS_Pin;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(IMU_CS_GPIO_Port, &g);
    g.Pin = BUZZER_Pin;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(BUZZER_GPIO_Port, &g);

    // IMU INT1: rising edge (push-pull, active high, configured in the IMU driver). The callback ignores edges
    // until spi_imu_stream_start().
    g.Pin = IMU_INT_Pin;
    g.Mode = GPIO_MODE_IT_RISING;
    g.Pull = GPIO_PULLDOWN;  // defined level while the IMU is unconfigured
    HAL_GPIO_Init(IMU_INT_GPIO_Port, &g);
    HAL_NVIC_SetPriority(EXTI3_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(EXTI3_IRQn);
}

static void dma_init(DMA_HandleTypeDef *h, DMA_Stream_TypeDef *stream, uint32_t request, uint32_t direction,
                     uint32_t mode, uint32_t priority, IRQn_Type irq, uint32_t irq_prio)
{
    h->Instance = stream;
    h->Init.Request = request;
    h->Init.Direction = direction;
    h->Init.PeriphInc = DMA_PINC_DISABLE;
    h->Init.MemInc = DMA_MINC_ENABLE;
    h->Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    h->Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    h->Init.Mode = mode;
    h->Init.Priority = priority;
    h->Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(h) != HAL_OK) {
        Error_Handler();
    }
    HAL_NVIC_SetPriority(irq, irq_prio, 0);
    HAL_NVIC_EnableIRQ(irq);
}

// 8 data bits unless parity (then 9 incl. parity), 16x oversampling, FIFO off. Overrun detection is disabled
// on the byte streams read from circular DMA (flow, GPS, radio): a lost byte is caught by the frame checksums,
// while an ORE would make HAL abort the DMA. SBUS keeps it so a corrupted frame is dropped (rc_uart.c).
static void uart_init(UART_HandleTypeDef *h, USART_TypeDef *inst, uint32_t baud, uint32_t parity,
                      uint32_t stop, uint32_t mode, bool overrun_off, IRQn_Type irq, uint32_t irq_prio)
{
    h->Instance = inst;
    h->Init.BaudRate = baud;
    h->Init.WordLength = (parity == UART_PARITY_NONE) ? UART_WORDLENGTH_8B : UART_WORDLENGTH_9B;
    h->Init.StopBits = stop;
    h->Init.Parity = parity;
    h->Init.Mode = mode;
    h->Init.HwFlowCtl = UART_HWCONTROL_NONE;
    h->Init.OverSampling = UART_OVERSAMPLING_16;
    h->Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    h->Init.ClockPrescaler = UART_PRESCALER_DIV1;
    h->AdvancedInit.AdvFeatureInit = overrun_off ? UART_ADVFEATURE_RXOVERRUNDISABLE_INIT : UART_ADVFEATURE_NO_INIT;
    h->AdvancedInit.OverrunDisable = UART_ADVFEATURE_OVERRUN_DISABLE;
    if (HAL_UART_Init(h) != HAL_OK || HAL_UARTEx_DisableFifoMode(h) != HAL_OK) {
        Error_Handler();
    }
    HAL_NVIC_SetPriority(irq, irq_prio, 0);
    HAL_NVIC_EnableIRQ(irq);
}

static void uarts_init(void)
{
    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_USART3_CLK_ENABLE();
    __HAL_RCC_UART4_CLK_ENABLE();

    // SBUS: 100000 baud, 8E2 (9-bit frame incl. parity), RX only, not inverted (same receiver output as the F405).
    pin_af(GPIOB, GPIO_PIN_11, GPIO_MODE_AF_PP, GPIO_PULLUP, GPIO_SPEED_FREQ_LOW, GPIO_AF7_USART3);
    uart_init(&huart_rc, USART3, 100000u, UART_PARITY_EVEN, UART_STOPBITS_2, UART_MODE_RX, false, USART3_IRQn, 6);
    dma_init(&hdma_rc_rx, DMA1_Stream0, DMA_REQUEST_USART3_RX, DMA_PERIPH_TO_MEMORY, DMA_CIRCULAR,
             DMA_PRIORITY_HIGH, DMA1_Stream0_IRQn, 6);
    __HAL_LINKDMA(&huart_rc, hdmarx, hdma_rc_rx);

    // MTF-01P: 115200 8N1.
    pin_af(GPIOA, GPIO_PIN_9 | GPIO_PIN_10, GPIO_MODE_AF_PP, GPIO_PULLUP, GPIO_SPEED_FREQ_LOW, GPIO_AF7_USART1);
    uart_init(&huart_flow, USART1, 115200u, UART_PARITY_NONE, UART_STOPBITS_1, UART_MODE_TX_RX, true,
              USART1_IRQn, 7);
    dma_init(&hdma_flow_rx, DMA1_Stream1, DMA_REQUEST_USART1_RX, DMA_PERIPH_TO_MEMORY, DMA_CIRCULAR,
             DMA_PRIORITY_MEDIUM, DMA1_Stream1_IRQn, 7);
    __HAL_LINKDMA(&huart_flow, hdmarx, hdma_flow_rx);

    // GPS: 115200 8N1 (the receiver is configured to it by app code, as on the F405).
    pin_af(GPIOC, GPIO_PIN_10 | GPIO_PIN_11, GPIO_MODE_AF_PP, GPIO_PULLUP, GPIO_SPEED_FREQ_LOW, GPIO_AF8_UART4);
    uart_init(&huart_gps, UART4, 115200u, UART_PARITY_NONE, UART_STOPBITS_1, UART_MODE_TX_RX, true, UART4_IRQn, 7);
    dma_init(&hdma_gps_rx, DMA1_Stream2, DMA_REQUEST_UART4_RX, DMA_PERIPH_TO_MEMORY, DMA_CIRCULAR,
             DMA_PRIORITY_LOW, DMA1_Stream2_IRQn, 7);
    __HAL_LINKDMA(&huart_gps, hdmarx, hdma_gps_rx);

    // HC-05 radio: baud set in uart_link_init() (UART_LINK_BAUD), 8N1, RX circular + TX normal DMA.
    pin_af(GPIOD, GPIO_PIN_5 | GPIO_PIN_6, GPIO_MODE_AF_PP, GPIO_PULLUP, GPIO_SPEED_FREQ_LOW, GPIO_AF7_USART2);
    uart_init(&huart_link, USART2, 115200u, UART_PARITY_NONE, UART_STOPBITS_1, UART_MODE_TX_RX, true,
              USART2_IRQn, 7);
    dma_init(&hdma_link_rx, DMA1_Stream3, DMA_REQUEST_USART2_RX, DMA_PERIPH_TO_MEMORY, DMA_CIRCULAR,
             DMA_PRIORITY_LOW, DMA1_Stream3_IRQn, 7);
    __HAL_LINKDMA(&huart_link, hdmarx, hdma_link_rx);
    dma_init(&hdma_link_tx, DMA1_Stream4, DMA_REQUEST_USART2_TX, DMA_MEMORY_TO_PERIPH, DMA_NORMAL,
             DMA_PRIORITY_LOW, DMA1_Stream4_IRQn, 7);
    __HAL_LINKDMA(&huart_link, hdmatx, hdma_link_tx);
}

// SPI1 master, mode 0 (CPOL 0, CPHA 1st edge), 8-bit, MSB first, software CS (PA4), 100 MHz / 8 = 12.5 MHz.
// Mode and speed to be checked against the ICM-42688 datasheet with the IMU driver (milestone H1).
static void spi1_init(void)
{
    __HAL_RCC_SPI1_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();
    pin_af(GPIOA, GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_VERY_HIGH,
           GPIO_AF5_SPI1);
    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi1.Init.NSS = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial = 0x7;
    hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    hspi1.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
    hspi1.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
    hspi1.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
    hspi1.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
    hspi1.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
    hspi1.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
    hspi1.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
    hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_ENABLE;  // SCK stays low between transfers
    hspi1.Init.IOSwap = SPI_IO_SWAP_DISABLE;
    if (HAL_SPI_Init(&hspi1) != HAL_OK) {
        Error_Handler();
    }
    dma_init(&hdma_spi1_rx, DMA2_Stream0, DMA_REQUEST_SPI1_RX, DMA_PERIPH_TO_MEMORY, DMA_NORMAL,
             DMA_PRIORITY_VERY_HIGH, DMA2_Stream0_IRQn, 5);
    __HAL_LINKDMA(&hspi1, hdmarx, hdma_spi1_rx);
    dma_init(&hdma_spi1_tx, DMA2_Stream1, DMA_REQUEST_SPI1_TX, DMA_MEMORY_TO_PERIPH, DMA_NORMAL,
             DMA_PRIORITY_HIGH, DMA2_Stream1_IRQn, 5);
    __HAL_LINKDMA(&hspi1, hdmatx, hdma_spi1_tx);
    HAL_NVIC_SetPriority(SPI1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(SPI1_IRQn);
}

// I2C1 at ~400 kHz from the 100 MHz kernel clock. VERIFY: TIMINGR worked out from RM0433 §47.4.9 (I2C timings)
// with PRESC 3 (tPRESC 40 ns), fast-mode limits tr 300 ns, tf 300 ns, analog filter on:
//   SCLL 32 -> tLOW 1.32 us (>= 1.3), SCLH 19 -> tHIGH 0.8 us (+ sync, >= 0.6), period ~2.4-2.6 us;
//   SCLDEL 9 -> 400 ns >= tr + tSU;DAT 100 ns; SDADEL 6 -> 250 ns within [220, 300] ns.
// The bus only carries the IST8310 and the DPS310 (both 400 kHz parts): a slightly slower clock is harmless.
#define I2C1_TIMING ((3u << 28) | (9u << 20) | (6u << 16) | (19u << 8) | 32u)

static void i2c1_init(void)
{
    __HAL_RCC_I2C1_CLK_ENABLE();
    pin_af(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_MODE_AF_OD, GPIO_NOPULL, GPIO_SPEED_FREQ_LOW, GPIO_AF4_I2C1);
    hi2c1.Instance = I2C1;
    hi2c1.Init.Timing = I2C1_TIMING;
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0;
    hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK || HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK ||
        HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK) {
        Error_Handler();
    }
}

// TIM3 PWM for the ESCs: 200 MHz / (199 + 1) = 1 MHz tick (1 us per count). The period and the stop pulse are
// loaded by pwm_esc_init() before the outputs start.
static void tim3_init(void)
{
    __HAL_RCC_TIM3_CLK_ENABLE();
    pin_af(GPIOC, GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9, GPIO_MODE_AF_PP, GPIO_PULLDOWN,
           GPIO_SPEED_FREQ_LOW, GPIO_AF2_TIM3);
    htim3.Instance = TIM3;
    htim3.Init.Prescaler = 199u;
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = 3999u;
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&htim3) != HAL_OK) {
        Error_Handler();
    }
    TIM_OC_InitTypeDef oc = {0};
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = 0;  // no pulse until pwm_esc_init() loads the stop value
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    const uint32_t ch[4] = {TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4};
    for (int i = 0; i < 4; i++) {
        if (HAL_TIM_PWM_ConfigChannel(&htim3, &oc, ch[i]) != HAL_OK) {
            Error_Handler();
        }
    }
}

// WS2812 on PB0 = TIM1_CH2N (AF1, DS12110 alternate-function table). 200 MHz / (249 + 1) = 800 kHz bit slots
// (1.25 us); CCR2 = high time in 5 ns counts. Only the N output is enabled, so OC2N = OC2REF (CC2NP 0, no
// dead time; RM0433 "output control bits for complementary channels"). The timer runs all the time with CCR2 0
// (line low); bsp/ws2812.c streams one CCR2 value per update event through DMA2 Stream2 (request TIM1_UP).
static DMA_HandleTypeDef hdma_led;

static void tim1_led_init(void)
{
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();
    pin_af(GPIOB, GPIO_PIN_0, GPIO_MODE_AF_PP, GPIO_PULLDOWN, GPIO_SPEED_FREQ_HIGH, GPIO_AF1_TIM1);
    htim1.Instance = TIM1;
    htim1.Init.Prescaler = 0;
    htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim1.Init.Period = 249u;
    htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) {
        Error_Handler();
    }
    TIM_OC_InitTypeDef oc = {0};
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = 0;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    oc.OCIdleState = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_2) != HAL_OK) {  // sets OC2PE (CCR2 preload)
        Error_Handler();
    }
    // Memory -> TIM1->CCR2, 32-bit, one word per update; no interrupt (ws2812.c polls the stream EN bit).
    hdma_led.Instance = DMA2_Stream2;
    hdma_led.Init.Request = DMA_REQUEST_TIM1_UP;
    hdma_led.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_led.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_led.Init.MemInc = DMA_MINC_ENABLE;
    hdma_led.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    hdma_led.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
    hdma_led.Init.Mode = DMA_NORMAL;
    hdma_led.Init.Priority = DMA_PRIORITY_MEDIUM;
    hdma_led.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_led) != HAL_OK) {
        Error_Handler();
    }
    __HAL_TIM_ENABLE_DMA(&htim1, TIM_DMA_UPDATE);
    if (HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2) != HAL_OK) {  // CC2NE, MOE, counter on
        Error_Handler();
    }
}

// Buzzer on PE5 = TIM15_CH1 (AF4, DS12110). 200 MHz / (199 + 1) = 1 MHz tick; bsp/buzzer.c writes ARR (pitch)
// and CCR1 (0 = silent, ARR + 1 = steady on, half = tone). Works for an active buzzer (gated at the note
// frequency: rough tone) and a passive one.
static void tim15_buzzer_init(void)
{
    __HAL_RCC_TIM15_CLK_ENABLE();
    pin_af(GPIOE, GPIO_PIN_5, GPIO_MODE_AF_PP, GPIO_PULLDOWN, GPIO_SPEED_FREQ_LOW, GPIO_AF4_TIM15);
    htim15.Instance = TIM15;
    htim15.Init.Prescaler = 199u;
    htim15.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim15.Init.Period = 999u;
    htim15.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim15.Init.RepetitionCounter = 0;
    htim15.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&htim15) != HAL_OK) {
        Error_Handler();
    }
    TIM_OC_InitTypeDef oc = {0};
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = 0;  // silent
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    oc.OCIdleState = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    if (HAL_TIM_PWM_ConfigChannel(&htim15, &oc, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim15, TIM_CHANNEL_1) != HAL_OK) {  // also sets MOE (TIM15 has a break stage)
        Error_Handler();
    }
}

// Battery sense on PA0 = ADC1_INP16 (DS12110 pin table; RM0433 ADC1 channel 16 on PA0 needs PCSEL, set by
// HAL_ADC_ConfigChannel). Kernel clock: per_ck (CKPERSEL reset value = HSI 64 MHz, left on by SystemClock_Config)
// / 4 = 16 MHz; rev V divides it by 2 again (HAL sets BOOST from that). The input comes from the LMV358 follower
// through 470 ohm / 470 nF, so the source impedance is low: 810.5 cycles is plenty. 16-bit, 16x oversampling
// with >> 4 (still 16-bit, ~1.7 ms per result), continuous conversion: bsp/battery_adc.c only reads DR.
ADC_HandleTypeDef hadc1;

static void adc1_init(void)
{
    __HAL_RCC_ADC_CONFIG(RCC_ADCCLKSOURCE_CLKP);
    __HAL_RCC_ADC12_CLK_ENABLE();
    GPIO_InitTypeDef g = {0};
    g.Pin = GPIO_PIN_0;
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &g);

    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV4;
    hadc1.Init.Resolution = ADC_RESOLUTION_16B;
    hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    hadc1.Init.LowPowerAutoWait = DISABLE;
    hadc1.Init.ContinuousConvMode = ENABLE;
    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;
    hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    hadc1.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
    hadc1.Init.OversamplingMode = ENABLE;
    hadc1.Init.Oversampling.Ratio = 16;
    hadc1.Init.Oversampling.RightBitShift = ADC_RIGHTBITSHIFT_4;
    hadc1.Init.Oversampling.TriggeredMode = ADC_TRIGGEREDMODE_SINGLE_TRIGGER;
    hadc1.Init.Oversampling.OversamplingStopReset = ADC_REGOVERSAMPLING_CONTINUED_MODE;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) {
        Error_Handler();
    }
    ADC_ChannelConfTypeDef ch = {0};
    ch.Channel = ADC_CHANNEL_16;
    ch.Rank = ADC_REGULAR_RANK_1;
    ch.SamplingTime = ADC_SAMPLETIME_810CYCLES_5;
    ch.SingleDiff = ADC_SINGLE_ENDED;
    ch.OffsetNumber = ADC_OFFSET_NONE;
    ch.Offset = 0;
    if (HAL_ADC_ConfigChannel(&hadc1, &ch) != HAL_OK ||
        HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED) != HAL_OK ||
        HAL_ADC_Start(&hadc1) != HAL_OK) {
        Error_Handler();
    }
}

void board_init(void)
{
    gpio_init();
    tim3_init();
    tim1_led_init();
    tim15_buzzer_init();
    adc1_init();
    uarts_init();
    spi1_init();
    i2c1_init();
}

// ---- interrupt handlers (names from startup_stm32h743vitx.s) ----
void EXTI3_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(IMU_INT_Pin);
}

void SPI1_IRQHandler(void)
{
    HAL_SPI_IRQHandler(&hspi1);
}

void DMA2_Stream0_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_spi1_rx);
}

void DMA2_Stream1_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_spi1_tx);
}

void USART3_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart_rc);
}

void DMA1_Stream0_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_rc_rx);
}

void USART1_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart_flow);
}

void DMA1_Stream1_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_flow_rx);
}

void UART4_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart_gps);
}

void DMA1_Stream2_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_gps_rx);
}

void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart_link);
}

void DMA1_Stream3_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_link_rx);
}

void DMA1_Stream4_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_link_tx);
}
