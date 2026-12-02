// STM32H743 board layer (DevEBox core board on the drone carrier, schematic drone_stm32h743vit6_module,
// netlist read 2026-11-20). Every pin, DMA stream and interrupt of the application is set up here, in code:
// the CubeMX project only provided the startup file, linker script, clock tree and HAL (user, 2026-11-20).
//
//   IMU ICM-42688   SPI1   PA5 SCK, PA6 MISO, PA7 MOSI (AF5), CS PA4, INT1 PA3 (EXTI3)
//   ESC x4          TIM3   PC6 CH1, PC7 CH2, PC8 CH3, PC9 CH4 (AF2) -> motor connector J6 pins 4..1
//   SBUS receiver   USART3 PB11 RX (AF7)
//   MTF-01P flow    USART1 PA9 TX, PA10 RX (AF7)
//   GPS GEP-M10DI   UART4  PC10 TX, PC11 RX (AF8)
//   Compass + baro  I2C1   PB8 SCL, PB9 SDA (AF4)
//   HC-05 radio     USART2 PD5 TX, PD6 RX (AF7)
//   USB CDC         OTG_FS PA11/PA12 (USB_DEVICE/Target/usbd_conf.c)
//   Buzzer          PE5 TIM15_CH1 (AF4) PWM -> BC817 (high = on)
//   RGB LED WS2812  PB0 TIM1_CH2N (AF1), CCR2 reloaded by DMA2 Stream2 on TIM1 update
//   Battery         PA0 ADC1_INP16, 9k/1k divider (R16/R17) + LMV358 follower + 470R/470nF (bsp/battery_adc.c)
#pragma once

#include "main.h"

#define IMU_CS_GPIO_Port  GPIOA
#define IMU_CS_Pin        GPIO_PIN_4
#define IMU_INT_GPIO_Port GPIOA
#define IMU_INT_Pin       GPIO_PIN_3
#define BUZZER_GPIO_Port  GPIOE
#define BUZZER_Pin        GPIO_PIN_5

extern SPI_HandleTypeDef hspi1;
extern I2C_HandleTypeDef hi2c1;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim1;   // WS2812 bit timing (bsp/ws2812.c)
extern TIM_HandleTypeDef htim15;  // buzzer PWM (bsp/buzzer.c)
extern ADC_HandleTypeDef hadc1;   // battery voltage, continuous conversion (bsp/battery_adc.c)
extern UART_HandleTypeDef huart_rc;    // USART3, SBUS
extern UART_HandleTypeDef huart_flow;  // USART1, MTF-01P
extern UART_HandleTypeDef huart_gps;   // UART4
extern UART_HandleTypeDef huart_link;  // USART2, HC-05

// Before the scheduler, after SystemClock_Config(). Leaves IMU CS high, buzzer off, TIM3 configured (the ESC
// outputs start in pwm_esc_init()).
void board_init(void);
