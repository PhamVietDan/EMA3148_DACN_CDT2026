// TDK InvenSense ICM-42688-P over SPI: init/config and burst decoding. Sensor frame, SI units. RTOS-agnostic.
// Register addresses/values checked against TDK DS-000347 v1.6 (2026-11-21, PDF from the user); AFSR bits
// (undocumented there) from PX4 InvenSense_ICM42688P_registers.hpp (BSD-3).
#include "drivers/icm42688.h"

#include "bsp/spi_imu.h"

// User bank 0
#define REG_DEVICE_CONFIG  0x11u
#define REG_INT_CONFIG     0x14u
#define REG_ACCEL_DATA_X1  0x1Fu  // ACCEL_X1..GYRO_Z0 = 0x1F..0x2A
#define REG_INTF_CONFIG0   0x4Cu
#define REG_INTF_CONFIG1   0x4Du
#define REG_PWR_MGMT0      0x4Eu
#define REG_GYRO_CONFIG0   0x4Fu
#define REG_ACCEL_CONFIG0  0x50u
#define REG_INT_CONFIG1    0x64u
#define REG_INT_SOURCE0    0x65u
#define REG_WHO_AM_I       0x75u
#define REG_BANK_SEL       0x76u

#define WHO_AM_I_VALUE     0x47u
#define DEVICE_SOFT_RESET  0x01u  // DEVICE_CONFIG bit0; wait 1 ms before the next register access

#define INT_CONFIG_VALUE   0x03u  // INT1 pulsed, push-pull, active high
#define INT_CONFIG1_VALUE  0x60u  // 8 µs pulse + de-assert disabled (required at ODR >= 4 kHz), ASYNC_RESET = 0
#define INTF_CONFIG0_VALUE 0x33u  // big-endian data and FIFO count (reset values) + I2C disabled (SPI only)
#define AFSR_MASK          0xC0u  // INTF_CONFIG1[7:6]: 10 = adaptive full-scale range (reset), 01 = off
#define AFSR_OFF           0x40u  // off: AFSR switching glitches the gyro output near ~±100 °/s
#define GYRO_CONFIG0_VALUE 0x04u  // ±2000 °/s (FS_SEL 0), ODR 4 kHz (ODR 4)
#define ACCEL_CONFIG0_VAL  0x04u  // ±16 g (FS_SEL 0), ODR 4 kHz (ODR 4)
#define INT_SOURCE0_VALUE  0x08u  // UI_DRDY_INT1_EN only (reset value 0x10 = RESET_DONE)
#define PWR_MGMT0_VALUE    0x0Fu  // gyro + accel low-noise mode, temperature sensor on

#define GYR_RAD_S_PER_LSB ((3.14159265f / 180.0f) / 16.4f)  // ±2000 °/s: 16.4 LSB/(°/s)
#define ACC_M_S2_PER_LSB  (9.80665f / 2048.0f)              // ±16 g: 2048 LSB/g
#define CLIP_LSB          32000                             // |raw| at or above this counts as saturated
#define INVALID_RAW       (-32768)                          // data register value with the sensor off

// In RAM (DMA source). First byte = read of ACCEL_DATA_X1; the chip auto-increments through GYRO_DATA_Z0.
static uint8_t burst_tx[ICM42688_BURST_LEN] = {0x80u | REG_ACCEL_DATA_X1};

// SPI read: addr|0x80, then data bytes (no dummy byte).
static int read_reg(uint8_t reg, uint8_t *value)
{
    uint8_t tx[2] = {(uint8_t)(0x80u | reg), 0};
    uint8_t rx[2];
    if (spi_imu_xfer_blocking(tx, rx, sizeof tx) != 0) {
        return -1;
    }
    *value = rx[1];
    return 0;
}

static int write_reg(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = {(uint8_t)(reg & 0x7Fu), value};
    uint8_t rx[2];
    return spi_imu_xfer_blocking(tx, rx, sizeof tx);
}

static int write_check(uint8_t reg, uint8_t value)
{
    uint8_t v = 0;
    if (write_reg(reg, value) != 0 || read_reg(reg, &v) != 0) {
        return -1;
    }
    return (v == value) ? 0 : 1;
}

icm42688_status_t icm42688_init(void (*delay_ms)(uint32_t ms), icm42688_info_t *info)
{
    uint8_t v = 0;
    *info = (icm42688_info_t){0};

    delay_ms(2);  // power-up
    // The first access selects SPI (the chip starts able to speak I2C or SPI): read twice, use the second.
    if (read_reg(REG_WHO_AM_I, &v) != 0 || read_reg(REG_WHO_AM_I, &v) != 0) {
        return ICM42688_ERR_SPI;
    }
    info->who_am_i = v;
    if (v != WHO_AM_I_VALUE) {
        return ICM42688_ERR_WHO_AM_I;
    }

    if (write_reg(REG_BANK_SEL, 0) != 0 || write_reg(REG_DEVICE_CONFIG, DEVICE_SOFT_RESET) != 0) {
        return ICM42688_ERR_SPI;
    }
    delay_ms(2);
    if (read_reg(REG_WHO_AM_I, &v) != 0 || read_reg(REG_WHO_AM_I, &v) != 0) {
        return ICM42688_ERR_SPI;
    }
    info->who_am_i = v;
    if (v != WHO_AM_I_VALUE) {
        return ICM42688_ERR_WHO_AM_I_AFTER_RESET;
    }

    // Sensors are off after reset: configuration registers may only change in that state (DS §12.9).
    uint8_t intf1 = 0;
    if (read_reg(REG_INTF_CONFIG1, &intf1) != 0) {
        return ICM42688_ERR_SPI;
    }
    intf1 = (uint8_t)((intf1 & (uint8_t)~AFSR_MASK) | AFSR_OFF);  // keep CLKSEL (PLL) and RTC_MODE
    int rc = 0;
    rc |= write_check(REG_INTF_CONFIG0, INTF_CONFIG0_VALUE);
    rc |= write_check(REG_INTF_CONFIG1, intf1);
    rc |= write_check(REG_INT_CONFIG, INT_CONFIG_VALUE);
    rc |= write_check(REG_INT_CONFIG1, INT_CONFIG1_VALUE);
    rc |= write_check(REG_GYRO_CONFIG0, GYRO_CONFIG0_VALUE);
    rc |= write_check(REG_ACCEL_CONFIG0, ACCEL_CONFIG0_VAL);
    rc |= write_check(REG_INT_SOURCE0, INT_SOURCE0_VALUE);
    if (rc < 0) {
        return ICM42688_ERR_SPI;
    }

    // No register write for 200 µs after PWR_MGMT0; gyro start-up 30 ms (reads are fine meanwhile).
    if (write_reg(REG_PWR_MGMT0, PWR_MGMT0_VALUE) != 0) {
        return ICM42688_ERR_SPI;
    }
    delay_ms(50);
    if (read_reg(REG_PWR_MGMT0, &info->pwr_mgmt0) != 0 ||
        read_reg(REG_ACCEL_CONFIG0, &info->accel_config0) != 0 ||
        read_reg(REG_GYRO_CONFIG0, &info->gyro_config0) != 0) {
        return ICM42688_ERR_SPI;
    }
    if (rc != 0 || info->pwr_mgmt0 != PWR_MGMT0_VALUE) {
        return ICM42688_ERR_CONFIG;
    }
    return ICM42688_OK;
}

const uint8_t *icm42688_burst_tx(void)
{
    return burst_tx;
}

uint8_t icm42688_decode_burst(const uint8_t *rx, float gyro_rad_s[3], float acc_m_s2[3])
{
    const uint8_t *d = &rx[1];  // skip the command byte
    uint8_t clip = 0;
    for (int i = 0; i < 3; i++) {
        int16_t a = (int16_t)((d[2 * i] << 8) | d[2 * i + 1]);
        int16_t g = (int16_t)((d[6 + 2 * i] << 8) | d[6 + 2 * i + 1]);
        if (a == INVALID_RAW || g == INVALID_RAW) {
            clip |= ICM42688_INVALID;
        }
        if (a >= CLIP_LSB || a <= -CLIP_LSB) {
            clip |= ICM42688_CLIP_ACC;
        }
        if (g >= CLIP_LSB || g <= -CLIP_LSB) {
            clip |= ICM42688_CLIP_GYRO;
        }
        acc_m_s2[i] = (float)a * ACC_M_S2_PER_LSB;
        gyro_rad_s[i] = (float)g * GYR_RAD_S_PER_LSB;
    }
    return clip;
}
