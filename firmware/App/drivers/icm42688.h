// TDK InvenSense ICM-42688-P over SPI: init/config and burst decoding. Sensor frame, SI units. RTOS-agnostic.
#pragma once

#include <stdint.h>

#define ICM42688_BURST_LEN 13u  // cmd + ACCEL_X..Z + GYRO_X..Z (6 x int16, big-endian)
#define ICM42688_ODR_HZ    4000.0f

typedef enum {
    ICM42688_OK = 0,
    ICM42688_ERR_SPI = -1,
    ICM42688_ERR_WHO_AM_I = -2,
    ICM42688_ERR_WHO_AM_I_AFTER_RESET = -3,
    ICM42688_ERR_CONFIG = -4,  // config read-back mismatch
} icm42688_status_t;

typedef struct {
    uint8_t who_am_i;
    uint8_t pwr_mgmt0;
    uint8_t accel_config0;
    uint8_t gyro_config0;
} icm42688_info_t;

// delay_ms must wait at least the requested time. On return INT1 emits data-ready pulses (4 kHz).
icm42688_status_t icm42688_init(void (*delay_ms)(uint32_t ms), icm42688_info_t *info);

const uint8_t *icm42688_burst_tx(void);
// Returns ICM42688_CLIP_* flags: some axis at (or near) full scale in this sample.
#define ICM42688_CLIP_ACC  0x01u
#define ICM42688_CLIP_GYRO 0x02u
#define ICM42688_INVALID   0x80u  // -32768 on some axis: data not ready / sensor off (sample must be dropped)
uint8_t icm42688_decode_burst(const uint8_t *rx, float gyro_rad_s[3], float acc_m_s2[3]);
