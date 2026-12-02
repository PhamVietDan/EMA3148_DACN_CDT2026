// Per-sample IMU processing in the DMA-complete ISR (4000 Hz); wakes task_ctrl every 4th sample.
#pragma once

#define IMU_SAMPLES_PER_CTRL 4u  // 4000 Hz IMU -> 1000 Hz task_ctrl

void imu_pipeline_start(float gyro_lpf_hz, float acc_lpf_hz);
void imu_pipeline_set_filters(float gyro_lpf_hz, float acc_lpf_hz);
void imu_pipeline_set_notch(float center_hz, float q);  // center_hz <= 0: off
