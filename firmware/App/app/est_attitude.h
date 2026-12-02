// Attitude estimation (task_ctrl). Owner: attitude + altitude estimation (IMU + ToF).
#pragma once

#include <stdbool.h>

#include "app/levelcal.h"
#include "app/shared_state.h"
#include "drivers/icm42688.h"

typedef enum { EST_MSG_NONE, EST_MSG_CALIB_MOTION } est_msg_t;

// ICM-42688 init over SPI (task_ctrl, before the IMU stream starts); result also published in g_imu_info.
icm42688_status_t est_attitude_init_imu(void);
// One fresh IMU sample (task_ctrl): calibration until done, then the attitude Kalman (every CFG_KF_EVERY_CTRL
// cycles) and the vertical acceleration block. body_rate: bias-corrected body rates (rad/s) for the rate loop.
est_msg_t est_attitude_step(const imu_sample_t *s, float body_rate[3]);
bool est_attitude_calib_done(void);
void est_attitude_print_msg(est_msg_t msg);  // after the timed section
// LEVELCAL (task_slow): ~2 s of accel, then the SET lines for the trim.
void est_attitude_levelcal_step(levelcal_t *c, bool *active);
