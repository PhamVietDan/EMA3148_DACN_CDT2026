// Flight control (task_ctrl). Owner: PID / control (attitude, altitude, position).
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "app/arming.h"
#include "app/params.h"

extern volatile uint32_t g_gcs_land_req;  // writer: task_telem (LAND)

// Copies the parameters into the controllers (first = at start-up; later only when g_params_seq changed).
void control_apply_params(bool first);
const params_t *control_params(void);  // task_ctrl's copy (gyro/acc filter cut-offs for the IMU pipeline)
void control_init(void);               // arming state machine
// Arming, failsafe, motor test, Alt/Position/heading hold, rate PID, mixer, ESC output. Every cycle, also on IMU
// timeouts (rate == NULL: last motor command held) so the ESC watchdog is fed and an IMU loss disarms.
arming_out_t control_step(uint8_t imu_ok, uint32_t now_ms, const float *rate, float dt);
void control_notch_track(void);        // gyro notch from the mean motor command (fresh IMU cycles)
void control_print_events(const arming_out_t *o);  // after the timed section
