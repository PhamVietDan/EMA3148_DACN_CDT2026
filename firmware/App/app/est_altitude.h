// Altitude estimation (task_slow). Owner: attitude + altitude estimation (IMU + ToF).
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "app/params.h"
#include "app/shared_state.h"

#define TOF_TIMEOUT_MS 50u  // a ToF reading older than this is not used

extern volatile uint32_t g_altraw_on;  // writer: task_telem (ALTRAW)

void est_altitude_init(void);
// Bytes from the MTF-01P UART: range frames update the ToF here, flow frames go to app/est_flow.c.
void est_altitude_feed_mtf01p(const uint8_t *b, size_t n, uint32_t now_ms);
void est_altitude_publish_tof(uint32_t now_ms);  // g_tof, once per task_slow cycle
void est_altitude_step(uint32_t now_ms, const params_t *p);  // altitude Kalman -> g_alt
const tof_t *est_altitude_tof(void);  // task_slow only
// FLOWRAW: 1 s of MTF-01P link statistics (start on the command, feed every byte block, n = 0 closes the window).
void est_altitude_flowraw_start(uint32_t now_ms);
void est_altitude_flowraw_feed(const uint8_t *b, size_t n, uint32_t now_ms);
