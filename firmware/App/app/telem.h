// task_telem: telemetry, GCS commands, logs (app/telem.c). Owner: GUI + communication.
// task_telem() itself, params_boot_load() and task_telem_capture_reset_cause() are declared in app/tasks.h.
#pragma once

#include <stdint.h>

// Requests from GCS commands to task_slow. Single writer: task_telem; task_slow compares with the value it saw.
extern volatile uint32_t g_i2c_scan_req;   // I2CSCAN
extern volatile uint32_t g_flow_raw_req;   // FLOWRAW
extern volatile uint32_t g_levelcal_req;   // LEVELCAL
// MAGCAL: duration written before seq is incremented, like g_params.
typedef struct {
    uint32_t seq, duration_ms;
} magcal_req_t;
extern volatile magcal_req_t g_magcal_req;
