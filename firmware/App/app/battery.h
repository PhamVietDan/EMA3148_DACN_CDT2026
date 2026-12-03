// Battery voltage monitor: filtered pack voltage and low-voltage state (thresholds in config.h).
// Called from task_telem only.
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    BAT_NONE = 0,  // below CFG_VBAT_PRESENT_V: no pack (USB power only)
    BAT_OK,
    BAT_LOW,       // below CFG_VBAT_ALARM_V for CFG_VBAT_ALARM_MS
} bat_state_t;

typedef struct {
    float v;           // filtered pack voltage, V
    float v_now;       // latest unfiltered reading, V
    uint32_t raw;      // ADC result
    bat_state_t state;
} battery_t;

// One step per task_telem tick (dt_s = tick period). Returns true when the state changed.
bool battery_step(uint32_t now_ms, float dt_s);
const battery_t *battery_get(void);
