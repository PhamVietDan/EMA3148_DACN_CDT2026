// Throttle stick raw value -> [0, 1] with a 3-point calibration (min, mid, max): the mid point maps to 0.5, each
// half is linear on its own (a rebuilt stick, 2026-11-18, read 200 / 656 / 1720: far from linear). No dead band:
// throttle must stay continuous through the middle. Pure C (host-tested).
#pragma once

#include <stdint.h>

static inline float rc_thr_map(uint16_t raw, const uint16_t cal[3])
{
    float v;
    if (raw <= cal[0]) {
        v = 0.0f;
    } else if (raw >= cal[2]) {
        v = 1.0f;
    } else if (raw < cal[1]) {
        v = 0.5f * (float)(raw - cal[0]) / (float)(cal[1] - cal[0]);
    } else {
        v = 0.5f + 0.5f * (float)(raw - cal[1]) / (float)(cal[2] - cal[1]);
    }
    return v;
}
