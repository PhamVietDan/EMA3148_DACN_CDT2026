// GPS (GEP-M10DI, UBX NAV-PVT) in task_slow, observation only. Owner: position estimation.
#pragma once

#include <stdint.h>

void est_gps_init(void);
void est_gps_step(uint32_t now_ms, uint32_t start_ms);  // read bytes, configure while no fix, publish g_gps
