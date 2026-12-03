// Position estimation from the optical flow (task_slow). Owner: position estimation (optical flow).
#pragma once

#include <stdint.h>

#include "app/params.h"
#include "drivers/mtf01p.h"

extern volatile uint32_t g_flowlog_on;   // writer: task_telem (FLOWLOG)
extern volatile uint32_t g_poszero_req;  // writer: task_telem (POSZERO)

void est_flow_init(void);
void est_flow_on_frame(const mtf01p_flow_t *f, uint32_t now_ms);  // one MTF-01P flow frame (FLOWLOG + filter)
void est_flow_step(uint32_t now_ms, const params_t *p);  // predict + publish g_flow, every task_slow cycle
