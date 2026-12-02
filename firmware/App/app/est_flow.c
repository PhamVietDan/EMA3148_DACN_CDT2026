// Position estimation in task_slow (moved from app/tasks.c): optical flow frames -> horizontal velocity and
// position (app/flow_est.c), FLOWLOG, POSZERO. Owner: position estimation (optical flow).
#include "app/est_flow.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FreeRTOS.h"
#include "cmsis_os.h"

#include "app/config.h"
#include "app/log.h"
#include "app/shared_state.h"
#include "bsp/time_us.h"
#include "lib/mathx.h"
#include "app/est_altitude.h"
#include "app/flow_est.h"

// FLOWLOG 1: one "F" line per optical flow frame (~100 Hz) with the gyro and ToF of that moment, for
// tools/flow_cal.py (axis map, sign and scale of motion_x/y: units are not documented, PLAN §6.3).
volatile uint32_t g_flowlog_on;

static void flowlog_print(const mtf01p_flow_t *f, uint32_t now_ms)
{
    const tof_t *t = est_altitude_tof();
    attitude_t att;
    shared_read(&att, &g_attitude, sizeof att);
    mprintf_to(g_flowlog_on, "F,%lu,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\r\n", (unsigned long)now_ms, (unsigned)f->quality,
            (long)f->motion_x, (long)f->motion_y, (long)(att.rate[0] * 1000.0f), (long)(att.rate[1] * 1000.0f),
            (long)(att.rate[2] * 1000.0f), (long)(att.roll * MATHX_RAD2DEG * 100.0f),
            (long)(att.pitch * MATHX_RAD2DEG * 100.0f), (long)(t->distance_m * 1000.0f));
}

// Horizontal velocity from the flow (app/flow_est.h, position hold step 2): updated per flow frame here, predicted
// and published every task_slow cycle by flow_step().
static flow_est_t flow_est;
static flow_cfg_t flow_cfg;
static uint32_t flow_prev_cyc;
volatile uint32_t g_poszero_req;
static uint32_t poszero_seen;

static void flow_frame(const mtf01p_flow_t *m, uint32_t now_ms)
{
    const tof_t *t = est_altitude_tof();
    attitude_t att;
    shared_read(&att, &g_attitude, sizeof att);
    bool range_ok = t->distance_m >= 0.0f && now_ms - t->t_ms < TOF_TIMEOUT_MS;
    flow_frame_t f = {
        .mx = m->motion_x,
        .my = m->motion_y,
        .quality = m->quality,
        .p = att.rate[0],
        .q = att.rate[1],
        .h = range_ok ? t->distance_m : -1.0f,
        .tilt_cos = cosf(att.roll) * cosf(att.pitch),
    };
    (void)flow_est_frame(&flow_est, &flow_cfg, &f, now_ms);
}

void est_flow_step(uint32_t now_ms, const params_t *p)
{
    uint32_t cyc = time_cycles();
    float dt = (float)(cyc - flow_prev_cyc) / (float)(TIME_CYCLES_PER_US * 1000000u);
    flow_prev_cyc = cyc;
    if (dt <= 0.0f || dt > 0.1f) {
        dt = 0.01f;
    }
    flow_cfg = (flow_cfg_t){p->flow_k, p->flow_scale, p->flow_qmin, p->flow_sigma,
                            (uint8_t)((unsigned long)lroundf(p->flow_rot / 90.0f) & 3u)};
    if (g_poszero_req != poszero_seen) {
        poszero_seen = g_poszero_req;
        flow_est_zero_position(&flow_est);
    }
    acc_up_t acc;
    attitude_t att;
    shared_read(&acc, &g_acc_up, sizeof acc);
    shared_read(&att, &g_attitude, sizeof att);
    flow_est_predict(&flow_est, acc.a_h, att.rate[2], att.yaw, dt);
    flow_out_t out = {
        .v = {flow_est.v[0], flow_est.v[1]},
        .meas = {flow_est.meas[0], flow_est.meas[1]},
        .pos = {flow_est.pos[0], flow_est.pos[1]},
        .acc_bias = {flow_est.b[0], flow_est.b[1]},
        .quality = est_altitude_tof()->flow_quality,
        .valid = flow_est_valid(&flow_est, now_ms),
    };
    shared_write(&g_flow, &out, sizeof out);
}

void est_flow_init(void)
{
    flow_est_init(&flow_est);
    flow_prev_cyc = time_cycles();
    poszero_seen = g_poszero_req;
}

void est_flow_on_frame(const mtf01p_flow_t *f, uint32_t now_ms)
{
    if (g_flowlog_on) {
        flowlog_print(f, now_ms);
    }
    flow_frame(f, now_ms);
}
