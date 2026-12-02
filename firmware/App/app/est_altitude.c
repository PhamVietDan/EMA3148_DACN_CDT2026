// Altitude estimation in task_slow (moved from app/tasks.c): MTF-01P frame decoding with the ToF validity
// rules (out of range, zero, frozen), the altitude Kalman (app/alt_est.c) with its event messages and the
// ALTRAW log, and the FLOWRAW link check. Owner: attitude + altitude estimation (IMU + ToF).
#include "app/est_altitude.h"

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
#include "app/alt_est.h"
#include "app/calib.h"
#include "app/est_flow.h"
#include "bsp/flow_uart.h"
#include "drivers/mspv2.h"
#include "drivers/mtf01p.h"

// MTF-01P decoding (task_slow). The rangefinder is valid while in range and fresher than TOF_TIMEOUT_MS.
// Frozen sensor (user's pre-filter rule, 2026-11-23): a live raw reading always moves by at least 1 mm now and
// then. Logs 2026-11-21/23: identical consecutive values at most 10 frames in flight, 21 on the floor (runs fall
// off geometrically = chance repeats at 1 mm resolution). 50 frames (0.5 s) identical: invalid until it changes.
#define TOF_STUCK_FRAMES 50u
static mspv2_parser_t tof_parser;
static tof_t tof;
static int32_t tof_last_mm = -1;
static uint32_t tof_same_n;
static bool tof_stuck_reported;

void est_altitude_feed_mtf01p(const uint8_t *b, size_t n, uint32_t now_ms)
{
    for (size_t i = 0; i < n; i++) {
        if (!mspv2_feed(&tof_parser, b[i])) {
            continue;
        }
        mtf01p_range_t r;
        mtf01p_flow_t f;
        if (mtf01p_parse_range(&tof_parser.frame, &r)) {
            tof.t_ms = now_ms;
            tof.quality = r.quality;
            // < 0: out of range (MTF-01P). 0: never seen in flight logs (on the floor it reads 25-60 mm), so a 0 is
            // a bad frame, not a real distance (user's pre-filter rule, 2026-11-23): invalid too.
            tof_same_n = (r.distance_mm == tof_last_mm) ? tof_same_n + 1u : 0u;
            tof_last_mm = r.distance_mm;
            bool stuck = tof_same_n + 1u >= TOF_STUCK_FRAMES;
            if (stuck && !tof_stuck_reported) {
                mprintf("MSG,TOF stuck at %ld mm for %u frames: readings ignored until they change\r\n",
                        (long)r.distance_mm, (unsigned)TOF_STUCK_FRAMES);
            }
            tof_stuck_reported = stuck;
            tof.distance_m = (r.distance_mm <= 0 || stuck) ? -1.0f : (float)r.distance_mm * 0.001f;
        } else if (mtf01p_parse_flow(&tof_parser.frame, &f)) {
            tof.flow_t_ms = now_ms;
            tof.flow_quality = f.quality;
            tof.flow_x = f.motion_x;
            tof.flow_y = f.motion_y;
            est_flow_on_frame(&f, now_ms);  // FLOWLOG line + flow filter update (app/est_flow.c)
        }
    }
}

void est_altitude_publish_tof(uint32_t now_ms)
{
    tof.frames = tof_parser.frames;
    tof.crc_errors = tof_parser.crc_errors;
    tof.valid = tof.frames > 0u && tof.distance_m >= 0.0f && now_ms - tof.t_ms < TOF_TIMEOUT_MS;
    shared_write(&g_tof, &tof, sizeof tof);
}

// Altitude estimator (M9, observation only). Runs once the IMU calibration has fixed the accel bias.
// ALTRAW 1 adds an "A" line per step (inputs and outputs) for tools/replay_kf.py.
volatile uint32_t g_altraw_on;
static alt_est_t alt_est;
static uint32_t alt_tof_seen_ms;
static uint32_t alt_prev_cyc;

static long to_milli(float v)
{
    return (long)(v * 1000.0f + (v >= 0.0f ? 0.5f : -0.5f));
}

void est_altitude_step(uint32_t now_ms, const params_t *p)
{
    calib_info_t cal;
    shared_read(&cal, &g_calib, sizeof cal);
    uint32_t cyc = time_cycles();
    if (cal.state != CALIB_DONE) {
        alt_prev_cyc = cyc;
        return;
    }
    float dt = (float)(cyc - alt_prev_cyc) / (float)(TIME_CYCLES_PER_US * 1000000u);
    alt_prev_cyc = cyc;
    if (dt <= 0.0f || dt > 0.1f) {
        dt = 0.01f;  // first call or a stall: one nominal step
    }
    acc_up_t acc;
    attitude_t att;
    arm_status_t arm;
    shared_read(&acc, &g_acc_up, sizeof acc);
    shared_read(&att, &g_attitude, sizeof att);
    shared_read(&arm, &g_arm, sizeof arm);
    alt_in_t in = {
        .now_ms = now_ms,
        .dt = dt,
        .a_up = acc.a_up,
        .tof_new = tof.frames > 0u && tof.t_ms != alt_tof_seen_ms,
        .tof_in_range = tof.distance_m >= 0.0f,
        .tof_dist = tof.distance_m,
        .roll = att.roll,
        .pitch = att.pitch,
        .armed = arm.armed != 0u,
    };
    alt_tof_seen_ms = tof.t_ms;
    baro_t baro;
    shared_read(&baro, &g_baro, sizeof baro);
    static uint32_t baro_seen_ms;
    in.baro_new = baro.valid && baro.t_ms != baro_seen_ms;
    in.baro_alt = baro.alt_rel_m;
    baro_seen_ms = baro.t_ms;
    // A failsafe / commanded landing may take longer than the PLAN's 3 s baro bridge (2 m at 0.3 m/s ~ 7 s).
    uint32_t baro_max = (arm.mode == ARM_MODE_LAND) ? ALT_BARO_MAX_LAND_MS : ALT_BARO_MAX_MS;
    const alt_cfg_t cfg = {p->alt_sigma_a, p->alt_sigma_tof, p->alt_step_th, p->alt_sigma_baro, baro_max};
    alt_out_t out;
    alt_est_step(&alt_est, &cfg, &in, &out);
    shared_write(&g_alt, &out, sizeof out);

    switch ((alt_event_t)out.event) {
    case ALT_EV_INIT:
        mprintf("MSG,ALT init from ToF: z %ld mm\r\n", to_milli(out.z));
        break;
    case ALT_EV_STEP:
        mprintf("MSG,ALT step under the drone: h_terrain %ld mm, z %ld mm\r\n", to_milli(out.event_val),
                to_milli(out.z));
        break;
    case ALT_EV_RESYNC:
        mprintf("MSG,ALT ToF disagreed 0.1 s: z restarted from ToF (z error %ld mm; accel drift?)\r\n",
                to_milli(out.event_val));
        break;
    case ALT_EV_GROUND:
        mprintf("MSG,ALT on the floor again: h_terrain %ld -> 0 mm, z %ld mm\r\n", to_milli(out.event_val),
                to_milli(out.z));
        break;
    case ALT_EV_ARM:
        mprintf("MSG,ALT armed: z re-referenced to this floor, z %ld mm (h_terrain was %ld mm)\r\n",
                to_milli(out.z), to_milli(out.event_val));
        break;
    default:
        break;
    }
    if (g_altraw_on) {
        // H743 extra columns (tools/replay_kf.py ignores them): MTF-01P range quality (2026-11-23: 255 on good and
        // bad readings alike), then baro_new and baro altitude (mm, relative to boot), to see whether the baro can
        // tell the ToF's "reads 10-40 cm too far" periods from real height changes.
        mprintf_to(g_altraw_on, "A,%lu,%lu,%ld,%u,%u,%ld,%ld,%ld,%ld,%ld,%ld,%u,%u,%u,%u,%u,%u,%ld\r\n", (unsigned long)now_ms,
                (unsigned long)(dt * 1.0e6f), to_milli(in.a_up), (unsigned)in.tof_new, (unsigned)in.tof_in_range,
                to_milli(in.tof_dist), (long)(in.roll * MATHX_RAD2DEG * 100.0f),
                (long)(in.pitch * MATHX_RAD2DEG * 100.0f), to_milli(out.z), to_milli(out.vz),
                to_milli(out.h_terrain), (unsigned)out.src, (unsigned)out.step_state, (unsigned)out.valid,
                (unsigned)in.armed, (unsigned)tof.quality, (unsigned)in.baro_new, to_milli(in.baro_alt));
    }
}

// Byte count per second, "$X" (MSPv2) and "$M" (MSPv1) header counts, and the first bytes seen, to tell
// whether the MTF-01P is set to MSP and at the right baud rate.
typedef struct {
    uint32_t start_ms, bytes, msp2, msp1;
    uint8_t first[24];
    uint8_t n_first;
    uint8_t prev;
    bool active;
} flow_raw_t;

static flow_raw_t flow_raw;

static void flow_raw_feed(flow_raw_t *r, const uint8_t *b, size_t n, uint32_t now_ms)
{
    for (size_t i = 0; i < n; i++) {
        if (r->prev == '$' && b[i] == 'X') {
            r->msp2++;
        } else if (r->prev == '$' && b[i] == 'M') {
            r->msp1++;
        }
        r->prev = b[i];
        if (r->active && r->n_first < sizeof r->first) {
            r->first[r->n_first++] = b[i];
        }
    }
    if (!r->active) {
        return;
    }
    r->bytes += (uint32_t)n;
    if (now_ms - r->start_ms >= 1000u) {
        char hex[3 * sizeof r->first + 1];
        size_t h = 0;
        for (uint8_t i = 0; i < r->n_first; i++) {
            h += (size_t)snprintf(hex + h, sizeof hex - h, "%02X ", r->first[i]);
        }
        hex[h] = '\0';
        mprintf("MSG,FLOWRAW USART2 115200: %lu B/s, $X %lu, $M %lu, uart restarts %lu | %s\r\n",
                (unsigned long)r->bytes, (unsigned long)r->msp2, (unsigned long)r->msp1,
                (unsigned long)flow_uart_restarts(), r->n_first ? hex : "(no bytes)");
        mprintf("MSG,TOF %ld mm q %u valid %u | flow x %ld y %ld q %u | frames %lu crc_err %lu oversize %lu\r\n",
                (long)(tof.distance_m * 1000.0f), (unsigned)tof.quality, (unsigned)tof.valid, (long)tof.flow_x,
                (long)tof.flow_y, (unsigned)tof.flow_quality, (unsigned long)tof_parser.frames,
                (unsigned long)tof_parser.crc_errors, (unsigned long)tof_parser.oversize);
        r->active = false;
    }
}

void est_altitude_init(void)
{
    alt_est_init(&alt_est);
    alt_prev_cyc = time_cycles();
}

const tof_t *est_altitude_tof(void)
{
    return &tof;
}

void est_altitude_flowraw_start(uint32_t now_ms)
{
    flow_raw = (flow_raw_t){.start_ms = now_ms, .active = true};
}

void est_altitude_flowraw_feed(const uint8_t *b, size_t n, uint32_t now_ms)
{
    flow_raw_feed(&flow_raw, b, n, now_ms);
}
