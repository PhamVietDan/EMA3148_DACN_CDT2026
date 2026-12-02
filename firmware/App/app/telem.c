// task_telem (50 Hz, moved from app/tasks.c): telemetry lines to USB and the HC-05 radio, command interface
// (GET/SET/SAVE, DISARM, MOTOR_TEST, CAPTURE, DUMP, logs...), boot/status messages, trace dump, black box.
// Owner: GUI + communication.
#include "app/telem.h"

#include "app/tasks.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "app/alt_hold.h"
#include "app/arming.h"
#include "app/flow_est.h"
#include "app/pos_hold.h"
#include "app/attitude.h"
#include "app/blackbox.h"
#include "app/calib.h"
#include "app/capture.h"
#include "app/config.h"
#include "app/control.h"
#include "app/est_altitude.h"
#include "app/est_attitude.h"
#include "app/est_flow.h"
#include "app/est_gps.h"
#include "app/i2c_sensors.h"
#include "app/imu_pipeline.h"
#include "app/levelcal.h"
#include "app/link.h"
#include "app/log.h"
#include "app/rc.h"
#include "app/shared_state.h"
#include "app/telem_proto.h"
#include "app/yaw_hold.h"
#include "bsp/dbg_gpio.h"
#include "bsp/flash_params.h"
#include "bsp/flow_uart.h"
#include "bsp/gps_uart.h"
#include "bsp/pwm_esc.h"
#include "bsp/rc_uart.h"
#include "bsp/time_us.h"
#include "bsp/trace.h"
#include "bsp/usb_cdc_port.h"
#include "drivers/icm42688.h"
#include "app/battery.h"
#include "app/notify.h"
#include "bsp/ws2812.h"
#include "drivers/mtf01p.h"
#include "lib/mixer.h"
#include "lib/numfmt.h"
#include "lib/pid.h"
#include "bsp/board_h7.h"
#include "bsp/buzzer.h"
#include "main.h"

extern osThreadId telemTaskHandle;  // created by CubeMX in freertos.c

// Requests to task_slow (app/telem.h).
volatile uint32_t g_i2c_scan_req;
volatile uint32_t g_flow_raw_req;
volatile magcal_req_t g_magcal_req;
volatile uint32_t g_levelcal_req;

// "<prefix> 15.83 V (now 15.81 V, raw 34567) alarm below 15.20 V"
static void print_battery(const char *prefix)
{
    const battery_t *b = battery_get();
    char v[16], now[16], thr[16];
    log_fmt_2dp(v, sizeof v, b->v);
    log_fmt_2dp(now, sizeof now, b->v_now);
    log_fmt_2dp(thr, sizeof thr, CFG_VBAT_ALARM_V);
    mprintf("%s %s V (now %s V, raw %lu) alarm below %s V\r\n", prefix, v, now, (unsigned long)b->raw, thr);
}

/* ---- task_telem: telemetry, status/event messages, commands, trace dump ---- */

#define TELEM_PERIOD_MS      20u
#define STATS_EVERY_TICKS    50u    // 1 s
#define TRACE_LINES_PER_TICK 6u     // keeps output under one 512-byte USB chunk per 20 ms
#define CMD_LINE_MAX         48u
// DUMP / CAPTURE pace, ~75 B lines: USB 6 per tick (~22 KB/s, 1280 capture lines in ~4.3 s); the 115200-baud
// HC-05 2 per tick (~7.5 KB/s of its ~10 KB/s, ~13 s).
#define DUMP_LINES_PER_TICK       6u
#define DUMP_LINES_PER_TICK_RADIO 2u
// Radio share of the 50 Hz stream: T every 3rd tick (~17 Hz, ~3 KB/s), R every 5th RC line (2 Hz).
#define TELEM_RADIO_DIV      3u
#define RC_RADIO_DIV         5u
#define BB_TAIL_MS           2000u  // keep recording this long after disarm (landing / crash)
// Event lines must not be starved by telemetry when the host is slow or the ring is filling.
#define TELEM_MIN_TX_FREE    1024u

static uint32_t reset_flags;
static param_load_t params_load_result;
static unsigned params_loaded;

// Before the scheduler starts (single writer rule holds trivially): defaults, then whatever valid
// entries the flash image has.
void params_boot_load(void)
{
    params_t p;
    params_defaults(&p);
    size_t len;
    const uint8_t *img = flash_params_image(&len);
    params_load_result = params_image_load(&p, img, len, &params_loaded);
    if (params_load_result != PARAM_LOAD_OK) {
        params_defaults(&p);  // a corrupt image is not applied even partly
    }
    shared_write(&g_params, &p, sizeof p);
    g_params_seq = g_params_seq + 1u;
}

void task_telem_capture_reset_cause(void)
{
    reset_flags = RCC->RSR;  // H743 (F405: RCC->CSR)
    __HAL_RCC_CLEAR_RESET_FLAGS();
}

static void log_boot_banner(void)
{
    mprintf("MSG,== Drone FW H743 == SYSCLK %lu Hz, reset:%s%s%s%s%s%s\r\n",
            (unsigned long)SystemCoreClock,
            (reset_flags & RCC_RSR_PORRSTF) ? " POR" : "",
            (reset_flags & RCC_RSR_PINRSTF) ? " PIN" : "",
            (reset_flags & RCC_RSR_BORRSTF) ? " BOR" : "",
            (reset_flags & RCC_RSR_SFTRSTF) ? " SW" : "",
            (reset_flags & RCC_RSR_IWDG1RSTF) ? " IWDG" : "",
            (reset_flags & RCC_RSR_WWDG1RSTF) ? " WWDG" : "");
    if (params_load_result == PARAM_LOAD_OK) {
        mprintf("MSG,PARAMS %u of %u loaded from flash\r\n", params_loaded, (unsigned)params_count());
    } else {
        mprintf("MSG,PARAMS defaults (flash %s)\r\n", (params_load_result == PARAM_LOAD_EMPTY) ? "empty" : "CORRUPT");
    }
}

static void log_imu(uint32_t elapsed_ms)
{
    static imu_stats_t prev;
    imu_info_t info;
    imu_stats_t st;
    imu_sample_t s;
    shared_read(&info, &g_imu_info, sizeof info);
    shared_read(&st, &g_imu_stats, sizeof st);
    shared_read(&s, &g_imu_sample, sizeof s);

    uint32_t imu_hz = (st.samples - prev.samples) * 1000u / elapsed_ms;
    prev = st;
    float acc_norm = sqrtf(s.acc[0] * s.acc[0] + s.acc[1] * s.acc[1] + s.acc[2] * s.acc[2]);

    // Integer output only (mprintf has no %f): mrad/s and mm/s^2.
    mprintf("MSG,imu init %ld id 0x%02X pwr 0x%02X acc_conf 0x%02X gyr_conf 0x%02X | %lu Hz ovr %lu spierr %lu\r\n",
            (long)info.init_status, info.chip_id, info.pwr_mgmt, info.acc_conf, info.gyr_conf,
            (unsigned long)imu_hz, (unsigned long)st.overruns, (unsigned long)st.spi_errors);
    mprintf("MSG,imu gyro mrad/s %ld %ld %ld | acc mm/s2 %ld %ld %ld |a| %ld\r\n",
            (long)(s.gyro[0] * 1000.0f), (long)(s.gyro[1] * 1000.0f), (long)(s.gyro[2] * 1000.0f),
            (long)(s.acc[0] * 1000.0f), (long)(s.acc[1] * 1000.0f), (long)(s.acc[2] * 1000.0f),
            (long)(acc_norm * 1000.0f));
}

// Once a second, only when the IMU saturated meanwhile (vibration on a hard-mounted board biases a clipped
// accelerometer, which the altitude filter integrates).
static void report_imu_clips(void)
{
    static uint32_t prev_acc, prev_gyro, prev_samples;
    imu_stats_t st;
    shared_read(&st, &g_imu_stats, sizeof st);
    uint32_t acc = st.acc_clips - prev_acc, gyro = st.gyro_clips - prev_gyro, n = st.samples - prev_samples;
    prev_acc = st.acc_clips;
    prev_gyro = st.gyro_clips;
    prev_samples = st.samples;
    if (acc != 0u || gyro != 0u) {
        mprintf("MSG,IMU CLIP last 1 s: acc %lu gyro %lu of %lu samples (total acc %lu gyro %lu)\r\n",
                (unsigned long)acc, (unsigned long)gyro, (unsigned long)n, (unsigned long)st.acc_clips,
                (unsigned long)st.gyro_clips);
    }
}

static void log_stats(uint32_t elapsed_ms, uint32_t telem_runs)
{
    mprintf("MSG,task_telem is running: %lu Hz | stack free (words) ctrl %lu slow %lu telem %lu\r\n",
            (unsigned long)(telem_runs * 1000u / elapsed_ms),
            (unsigned long)uxTaskGetStackHighWaterMark(ctrlTaskHandle),
            (unsigned long)uxTaskGetStackHighWaterMark(slowTaskHandle),
            (unsigned long)uxTaskGetStackHighWaterMark(NULL));
    log_imu(elapsed_ms);
}

static const char *const trace_event_text[TR_COUNT] = {
    [TR_IMU_EXTI]     = "ISR  IMU data-ready (EXTI9_5) is running",
    [TR_IMU_DMA_DONE] = "ISR  IMU SPI DMA done is running (decode; every 4th -> SIG_IMU)",
    [TR_IMU_OVERRUN]  = "ISR  IMU overrun: previous burst still busy",
    [TR_IMU_SPI_ERR]  = "ISR  IMU SPI error",
    [TR_TICK_ISR]     = "ISR  TIM7 HAL tick is running",
    [TR_USB_ISR]      = "ISR  USB OTG_FS is running",
    [TR_TASK_IN]      = "",
    [TR_CTRL_DONE]    = "     task_ctrl cycle finished",
    [TR_CTRL_TIMEOUT] = "     task_ctrl timed out waiting for SIG_IMU",
};

static const char *const trace_task_text[] = {
    [TRACE_TASK_OTHER] = "TASK idle is running",
    [TRACE_TASK_CTRL]  = "TASK task_ctrl is running",
    [TRACE_TASK_SLOW]  = "TASK task_slow is running",
    [TRACE_TASK_TELEM] = "TASK task_telem is running",
};

static uint32_t boot_printed;
static bool trace_printing;
static uint32_t trace_print_idx;

static void print_new_boot_lines(void)
{
    uint32_t n = trace_boot_count();
    while (boot_printed < n) {
        mprintf("MSG,BOOT %s\r\n", trace_boot_text(boot_printed));
        boot_printed++;
    }
}

static void trace_start(void)
{
    if (trace_printing || trace_capture_count() != 0u) {
        mprintf("ERR,trace,busy\r\n");
        return;
    }
    trace_capture_arm();
    mprintf("OK,trace capturing %u events\r\n", (unsigned)TRACE_CAPTURE_LEN);
}

// Prints a few lines per tick so a 512-event capture never overflows the USB TX ring.
static void print_trace_chunk(void)
{
    if (!trace_printing) {
        if (!trace_capture_done()) {
            return;
        }
        trace_printing = true;
        trace_print_idx = 0;
        const trace_rec_t *r = trace_capture_buf();
        mprintf("TRC,begin %u events over %lu us (t = since first event, +dt = since previous)\r\n",
                (unsigned)TRACE_CAPTURE_LEN,
                (unsigned long)time_cycles_to_us(r[TRACE_CAPTURE_LEN - 1u].t_cyc - r[0].t_cyc));
    }

    const trace_rec_t *r = trace_capture_buf();
    for (uint32_t k = 0; k < TRACE_LINES_PER_TICK && trace_print_idx < TRACE_CAPTURE_LEN; k++) {
        const trace_rec_t *e = &r[trace_print_idx];
        uint32_t t_us = time_cycles_to_us(e->t_cyc - r[0].t_cyc);
        uint32_t dt_us = (trace_print_idx == 0u) ? 0u : time_cycles_to_us(e->t_cyc - r[trace_print_idx - 1u].t_cyc);
        const char *text = "?";
        if (e->event == TR_TASK_IN && e->arg <= TRACE_TASK_TELEM) {
            text = trace_task_text[e->arg];
        } else if (e->event < TR_COUNT) {
            text = trace_event_text[e->event];
        }
        mprintf("TRC,%6lu us +%4lu  %s\r\n", (unsigned long)t_us, (unsigned long)dt_us, text);
        trace_print_idx++;
    }

    if (trace_print_idx >= TRACE_CAPTURE_LEN) {
        mprintf("TRC,end (type 'trace' + Enter to capture again)\r\n");
        trace_printing = false;
        trace_capture_release();
    }
}

static void print_param(size_t i, const params_t *p)
{
    const param_desc_t *d = params_desc(i);
    char v[16], lo[16], hi[16];
    numfmt_float(v, sizeof v, params_get(p, i), 5);
    numfmt_float(lo, sizeof lo, d->min, 5);
    numfmt_float(hi, sizeof hi, d->max, 5);
    mprintf("P,%s,%s,%s,%s\r\n", d->name, v, lo, hi);
}

static void cmd_get(const char *name)
{
    int i = params_find(name);
    if (i < 0) {
        mprintf("ERR,GET,unknown param %s\r\n", name);
        return;
    }
    params_t p;
    shared_read(&p, &g_params, sizeof p);
    print_param((size_t)i, &p);
}

static void cmd_list(void)
{
    params_t p;
    shared_read(&p, &g_params, sizeof p);
    for (size_t i = 0; i < params_count(); i++) {
        print_param(i, &p);
    }
    mprintf("OK,LIST\r\n");
}

static void cmd_set(char *args)
{
    char *name = args;
    char *val = strchr(args, ' ');
    if (val == NULL) {
        mprintf("ERR,SET,usage: SET <name> <value>\r\n");
        return;
    }
    *val++ = '\0';
    int i = params_find(name);
    float v;
    if (i < 0) {
        mprintf("ERR,SET,unknown param %s\r\n", name);
        return;
    }
    if (!numfmt_parse_float(val, &v)) {
        mprintf("ERR,SET,bad number %s\r\n", val);
        return;
    }
    arm_status_t arm;
    shared_read(&arm, &g_arm, sizeof arm);
    if (arm.armed && (params_desc((size_t)i)->flags & PARAM_DISARMED_ONLY)) {
        mprintf("ERR,SET,%s can only change while disarmed\r\n", name);
        return;
    }
    params_t p;
    shared_read(&p, &g_params, sizeof p);
    if (params_set(&p, (size_t)i, v) != PARAM_OK) {
        char lo[16], hi[16];
        numfmt_float(lo, sizeof lo, params_desc((size_t)i)->min, 5);
        numfmt_float(hi, sizeof hi, params_desc((size_t)i)->max, 5);
        mprintf("ERR,SET,%s out of range [%s..%s]\r\n", name, lo, hi);
        return;
    }
    shared_write(&g_params, &p, sizeof p);  // values first, then the sequence number
    g_params_seq = g_params_seq + 1u;
    print_param((size_t)i, &p);
    mprintf("OK,SET\r\n");
}

static void cmd_save(void)
{
    arm_status_t arm;
    shared_read(&arm, &g_arm, sizeof arm);
    if (arm.armed || arm.motor[0] + arm.motor[1] + arm.motor[2] + arm.motor[3] > 0.0f) {
        mprintf("ERR,SAVE,disarm first (and no motor test running)\r\n");
        return;
    }
    params_t p;
    shared_read(&p, &g_params, sizeof p);
    uint8_t img[PARAMS_IMAGE_MAX];
    size_t len = params_image_build(&p, img, sizeof img);
    // The whole MCU stalls during the sector erase (~1-2 s): ESC keeps its 900 us stop pulse in hardware.
    bool ok = len > 0u && flash_params_write(img, len);
    mprintf(ok ? "OK,SAVE\r\n" : "ERR,SAVE,flash write failed\r\n");
}

static void print_calib_status(const calib_info_t *c);

// SENSORS: one snapshot of the magnetometer and barometer (integers: mprintf has no %f).
static void print_i2c_sensors(void)
{
    mag_t m;
    baro_t b;
    shared_read(&m, &g_mag, sizeof m);
    shared_read(&b, &g_baro, sizeof b);
    float norm = sqrtf(m.field[0] * m.field[0] + m.field[1] * m.field[1] + m.field[2] * m.field[2]);
    // Heading only meaningful with the drone level: FRD body, magnetic north = atan2(-y, x).
    float hdg = atan2f(-m.field[1], m.field[0]) * MATHX_RAD2DEG;
    if (hdg < 0.0f) {
        hdg += 360.0f;
    }
    mprintf("MSG,MAG valid %u init %d err %lu | body FRD x %ld y %ld z %ld |B| %ld (0.1 uT) | heading %ld deg "
            "(level only)\r\n",
            (unsigned)m.valid, m.init_status, (unsigned long)m.bus_errors, (long)(m.field[0] * 10.0f),
            (long)(m.field[1] * 10.0f), (long)(m.field[2] * 10.0f), (long)(norm * 10.0f), (long)hdg);
    mprintf("MSG,BARO valid %u init %d err %lu | %ld Pa | %ld.%ld C | alt_rel %ld cm\r\n", (unsigned)b.valid,
            b.init_status, (unsigned long)b.bus_errors, (long)b.pressure_pa, (long)b.temp_c,
            (long)(fabsf(b.temp_c) * 10.0f) % 10, (long)(b.alt_rel_m * 100.0f));
}

static bool dump_active;
static size_t dump_idx;
// Port of the command being handled (set by poll_commands): DUMP, CAPTURE, ALTRAW and FLOWLOG output goes
// only there, so a USB dump does not flood the 115200-baud radio and vice versa.
static unsigned cmd_to = LINK_TO_ALL;
static unsigned dump_to = LINK_TO_ALL, capture_to = LINK_TO_ALL;
static bool bb_recording;

static void cmd_dump(void)
{
    arm_status_t arm;
    shared_read(&arm, &g_arm, sizeof arm);
    if (arm.armed || bb_recording) {
        mprintf("ERR,DUMP,disarm and wait 2 s first\r\n");
    } else if (blackbox_count() == 0u) {
        mprintf("ERR,DUMP,empty (records start when armed)\r\n");
    } else {
        dump_to = cmd_to;
        mprintf_to(dump_to, "MSG,DUMP %u records\r\n", (unsigned)blackbox_count());
        link_write_to(dump_to, blackbox_header(), strlen(blackbox_header()));
        dump_active = true;
        dump_idx = 0;
    }
}

static void handle_command(const char *line_in)
{
    char line[CMD_LINE_MAX];
    strncpy(line, line_in, sizeof line - 1u);
    line[sizeof line - 1u] = '\0';
    if (line[0] == '\0') {
        return;
    }
    if (strncmp(line, "GET ", 4) == 0) {
        cmd_get(&line[4]);
    } else if (strncmp(line, "SET ", 4) == 0) {
        cmd_set(&line[4]);
    } else if (strcmp(line, "LIST") == 0) {
        cmd_list();
    } else if (strcmp(line, "SAVE") == 0) {
        cmd_save();
    } else if (strcmp(line, "DUMP") == 0) {
        cmd_dump();
    } else if (strcmp(line, "trace") == 0) {
        trace_start();
    } else if (strncmp(line, "MOTOR_TEST ", 11) == 0) {
        // "MOTOR_TEST <1..4> CONFIRM": the confirm word (sent by the GCS after the props-off dialog) keeps a
        // stray terminal line from spinning a motor.
        arm_status_t arm;
        shared_read(&arm, &g_arm, sizeof arm);
        char ch = line[11];
        if (ch < '1' || ch > '4' || strcmp(&line[12], " CONFIRM") != 0) {
            mprintf("ERR,MOTOR_TEST,usage: MOTOR_TEST <1..4> CONFIRM\r\n");
        } else if (arm.armed) {
            mprintf("ERR,MOTOR_TEST,armed\r\n");
        } else {
            motor_test_req_t req;
            shared_read(&req, &g_motor_test_req, sizeof req);
            req.seq++;
            req.esc_ch = (uint8_t)(ch - '1');
            shared_write(&g_motor_test_req, &req, sizeof req);
            mprintf("OK,MOTOR_TEST\r\n");
        }
    } else if (strcmp(line, "DISARM") == 0) {
        g_gcs_disarm_req = g_gcs_disarm_req + 1u;  // single writer; task_ctrl acts on the change
        mprintf("OK,DISARM\r\n");
    } else if (strncmp(line, "CAPTURE", 7) == 0 && (line[7] == '\0' || line[7] == ' ')) {
        // "CAPTURE [n]": n control cycles averaged per record (1..8), default CAP_DECIM_DEFAULT.
        uint32_t d = CAP_DECIM_DEFAULT;
        if (line[7] == ' ') {
            d = (line[8] >= '0' && line[8] <= '9' && line[9] == '\0') ? (uint32_t)(line[8] - '0') : 0u;
        }
        if (d < CAP_DECIM_MIN || d > CAP_DECIM_MAX) {
            mprintf("ERR,CAPTURE,usage: CAPTURE [%u..%u]\r\n", (unsigned)CAP_DECIM_MIN, (unsigned)CAP_DECIM_MAX);
        } else if (dump_active || !capture_arm(d)) {
            mprintf("ERR,CAPTURE,busy (a capture or DUMP is still being sent)\r\n");
        } else {
            capture_to = cmd_to;
            float hz = CFG_CTRL_LOOP_HZ / (float)d;
            mprintf("OK,CAPTURE,started %u records at ~%u Hz (~%u ms)\r\n", (unsigned)CAP_RECORDS, (unsigned)hz,
                    (unsigned)((float)CAP_RECORDS * 1000.0f / hz));
        }
    } else if (strcmp(line, "I2CSCAN") == 0) {
        g_i2c_scan_req = g_i2c_scan_req + 1u;  // task_slow runs it and prints the result
    } else if (strncmp(line, "MAGCAL", 6) == 0 && (line[6] == '\0' || line[6] == ' ')) {
        // "MAGCAL [seconds]", default 30 s (PLAN §6.2).
        unsigned s = 30u;
        if (line[6] == ' ') {
            s = 0u;
            for (const char *c = &line[7]; *c >= '0' && *c <= '9' && s < 1000u; c++) {
                s = s * 10u + (unsigned)(*c - '0');
            }
        }
        if (s < 5u || s > 120u) {
            mprintf("ERR,MAGCAL,usage: MAGCAL [5..120 s]\r\n");
        } else {
            g_magcal_req.duration_ms = s * 1000u;
            g_magcal_req.seq = g_magcal_req.seq + 1u;
            mprintf("OK,MAGCAL,%u s: rotate the drone slowly through every orientation (nose up/down, rolled, "
                    "upside down)\r\n", s);
        }
    } else if (strcmp(line, "ALTRAW 1") == 0 || strcmp(line, "ALTRAW 0") == 0) {
        g_altraw_on = (line[7] == '1') ? cmd_to : 0u;  // ~7 KB/s of "A" lines, to the requesting port only
        mprintf("OK,ALTRAW,%c\r\n", line[7]);
    } else if (strcmp(line, "LEVELCAL") == 0) {
        arm_status_t arm;
        shared_read(&arm, &g_arm, sizeof arm);
        if (arm.armed) {
            mprintf("ERR,LEVELCAL,disarm first\r\n");
        } else {
            g_levelcal_req = g_levelcal_req + 1u;  // task_slow averages ~2 s and prints the result
            mprintf("OK,LEVELCAL,keep still 2 s (upright on a level surface, or upside down on the motor caps)\r\n");
        }
    } else if (strcmp(line, "LAND") == 0) {
        g_gcs_land_req = g_gcs_land_req + 1u;  // task_ctrl starts the landing (or refuses) and answers
    } else if (strcmp(line, "POSZERO") == 0) {
        g_poszero_req = g_poszero_req + 1u;  // task_slow zeroes the flow position on its next cycle
        mprintf("OK,POSZERO\r\n");
    } else if (strcmp(line, "FLOWLOG 1") == 0 || strcmp(line, "FLOWLOG 0") == 0) {
        g_flowlog_on = (line[8] == '1') ? cmd_to : 0u;  // ~6 KB/s of "F" lines, to the requesting port only
        mprintf("OK,FLOWLOG,%c\r\n", line[8]);
    } else if (strcmp(line, "SENSORS") == 0) {
        print_i2c_sensors();
    } else if (strcmp(line, "FLOWRAW") == 0) {
        g_flow_raw_req = g_flow_raw_req + 1u;  // task_slow prints 1 s of USART2 statistics
    } else if (strcmp(line, "TUNE") == 0 || (strncmp(line, "TUNE ", 5) == 0 && line[5] >= '0' && line[5] <= '3' &&
                                             line[6] == '\0')) {
        // "TUNE <n>": play n octaves up (0..3) and keep that until reboot; "TUNE": current setting.
        if (line[4] == ' ') {
            notify_set_octave((uint32_t)(line[5] - '0'));
        }
        notify_play_mario(osKernelSysTick());
        mprintf("OK,TUNE\r\n");
    } else if (strcmp(line, "LEDDIAG") == 0) {
        ws2812_diag_t d;
        ws2812_get_diag(&d);
        mprintf("MSG,LEDDIAG frames %lu lisr 0x%08lX ndtr %lu dma_cr 0x%08lX mux %lu | TIM1 cr1 0x%lX dier 0x%lX "
                "ccer 0x%lX ccmr1 0x%lX bdtr 0x%lX arr %lu ccr2 %lu | PB0 mode %lu af %lu\r\n",
                (unsigned long)d.frames, (unsigned long)d.dma_lisr, (unsigned long)d.dma_ndtr,
                (unsigned long)d.dma_cr, (unsigned long)d.dmamux, (unsigned long)d.tim_cr1,
                (unsigned long)d.tim_dier, (unsigned long)d.tim_ccer, (unsigned long)d.tim_ccmr1,
                (unsigned long)d.tim_bdtr, (unsigned long)d.tim_arr, (unsigned long)d.tim_ccr2,
                (unsigned long)d.pb0_mode, (unsigned long)d.pb0_af);
    } else if (strcmp(line, "LEDTEST") == 0) {
        notify_led_demo(osKernelSysTick());
        mprintf("OK,LEDTEST\r\n");
    } else if (strcmp(line, "LED AUTO") == 0) {
        notify_led_auto(osKernelSysTick());
        mprintf("OK,LED,AUTO\r\n");
    } else if (strcmp(line, "BAT") == 0) {
        print_battery("MSG,BAT");
    } else if (strncmp(line, "TUNE ", 5) == 0 && notify_play_named(&line[5], osKernelSysTick())) {
        mprintf("OK,TUNE,%s\r\n", &line[5]);  // TUNE MARIO / CHIME / READY / MARY / BUNS
    } else if (strcmp(line, "CHIME") == 0) {
        notify_play_chime(osKernelSysTick());
        mprintf("OK,CHIME\r\n");
    } else if (strncmp(line, "TUNEST ", 7) == 0) {
        // "TUNEST <n>": transpose the melodies by n semitones (-24..36, 24 = TUNE 2) until reboot, then play Mario.
        char *end;
        long st = strtol(&line[7], &end, 10);
        if (end == &line[7] || *end != '\0' || st < -24 || st > 36) {
            mprintf("ERR,TUNEST,usage: TUNEST <-24..36 semitones> (now %ld)\r\n", (long)notify_get_semitones());
        } else {
            notify_set_semitones((int32_t)st);
            notify_play_mario(osKernelSysTick());
            mprintf("OK,TUNEST,%ld\r\n", st);
        }
    } else if (strncmp(line, "BUZZDUTY ", 9) == 0) {
        // "BUZZDUTY <pct>": square-wave duty 5..50 % until reboot (50 = loudest), then play Mario.
        char *end;
        long pct = strtol(&line[9], &end, 10);
        if (end == &line[9] || *end != '\0' || pct < 5 || pct > 50) {
            mprintf("ERR,BUZZDUTY,usage: BUZZDUTY <5..50>\r\n");
        } else {
            buzzer_set_duty((uint32_t)pct);
            notify_play_mario(osKernelSysTick());
            mprintf("OK,BUZZDUTY,%ld\r\n", pct);
        }
    } else if (strcmp(line, "BEEP") == 0 || strncmp(line, "BEEP ", 5) == 0) {
        // "BEEP": 0.5 s at the buzzer's resonance (2300 Hz); "BEEP <hz>": 0.5 s square wave at hz.
        unsigned long hz = (line[4] == ' ') ? strtoul(&line[5], NULL, 10) : 2300u;
        if (hz != 0u && (hz < 100u || hz > 10000u)) {
            mprintf("ERR,BEEP,usage: BEEP or BEEP <100..10000 Hz>\r\n");
        } else {
            notify_beep(osKernelSysTick(), (uint32_t)hz, 500u);
            mprintf("OK,BEEP,%lu\r\n", hz);
        }
    } else if (strncmp(line, "LED ", 4) == 0) {
        // "LED <r> <g> <b>", each 0..255.
        unsigned v[3] = {0, 0, 0};
        const char *c = &line[4];
        int n = 0;
        for (; n < 3; n++) {
            while (*c == ' ') {
                c++;
            }
            if (*c < '0' || *c > '9') {
                break;
            }
            for (; *c >= '0' && *c <= '9' && v[n] <= 255u; c++) {
                v[n] = v[n] * 10u + (unsigned)(*c - '0');
            }
        }
        if (n != 3 || *c != '\0' || v[0] > 255u || v[1] > 255u || v[2] > 255u) {
            mprintf("ERR,LED,usage: LED <r> <g> <b> (0..255)\r\n");
        } else {
            notify_led_set((uint8_t)v[0], (uint8_t)v[1], (uint8_t)v[2]);
            mprintf("OK,LED,%u %u %u\r\n", v[0], v[1], v[2]);
        }
    } else if (strcmp(line, "HELLO") == 0) {
        // Sent by the GCS on connect: over the radio bridge there is no DTR edge to replay the banner on.
        calib_info_t c;
        shared_read(&c, &g_calib, sizeof c);
        log_boot_banner();
        print_calib_status(&c);
    } else {
        mprintf("ERR,%s,unknown (GET SET LIST SAVE DUMP CAPTURE DISARM MOTOR_TEST HELLO I2CSCAN FLOWRAW FLOWLOG POSZERO LAND SENSORS MAGCAL LEVELCAL ALTRAW TUNE TUNEST CHIME BUZZDUTY BEEP BAT LED LEDTEST LEDDIAG trace)\r\n",
                line);
    }
}

// One line buffer per source, so bytes arriving on USB and radio in the same tick never mix.
static void poll_commands(void)
{
    static char line[LINK_SRC_COUNT][CMD_LINE_MAX];
    static uint32_t len[LINK_SRC_COUNT];
    static bool junk[LINK_SRC_COUNT];
    uint8_t rx[32];
    size_t n;
    for (int s = 0; s < LINK_SRC_COUNT; s++) {
        while ((n = link_read((link_src_t)s, rx, sizeof rx)) > 0u) {
            // Echo for terminals on USB only: if the radio RX ever hears our own TX (floating or coupled PC7), an
            // echo there would feed back forever and flood both links.
            if (s == LINK_SRC_USB) {
                link_write(rx, n);
            }
            for (size_t i = 0; i < n; i++) {
                char c = (char)rx[i];
                if (c == '\r' || c == '\n') {
                    if (c == '\r' && s == LINK_SRC_USB) {
                        mprintf("\n");
                    }
                    line[s][len[s]] = '\0';
                    // No command has a comma or a non-printable byte: such a line is our own output heard back
                    // or line noise, dropped without an ERR reply (that reply would loop too).
                    if (!junk[s]) {
                        cmd_to = LINK_TO_SRC(s);
                        handle_command(line[s]);
                        cmd_to = LINK_TO_ALL;
                    }
                    len[s] = 0;
                    junk[s] = false;
                } else if (c == ',' || c < 0x20 || c > 0x7E) {
                    junk[s] = true;
                } else if (len[s] < CMD_LINE_MAX - 1u) {
                    line[s][len[s]++] = c;
                }
            }
        }
    }
}

static void print_calib_status(const calib_info_t *c)
{
    if (c->state == CALIB_DONE) {
        mprintf("MSG,CALIB done: gyro_bias mrad/s %ld %ld %ld | acc_up_bias0 mm/s2 %ld | restarts %u\r\n",
                (long)(c->gyro_bias[0] * 1000.0f), (long)(c->gyro_bias[1] * 1000.0f),
                (long)(c->gyro_bias[2] * 1000.0f), (long)(c->acc_up_bias0 * 1000.0f), (unsigned)c->restarts);
    } else {
        mprintf("MSG,CALIB running: keep the drone still and level (restarts %u)\r\n", (unsigned)c->restarts);
    }
}

// Reports calibration completion, and replays banner + status whenever a host opens the port
// (anything printed while the port was closed may have been dropped).
static void report_status(void)
{
    static bool was_open;
    static uint8_t reported_state = 0xFFu;
    calib_info_t c;
    shared_read(&c, &g_calib, sizeof c);
    bool open = usb_cdc_port_host_open();
    if (open && !was_open) {
        log_boot_banner();
        print_calib_status(&c);
        reported_state = c.state;
    } else if (open && c.state != reported_state) {
        if (c.state == CALIB_DONE) {
            print_calib_status(&c);
        }
        reported_state = c.state;
    }
    was_open = open;
}

// Each port gets the line only with room left for event lines; the radio only every TELEM_RADIO_DIV ticks.
static unsigned telem_dest(uint32_t *radio_div, uint32_t every)
{
    unsigned to = 0u;
    if (link_tx_free_to(LINK_TO_USB) >= TELEM_MIN_TX_FREE) {
        to |= LINK_TO_USB;
    }
    if (++*radio_div >= every) {
        *radio_div = 0u;
        if (link_tx_free_to(LINK_TO_RADIO) >= TELEM_MIN_TX_FREE) {
            to |= LINK_TO_RADIO;
        }
    }
    return to;
}

static void send_telemetry(void)
{
    static uint32_t radio_div;
    unsigned to = telem_dest(&radio_div, TELEM_RADIO_DIV);
    if (to == 0u) {
        return;
    }
    static char line[TELEM_LINE_MAX];
    attitude_t att;
    ctrl_stats_t ctrl;
    arm_status_t arm;
    shared_read(&att, &g_attitude, sizeof att);
    shared_read(&ctrl, &g_ctrl_stats, sizeof ctrl);
    shared_read(&arm, &g_arm, sizeof arm);

    telem_frame_t f = {0};  // fields of later milestones stay 0
    f.t_ms = osKernelSysTick();
    f.arm = arm.armed;
    f.mode = arm.mode;
    f.fs = arm.fs;
    f.thr = arm.thr_cmd;
    f.roll_sp = arm.roll_sp;
    f.pitch_sp = arm.pitch_sp;
    f.yawr_sp = arm.yawr_sp;
    f.p_sp = arm.p_sp;
    f.q_sp = arm.q_sp;
    f.acro = arm.acro;
    for (int i = 0; i < 4; i++) {
        f.motor[i] = arm.motor[i];
    }
    f.roll = att.roll;
    f.pitch = att.pitch;
    f.yaw = att.yaw;
    f.p = att.rate[0];
    f.q = att.rate[1];
    f.r = att.rate[2];
    tof_t tf;
    shared_read(&tf, &g_tof, sizeof tf);
    f.tof = tf.valid ? tf.distance_m : -1.0f;  // -1: no fresh in-range reading
    baro_t bo;
    shared_read(&bo, &g_baro, sizeof bo);
    f.baro_rel = bo.valid ? bo.alt_rel_m : 0.0f;
    alt_out_t alt;
    shared_read(&alt, &g_alt, sizeof alt);
    f.z = alt.z;
    f.vz = alt.vz;
    f.z_sp = arm.z_sp;
    f.h_terrain = alt.h_terrain;
    f.alt_src = alt.src;
    f.alt_valid = alt.valid;
    flow_out_t fl;
    shared_read(&fl, &g_flow, sizeof fl);
    f.vel_fwd = fl.v[0];
    f.vel_right = fl.v[1];
    f.pos_x = fl.pos[0];
    f.pos_y = fl.pos[1];
    f.flow_q = fl.quality;
    f.flow_valid = fl.valid;
    f.ctrl_us_max = ctrl.exec_us_max;
    f.jitter_us_max = ctrl.jitter_us_max;
    size_t n = telem_proto_build_T(line, sizeof line, &f);
    link_write_to(to, line, n);
}

// Battery line for the GCS at 2 Hz, USB and radio: B,vbat_mv,state,alarm_mv (state 0 = no pack, 1 = ok,
// 2 = low / alarm; app/battery.h). A separate line keeps the T line (and older GCS / F405 builds) unchanged.
#define BAT_EVERY_TICKS 25u

static void send_battery(void)
{
    static uint32_t radio_div;
    unsigned to = telem_dest(&radio_div, 1u);
    if (to == 0u) {
        return;
    }
    const battery_t *b = battery_get();
    char line[48];
    int n = snprintf(line, sizeof line, "B,%lu,%u,%lu\r\n", (unsigned long)(b->v * 1000.0f + 0.5f),
                     (unsigned)b->state, (unsigned long)(CFG_VBAT_ALARM_V * 1000.0f + 0.5f));
    if (n > 0 && n < (int)sizeof line) {
        link_write_to(to, line, (size_t)n);
    }
}

// M4 step 1 RC test line at 10 Hz: R,valid,failsafe,age_ms,frames/s,bad,uart_errs,lost,roll,pitch,yaw,thr,ch1..ch16
// (sticks x1000). Lets the user find the ARM/MODE switch channels on the GCS.
#define RC_TEST_EVERY_TICKS 5u

static void send_rc_test(uint32_t now_ms)
{
    static uint32_t prev_frames, prev_ms, radio_div;
    unsigned to = telem_dest(&radio_div, RC_RADIO_DIV);
    if (to == 0u) {
        return;
    }
    rc_t rc;
    rc_uart_stats_t us;
    shared_read(&rc, &g_rc, sizeof rc);
    rc_uart_get_stats(&us);
    uint32_t dt = now_ms - prev_ms;
    uint32_t fps = (dt > 0u) ? (us.frames - prev_frames) * 1000u / dt : 0u;
    prev_frames = us.frames;
    prev_ms = now_ms;

    char line[200];
    int n = snprintf(line, sizeof line, "R,%u,%u,%lu,%lu,%lu,%lu,%lu,%ld,%ld,%ld,%ld",
                     (unsigned)rc.valid, (unsigned)rc.failsafe_flag,
                     (unsigned long)((rc.age_ms > 99999u) ? 99999u : rc.age_ms), (unsigned long)fps,
                     (unsigned long)us.bad_len, (unsigned long)us.uart_errs, (unsigned long)rc.frames_lost,
                     (long)(rc.roll * 1000.0f), (long)(rc.pitch * 1000.0f), (long)(rc.yaw * 1000.0f),
                     (long)(rc.thr * 1000.0f));
    for (int i = 0; i < 16 && n > 0 && n < (int)sizeof line - 8; i++) {
        n += snprintf(line + n, sizeof line - (size_t)n, ",%u", (unsigned)rc.raw[i]);
    }
    if (n > 0 && n < (int)sizeof line - 3) {
        line[n++] = '\r';
        line[n++] = '\n';
        link_write_to(to, line, (size_t)n);
    }
}

// G1 GPS line at 5 Hz (radio 1 Hz): G,age_ms,fix_type,fix_ok,num_sv,lat_e7,lon_e7,hmsl_mm,h_acc_mm,v_acc_mm,
// vel_n,vel_e,vel_d (mm/s),s_acc_mm,pdop_x100,bytes,pvt_count,ck_errors,nmea_lines,cfg_sent,acks,naks
#define GPS_EVERY_TICKS 10u
#define GPS_RADIO_DIV   5u

static void send_gps(uint32_t now_ms)
{
    static uint32_t radio_div;
    unsigned to = telem_dest(&radio_div, GPS_RADIO_DIV);
    if (to == 0u) {
        return;
    }
    gps_t g;
    shared_read(&g, &g_gps, sizeof g);
    uint32_t age = g.pvt_count ? now_ms - g.t_ms : 99999u;
    char line[220];
    int n = snprintf(line, sizeof line,
                     "G,%lu,%u,%u,%u,%ld,%ld,%ld,%lu,%lu,%ld,%ld,%ld,%lu,%u,%lu,%lu,%lu,%lu,%lu,%lu,%lu\r\n",
                     (unsigned long)(age > 99999u ? 99999u : age), (unsigned)g.pvt.fix_type, (unsigned)g.pvt.fix_ok,
                     (unsigned)g.pvt.num_sv, (long)g.pvt.lat_e7, (long)g.pvt.lon_e7, (long)g.pvt.hmsl_mm,
                     (unsigned long)g.pvt.h_acc_mm, (unsigned long)g.pvt.v_acc_mm, (long)g.pvt.vel_n_mm,
                     (long)g.pvt.vel_e_mm, (long)g.pvt.vel_d_mm, (unsigned long)g.pvt.s_acc_mm, (unsigned)g.pvt.pdop,
                     (unsigned long)g.bytes, (unsigned long)g.pvt_count, (unsigned long)g.ck_errors,
                     (unsigned long)g.nmea_lines, (unsigned long)g.cfg_sent, (unsigned long)g.acks,
                     (unsigned long)g.naks);
    if (n > 0 && n < (int)sizeof line) {
        link_write_to(to, line, (size_t)n);
    }
}

// Fixed-point "-12.3" text (mprintf has no %f).
static void fmt_1dp(char *out, size_t size, float v)
{
    long t = (long)(v * 10.0f + (v >= 0.0f ? 0.5f : -0.5f));
    unsigned long a = (unsigned long)(t < 0 ? -t : t);
    snprintf(out, size, "%s%lu.%lu", (t < 0) ? "-" : "", a / 10u, a % 10u);
}

static void print_raw_imu(void)
{
    imu_sample_t s;
    shared_read(&s, &g_imu_sample, sizeof s);
    if (LOG_RAW_MODE == 1) {
        mprintf("%7ld %7ld %7ld\r\n",
                (long)(s.acc[0] * 1000.0f), (long)(s.acc[1] * 1000.0f), (long)(s.acc[2] * 1000.0f));
        return;
    }
    char gx[12], gy[12], gz[12];
    fmt_1dp(gx, sizeof gx, s.gyro[0] * MATHX_RAD2DEG);
    fmt_1dp(gy, sizeof gy, s.gyro[1] * MATHX_RAD2DEG);
    fmt_1dp(gz, sizeof gz, s.gyro[2] * MATHX_RAD2DEG);
    mprintf("%8s %8s %8s\r\n", gx, gy, gz);
}

static int16_t to_i16(float v)
{
    return (int16_t)clampf(v + (v >= 0.0f ? 0.5f : -0.5f), -32768.0f, 32767.0f);
}

// 50 Hz from task_telem. A new arm starts a new recording; it continues BB_TAIL_MS after disarm.
static void blackbox_tick(uint32_t now_ms)
{
    static bool was_armed;
    static uint32_t disarm_ms;
    arm_status_t arm;
    attitude_t att;
    rc_t rc;
    shared_read(&arm, &g_arm, sizeof arm);
    shared_read(&att, &g_attitude, sizeof att);
    shared_read(&rc, &g_rc, sizeof rc);

    if (arm.armed && !was_armed) {
        blackbox_reset();
        bb_recording = true;
        dump_active = false;
    } else if (!arm.armed && was_armed) {
        disarm_ms = now_ms;
    }
    was_armed = arm.armed;
    if (bb_recording && !arm.armed && now_ms - disarm_ms > BB_TAIL_MS) {
        bb_recording = false;
    }
    if (!bb_recording) {
        return;
    }
    bb_rec_t r = {
        .t_ms = now_ms,
        .roll = to_i16(att.roll * MATHX_RAD2DEG * 100.0f),
        .pitch = to_i16(att.pitch * MATHX_RAD2DEG * 100.0f),
        .yaw = to_i16(att.yaw * MATHX_RAD2DEG * 100.0f),
        .p = to_i16(att.rate[0] * MATHX_RAD2DEG * 10.0f),
        .q = to_i16(att.rate[1] * MATHX_RAD2DEG * 10.0f),
        .r = to_i16(att.rate[2] * MATHX_RAD2DEG * 10.0f),
        .roll_sp = to_i16(arm.roll_sp * MATHX_RAD2DEG * 100.0f),
        .pitch_sp = to_i16(arm.pitch_sp * MATHX_RAD2DEG * 100.0f),
        .yawr_sp = to_i16(arm.yawr_sp * MATHX_RAD2DEG * 10.0f),
        .thr = (uint16_t)to_i16(arm.thr_cmd * 1000.0f),
        .arm = arm.armed,
        .fs = arm.fs,
        .mode = arm.mode,
        .rc_valid = rc.valid,
    };
    for (int i = 0; i < 4; i++) {
        r.m_us[i] = (uint16_t)((float)ESC_STOP_US + arm.motor[i] * (float)(ESC_MAX_US - ESC_STOP_US) + 0.5f);
    }
    blackbox_add(&r);
}

static void dump_chunk(void)
{
    char line[120];
    uint32_t per_tick = (dump_to & LINK_TO_RADIO) ? DUMP_LINES_PER_TICK_RADIO : DUMP_LINES_PER_TICK;
    for (uint32_t k = 0; k < per_tick && dump_idx < blackbox_count(); k++) {
        if (link_tx_free_to(dump_to) < sizeof line) {
            return;  // resume next tick
        }
        size_t n = blackbox_format(blackbox_get(dump_idx), line, sizeof line);
        link_write_to(dump_to, line, n);
        dump_idx++;
    }
    if (dump_idx >= blackbox_count()) {
        dump_active = false;
        mprintf_to(dump_to, "OK,DUMP\r\n");
    }
}

// Sends a finished capture like a DUMP (telemetry paused), then frees the buffer for the next one.
static void capture_chunk(void)
{
    static bool sending;
    static size_t idx;
    if (!sending) {
        mprintf_to(capture_to, "MSG,CAPTURE sending %u records\r\n", (unsigned)capture_count());
        link_write_to(capture_to, capture_header(), strlen(capture_header()));
        sending = true;
        idx = 0;
    }
    char line[120];
    uint32_t per_tick = (capture_to & LINK_TO_RADIO) ? DUMP_LINES_PER_TICK_RADIO : DUMP_LINES_PER_TICK;
    for (uint32_t k = 0; k < per_tick && idx < capture_count(); k++) {
        if (link_tx_free_to(capture_to) < sizeof line) {
            return;  // resume next tick
        }
        size_t n = capture_format(idx, capture_get(idx), line, sizeof line);
        link_write_to(capture_to, line, n);
        idx++;
    }
    if (idx >= capture_count()) {
        sending = false;
        capture_release();
        mprintf_to(capture_to, "OK,CAPTURE,done\r\n");
    }
}

void task_telem(void const *argument)
{
    (void)argument;
    usb_cdc_port_set_rx_notify(osThreadGetId(), SIG_USB_RX);
    trace_set_task_handles(ctrlTaskHandle, slowTaskHandle, telemTaskHandle);
    trace_boot("task_telem is running (osPriorityBelowNormal, 50 Hz)");

    uint32_t last_wake = osKernelSysTick();
    uint32_t stats_start_ms = last_wake;
    uint32_t runs = 0;
    uint32_t raw_runs = 0;
    uint32_t rc_runs = 0;
    uint32_t gps_runs = 0;
    uint32_t bat_runs = 0;
    (void)notify_play_named(CFG_BOOT_TUNE, last_wake);  // start-up tune (config.h)
    notify_led_demo(last_wake);

    for (;;) {
        osDelayUntil(&last_wake, TELEM_PERIOD_MS);
        DBG3_TOGGLE();
        (void)osSignalWait(SIG_USB_RX, 0);  // clear the flag; the ring buffer is drained below anyway

        poll_commands();
        if (battery_step(osKernelSysTick(), (float)TELEM_PERIOD_MS * 0.001f)) {
            const battery_t *b = battery_get();
            notify_set_battery(b->state != BAT_NONE, b->state == BAT_LOW);
            print_battery(b->state == BAT_LOW    ? "MSG,BAT LOW - alarm"
                          : b->state == BAT_NONE ? "MSG,BAT none (USB power)"
                                                 : "MSG,BAT ok");
        }
        notify_tick(osKernelSysTick());
        if (LOG_RAW_MODE != 0) {
            if (++raw_runs >= 10u) {  // 5 Hz
                raw_runs = 0;
                print_raw_imu();
            }
            link_flush();
            continue;
        }
        print_new_boot_lines();

        uint32_t now_ms = osKernelSysTick();
        blackbox_tick(now_ms);
        report_status();  // banner is sent here, once the host has the port open
        if (dump_active) {
            dump_chunk();  // telemetry paused so the dump finishes quickly
            link_flush();
            continue;
        }
        if (capture_state() == CAP_DONE) {
            capture_chunk();
            link_flush();
            continue;
        }
        print_trace_chunk();
        if (!trace_printing) {
            send_telemetry();
            if (++rc_runs >= RC_TEST_EVERY_TICKS) {
                rc_runs = 0;
                send_rc_test(now_ms);
            }
            if (++gps_runs >= GPS_EVERY_TICKS) {
                gps_runs = 0;
                send_gps(now_ms);
            }
            if (++bat_runs >= BAT_EVERY_TICKS) {
                bat_runs = 0;
                send_battery();
            }
        }

        if (++runs >= STATS_EVERY_TICKS) {
            if (LOG_PERIODIC_STATS && !trace_printing) {  // keep the timeline dump contiguous
                log_stats(now_ms - stats_start_ms, runs);
            }
            report_imu_clips();
            stats_start_ms = now_ms;
            runs = 0;
        }

        link_flush();
    }
}
