// RTOS tasks task_ctrl and task_slow: scheduling, signals, timeouts, timing statistics. task_telem is in
// app/telem.c. Sensor ISR path: bsp/spi_imu.c -> app/imu_pipeline.c -> SIG_IMU -> task_ctrl. The work each task calls
// lives in per-owner modules: app/est_attitude.c (attitude), app/est_altitude.c (ToF + altitude), app/est_flow.c and
// app/est_gps.c (position), app/control.c (arming, PID, Alt/Position hold). Owner of this file: FreeRTOS.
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
#include "app/telem.h"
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

/* ---- task_ctrl: IMU init, start-up calibration, attitude Kalman, arming, motor output ---- */

// 4 gyro samples at 4000 Hz. The ICM-42688 clock may differ slightly from the MCU's.
#define CTRL_NOMINAL_PERIOD_US 1000u
#define CTRL_WARMUP_CYCLES     1000u
#define CTRL_IMU_TIMEOUT_MS    5u
// No MCU watchdog (user decision): IMU silence clears imu_ok, which disarms and blocks arming.
#define CTRL_IMU_LOST_TIMEOUTS 4u  // ~20 ms without data
#define CTRL_PRINT_PERIOD_MS   1000u

// Diagnostic switch: 0 = init the IMU over SPI but never start the EXTI/DMA stream (isolates hangs).
#define APP_IMU_STREAM 1

// Printed outside the timed section; costs ~tens of µs once per second (shows up in jitter_max).
static void print_ctrl_status(const ctrl_stats_t *st, uint32_t elapsed_ms)
{
    static uint32_t prev_cycles;
    uint32_t hz = (st->cycles - prev_cycles) * 1000u / elapsed_ms;
    prev_cycles = st->cycles;
    mprintf("MSG,task_ctrl is running: %lu Hz exec_max %lu us jitter_max %lu us imu_timeouts %lu imu_ok %u\r\n",
            (unsigned long)hz, (unsigned long)st->exec_us_max, (unsigned long)st->jitter_us_max,
            (unsigned long)st->imu_timeouts, (unsigned)st->imu_ok);
}

void task_ctrl(void const *argument)
{
    (void)argument;
    trace_boot("task_ctrl is running (osPriorityRealtime)");

    if (est_attitude_init_imu() != ICM42688_OK) {
        for (;;) {
            mprintf("MSG,task_ctrl is running: IMU init failed, motors disabled\r\n");
            osDelay(CTRL_PRINT_PERIOD_MS);
        }
    }
    control_apply_params(true);
#if APP_IMU_STREAM
    imu_pipeline_start(control_params()->gyro_lpf_hz, control_params()->acc_lpf_hz);
    trace_boot("IMU stream is running (INT1 EXTI -> SPI DMA -> ISR, 4000 Hz)");
#else
    trace_boot("IMU stream DISABLED (APP_IMU_STREAM 0): task_ctrl only times out");
#endif
    trace_boot("task_ctrl loop is running (woken by SIG_IMU every 4 samples)");

    ctrl_stats_t st = {0};
    uint32_t prev_start = time_cycles();
    uint32_t consecutive_timeouts = 0;
    uint32_t last_print_ms = osKernelSysTick();
    control_init();
    float body_rate[3] = {0.0f, 0.0f, 0.0f};
    float rate_dt = 1.0f / CFG_CTRL_LOOP_HZ;
    uint32_t rate_last_t_cyc = time_cycles();

    for (;;) {
        osEvent ev = osSignalWait(SIG_IMU, CTRL_IMU_TIMEOUT_MS);
        uint32_t now_ms = osKernelSysTick();
        control_apply_params(false);
        if (LOG_PERIODIC_STATS && LOG_RAW_MODE == 0 && now_ms - last_print_ms >= CTRL_PRINT_PERIOD_MS) {
            print_ctrl_status(&st, now_ms - last_print_ms);
            last_print_ms = now_ms;
        }

        bool fresh = ev.status == osEventSignal;
        if (fresh) {
            consecutive_timeouts = 0;
            st.imu_ok = 1;
        } else {
            st.imu_timeouts++;
            if (++consecutive_timeouts >= CTRL_IMU_LOST_TIMEOUTS) {
                st.imu_ok = 0;
            }
            trace_mark(TR_CTRL_TIMEOUT, 0);
        }

        uint32_t start = time_cycles();
        DBG1_HIGH();
        uint32_t period_us = time_cycles_to_us(start - prev_start);
        est_msg_t msg = EST_MSG_NONE;
        if (fresh) {
            prev_start = start;
            imu_sample_t sample;
            shared_read(&sample, &g_imu_sample, sizeof sample);
            msg = est_attitude_step(&sample, body_rate);
            rate_dt = (float)(sample.t_cyc - rate_last_t_cyc) / (float)(TIME_CYCLES_PER_US * 1000000u);
            rate_last_t_cyc = sample.t_cyc;
        }
        arming_out_t arm_out = control_step(st.imu_ok, now_ms, fresh ? body_rate : NULL, rate_dt);
        if (fresh) {
            control_notch_track();
        }
        DBG1_LOW();
        trace_mark(TR_CTRL_DONE, 0);
        uint32_t exec_us = time_cycles_to_us(time_cycles() - start);

        // Text output only after the timed section.
        est_attitude_print_msg(msg);
        control_print_events(&arm_out);

        if (fresh) {
            st.cycles++;
            if (st.cycles > CTRL_WARMUP_CYCLES) {
                uint32_t jitter_us = (period_us > CTRL_NOMINAL_PERIOD_US) ? period_us - CTRL_NOMINAL_PERIOD_US
                                                                          : CTRL_NOMINAL_PERIOD_US - period_us;
                if (jitter_us > st.jitter_us_max) {
                    st.jitter_us_max = jitter_us;
                }
                if (exec_us > st.exec_us_max) {
                    st.exec_us_max = exec_us;
                }
            }
        }
        shared_write(&g_ctrl_stats, &st, sizeof st);
    }
}

/* ---- task_slow: ~100 Hz: RC input (M4); ToF/baro/mag/altitude in later milestones ---- */

// No ToF packets yet, so the timeout paces the loop at ~100 Hz. Becomes 15 ms once ToF wakes it (M8).
#define SLOW_TOF_TIMEOUT_MS  10u
#define SLOW_PRINT_PERIOD_MS 1000u

// Requests from GCS commands (written by task_telem, app/telem.h); only task_slow touches I2C1 and the
// MTF-01P UART.

// Every 7-bit address answering an address-only probe. Takes ~0.1 s; the RC is read again right after.
static void i2c_scan(void)
{
    char line[160];
    int n = snprintf(line, sizeof line, "MSG,I2CSCAN I2C1 (PB6 SCL, PB7 SDA) found:");
    unsigned found = 0;
    for (uint16_t a = 0x08u; a <= 0x77u; a++) {
        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(a << 1), 1, 2) == HAL_OK) {
            found++;
            if (n > 0 && n < (int)sizeof line - 8) {
                n += snprintf(line + n, sizeof line - (size_t)n, " 0x%02X", (unsigned)a);
            }
        }
    }
    mprintf("%s%s (bus error code 0x%lX)\r\n", line, found ? "" : " none",
            (unsigned long)HAL_I2C_GetError(&hi2c1));

    // Identity registers of the usual candidates at these addresses. Raw values only: which value means
    // which chip is checked against the datasheets before a driver is written (PLAN §6.2).
    static const struct { uint8_t addr, reg; const char *what; } ids[] = {
        {0x0Eu, 0x00u, "0x0E reg 0x00 (IST8310 WAI)"}, {0x0Du, 0x0Du, "0x0D reg 0x0D (QMC5883L ID)"},
        {0x76u, 0x0Du, "0x76 reg 0x0D (DPS310/368 ID)"}, {0x76u, 0xD0u, "0x76 reg 0xD0 (BMP280/BME280 ID)"},
        {0x76u, 0x00u, "0x76 reg 0x00 (BMP388/390 ID)"}, {0x77u, 0x0Du, "0x77 reg 0x0D (DPS310/368 ID)"},
    };
    for (size_t i = 0; i < sizeof ids / sizeof ids[0]; i++) {
        uint8_t v = 0;
        if (HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(ids[i].addr << 1), ids[i].reg, I2C_MEMADD_SIZE_8BIT, &v, 1, 5) ==
            HAL_OK) {
            mprintf("MSG,I2CID %s = 0x%02X\r\n", ids[i].what, v);
        }
    }
}

void task_slow(void const *argument)
{
    (void)argument;
    slow_stats_t st = {0};
    trace_boot("task_slow is running (osPriorityHigh, ~100 Hz)");
    uint32_t last_print_ms = osKernelSysTick();
    uint32_t prev_cycles = 0;
    rc_start();
    trace_boot("RC SBUS is running (USART1 DMA + IDLE)");
    flow_uart_start();
    gps_uart_start();
    est_gps_init();
    const uint32_t slow_start_ms = osKernelSysTick();
    i2c_sensors_init();
    est_altitude_init();
    uint32_t prm_seq_slow = g_params_seq - 1u;  // forces the first copy
    params_t slow_prm;
    shared_read(&slow_prm, &g_params, sizeof slow_prm);
    uint32_t magcal_seen = g_magcal_req.seq;
    uint32_t i2c_scan_seen = g_i2c_scan_req;
    uint32_t flow_raw_seen = g_flow_raw_req;
    uint32_t levelcal_seen = g_levelcal_req;
    est_flow_init();
    levelcal_t levelcal;
    bool levelcal_active = false;

    for (;;) {
        (void)osSignalWait(SIG_TOF, SLOW_TOF_TIMEOUT_MS);
        DBG2_TOGGLE();
        if (g_params_seq != prm_seq_slow) {
            prm_seq_slow = g_params_seq;
            shared_read(&slow_prm, &g_params, sizeof slow_prm);
            rc_set_deadband(slow_prm.rc_deadband);
        }
        rc_update(osKernelSysTick());
        {
            // H743: report the SBUS polarity the receiver turned out to need (bsp/rc_uart.c auto-detection).
            // Once per connection: a task_slow cycle (10 ms) often sees no new frame (SBUS every 7-14 ms), so
            // "gone" means no frame for 1 s.
            static uint32_t rc_frames_seen, rc_frames_at_start, rc_last_frame_ms;
            static bool rc_reported;
            rc_uart_stats_t us;
            rc_uart_get_stats(&us);
            uint32_t rc_now = osKernelSysTick();
            if (us.frames != rc_frames_seen) {
                rc_frames_seen = us.frames;
                rc_last_frame_ms = rc_now;
                if (!rc_reported && us.frames - rc_frames_at_start > 10u) {
                    rc_reported = true;
                    mprintf("MSG,RC SBUS frames received on USART3 (RX %s)\r\n",
                            us.rx_inverted ? "inverted" : "not inverted");
                }
            } else if (rc_reported && rc_now - rc_last_frame_ms > 1000u) {
                rc_reported = false;  // receiver gone for 1 s: report again when it comes back
                rc_frames_at_start = us.frames;
                mprintf("MSG,RC SBUS frames stopped\r\n");
            }
        }
        st.cycles++;
        shared_write(&g_slow_stats, &st, sizeof st);

        uint32_t now_ms = osKernelSysTick();
        est_flow_step(now_ms, &slow_prm);  // predict before this cycle's flow frames update it
        uint8_t fb[64];
        size_t fn;
        if (g_flow_raw_req != flow_raw_seen) {
            flow_raw_seen = g_flow_raw_req;
            est_altitude_flowraw_start(now_ms);
        }
        while ((fn = flow_uart_read(fb, sizeof fb)) > 0u) {
            est_altitude_flowraw_feed(fb, fn, now_ms);
            est_altitude_feed_mtf01p(fb, fn, now_ms);
        }
        est_altitude_flowraw_feed(fb, 0u, now_ms);  // closes the 1 s window even with no bytes
        est_altitude_publish_tof(now_ms);
        if (g_magcal_req.seq != magcal_seen) {
            magcal_seen = g_magcal_req.seq;
            i2c_sensors_magcal_start(now_ms, g_magcal_req.duration_ms);
        }
        i2c_sensors_step(now_ms, &slow_prm);
        est_gps_step(now_ms, slow_start_ms);
        est_altitude_step(now_ms, &slow_prm);
        if (g_levelcal_req != levelcal_seen) {
            levelcal_seen = g_levelcal_req;
            levelcal_start(&levelcal);
            levelcal_active = true;
        }
        if (levelcal_active) {
            est_attitude_levelcal_step(&levelcal, &levelcal_active);
        }
        if (g_i2c_scan_req != i2c_scan_seen) {
            i2c_scan_seen = g_i2c_scan_req;
            arm_status_t arm;
            shared_read(&arm, &g_arm, sizeof arm);
            if (arm.armed) {
                mprintf("ERR,I2CSCAN,disarm first\r\n");  // the scan stalls task_slow (RC) for ~0.1 s
            } else {
                i2c_scan();
            }
        }
        if (LOG_PERIODIC_STATS && LOG_RAW_MODE == 0 && now_ms - last_print_ms >= SLOW_PRINT_PERIOD_MS) {
            mprintf("MSG,task_slow is running: %lu Hz\r\n",
                    (unsigned long)((st.cycles - prev_cycles) * 1000u / (now_ms - last_print_ms)));
            prev_cycles = st.cycles;
            last_print_ms = now_ms;
        }
    }
}
