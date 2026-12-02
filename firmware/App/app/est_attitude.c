// Attitude estimation in task_ctrl (moved from app/tasks.c): IMU bring-up, start-up calibration, attitude
// Kalman, vertical/horizontal acceleration for the altitude and flow filters, and LEVELCAL.
// Owner: attitude + altitude estimation (IMU + ToF).
#include "app/est_attitude.h"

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
#include "app/attitude.h"
#include "app/calib.h"
#include "app/imu_pipeline.h"
#include "bsp/trace.h"

static calib_acc_t calib_acc;
static calib_info_t calib_info;
static uint32_t kf_divider;
static uint32_t kf_last_t_cyc;

// Calibration first (vehicle still), then bias-corrected rates feed the attitude KF every 2nd cycle.
static est_msg_t estimator_step(const imu_sample_t *s)
{
    if (calib_info.state != CALIB_DONE) {
        if (calib_info.state == CALIB_WAITING_IMU) {
            calib_start(&calib_acc, (uint32_t)(CFG_CALIB_TIME_S * CFG_IMU_SAMPLE_HZ / (float)IMU_SAMPLES_PER_CTRL),
                        CFG_CALIB_GYRO_RANGE, CFG_CALIB_ACC_RANGE);
            calib_info.state = CALIB_RUNNING;
        }
        calib_step_t step = calib_add(&calib_acc, s->gyro, s->acc);
        if (step == CALIB_STEP_MOTION) {
            calib_info.restarts++;
            calib_info.state = CALIB_WAITING_IMU;
            shared_write(&g_calib, &calib_info, sizeof calib_info);
            return EST_MSG_CALIB_MOTION;
        }
        if (step == CALIB_STEP_BUSY) {
            return EST_MSG_NONE;
        }
        calib_result(&calib_acc, calib_info.gyro_bias, calib_info.acc_mean);
        float roll0, pitch0;
        attitude_acc_angles(calib_info.acc_mean, &roll0, &pitch0);
        calib_info.acc_up_bias0 = attitude_acc_up(calib_info.acc_mean, roll0, pitch0);
        calib_info.state = CALIB_DONE;
        shared_write(&g_calib, &calib_info, sizeof calib_info);  // task_telem reports "CALIB done"
        attitude_init(calib_info.acc_mean);
        kf_last_t_cyc = s->t_cyc;
        kf_divider = 0;
        return EST_MSG_NONE;
    }

    if (++kf_divider < CFG_KF_EVERY_CTRL) {
        return EST_MSG_NONE;
    }
    kf_divider = 0;
    float dt = (float)(s->t_cyc - kf_last_t_cyc) / (float)(TIME_CYCLES_PER_US * 1000000u);
    kf_last_t_cyc = s->t_cyc;
    float rate[3];
    for (int i = 0; i < 3; i++) {
        rate[i] = s->gyro[i] - calib_info.gyro_bias[i];
    }
    attitude_t att;
    att.t_cyc = s->t_cyc;
    attitude_update(&att, rate, s->acc, dt);
    shared_write(&g_attitude, &att, sizeof att);
    return EST_MSG_NONE;
}

// Vertical acceleration block mean for the altitude filter (task_slow), every control cycle after calibration.
static void acc_up_step(const imu_sample_t *s)
{
    static float sum, sum_h[2];
    static uint32_t n;
    static acc_up_t out;
    attitude_t att;
    shared_read(&att, &g_attitude, sizeof att);
    sum += attitude_acc_up(s->acc, att.roll, att.pitch) - calib_info.acc_up_bias0;
    float ah[2];
    attitude_acc_horizontal(s->acc, att.roll, att.pitch, ah);
    sum_h[0] += ah[0];
    sum_h[1] += ah[1];
    if (++n >= ACC_UP_BLOCK) {
        out.a_up = sum / (float)n;
        out.a_h[0] = sum_h[0] / (float)n;
        out.a_h[1] = sum_h[1] / (float)n;
        out.seq++;
        shared_write(&g_acc_up, &out, sizeof out);
        sum = sum_h[0] = sum_h[1] = 0.0f;
        n = 0;
    }
}

static void delay_ms_rtos(uint32_t ms)
{
    osDelay(ms + 1u);  // osDelay(n) may return after n-1 full ticks
}

icm42688_status_t est_attitude_init_imu(void)
{
    icm42688_info_t chip;
    trace_boot("ICM-42688 init (SPI polling) is running");
    icm42688_status_t rc = icm42688_init(delay_ms_rtos, &chip);
    imu_info_t info = {
        .init_status = rc,
        .chip_id = chip.who_am_i,
        .pwr_mgmt = chip.pwr_mgmt0,
        .acc_conf = chip.accel_config0,
        .gyr_conf = chip.gyro_config0,
    };
    shared_write(&g_imu_info, &info, sizeof info);
    if (rc == ICM42688_OK) {
        trace_boot("ICM-42688 init OK");
    } else {
        mprintf("MSG,ICM-42688 init FAILED %ld (WHO_AM_I 0x%02X, want 0x47): imu_ok stays 0, motors stay off\r\n",
                (long)rc, (unsigned)chip.who_am_i);
    }
    return rc;
}

// LEVELCAL (app/levelcal.h): ~2 s of filtered accel, then the trim for a level prop plane as SET lines,
// like MAGCAL (parameters have a single writer, task_telem).
void est_attitude_levelcal_step(levelcal_t *c, bool *active)
{
    imu_sample_t s;
    shared_read(&s, &g_imu_sample, sizeof s);
    if (!levelcal_add(c, s.acc)) {
        return;
    }
    *active = false;
    float roll, pitch;
    bool inverted;
    levelcal_result_t r = levelcal_finish(c, &roll, &pitch, &inverted);
    char rs[16], ps[16];
    log_fmt_2dp(rs, sizeof rs, roll * MATHX_RAD2DEG);
    log_fmt_2dp(ps, sizeof ps, pitch * MATHX_RAD2DEG);
    if (r == LEVELCAL_MOVED) {
        mprintf("ERR,LEVELCAL,moved during the 2 s: keep the drone still and retry\r\n");
    } else if (r == LEVELCAL_TILTED) {
        mprintf("ERR,LEVELCAL,prop plane %s %s deg from level (> 10): not on a level surface?\r\n", rs, ps);
    } else {
        mprintf("MSG,LEVELCAL %s: IMU reads roll %s pitch %s deg with the prop plane level\r\n",
                inverted ? "upside down on the motor caps" : "upright", rs, ps);
        mprintf("MSG,LEVELCAL SET trim_roll %s\r\n", rs);
        mprintf("MSG,LEVELCAL SET trim_pitch %s\r\n", ps);
        mprintf("MSG,LEVELCAL send the 2 SET lines above, then SAVE\r\n");
    }
}

est_msg_t est_attitude_step(const imu_sample_t *s, float body_rate[3])
{
    est_msg_t msg = estimator_step(s);
    if (calib_info.state == CALIB_DONE) {
        acc_up_step(s);
    }
    for (int i = 0; i < 3; i++) {
        body_rate[i] = s->gyro[i] - calib_info.gyro_bias[i];
    }
    return msg;
}

bool est_attitude_calib_done(void)
{
    return calib_info.state == CALIB_DONE;
}

// Printed by task_ctrl after its timed section.
void est_attitude_print_msg(est_msg_t msg)
{
if (msg == EST_MSG_CALIB_MOTION) {
        // calib_acc still holds the aborted window until the next cycle restarts it.
        float gyro_pp = 0.0f;
        for (int i = 0; i < 3; i++) {
            gyro_pp = fmaxf(gyro_pp, calib_acc.gyro_max[i] - calib_acc.gyro_min[i]);
        }
        mprintf("MSG,CALIB motion detected (gyro p-p %ld mrad/s, limit %ld | |a| p-p %ld mm/s2, limit %ld),"
                " restarting (restarts %u)\r\n",
                (long)(gyro_pp * 1000.0f), (long)(CFG_CALIB_GYRO_RANGE * 1000.0f),
                (long)((calib_acc.acc_norm_max - calib_acc.acc_norm_min) * 1000.0f),
                (long)(CFG_CALIB_ACC_RANGE * 1000.0f), (unsigned)calib_info.restarts);
    }
}
