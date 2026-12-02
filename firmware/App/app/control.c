// Flight control in task_ctrl (moved from app/tasks.c): arming and failsafe, GCS motor test, cascaded
// angle -> rate PID -> quad X mixer, throttle-tracking gyro notch, Alt Hold / Position Hold / heading hold /
// LAND, ESC output, and their event messages. Owner: PID / control (attitude, altitude, position).
#include "app/control.h"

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
#include "app/alt_hold.h"
#include "app/attitude.h"
#include "app/capture.h"
#include "app/est_attitude.h"
#include "app/imu_pipeline.h"
#include "app/pos_hold.h"
#include "app/rc.h"
#include "app/yaw_hold.h"
#include "bsp/pwm_esc.h"
#include "lib/mixer.h"
#include "lib/pid.h"

static arming_t arming;
static uint32_t gcs_disarm_seen;

// GCS motor test (ArduPilot-style "motor test"): one ESC channel spins for CFG_MOTOR_TEST_MS while disarmed.
typedef enum { MTEST_MSG_NONE, MTEST_MSG_START, MTEST_MSG_DONE, MTEST_MSG_CANCELLED, MTEST_MSG_REFUSED } mtest_msg_t;
static uint32_t mtest_seq_seen;
static bool mtest_active;
static uint8_t mtest_ch;
static uint32_t mtest_end_ms;
static mtest_msg_t mtest_msg;
static const uint8_t motor_to_tim_ch[4] = CFG_MOTOR_TO_TIM_CH;

// Cascaded attitude control (PLAN §7.5): angle P -> rate PID (per axis) -> quad X mixer.
static pid_ctrl_t rate_pid[3];
static pid_gains_t rate_gains[3];
static mixer_sat_t mixer_sat;
static float motor_cmd[4];  // last M1..M4 command, held on cycles without a new IMU sample
static float sp_roll, sp_pitch, sp_yawr;
static float sp_p, sp_q;  // roll/pitch rate setpoints of the last cycle

// task_ctrl's copy of the parameters, refreshed at the start of a cycle when g_params_seq changes
// (PLAN §3.4). Angles/rates converted to rad once here.
static params_t prm;
static uint32_t prm_seq;
static float ang_p, max_angle, max_rate_rp, max_yaw_rate, motor_idle, lc_angle, trim_roll, trim_pitch, yaw_hold_p;
static yaw_hold_t yhold;
static uint32_t lc_ms;
static alt_hold_t ahold;
static alt_hold_cfg_t ah_cfg;
// Failsafe stage 2 / LAND command landing (app/alt_hold.c): touchdown seen this cycle, disarm on the next.
static bool land_touchdown;
static bool gcs_land;
static uint32_t gcs_land_seen;
static uint8_t gcs_land_mode_sw;
volatile uint32_t g_gcs_land_req;
enum { LAND_MSG_NONE, LAND_MSG_START, LAND_MSG_REFUSED, LAND_MSG_CANCELLED };
static uint8_t land_msg;
static pos_hold_t phold;
static pos_hold_cfg_t ph_cfg;
static pos_hold_out_t ph_out;
static uint8_t ph_event;  // pos_hold_event_t, cleared once printed
static float ph_event_pos[2];
static uint8_t ph_event_why;  // PH_EV_OFF: 0 Alt Hold off, 1 flow lost, 2 low or switched off, 3 touching down
static uint8_t ah_event;  // alt_hold_event_t, cleared once printed
static float ah_event_val;

// Gyro notch follows the mean motor command (prop vibration frequency rises with motor speed). Updated
// every NOTCH_UPDATE_CYCLES control cycles (~100 Hz) or when the parameters change.
#define NOTCH_UPDATE_CYCLES 10u
static uint32_t notch_div;
static float notch_hz_applied = -1.0f;

void control_notch_track(void)
{
    if (++notch_div < NOTCH_UPDATE_CYCLES && notch_hz_applied >= 0.0f) {
        return;
    }
    notch_div = 0;
    float hz = 0.0f;
    if (prm.notch_lo_hz > 0.0f) {
        float m = 0.25f * (motor_cmd[0] + motor_cmd[1] + motor_cmd[2] + motor_cmd[3]);
        hz = prm.notch_lo_hz + (prm.notch_hi_hz - prm.notch_lo_hz) * clampf(m, 0.0f, 1.0f);
        hz = clampf(hz, 10.0f, 0.45f * CFG_IMU_SAMPLE_HZ);
    }
    if (fabsf(hz - notch_hz_applied) >= 0.5f) {
        imu_pipeline_set_notch(hz, prm.notch_q);
        notch_hz_applied = hz;
    }
}

void control_apply_params(bool first)
{
    uint32_t seq = g_params_seq;
    if (!first && seq == prm_seq) {
        return;
    }
    params_t old = prm;
    shared_read(&prm, &g_params, sizeof prm);
    prm_seq = seq;
    rate_gains[0] = (pid_gains_t){prm.rate_p_rp, prm.rate_i_rp, prm.rate_d_rp, 0.0f, prm.rate_ilim};
    rate_gains[1] = rate_gains[0];
    rate_gains[2] = (pid_gains_t){prm.rate_p_y, prm.rate_i_y, 0.0f, 0.0f, prm.rate_ilim};
    ang_p = prm.ang_p_rp;
    max_angle = prm.max_angle * MATHX_DEG2RAD;
    max_rate_rp = prm.max_rate_rp * MATHX_DEG2RAD;
    max_yaw_rate = prm.max_yaw_rate * MATHX_DEG2RAD;
    motor_idle = (prm.motor_idle_us - (float)ESC_STOP_US) / (float)(ESC_MAX_US - ESC_STOP_US);
    lc_angle = prm.lc_angle * MATHX_DEG2RAD;
    lc_ms = (uint32_t)prm.lc_time_ms;
    trim_roll = prm.trim_roll * MATHX_DEG2RAD;
    trim_pitch = prm.trim_pitch * MATHX_DEG2RAD;
    yaw_hold_p = prm.yaw_hold_p;
    ah_cfg = (alt_hold_cfg_t){prm.alt_p, prm.vz_p, prm.vz_i, prm.vz_max, prm.alt_thr_rng, prm.hover_thr,
                              prm.takeoff_alt};
    ph_cfg = (pos_hold_cfg_t){prm.pos_p, prm.vel_p * MATHX_DEG2RAD, prm.vel_i * MATHX_DEG2RAD, prm.vel_max,
                              prm.pos_ang_max * MATHX_DEG2RAD};
    notch_hz_applied = -1.0f;  // re-apply with the new notch parameters on the next cycle
    attitude_set_sigmas(prm.kf_sg * MATHX_DEG2RAD, prm.kf_sacc * MATHX_DEG2RAD);
    // Filter parameters are DISARMED_ONLY (refused by SET while armed), so a restart here is safe.
    if (first || prm.dterm_lpf_hz != old.dterm_lpf_hz) {
        for (int i = 0; i < 3; i++) {
            pid_init(&rate_pid[i], prm.dterm_lpf_hz, CFG_CTRL_LOOP_HZ);
        }
    }
    if (!first && (prm.gyro_lpf_hz != old.gyro_lpf_hz || prm.acc_lpf_hz != old.acc_lpf_hz)) {
        imu_pipeline_set_filters(prm.gyro_lpf_hz, prm.acc_lpf_hz);
    }
}

// rate: bias-corrected body rates (rad/s) of this cycle; att: latest attitude estimate; ph: position hold angles
// and their weight against the stick angles (0 outside position hold).
static void attitude_rate_control(const arming_out_t *o, const attitude_t *att, const float rate[3], float dt,
                                  float thr, const pos_hold_out_t *ph)
{
    // Stick centred (exactly 0 inside the dead band, and in failsafe): hold the heading.
    sp_yawr = yaw_hold_step(&yhold, o->yaw_cmd * max_yaw_rate, o->yaw_cmd == 0.0f, att->yaw, rate[2], yaw_hold_p);
    float w = ph->weight;
    sp_roll = (1.0f - w) * o->roll_cmd * max_angle + w * ph->roll_sp + ph->add_roll + trim_roll;
    sp_pitch = (1.0f - w) * o->pitch_cmd * max_angle + w * ph->pitch_sp + ph->add_pitch + trim_pitch;
    sp_p = clampf(ang_p * (sp_roll - att->roll), -max_rate_rp, max_rate_rp);
    sp_q = clampf(ang_p * (sp_pitch - att->pitch), -max_rate_rp, max_rate_rp);
    float rate_sp[3] = {sp_p, sp_q, sp_yawr};
    // I only in normal flight; spool-up / idle on the ground must not wind it up (PLAN §7.5, PX4 "landed").
    bool integrate = o->motor_state == MOTOR_RUN;
    float torque[3];
    for (int i = 0; i < 3; i++) {
        torque[i] = pid_update(&rate_pid[i], &rate_gains[i], rate_sp[i], rate[i], dt, integrate,
                               mixer_sat.pos[i], mixer_sat.neg[i]);
    }
    mixer_quadx(fminf(thr, o->thr_ceiling), torque, motor_idle, motor_cmd, &mixer_sat);
}

// This cycle's rates, setpoints, PID terms and motors into the high-rate capture (app/capture.h).
static void capture_sample(const float rate[3], const arm_status_t *st, float dt)
{
    cap_in_t in = {
        .rate = {rate[0], rate[1], rate[2]},
        .sp = {sp_p, sp_q, sp_yawr},
        .term = {rate_pid[0].out_p, rate_pid[0].integ, rate_pid[0].out_d,
                 rate_pid[1].out_p, rate_pid[1].integ, rate_pid[1].out_d,
                 rate_pid[2].out_p, rate_pid[2].integ},
        .thr = st->thr_cmd,
    };
    for (int i = 0; i < 4; i++) {
        in.m_us[i] = (float)ESC_STOP_US + st->motor[i] * (float)(ESC_MAX_US - ESC_STOP_US);
    }
    capture_add(&in, (uint32_t)(dt * 1.0e6f));
}

// Arming + motor output. Runs every cycle, including IMU timeouts, so the ESC output watchdog is fed
// and an IMU loss disarms at once. M4: all motors get the same throttle (mixer + PID come in M5).
// rate == NULL on cycles without a fresh IMU sample: the last motor command is held.
arming_out_t control_step(uint8_t imu_ok, uint32_t now_ms, const float *rate, float dt)
{
    rc_t rc;
    attitude_t att;
    shared_read(&rc, &g_rc, sizeof rc);
    shared_read(&att, &g_attitude, sizeof att);
    uint32_t disarm_req = g_gcs_disarm_req;
    bool esc_wd = pwm_esc_watchdog_tripped();

    arming_in_t in = {
        .now_ms = now_ms,
        .rc_valid = rc.valid,
        .rc_roll = rc.roll,
        .rc_pitch = rc.pitch,
        .rc_yaw = rc.yaw,
        .rc_thr = rc.thr,
        .arm_sw = rc.arm_sw,
        .imu_ok = imu_ok != 0u,
        .calib_done = est_attitude_calib_done(),
        .roll = att.roll,
        .pitch = att.pitch,
        .gcs_disarm = disarm_req != gcs_disarm_seen,
        .esc_wd_tripped = esc_wd,
        // Setpoints of the previous control cycle (one cycle old: ~1 ms, irrelevant against lc_ms).
        .att_err = fmaxf(fabsf(sp_roll - att.roll), fabsf(sp_pitch - att.pitch)),
        .lc_angle = lc_angle,
        .lc_ms = lc_ms,
    };
    gcs_disarm_seen = disarm_req;
    alt_out_t alt;
    shared_read(&alt, &g_alt, sizeof alt);
    // Failsafe stage 2 lands rather than disarms while z is known and the landing has not had to quit.
    in.land_ok = alt.valid && !ahold.land_failed;
    in.land_done = land_touchdown;   // a forced landing reached the floor on the previous cycle
    land_touchdown = false;
    if (ahold.landed) {
        in.rc_thr = 0.0f;  // landed in Alt Hold: motors to idle (auto-disarm timer runs) until the stick is lowered
    } else if (ahold.active) {
        // Alt Hold: a low stick means "descend", not "stop the motors" (no IDLE, no idle auto-disarm, no stick
        // disarm gesture; the ARM switch still disarms).
        in.rc_thr = fmaxf(in.rc_thr, CFG_THR_IDLE_EXIT + 0.01f);
    }
    arming_out_t out;
    arming_update(&arming, &in, &out);

    motor_test_req_t treq;
    shared_read(&treq, &g_motor_test_req, sizeof treq);
    mtest_msg = MTEST_MSG_NONE;
    if (treq.seq != mtest_seq_seen) {
        mtest_seq_seen = treq.seq;
        if (out.armed || treq.esc_ch > 3u) {
            mtest_msg = MTEST_MSG_REFUSED;
        } else {
            mtest_active = true;
            mtest_ch = treq.esc_ch;
            mtest_end_ms = now_ms + CFG_MOTOR_TEST_MS;
            mtest_msg = MTEST_MSG_START;
        }
    }
    if (mtest_active && (out.armed || in.gcs_disarm)) {
        mtest_active = false;  // arming or any DISARM command ends the test at once
        mtest_msg = MTEST_MSG_CANCELLED;
    } else if (mtest_active && (int32_t)(now_ms - mtest_end_ms) >= 0) {
        mtest_active = false;
        mtest_msg = MTEST_MSG_DONE;
    }

    // Switch values are stale without a link: in failsafe an engaged Alt Hold keeps holding (PLAN §7.7 stage 1).
    bool rc_live = rc.valid && out.fs == FS_NONE;
    bool flying = out.armed && out.motor_state != MOTOR_IDLE;

    // LAND command (GCS): until touchdown, disarm, or the pilot flips CH6 (takes over).
    uint32_t land_req = g_gcs_land_req;
    if (land_req != gcs_land_seen) {
        gcs_land_seen = land_req;
        if (out.armed && out.motor_state == MOTOR_RUN && alt.valid) {
            gcs_land = true;
            gcs_land_mode_sw = rc.mode_sw;
            land_msg = LAND_MSG_START;
        } else {
            land_msg = LAND_MSG_REFUSED;
        }
    }
    if (gcs_land && (!out.armed || (rc_live && rc.mode_sw != gcs_land_mode_sw) || ahold.land_failed)) {
        gcs_land = false;
        land_msg = out.armed ? LAND_MSG_CANCELLED : LAND_MSG_NONE;
    }
    bool land = out.armed && (out.fs == FS_STAGE2 || gcs_land);

    // Throttle stick curve (thr_mid / thr_expo) for Angle; Alt Hold gets the curved stick too, so its engagement
    // and the blend back to the stick after an exit match what Angle would fly.
    float thr = thr_curve(out.thr_cmd, prm.thr_mid, prm.thr_expo);
    if (rate != NULL) {
        alt_hold_in_t ah_in = {
            .dt = dt,
            .request = land || (rc_live ? rc.mode_sw == CFG_RC_MODE_ALT : ahold.active),
            .land = land,
            .flying = out.armed && out.motor_state == MOTOR_RUN,
            .alt_valid = alt.valid,
            .z = alt.z,
            .vz = alt.vz,
            // The real stick (out.thr_cmd is altered above while engaged or landed); failsafe: hold the height.
            .stick_thr = rc_live ? thr_curve(rc.thr, prm.thr_mid, prm.thr_expo) : 0.5f,
            .tilt_cos = cosf(att.roll) * cosf(att.pitch),
            .z_floor = alt.z_floor,
        };
        uint8_t ev;
        float ev_val;
        bool was_landing = ahold.landing;
        thr = alt_hold_step(&ahold, &ah_cfg, &ah_in, &ev, &ev_val);
        if (ev != AH_EV_NONE) {
            ah_event = ev;  // printed by the task loop, outside the timed section
            ah_event_val = ev_val;
        }
        if (ev == AH_EV_LANDED && was_landing) {
            land_touchdown = true;  // arming disarms on the next cycle (DISARM_LANDED)
            gcs_land = false;
        }

        // Position hold on top of an engaged Alt Hold, only with a valid flow estimate and above POS_HOLD_MIN_Z
        // (flow unreliable near the floor; also lets a stick landing end on plain levelling).
        flow_out_t fl;
        shared_read(&fl, &g_flow, sizeof fl);
        pos_hold_in_t ph_in = {
            .dt = dt,
            // Touching down (maybe landed): no horizontal control at all, legs on the floor could tip it over.
            .request = ahold.active && !ahold.maybe_landed && ph_cfg.pos_p > 0.0f && fl.valid &&
                       alt.z >= POS_HOLD_MIN_Z,
            .freeze = ahold.active && !ahold.maybe_landed && ph_cfg.pos_p > 0.0f,
            .stick = {out.roll_cmd, out.pitch_cmd},
            .v = {fl.v[0], fl.v[1]},
            .pos = {fl.pos[0], fl.pos[1]},
            .yaw = att.yaw,
        };
        pos_hold_event_t pev = pos_hold_step(&phold, &ph_cfg, &ph_in, &ph_out);
        if (pev != PH_EV_NONE) {
            ph_event = (uint8_t)pev;
            ph_event_pos[0] = fl.pos[0];
            ph_event_pos[1] = fl.pos[1];
            ph_event_why = !ahold.active ? 0u : ahold.maybe_landed ? 3u : !fl.valid ? 1u : 2u;
        }
    }
    if (!flying) {
        // Disarmed or idle at minimum throttle: no attitude control, I terms cleared.
        for (int i = 0; i < 3; i++) {
            pid_reset(&rate_pid[i]);
            motor_cmd[i] = out.armed ? motor_idle : 0.0f;
        }
        motor_cmd[3] = out.armed ? motor_idle : 0.0f;
        mixer_sat = (mixer_sat_t){0};
        sp_roll = sp_pitch = sp_yawr = sp_p = sp_q = 0.0f;
        yaw_hold_reset(&yhold);  // heading taken again once flying (turning on the ground is not held against)
    } else if (rate != NULL) {
        attitude_rate_control(&out, &att, rate, dt, thr, &ph_out);
    }

    if (out.armed) {
        uint16_t us[4];
        for (int i = 0; i < 4; i++) {
            us[motor_to_tim_ch[i]] =
                (uint16_t)((float)ESC_STOP_US + motor_cmd[i] * (float)(ESC_MAX_US - ESC_STOP_US) + 0.5f);
        }
        pwm_esc_write_us(us);
    } else if (mtest_active) {
        uint16_t us[4] = {ESC_STOP_US, ESC_STOP_US, ESC_STOP_US, ESC_STOP_US};
        us[mtest_ch] = CFG_MOTOR_TEST_US;
        pwm_esc_write_us(us);  // fed like normal output, so the ESC watchdog still covers a stall
    } else {
        pwm_esc_stop();
        pwm_esc_watchdog_clear();  // the disarm already latched "cycle the switch" (arming.c)
    }

    arm_status_t st = {
        .armed = out.armed,
        .motor_state = (uint8_t)out.motor_state,
        .fs = (uint8_t)out.fs,
        .mode = ahold.landing ? ARM_MODE_LAND : phold.active ? ARM_MODE_POS_HOLD
                : ahold.active ? ARM_MODE_ALT_HOLD : ARM_MODE_ANGLE,
        .block_mask = out.block_mask,
        .thr_cmd = flying ? thr : out.thr_cmd,
        .z_sp = ahold.active ? ahold.z_sp : 0.0f,
        .esc_wd_tripped = esc_wd,
        .roll_sp = sp_roll,
        .pitch_sp = sp_pitch,
        .yawr_sp = sp_yawr,
        .p_sp = sp_p,
        .q_sp = sp_q,
    };
    for (int i = 0; i < 4; i++) {
        st.motor[i] = out.armed ? motor_cmd[i] : 0.0f;
    }
    if (!out.armed && mtest_active) {
        // During a motor test the T line shows the ESC channel (CH1..CH4) order, not M1..M4.
        st.motor[mtest_ch] = (float)(CFG_MOTOR_TEST_US - ESC_STOP_US) / (float)(ESC_MAX_US - ESC_STOP_US);
    }
    shared_write(&g_arm, &st, sizeof st);
    if (rate != NULL && capture_state() == CAP_RECORDING) {
        capture_sample(rate, &st, dt);
    }
    return out;
}

static const char *const disarm_text[] = {
    [DISARM_SWITCH] = "switch", [DISARM_STICK] = "stick (yaw left)", [DISARM_GCS] = "GCS command",
    [DISARM_FAILSAFE] = "RC failsafe stage 2", [DISARM_FLIP] = "flip > 70 deg", [DISARM_IMU] = "IMU lost",
    [DISARM_AUTO] = "idle throttle timeout", [DISARM_ESC_WD] = "motor output watchdog",
    [DISARM_LOST_CONTROL] = "lost control (attitude far from setpoint)",
    [DISARM_LANDED] = "landed (failsafe / LAND command)",
};

static void format_block_reasons(uint32_t m, char *buf, size_t size)
{
    static const struct { uint32_t bit; const char *text; } names[] = {
        {ARM_BLK_SWITCH, " switch-not-ARM"}, {ARM_BLK_SWITCH_CYCLE, " cycle-switch-first"},
        {ARM_BLK_RC, " no-RC"}, {ARM_BLK_THROTTLE, " throttle-not-low"}, {ARM_BLK_STICKS, " sticks-not-centred"},
        {ARM_BLK_IMU, " IMU"}, {ARM_BLK_CALIB, " not-calibrated"}, {ARM_BLK_ANGLE, " tilted>15deg"},
        {ARM_BLK_FAILSAFE, " RC-recovering"}, {ARM_BLK_ESC_WD, " ESC-watchdog"},
    };
    size_t n = 0;
    buf[0] = '\0';
    for (size_t i = 0; i < sizeof names / sizeof names[0]; i++) {
        size_t len = strlen(names[i].text);
        if ((m & names[i].bit) && n + len + 1u < size) {
            memcpy(buf + n, names[i].text, len + 1u);
            n += len;
        }
    }
}

static void print_arm_event(const arming_out_t *o)
{
    char reasons[100];
    switch (o->event) {
    case ARM_EV_ARMED:
        mprintf("MSG,ARMED by switch\r\n");
        break;
    case ARM_EV_DISARMED:
        mprintf("MSG,DISARMED: %s\r\n",
                (o->event_arg < sizeof disarm_text / sizeof disarm_text[0] && disarm_text[o->event_arg])
                    ? disarm_text[o->event_arg] : "?");
        break;
    case ARM_EV_BLOCKED:
        format_block_reasons(o->block_mask, reasons, sizeof reasons);
        mprintf("MSG,ARM refused:%s\r\n", reasons);
        break;
    case ARM_EV_FS_STAGE1:
        mprintf("MSG,FAILSAFE stage 1: RC lost, levelling and holding throttle\r\n");
        break;
    case ARM_EV_FS_RECOVERED:
        mprintf("MSG,FAILSAFE cleared: RC back\r\n");
        break;
    default:
        break;
    }
}

static void print_motor_test_event(void)
{
    switch (mtest_msg) {
    case MTEST_MSG_START:
        mprintf("MSG,MOTOR_TEST ESC%u (TIM3 CH%u) at %u us for %u ms\r\n", (unsigned)mtest_ch + 1u,
                (unsigned)mtest_ch + 1u, (unsigned)CFG_MOTOR_TEST_US, (unsigned)CFG_MOTOR_TEST_MS);
        break;
    case MTEST_MSG_DONE:
        mprintf("MSG,MOTOR_TEST done\r\n");
        break;
    case MTEST_MSG_CANCELLED:
        mprintf("MSG,MOTOR_TEST cancelled\r\n");
        break;
    case MTEST_MSG_REFUSED:
        mprintf("ERR,MOTOR_TEST,armed\r\n");
        break;
    default:
        break;
    }
}

static void print_alt_hold_event(void)
{
    uint8_t ev = ah_event;
    ah_event = AH_EV_NONE;
    long mm = (long)(ah_event_val * 1000.0f);
    bool left = ev == AH_EV_EXIT_SWITCH || ev == AH_EV_EXIT_INVALID || ev == AH_EV_EXIT_ERROR || ev == AH_EV_LANDED;
    if (left && fabsf(ahold.hover - prm.hover_thr) >= 0.01f) {
        long h = (long)(ahold.hover * 1000.0f + 0.5f);
        mprintf("MSG,ALTHOLD hover throttle learnt %ld/1000 (hover_thr %ld): SET hover_thr 0.%03ld then SAVE to keep\r\n",
                h, (long)(prm.hover_thr * 1000.0f + 0.5f), h);
    }
    switch (ev) {
    case AH_EV_ENGAGED:
        mprintf("MSG,ALTHOLD on: holding z %ld mm, base throttle %ld/1000\r\n", mm, (long)(ahold.base_thr * 1000.0f));
        break;
    case AH_EV_EXIT_SWITCH:
        mprintf("MSG,ALTHOLD off (switch): throttle back to the stick over 0.5 s\r\n");
        break;
    case AH_EV_EXIT_INVALID:
        mprintf("MSG,ALTHOLD off: altitude estimate lost, throttle back to the stick (CH6 out and in to retry)\r\n");
        break;
    case AH_EV_EXIT_ERROR:
        mprintf("MSG,ALTHOLD off: z %ld mm from the setpoint, throttle back to the stick\r\n", mm);
        break;
    case AH_EV_REFUSED_INVALID:
        mprintf("MSG,ALTHOLD refused: altitude estimate not valid (CH6 out and in to retry)\r\n");
        break;
    case AH_EV_LAND:
        mprintf("MSG,LAND: descending from %ld mm at 0.3 m/s, disarm at touchdown\r\n", mm);
        break;
    case AH_EV_TAKEOFF:
        mprintf("MSG,ALTHOLD take-off: climbing to %ld mm at vz_max, base throttle %ld/1000 (stick below the hold "
                "band cancels)\r\n", mm, (long)(ahold.base_thr * 1000.0f));
        break;
    case AH_EV_LANDED:
        mprintf("MSG,ALTHOLD landed (z %ld mm): motors to idle, lower the throttle stick, then disarm\r\n", mm);
        break;
    case AH_EV_REFUSED_LOW:
        mprintf("MSG,ALTHOLD refused: z %ld mm below 300 mm (CH6 out and in to retry)\r\n", mm);
        break;
    default:
        break;
    }
}

static void print_land_msg(void)
{
    uint8_t m = land_msg;
    land_msg = LAND_MSG_NONE;
    if (m == LAND_MSG_START) {
        mprintf("OK,LAND,landing (flip CH6 to take over, DISARM to cut)\r\n");
    } else if (m == LAND_MSG_REFUSED) {
        mprintf("ERR,LAND,not flying or no altitude estimate\r\n");
    } else if (m == LAND_MSG_CANCELLED) {
        mprintf("MSG,LAND cancelled (CH6 moved, or the altitude estimate was lost): the pilot has it\r\n");
    }
}

static void print_pos_hold_event(void)
{
    uint8_t ev = ph_event;
    ph_event = PH_EV_NONE;
    long x = (long)(ph_event_pos[0] * 100.0f), y = (long)(ph_event_pos[1] * 100.0f);
    static const char *const why[] = {"Alt Hold off", "flow lost (quality / ToF / tilt)", "below 0.2 m or pos_p 0",
                                      "touching down"};
    switch (ev) {
    case PH_EV_ON:
        mprintf("MSG,POSHOLD on: braking, then anchoring where it stops\r\n");
        break;
    case PH_EV_ANCHOR:
        mprintf("MSG,POSHOLD anchored at x %ld y %ld cm\r\n", x, y);
        break;
    case PH_EV_OFF:
        mprintf("MSG,POSHOLD off (%s): roll/pitch back to the sticks over 0.5 s\r\n",
                why[ph_event_why < 4u ? ph_event_why : 0u]);
        if (phold.steady_t >= POS_HOLD_TRIM_MIN_S) {
            // In-flight trim: the integral averaged while hovering in place, added to the current trim.
            long r = lroundf((prm.trim_roll + phold.i_avg[1] * MATHX_RAD2DEG) * 100.0f);
            long p = lroundf((prm.trim_pitch - phold.i_avg[0] * MATHX_RAD2DEG) * 100.0f);
            mprintf("MSG,POSHOLD trim learnt over %lu s of hover: SET trim_roll %s%ld.%02ld / SET trim_pitch "
                    "%s%ld.%02ld (then SAVE)\r\n", (unsigned long)phold.steady_t, r < 0 ? "-" : "", labs(r) / 100,
                    labs(r) % 100, p < 0 ? "-" : "", labs(p) / 100, labs(p) % 100);
        }
        {
            // Accel bias learnt by the flow filter, as degrees of attitude error (bias / g): a few tenths is
            // normal; several degrees means the IMU reads a tilt the drone does not have (mounting, vibration).
            flow_out_t fl;
            shared_read(&fl, &g_flow, sizeof fl);
            long bf = lroundf(fl.acc_bias[0] / MATHX_G * MATHX_RAD2DEG * 10.0f);
            long br = lroundf(fl.acc_bias[1] / MATHX_G * MATHX_RAD2DEG * 10.0f);
            mprintf("MSG,FLOW accel bias learnt: fwd %s%ld.%ld deg, right %s%ld.%ld deg (as attitude error)\r\n",
                    bf < 0 ? "-" : "", labs(bf) / 10, labs(bf) % 10, br < 0 ? "-" : "", labs(br) / 10, labs(br) % 10);
        }
        break;
    default:
        break;
    }
}

const params_t *control_params(void)
{
    return &prm;
}

void control_init(void)
{
    arming_init(&arming);
}

// Printed by task_ctrl after its timed section.
void control_print_events(const arming_out_t *o)
{
    print_arm_event(o);
    print_motor_test_event();
    print_alt_hold_event();
    print_pos_hold_event();
    print_land_msg();
}
