// GPS in task_slow (moved from app/tasks.c): UBX configuration and NAV-PVT decoding, observation only.
// Owner: position estimation.
#include "app/est_gps.h"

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
#include "bsp/gps_uart.h"
#include "drivers/ubx.h"
#include "lib/numfmt.h"

// ---- GPS (G1, 2026-11-14): GEP-M10DI on USART3, UBX NAV-PVT at 10 Hz, observation only ----
#define GPS_CFG_FIRST_MS  1000u  // after task_slow starts (the module boots with the board)
#define GPS_CFG_RETRY_MS  2000u  // resend while no NAV-PVT arrives (module powered later, config lost)
#define GPS_FRESH_MS      500u
#define GPS_NODATA_MS     5000u
#define GPS_REPORT_MS     10000u // repeat the "no fix" line this often

static ubx_parser_t gps_parser;
static gps_t gps;

// RAM layer only: UBX out on UART1 with NAV-PVT every solution, 10 Hz, NMEA off (the bandwidth it frees and
// one protocol to parse). Each VALSET is applied whole or not at all (ACK-NAK).
static void gps_configure(void)
{
    static const ubx_kv_t kv[] = {
        {UBX_CFG_KEY_UART1OUTPROT_UBX, 1u},
        {UBX_CFG_KEY_MSGOUT_NAV_PVT_UART1, 1u},
        {UBX_CFG_KEY_RATE_MEAS, 100u},
        {UBX_CFG_KEY_UART1OUTPROT_NMEA, 0u},
    };
    uint8_t buf[64];
    size_t n = ubx_build_valset(buf, sizeof buf, kv, sizeof kv / sizeof kv[0]);
    if (n > 0u) {
        gps_uart_write(buf, n);  // ~3 ms blocking, only while disarmed
        gps.cfg_sent++;
    }
}

// 0 no bytes, 1 bytes but no NAV-PVT, 2 NAV-PVT without a usable fix, 3 3D fix (gnssFixOK)
static unsigned gps_state(void)
{
    if (gps.bytes == 0u) {
        return 0u;
    }
    if (!gps.fresh) {
        return 1u;
    }
    return (gps.pvt.fix_ok && gps.pvt.fix_type >= 3u) ? 3u : 2u;
}

static void gps_report(unsigned s)
{
    char acc[16];
    switch (s) {
    case 0u:
        mprintf("MSG,GPS no bytes on USART3 for 5 s: check power and GPS TX -> PC11, GPS RX -> PC10\r\n");
        break;
    case 1u:
        mprintf("MSG,GPS bytes %lu but no NAV-PVT (NMEA lines %lu, UBX frames %lu, checksum errors %lu, config sent "
                "%lu ack %lu nak %lu): baud not 115200 or config refused\r\n",
                (unsigned long)gps.bytes, (unsigned long)gps.nmea_lines, (unsigned long)gps_parser.frames,
                (unsigned long)gps.ck_errors, (unsigned long)gps.cfg_sent, (unsigned long)gps.acks,
                (unsigned long)gps.naks);
        break;
    case 2u:
        mprintf("MSG,GPS NAV-PVT ok, no 3D fix yet: fix type %u, %u satellites (outdoors, open sky; first fix can "
                "take a few minutes)\r\n", (unsigned)gps.pvt.fix_type, (unsigned)gps.pvt.num_sv);
        break;
    default:
        (void)numfmt_float(acc, sizeof acc, (float)gps.pvt.h_acc_mm * 0.001f, 2u);
        mprintf("MSG,GPS 3D fix: %u satellites, horizontal accuracy %s m\r\n", (unsigned)gps.pvt.num_sv, acc);
        break;
    }
}

void est_gps_step(uint32_t now_ms, uint32_t start_ms)
{
    static uint32_t last_cfg_ms, last_report_ms;
    static unsigned reported = 99u;
    static uint8_t prev_byte;
    uint8_t b[64];
    size_t n;
    while ((n = gps_uart_read(b, sizeof b)) > 0u) {
        gps.bytes += (uint32_t)n;
        for (size_t i = 0; i < n; i++) {
            if (prev_byte == '$' && b[i] == 'G') {
                gps.nmea_lines++;  // "$GNGGA" etc.: the module talks NMEA (default) at this baud
            }
            prev_byte = b[i];
            if (!ubx_parse_byte(&gps_parser, b[i])) {
                continue;
            }
            if (gps_parser.cls == UBX_CLASS_NAV && gps_parser.id == UBX_ID_NAV_PVT) {
                if (ubx_decode_nav_pvt(gps_parser.payload, gps_parser.len, &gps.pvt)) {
                    gps.t_ms = now_ms;
                    gps.pvt_count++;
                }
            } else if (gps_parser.cls == UBX_CLASS_ACK && gps_parser.len >= 2u &&
                       gps_parser.payload[0] == UBX_CLASS_CFG && gps_parser.payload[1] == UBX_ID_CFG_VALSET) {
                if (gps_parser.id == UBX_ID_ACK_ACK) {
                    gps.acks++;
                } else {
                    gps.naks++;
                }
            }
        }
    }
    gps.ck_errors = gps_parser.ck_errors;
    gps.fresh = gps.pvt_count > 0u && now_ms - gps.t_ms < GPS_FRESH_MS;
    arm_status_t arm;
    shared_read(&arm, &g_arm, sizeof arm);
    if (!gps.fresh && !arm.armed && now_ms - start_ms >= GPS_CFG_FIRST_MS &&
        (gps.cfg_sent == 0u || now_ms - last_cfg_ms >= GPS_CFG_RETRY_MS)) {
        gps_configure();
        last_cfg_ms = now_ms;
    }
    shared_write(&g_gps, &gps, sizeof gps);

    unsigned s = gps_state();
    if (s == 0u && now_ms - start_ms < GPS_NODATA_MS) {
        return;
    }
    if (s != reported || (s < 3u && now_ms - last_report_ms >= GPS_REPORT_MS)) {
        if (s != reported || s != 0u) {  // "no bytes" once; the others repeat while not fixed
            gps_report(s);
        }
        reported = s;
        last_report_ms = now_ms;
    }
}

void est_gps_init(void)
{
    ubx_parser_init(&gps_parser);
}
