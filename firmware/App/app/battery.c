#include "app/battery.h"

#include "app/config.h"
#include "bsp/battery_adc.h"

static battery_t bat;
static bool started;
static bool below;          // currently under CFG_VBAT_ALARM_V (not yet long enough for BAT_LOW)
static uint32_t below_since_ms;

bool battery_step(uint32_t now_ms, float dt_s)
{
    bat.raw = battery_adc_raw();
    bat.v_now = (float)bat.raw * (CFG_VBAT_VREF_V * CFG_VBAT_DIVIDER / (float)BATTERY_ADC_FULL_SCALE);
    if (!started) {
        started = true;
        bat.v = bat.v_now;
    } else {
        bat.v += (bat.v_now - bat.v) * (dt_s / (CFG_VBAT_FILTER_TAU_S + dt_s));
    }
    // Plugging a pack in jumps the unfiltered reading: follow it at once instead of waiting for the filter.
    if ((bat.v < CFG_VBAT_PRESENT_V) != (bat.v_now < CFG_VBAT_PRESENT_V)) {
        bat.v = bat.v_now;
    }

    bat_state_t prev = bat.state;
    if (bat.v < CFG_VBAT_PRESENT_V) {
        bat.state = BAT_NONE;
        below = false;
    } else if (bat.state == BAT_LOW) {
        if (bat.v > CFG_VBAT_ALARM_V + CFG_VBAT_ALARM_HYST_V) {
            bat.state = BAT_OK;
            below = false;
        }
    } else if (bat.v < CFG_VBAT_ALARM_V) {
        if (!below) {
            below = true;
            below_since_ms = now_ms;
        }
        bat.state = (now_ms - below_since_ms >= CFG_VBAT_ALARM_MS) ? BAT_LOW : BAT_OK;
    } else {
        below = false;
        bat.state = BAT_OK;
    }
    return bat.state != prev;
}

const battery_t *battery_get(void)
{
    return &bat;
}
