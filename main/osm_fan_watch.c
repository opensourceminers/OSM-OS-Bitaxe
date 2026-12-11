// OSM: fan failure detection (all Bitaxe boards).
//
// After the cooler swap on 09.12.2026 one Gamma ran with a fan that did not turn (0 rpm even
// at 100 %). The firmware did not notice; the chip heated three times as fast as on the other
// boards and only the overheat stop at 75 C would have caught it.
//
// A fan that is driven at 30 % or more and reports 0 rpm for 15 s is suspect:
// - if the chip is 10 C above the fan target or the regulator 30 C above it, mining stops
//   (status "stopped"); the fan controller then drives the fan at 100 %, and mining resumes
//   by itself once the fan reports a speed again;
// - otherwise only a warning (status "no_signal"): fans without a speed signal keep working.
// While stopped, mining is tried again every 10 min once the regulator has cooled down, so a
// fan without speed signal in a warm room does not stop mining for good.

#include <stdint.h>

#include "esp_log.h"
#include "esp_timer.h"

#include "global_state.h"
#include "nvs_config.h"
#include "osm_fan_watch.h"

static const char * TAG = "osm_fan_watch";

#define SEC(x) ((int64_t) (x) * 1000000LL)

#define TICK_US SEC(1)
#define START_DELAY_US SEC(20)       // fan spin-up after boot
#define MIN_DRIVE_PERC 30.0f         // only judge a fan that is driven at least this hard
#define ZERO_SECONDS 15              // seconds at 0 rpm before acting
#define HOT_CHIP_MARGIN_C 10.0f      // chip above the fan target
#define HOT_VR_MARGIN_C 30.0f        // regulator above the fan target
#define RECOVER_RPM 300              // a fan that turns again
#define RECOVER_SECONDS 5
#define RETRY_US SEC(10 * 60)        // try mining again while stopped
#define RETRY_VR_MARGIN_C 10.0f      // ... once the regulator is below the fan target + 10 C
#define DEFAULT_TARGET_C 60.0f       // fan target when the fan is set by hand

static OsmFanStatus status = OSM_FAN_OK;
static int zero_seconds;
static int turning_seconds;
static int64_t last_tick_us;
static int64_t stopped_since_us;

// Boards with two fan inputs (EMC2302: Supra Hex) may use only one of them: the Supra Hex 702
// reports its fan on input 2, input 1 stays at 0 (11.12.2026). At least one fan has to turn, and
// an input that has reported a speed since boot has to keep turning; an empty input is ignored.
static bool seen_fan1, seen_fan2;

static bool fans_turning(GlobalState * g, uint16_t min_rpm)
{
    PowerManagementModule * pm = &g->POWER_MANAGEMENT_MODULE;
    if (!g->DEVICE_CONFIG.EMC2302) {
        return pm->fan_rpm >= min_rpm;
    }
    if (pm->fan_rpm >= RECOVER_RPM) seen_fan1 = true;
    if (pm->fan2_rpm >= RECOVER_RPM) seen_fan2 = true;
    if (pm->fan_rpm < min_rpm && pm->fan2_rpm < min_rpm) {
        return false;
    }
    if (seen_fan1 && pm->fan_rpm < min_rpm) {
        return false;
    }
    if (seen_fan2 && pm->fan2_rpm < min_rpm) {
        return false;
    }
    return true;
}

static float fan_target_c(void)
{
    if (!nvs_config_get_bool(NVS_CONFIG_AUTO_FAN_SPEED)) {
        return DEFAULT_TARGET_C;
    }
    return (float) nvs_config_get_u16(NVS_CONFIG_TEMP_TARGET);
}

static void set_stopped(GlobalState * g, bool stopped)
{
    g->SYSTEM_MODULE.osm_fan_stopped = stopped;
}

void OSM_FAN_WATCH_tick(GlobalState * GLOBAL_STATE)
{
    int64_t now = esp_timer_get_time();
    if (now < START_DELAY_US || (last_tick_us && now - last_tick_us < TICK_US)) {
        return;
    }
    last_tick_us = now;

    PowerManagementModule * pm = &GLOBAL_STATE->POWER_MANAGEMENT_MODULE;
    float target = fan_target_c();
    float chip = pm->chip_temp2_avg > pm->chip_temp_avg ? pm->chip_temp2_avg : pm->chip_temp_avg;
    float vr = pm->vr_temp;
    bool hot = chip > target + HOT_CHIP_MARGIN_C || vr > target + HOT_VR_MARGIN_C;

    if (status == OSM_FAN_STOPPED) {
        // the fan controller drives the fan at 100 % (OSM_FAN_WATCH_full_speed)
        if (fans_turning(GLOBAL_STATE, RECOVER_RPM)) {
            if (++turning_seconds >= RECOVER_SECONDS) {
                ESP_LOGW(TAG, "fan turns again (%u / %u rpm), mining resumes", pm->fan_rpm, pm->fan2_rpm);
                status = OSM_FAN_OK;
                zero_seconds = 0;
                turning_seconds = 0;
                set_stopped(GLOBAL_STATE, false);
            }
            return;
        }
        turning_seconds = 0;
        if (now - stopped_since_us >= RETRY_US && vr > 0.0f && vr < target + RETRY_VR_MARGIN_C) {
            // maybe a fan without speed signal in a warm room: try again
            ESP_LOGW(TAG, "still no fan speed signal, regulator %.0f C: trying to mine again", vr);
            status = OSM_FAN_NO_SIGNAL;
            zero_seconds = 0;
            set_stopped(GLOBAL_STATE, false);
        }
        return;
    }

    if (pm->fan_perc < MIN_DRIVE_PERC || fans_turning(GLOBAL_STATE, 1)) {
        if (status == OSM_FAN_NO_SIGNAL && fans_turning(GLOBAL_STATE, 1)) {
            ESP_LOGI(TAG, "fan speed signal back (%u / %u rpm)", pm->fan_rpm, pm->fan2_rpm);
            status = OSM_FAN_OK;
        }
        zero_seconds = 0;
        return;
    }

    if (++zero_seconds < ZERO_SECONDS) {
        return;
    }
    if (hot) {
        ESP_LOGE(TAG, "fan not turning (0 rpm at %.0f %%), chip %.1f C, regulator %.0f C: mining stopped", pm->fan_perc,
                 chip, vr);
        status = OSM_FAN_STOPPED;
        stopped_since_us = now;
        turning_seconds = 0;
        set_stopped(GLOBAL_STATE, true);
    } else if (status != OSM_FAN_NO_SIGNAL) {
        ESP_LOGW(TAG, "no fan speed signal at %.0f %%, temperatures normal (chip %.1f C, regulator %.0f C)", pm->fan_perc,
                 chip, vr);
        status = OSM_FAN_NO_SIGNAL;
    }
}

bool OSM_FAN_WATCH_full_speed(void)
{
    return status == OSM_FAN_STOPPED;
}

OsmFanStatus OSM_FAN_WATCH_status(void)
{
    return status;
}

const char * OSM_FAN_WATCH_status_name(void)
{
    switch (status) {
        case OSM_FAN_NO_SIGNAL: return "no_signal";
        case OSM_FAN_STOPPED:   return "stopped";
        default:                return "ok";
    }
}
