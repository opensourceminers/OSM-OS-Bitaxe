// OSM: shop test mode (burn-in).
//
// For checking a miner before it ships: runs it for 5..240 min at its current setting and
// assesses it against limits taken from our own measurements (messungen/2026-12-09-*).
// The first 3 minutes are warm-up and not assessed. Autotune pauses during the test
// (osm_tuner.c), the guards stay active. The report is stored in NVS ("burnin_report") so
// it survives a restart; a test cut short by a restart is reported as "interrupted".
//
// Checks (pass / warning / fail):
//   hashrate   counted hashrate vs expected (frequency x cores): >= 95 % / >= 90 %
//   errors     chip error rate:                                <= 3 % / <= 8 %
//   chip       chip temperature max:                           <= 65 C / <= 70 C
//   regulator  regulator temperature max:                      <= 85 C / <= 95 C
//   fan        fan turning all the time (osm_fan_watch.c):     ok / no speed signal / stopped
//   supply     input voltage min vs nominal:                   >= 96 % / >= 92 %
//   shares     rejected share of all shares, at least one:     <= 1 % / <= 3 %
//   stability  no guard step down, overheat or mining stop:    none / guard step / stop

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_wifi.h"

#include "global_state.h"
#include "nvs_config.h"
#include "osm_burnin.h"
#include "osm_fan_watch.h"
#include "osm_tuner.h"

static const char * TAG = "osm_burnin";

#define SEC(x) ((int64_t) (x) * 1000000LL)

#define TICK_US SEC(2)
#define SETTLE_US SEC(3 * 60)
#define MIN_MINUTES 5
#define MAX_MINUTES 240
#define REPORT_VERSION 1

typedef enum { RESULT_PASS = 0, RESULT_WARN = 1, RESULT_FAIL = 2 } Result;

typedef struct {
    bool active;
    uint16_t minutes;
    int64_t start_us;
    time_t start_time;
    uint16_t frequency;
    uint16_t voltage;
    bool autotune;
    // collected after the warm-up
    uint32_t samples;
    double counted_sum;
    double effective_sum;
    double expected_sum;
    double error_sum;
    double power_sum;
    double chip_sum;
    double fan_sum;
    float chip_max;
    float vr_max;
    float vin_min;
    uint16_t rpm_min;
    // over the whole test
    uint64_t accepted_start;
    uint64_t rejected_start;
    uint32_t guard_start;
    bool mining_stopped;
    bool overheat;
    OsmFanStatus fan_worst;
} Test;

static Test test;
static int64_t last_tick_us;
static bool boot_checked;

static const char * result_name(Result r)
{
    switch (r) {
        case RESULT_WARN: return "warning";
        case RESULT_FAIL: return "fail";
        default:          return "pass";
    }
}

static Result at_least(float value, float pass, float warn)
{
    return value >= pass ? RESULT_PASS : (value >= warn ? RESULT_WARN : RESULT_FAIL);
}

static Result at_most(float value, float pass, float warn)
{
    return value <= pass ? RESULT_PASS : (value <= warn ? RESULT_WARN : RESULT_FAIL);
}

static float mean(double sum, uint32_t n)
{
    return n ? (float) (sum / n) : 0.0f;
}

static void add_check(cJSON * checks, const char * id, float value, const char * unit, float pass, float warn,
                      Result result, Result * overall)
{
    cJSON * c = cJSON_CreateObject();
    cJSON_AddStringToObject(c, "id", id);
    cJSON_AddNumberToObject(c, "value", roundf(value * 100.0f) / 100.0f);
    cJSON_AddStringToObject(c, "unit", unit);
    cJSON_AddNumberToObject(c, "pass", pass);
    cJSON_AddNumberToObject(c, "warning", warn);
    cJSON_AddStringToObject(c, "result", result_name(result));
    cJSON_AddItemToArray(checks, c);
    if (result > *overall) {
        *overall = result;
    }
}

static uint64_t accepted_now(GlobalState * g)
{
    return g->SYSTEM_MODULE.shares_accepted;
}

static uint64_t rejected_now(GlobalState * g)
{
    return g->SYSTEM_MODULE.shares_rejected;
}

// Values and checks so far (live) or at the end (report).
static cJSON * build_assessment(GlobalState * g, const char * state, Result * overall_out)
{
    cJSON * root = cJSON_CreateObject();
    Result overall = RESULT_PASS;
    PowerManagementModule * pm = &g->POWER_MANAGEMENT_MODULE;

    float counted = mean(test.counted_sum, test.samples);
    float effective = mean(test.effective_sum, test.samples);
    float expected = mean(test.expected_sum, test.samples);
    float errors = mean(test.error_sum, test.samples);
    float power = mean(test.power_sum, test.samples);
    uint64_t accepted = accepted_now(g) - test.accepted_start;
    uint64_t rejected = rejected_now(g) - test.rejected_start;
    uint32_t guards = OSM_TUNER_guard_events() - test.guard_start;
    float nominal = g->DEVICE_CONFIG.family.nominal_voltage;

    cJSON * values = cJSON_AddObjectToObject(root, "values");
    cJSON_AddNumberToObject(values, "hashrateCounted", counted);
    cJSON_AddNumberToObject(values, "hashrateEffective", effective);
    cJSON_AddNumberToObject(values, "hashrateExpected", expected);
    cJSON_AddNumberToObject(values, "errorRate", errors);
    cJSON_AddNumberToObject(values, "power", power);
    cJSON_AddNumberToObject(values, "efficiency", effective > 0 ? power / (effective / 1000.0f) : 0);
    cJSON_AddNumberToObject(values, "chipMean", mean(test.chip_sum, test.samples));
    cJSON_AddNumberToObject(values, "chipMax", test.chip_max);
    cJSON_AddNumberToObject(values, "regulatorMax", test.vr_max);
    cJSON_AddNumberToObject(values, "fanMean", mean(test.fan_sum, test.samples));
    cJSON_AddNumberToObject(values, "fanRpmMin", test.rpm_min == UINT16_MAX ? 0 : test.rpm_min);
    cJSON_AddNumberToObject(values, "inputVoltageMin", test.vin_min > 1e8f ? 0 : test.vin_min);
    cJSON_AddNumberToObject(values, "sharesAccepted", (double) accepted);
    cJSON_AddNumberToObject(values, "sharesRejected", (double) rejected);
    cJSON_AddNumberToObject(values, "guardEvents", guards);
    cJSON_AddNumberToObject(values, "samples", test.samples);
    (void) pm;

    cJSON * checks = cJSON_AddArrayToObject(root, "checks");
    if (test.samples > 0) {
        float hr_pct = expected > 0 ? counted / expected * 100.0f : 0;
        add_check(checks, "hashrate", hr_pct, "%", 95, 90, at_least(hr_pct, 95, 90), &overall);
        add_check(checks, "errors", errors, "%", 3, 8, at_most(errors, 3, 8), &overall);
        add_check(checks, "chip", test.chip_max, "C", 65, 70, at_most(test.chip_max, 65, 70), &overall);
        add_check(checks, "regulator", test.vr_max, "C", 85, 95, at_most(test.vr_max, 85, 95), &overall);
        Result fan = test.fan_worst == OSM_FAN_STOPPED ? RESULT_FAIL
                     : (test.fan_worst == OSM_FAN_NO_SIGNAL ? RESULT_WARN : RESULT_PASS);
        add_check(checks, "fan", test.rpm_min == UINT16_MAX ? 0 : test.rpm_min, "rpm", 0, 0, fan, &overall);
        if (nominal > 0 && test.vin_min < 1e8f) {
            float vin_pct = test.vin_min / nominal * 100.0f;
            add_check(checks, "supply", vin_pct, "%", 96, 92, at_least(vin_pct, 96, 92), &overall);
        }
        float rej_pct = accepted + rejected > 0 ? (float) rejected / (float) (accepted + rejected) * 100.0f : 100.0f;
        Result shares = accepted == 0 ? RESULT_FAIL : at_most(rej_pct, 1, 3);
        add_check(checks, "shares", rej_pct, "%", 1, 3, shares, &overall);
        Result stability = (test.mining_stopped || test.overheat) ? RESULT_FAIL
                           : (guards > 0 ? RESULT_WARN : RESULT_PASS);
        add_check(checks, "stability", guards, "", 0, 0, stability, &overall);
    }

    cJSON_AddStringToObject(root, "state", state);
    cJSON_AddStringToObject(root, "result", test.samples > 0 ? result_name(overall) : "none");
    if (test.mining_stopped) {
        cJSON_AddTrueToObject(root, "miningStopped");
    }
    if (test.overheat) {
        cJSON_AddTrueToObject(root, "overheat");
    }
    if (overall_out) {
        *overall_out = overall;
    }
    return root;
}

static void add_device(cJSON * report, GlobalState * g)
{
    cJSON * device = cJSON_AddObjectToObject(report, "device");
    cJSON_AddStringToObject(device, "board", g->DEVICE_CONFIG.board_version ? g->DEVICE_CONFIG.board_version : "");
    cJSON_AddStringToObject(device, "asic", g->DEVICE_CONFIG.family.asic.name ? g->DEVICE_CONFIG.family.asic.name : "");
    cJSON_AddNumberToObject(device, "asicCount", g->DEVICE_CONFIG.family.asic_count);
    cJSON_AddStringToObject(device, "family", g->DEVICE_CONFIG.family.name ? g->DEVICE_CONFIG.family.name : "");
    cJSON_AddStringToObject(device, "firmware", g->SYSTEM_MODULE.version ? g->SYSTEM_MODULE.version : "");
    uint8_t mac[6] = {0};
    esp_wifi_get_mac(WIFI_IF_STA, mac);
    char mac_str[18];
    snprintf(mac_str, sizeof(mac_str), "%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    cJSON_AddStringToObject(device, "mac", mac_str);
    char * hostname = nvs_config_get_string(NVS_CONFIG_HOSTNAME);
    cJSON_AddStringToObject(device, "hostname", hostname ? hostname : "");
    free(hostname);
}

static void add_setting(cJSON * report)
{
    cJSON * setting = cJSON_AddObjectToObject(report, "setting");
    cJSON_AddNumberToObject(setting, "frequency", test.frequency);
    cJSON_AddNumberToObject(setting, "coreVoltage", test.voltage);
    cJSON_AddBoolToObject(setting, "autotune", test.autotune);
    cJSON_AddNumberToObject(setting, "minutes", test.minutes);
}

static time_t valid_time(void)
{
    time_t now = time(NULL);
    return now > 1700000000 ? now : 0; // the clock comes from the pool; 0 = not set yet
}

static void finish(GlobalState * g, const char * state)
{
    Result overall = RESULT_PASS;
    cJSON * report = build_assessment(g, state, &overall);
    cJSON_AddNumberToObject(report, "version", REPORT_VERSION);
    cJSON_AddNumberToObject(report, "started", (double) test.start_time);
    cJSON_AddNumberToObject(report, "finished", (double) valid_time());
    cJSON_AddNumberToObject(report, "durationSeconds", (double) ((esp_timer_get_time() - test.start_us) / 1000000LL));
    add_device(report, g);
    add_setting(report);
    if (strcmp(state, "completed") != 0) {
        // aborted: the assessment covers only the time that ran
        cJSON_ReplaceItemInObject(report, "result", cJSON_CreateString(state));
    }

    char * json = cJSON_PrintUnformatted(report);
    if (json) {
        nvs_config_set_string(NVS_CONFIG_BURNIN_REPORT, json);
        ESP_LOGI(TAG, "test %s after %lld s: %s", state, (long long) ((esp_timer_get_time() - test.start_us) / 1000000LL),
                 strcmp(state, "completed") == 0 ? result_name(overall) : state);
        free(json);
    }
    cJSON_Delete(report);
    nvs_config_set_u16(NVS_CONFIG_BURNIN_RUN, 0);
    test.active = false;
}

esp_err_t OSM_BURNIN_start(GlobalState * GLOBAL_STATE, uint16_t minutes)
{
    if (test.active) {
        return ESP_ERR_INVALID_STATE;
    }
    if (minutes < MIN_MINUTES || minutes > MAX_MINUTES) {
        return ESP_ERR_INVALID_ARG;
    }
    SystemModule * sys = &GLOBAL_STATE->SYSTEM_MODULE;
    if (!GLOBAL_STATE->ASIC_initalized || sys->mining_paused || sys->hardware_fault || sys->osm_fan_stopped ||
        nvs_config_get_bool(NVS_CONFIG_OVERHEAT_MODE)) {
        return ESP_ERR_INVALID_STATE;
    }

    memset(&test, 0, sizeof(test));
    test.active = true;
    test.minutes = minutes;
    test.start_us = esp_timer_get_time();
    test.start_time = valid_time();
    test.frequency = (uint16_t) lroundf(nvs_config_get_float(NVS_CONFIG_ASIC_FREQUENCY));
    test.voltage = nvs_config_get_u16(NVS_CONFIG_ASIC_VOLTAGE);
    test.autotune = nvs_config_get_bool(NVS_CONFIG_AUTO_OPTIMIZE);
    test.chip_max = 0;
    test.vr_max = 0;
    test.vin_min = 1e9f;
    test.rpm_min = UINT16_MAX;
    test.accepted_start = accepted_now(GLOBAL_STATE);
    test.rejected_start = rejected_now(GLOBAL_STATE);
    test.guard_start = OSM_TUNER_guard_events();
    test.fan_worst = OSM_FAN_OK;
    nvs_config_set_u16(NVS_CONFIG_BURNIN_RUN, 1);
    ESP_LOGI(TAG, "test started: %u min at %u MHz / %u mV", minutes, test.frequency, test.voltage);
    return ESP_OK;
}

void OSM_BURNIN_stop(GlobalState * GLOBAL_STATE)
{
    if (test.active) {
        finish(GLOBAL_STATE, "aborted");
    }
}

bool OSM_BURNIN_active(void)
{
    return test.active;
}

void OSM_BURNIN_tick(GlobalState * GLOBAL_STATE, bool mining_stopped)
{
    int64_t now = esp_timer_get_time();
    if (last_tick_us && now - last_tick_us < TICK_US) {
        return;
    }
    last_tick_us = now;

    if (!boot_checked) {
        boot_checked = true;
        if (nvs_config_get_u16(NVS_CONFIG_BURNIN_RUN)) {
            // a test was running when the device restarted
            cJSON * report = cJSON_CreateObject();
            cJSON_AddStringToObject(report, "state", "interrupted");
            cJSON_AddStringToObject(report, "result", "interrupted");
            cJSON_AddNumberToObject(report, "version", REPORT_VERSION);
            add_device(report, GLOBAL_STATE);
            char * json = cJSON_PrintUnformatted(report);
            if (json) {
                nvs_config_set_string(NVS_CONFIG_BURNIN_REPORT, json);
                free(json);
            }
            cJSON_Delete(report);
            nvs_config_set_u16(NVS_CONFIG_BURNIN_RUN, 0);
            ESP_LOGW(TAG, "the device restarted during a test: report marked interrupted");
        }
    }

    if (!test.active) {
        return;
    }

    PowerManagementModule * pm = &GLOBAL_STATE->POWER_MANAGEMENT_MODULE;
    SystemModule * sys = &GLOBAL_STATE->SYSTEM_MODULE;

    if (mining_stopped) {
        test.mining_stopped = true;
    }
    if (nvs_config_get_bool(NVS_CONFIG_OVERHEAT_MODE)) {
        test.overheat = true;
    }
    OsmFanStatus fan = OSM_FAN_WATCH_status();
    if (fan > test.fan_worst) {
        test.fan_worst = fan;
    }

    if (now - test.start_us >= SETTLE_US && !mining_stopped && sys->current_hashrate > 0.0f) {
        float chip = pm->chip_temp2_avg > pm->chip_temp_avg ? pm->chip_temp2_avg : pm->chip_temp_avg;
        float vin = pm->voltage / 1000.0f;
        test.samples++;
        test.counted_sum += sys->current_hashrate;
        test.effective_sum += sys->osm_hashrate_effective;
        test.expected_sum += pm->expected_hashrate;
        test.error_sum += sys->error_percentage;
        test.power_sum += pm->power;
        test.chip_sum += chip;
        test.fan_sum += pm->fan_perc;
        if (chip > test.chip_max) test.chip_max = chip;
        if (pm->vr_temp > test.vr_max) test.vr_max = pm->vr_temp;
        if (vin > 0.5f && vin < test.vin_min) test.vin_min = vin;
        uint16_t rpm = pm->fan_rpm > pm->fan2_rpm ? pm->fan_rpm : pm->fan2_rpm; // Supra Hex: fan on input 2
        if (rpm < test.rpm_min) test.rpm_min = rpm;
    }

    if (now - test.start_us >= SEC(60LL * test.minutes)) {
        finish(GLOBAL_STATE, "completed");
    }
}

void OSM_BURNIN_add_json(cJSON * root, GlobalState * GLOBAL_STATE)
{
    cJSON_AddStringToObject(root, "state", test.active ? "running" : "idle");
    cJSON_AddNumberToObject(root, "minMinutes", MIN_MINUTES);
    cJSON_AddNumberToObject(root, "maxMinutes", MAX_MINUTES);
    cJSON_AddNumberToObject(root, "settleSeconds", SETTLE_US / 1000000LL);
    if (test.active) {
        cJSON * live = build_assessment(GLOBAL_STATE, "running", NULL);
        cJSON_AddNumberToObject(live, "minutes", test.minutes);
        cJSON_AddNumberToObject(live, "elapsedSeconds", (double) ((esp_timer_get_time() - test.start_us) / 1000000LL));
        cJSON_AddNumberToObject(live, "frequency", test.frequency);
        cJSON_AddNumberToObject(live, "coreVoltage", test.voltage);
        cJSON_AddItemToObject(root, "live", live);
    }
    char * stored = nvs_config_get_string(NVS_CONFIG_BURNIN_REPORT);
    if (stored && stored[0]) {
        cJSON * report = cJSON_Parse(stored);
        if (report) {
            cJSON_AddItemToObject(root, "report", report);
        }
    }
    free(stored);
}
