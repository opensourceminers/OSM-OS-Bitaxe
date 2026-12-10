// OSM: guards and autotune, ported from the Nerdaxe Gaia (OSM-OS-Nerdaxe,
// power_management_task.cpp) and adapted to the Bitaxe.
//
// Guards (always on for supported boards):
// - temperature: chip 10 s above 72 C (3 C below the 75 C overheat stop of
//   power_management_task.c) or regulator above 100 C (105 C stop) -> one step down,
//   saved. The overheat stop halts mining and saves -100 MHz / -100 mV; at e.g.
//   1100 mV the BM1370 delivers many errors.
// - current: core current 6 s above the TPS546 fault limit - 2 A -> one step down,
//   saved. At the fault limit the TPS546 shuts down without retry.
// - regulator off: Vcore 4 s below 0.1 V while mining -> one step down, saved,
//   restart (clears the TPS546 latch).
//
// Fan: on supported boards the fan PID also holds the regulator at the fan target + 20 C
// (a large cooler keeps the chip cold while the regulator overheats at minimum fan).
//
// Autotune (setting "autoopt", off by default): after 20 min with headroom
// (chip <= 65 C, regulator <= 85 C, current, input voltage, power supply) it tries the next
// measured step for 13 min and keeps it only if the effective hashrate rose and the
// limits kept their distance (chip <= 67 C, regulator <= 90 C, ...). Effective
// hashrate = hashrate counter x (1 - error rate): the counter includes the chip's wrong
// results (up to 18 % at 1150 mV on a Gamma, verified by counting nonces). A probe that
// misses only because of errors gets one retry with 25 mV more. Failed steps are left
// alone for 6/12/24/48 h; the guards step down along the same steps.
//
// Voltage fine-tuning: when no step up is possible, autotune tries 25 mV less on the current
// step if the chip makes almost no errors (< 0.3 %; kept if the effective hashrate does not
// drop and errors stay < 1 %), or 25 mV more if it makes many (> 1.5 %; kept only with 1 %
// more effective hashrate and headroom). The learned offset per step (at most +-50 mV) is
// kept in NVS "autoopt_trim"; a step not learned yet starts with the offset of the step below.
// A failed voltage probe is kept there too, so a restart does not repeat it before 12 h.
// Less voltage means less power and supply current, which can open the next step on a 6 A supply.
//
// Power supply (setting "psu_amps", default 6 A = the usual 5 V 6 A supply of a Gamma):
// the TPS546 does not measure its input current, so the optimizer estimates it from the
// dashboard power (Vout x Iout + 5 W for the rest of the board) / Vin. A step up needs
// 0.4 A headroom, a new step must stay within the rating, and a kept step that later
// draws 3 % more is left again. On a 6 A supply a Gamma with Copper Pro cooler stops at
// about 800/1250; 850/1300 draws about 6.5 A (09.12.2026).
//
// Boards: Bitaxe Gamma 600-603 (incl. Gamma 601 Copper Pro) and, since 10.12.2026, Bitaxe Gamma
// Hex 1300 (12 V, power supply default 29 A; family max_power raised to 210 W in device_config.h).

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "global_state.h"
#include "nvs_config.h"
#include "osm_tuner.h"
#include "TPS546.h"
#include "osm_burnin.h"

static const char * TAG = "osm_tuner";

#define SEC(x) ((int64_t) (x) * 1000000LL)

#define TICK_US SEC(2)

// guards
#define OVERHEAT_C 75.0f                       // THROTTLE_TEMP in power_management_task.c
#define TEMP_GUARD_MARGIN_C 3.0f               // guard at 72 C
#define VR_THROTTLE_C 105.0f                   // TPS546_THROTTLE_TEMP in power_management_task.c
#define VR_GUARD_MARGIN_C 5.0f                 // regulator guard at 100 C
#define TEMP_GUARD_SAMPLES 5                   // 10 s above the limit
#define TEMP_GUARD_HOLDOFF_US SEC(120)         // the chip needs a minute or two to cool down
#define CURRENT_GUARD_MARGIN_A 2.0f            // guard 2 A below the TPS546 fault limit
#define CURRENT_GUARD_SAMPLES 3                // 6 s above the guard
#define CURRENT_GUARD_HOLDOFF_US SEC(10)
#define VR_OFF_SAMPLES 2                       // 4 s of collapsed Vcore = regulator latched off
#define VR_OFF_MV 100.0f
#define VR_OFF_START_DELAY_US SEC(30)          // after mining (re)started

// fan
#define FAN_VR_OFFSET_C 20.0f                  // regulator held at the fan target + 20 C

// autotune
#define AO_SETTLE_US SEC(3 * 60)               // ignore the first minutes after a change
#define AO_STABLE_US SEC(20 * 60)              // time at a setting before trying the next step
#define AO_PROBE_US SEC(13 * 60)               // settle + 10 min measuring on a new step
#define AO_MIN_FILL 0.8f                       // share of samples that need a hashrate reading
#define AO_UP_CHIP_C 65.0f                     // try a step up only below this chip temperature
#define AO_KEEP_CHIP_C 67.0f                   // keep a new step only below this
#define AO_UP_VR_C 85.0f
#define AO_KEEP_VR_C 90.0f
#define AO_UP_CURRENT_MARGIN_A 1.5f            // headroom to the current guard to try a step up
#define AO_KEEP_CURRENT_MARGIN_A 0.5f
#define AO_UP_VIN_FACTOR 0.97f                 // input voltage x nominal: 4.85 V at 5 V
#define AO_KEEP_VIN_FACTOR 0.96f               // 4.80 V at 5 V (TPS546 switches off at 4.5 V)
#define AO_UP_POWER_MARGIN_W 3.0f              // headroom to the family's max power
#define AO_UP_PSU_MARGIN_A 0.4f                // headroom to the power supply rating to try a step up
#define AO_PSU_OVER_FACTOR 1.03f               // a kept step that later draws 3 % more is left
// voltage fine-tuning per step (learned offset to the step's voltage, kept in NVS)
#define AO_TRIM_MV 25                          // one trim step
#define AO_TRIM_MAX_MV 50                      // at most this far from the step's voltage
#define AO_TRIM_DOWN_ERROR_PCT 0.3f            // try less voltage below this error rate
#define AO_TRIM_DOWN_KEEP_ERROR_PCT 1.0f       // ... and keep it only below this one
#define AO_TRIM_DOWN_MAX_LOSS 0.005f           // ... losing at most 0.5 % effective hashrate
#define AO_TRIM_UP_ERROR_PCT 1.5f              // try more voltage above this error rate
#define AO_TRIM_UP_MIN_GAIN 0.01f              // ... and keep it only with 1 % more effective hashrate
#define AO_BLOCK_TRIM_US SEC(12 * 3600)        // a failed trim probe: 12 h
#define AO_TRIM_UNKNOWN INT16_MIN
#define AO_RETRY_ERROR_PCT 1.5f                // probe missed with this error rate: retry +25 mV
#define AO_RETRY_MV 25
#define AO_BLOCK_FAILED_H 6                    // failed probe: 6 h,
#define AO_BLOCK_FAILED_MAX_SHIFT 3            // doubled after each further failure (12, 24, 48 h)
#define AO_BLOCK_GUARD_US SEC(2 * 3600)        // a guard stepped down from it
#define AO_BLOCK_TRIP_US SEC(24 * 3600)        // the regulator latched off on it
#define AO_MAX_STEPS 12

typedef struct {
    uint16_t mhz;
    uint16_t mv;
} TuneStep;

// Bitaxe Gamma 601, measured 09.12.2026 (messungen/2026-12-09-bitaxe-gamma and
// ...-copperpro). Stock cooler, 5 boards: 1150 mV gives up to 18 % errors, 690/1200 is the
// best basic setting, 725/1250 and 750/1250 only with a well seated cooler (chip 61-63 C at
// full fan). Copper Pro cooler, 4 boards: chip 45-55 C up to 900 MHz, the regulator is the
// limit: 800/1250 1.57-1.62 TH/s, 850/1300 1.67-1.76 TH/s at 32-33 W with the regulator at
// 80-82 C (fan 100 %); 850/1350 brings nothing, 900/1350 drives the regulator above 92 C.
static const TuneStep GAMMA_STEPS[] = {
    {525, 1150}, {600, 1200}, {625, 1200}, {690, 1200}, {725, 1250}, {750, 1250}, {800, 1250}, {850, 1300},
};

// Bitaxe Gamma Hex 1300 (6x BM1370), measured 10.12.2026 (messungen/2026-12-10-bitaxe-gamma-hex),
// stock cooler, fan holding the chip at 60 C, Mean Well LRS-350-12. Effective hashrate / dashboard power:
// 600/1200 7.32 TH/s 142 W, 690/1200 8.32 TH/s 156 W, 725/1250 8.88 TH/s 173 W, 750/1250 9.17 TH/s
// 177 W, 800/1250 9.69 TH/s 185 W, 830/1250 10.08 TH/s 190 W, 860/1280 10.52 TH/s 202 W (fan 93 %).
// 1150 mV gives 5.5 % errors at 690 MHz, 1250 mV 0.2-0.3 %; 860/1230 1.7 %, 860/1300 brings nothing.
static const TuneStep GAMMA_HEX_STEPS[] = {
    {600, 1200}, {625, 1200}, {690, 1200}, {725, 1250}, {750, 1250}, {800, 1250}, {830, 1250}, {860, 1280},
};

typedef enum {
    PROBE_STEP = 0, // next frequency step
    PROBE_TRIM_DOWN, // same step, 25 mV less
    PROBE_TRIM_UP,   // same step, 25 mV more
} ProbeKind;

typedef struct {
    bool active;
    bool probing;
    bool retried;
    ProbeKind probe_kind;
    uint16_t last_mhz;
    uint16_t last_mv;
    uint16_t prev_mhz;
    uint16_t prev_mv;
    int probe_idx;
    float baseline;
    int64_t phase_start_us;
    int64_t settle_until_us;
    uint32_t samples;
    uint32_t hash_samples;
    double hash_sum;
    double err_sum;
    float iout_max;
    float temp_max;
    float vr_max;
    float vin_min;
    float power_max;
    float supply_a_max;
    int64_t blocked_until_us[AO_MAX_STEPS];
    uint8_t fails[AO_MAX_STEPS];
    int64_t trim_down_blocked_until_us[AO_MAX_STEPS];
    int64_t trim_up_blocked_until_us[AO_MAX_STEPS];
} AutoOptimizeState;

// learned voltage offset per step in mV (AO_TRIM_UNKNOWN = not learned yet), NVS "autoopt_trim"
static int16_t trim_mv[AO_MAX_STEPS];
// a voltage probe from the learned offset failed (kept in NVS, so that a restart does not
// lift the 12 h hold: after a restart the hold starts again); cleared when the offset changes
#define TRIM_FAILED_DOWN 0x01
#define TRIM_FAILED_UP 0x02
static uint8_t trim_failed[AO_MAX_STEPS];
static bool trims_loaded;

static AutoOptimizeState ao;
static char ao_status[64] = "unsupported";
static portMUX_TYPE status_mux = portMUX_INITIALIZER_UNLOCKED;

static int64_t last_tick_us;
static int64_t mining_since_us;
static bool was_mining;
static int temp_samples;
static int current_samples;
static int vr_off_samples;
static int64_t last_temp_step_us;
static int64_t last_current_step_us;
static bool guard_stepped;                     // a guard of this module lowered the setting
static uint32_t guard_events;                  // guard step downs since boot (burn-in report)

// nvs_config_set_*() only queue the value; nvs_task applies it a moment later. Until our
// own change shows up in the getters, the old (or a half-applied) setting must not be
// taken for a change by a guard or by hand.
#define PENDING_MAX_US SEC(5)
static uint16_t pending_mhz;
static uint16_t pending_mv;
static int64_t pending_until_us;

static const TuneStep * board_steps(GlobalState * g, int * n)
{
    const TuneStep * steps = NULL;
    *n = 0;
    if (g->DEVICE_CONFIG.TPS546 && g->DEVICE_CONFIG.family.id == GAMMA) {
        steps = GAMMA_STEPS;
        *n = (int) (sizeof(GAMMA_STEPS) / sizeof(GAMMA_STEPS[0]));
    } else if (g->DEVICE_CONFIG.TPS546 && g->DEVICE_CONFIG.family.id == GAMMA_HEX) {
        steps = GAMMA_HEX_STEPS;
        *n = (int) (sizeof(GAMMA_HEX_STEPS) / sizeof(GAMMA_HEX_STEPS[0]));
    }
    if (*n > AO_MAX_STEPS) {
        *n = AO_MAX_STEPS;
    }
    return steps;
}

bool OSM_TUNER_supported(GlobalState * GLOBAL_STATE)
{
    int n;
    return board_steps(GLOBAL_STATE, &n) != NULL && n > 0;
}

// Power supply rating in A at the board's nominal voltage, 0 = no limit. Without a stored
// value: 6 A on 5 V boards (the usual 5 V 6 A supply of a Gamma), 29 A on 12 V boards (the
// Mean Well LRS-350-12 supplied with the Gamma Hex). The board's own rating (family
// max_power, Gamma Hex 210 W) applies in addition.
#define PSU_DEFAULT_12V_A 29
uint16_t OSM_TUNER_psu_amps(GlobalState * GLOBAL_STATE)
{
    if (nvs_config_has_key(NVS_CONFIG_PSU_AMPS)) {
        return nvs_config_get_u16(NVS_CONFIG_PSU_AMPS);
    }
    if (GLOBAL_STATE->DEVICE_CONFIG.family.nominal_voltage > 6.0f) {
        return PSU_DEFAULT_12V_A;
    }
    return nvs_config_get_u16(NVS_CONFIG_PSU_AMPS);
}

static void set_status(const char * fmt, ...) __attribute__((format(printf, 1, 2)));
static void set_status(const char * fmt, ...)
{
    char buf[sizeof(ao_status)];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    taskENTER_CRITICAL(&status_mux);
    memcpy(ao_status, buf, sizeof(ao_status));
    taskEXIT_CRITICAL(&status_mux);
}

uint32_t OSM_TUNER_guard_events(void)
{
    return guard_events;
}

void OSM_TUNER_get_status(char * buf, size_t len)
{
    if (!buf || !len) {
        return;
    }
    char copy[sizeof(ao_status)];
    taskENTER_CRITICAL(&status_mux);
    memcpy(copy, ao_status, sizeof(copy));
    taskEXIT_CRITICAL(&status_mux);
    snprintf(buf, len, "%s", copy);
}

static uint16_t current_mhz(void)
{
    return (uint16_t) lroundf(nvs_config_get_float(NVS_CONFIG_ASIC_FREQUENCY));
}

static uint16_t current_mv(void)
{
    return nvs_config_get_u16(NVS_CONFIG_ASIC_VOLTAGE);
}

// The power management loop applies both on its next pass (voltage first).
static void save_setting(uint16_t mhz, uint16_t mv)
{
    nvs_config_set_u16(NVS_CONFIG_ASIC_VOLTAGE, mv);
    nvs_config_set_float(NVS_CONFIG_ASIC_FREQUENCY, (float) mhz);
    pending_mhz = mhz;
    pending_mv = mv;
    pending_until_us = esp_timer_get_time() + PENDING_MAX_US;
}

// True while our last change has not reached the getters yet (at most 5 s; after that
// it was overwritten, e.g. by hand, and the current setting counts).
static bool setting_pending(int64_t now)
{
    if (!pending_until_us) {
        return false;
    }
    if ((current_mhz() == pending_mhz && current_mv() == pending_mv) || now >= pending_until_us) {
        pending_until_us = 0;
        return false;
    }
    return true;
}

static float oc_fault_limit_a(GlobalState * g)
{
    if (nvs_config_has_key(NVS_CONFIG_TPS546_IOUT_OC_FAULT)) {
        return nvs_config_get_float(NVS_CONFIG_TPS546_IOUT_OC_FAULT);
    }
    return g->DEVICE_CONFIG.family.tps546_config ? g->DEVICE_CONFIG.family.tps546_config->TPS546_INIT_IOUT_OC_FAULT_LIMIT
                                                 : 0.0f;
}

static float current_guard_a(GlobalState * g)
{
    float fault = oc_fault_limit_a(g);
    return fault > CURRENT_GUARD_MARGIN_A ? fault - CURRENT_GUARD_MARGIN_A : 0.0f;
}

static float chip_temp(GlobalState * g)
{
    PowerManagementModule * pm = &g->POWER_MANAGEMENT_MODULE;
    return pm->chip_temp2_avg > pm->chip_temp_avg ? pm->chip_temp2_avg : pm->chip_temp_avg;
}

static uint16_t step_mv(const TuneStep * steps, int n, int idx);

// Saves the next lower step (voltage never raised; with autotune on its learned voltage),
// below the lowest step the next lower entry of the chip's frequency list. False if there
// is nothing lower.
static bool lower_step(GlobalState * g, uint16_t * new_mhz, uint16_t * new_mv)
{
    int n;
    const TuneStep * steps = board_steps(g, &n);
    uint16_t mhz = current_mhz();
    uint16_t mv = current_mv();

    for (int i = n - 1; i >= 0; i--) {
        if (steps[i].mhz < mhz) {
            uint16_t target = nvs_config_get_bool(NVS_CONFIG_AUTO_OPTIMIZE) ? step_mv(steps, n, i) : steps[i].mv;
            *new_mhz = steps[i].mhz;
            *new_mv = target < mv ? target : mv;
            save_setting(*new_mhz, *new_mv);
            return true;
        }
    }
    uint16_t lower = 0;
    const uint16_t * options = g->DEVICE_CONFIG.family.asic.frequency_options;
    for (int i = 0; options && options[i]; i++) {
        if (options[i] < mhz && options[i] > lower) {
            lower = options[i];
        }
    }
    if (!lower) {
        return false;
    }
    *new_mhz = lower;
    *new_mv = mv;
    save_setting(lower, mv);
    return true;
}

static void check_temp_guard(GlobalState * g, int64_t now)
{
    float limit = OVERHEAT_C - TEMP_GUARD_MARGIN_C;
    float vr_limit = VR_THROTTLE_C - VR_GUARD_MARGIN_C;
    float chip = chip_temp(g);
    float vr = g->POWER_MANAGEMENT_MODULE.vr_temp;
    if (chip <= limit && vr <= vr_limit) {
        temp_samples = 0;
        return;
    }
    if (++temp_samples < TEMP_GUARD_SAMPLES) {
        return;
    }
    if (last_temp_step_us && now - last_temp_step_us < TEMP_GUARD_HOLDOFF_US) {
        return;
    }
    last_temp_step_us = now;
    temp_samples = 0;

    uint16_t mhz = current_mhz(), mv = current_mv(), new_mhz, new_mv;
    if (lower_step(g, &new_mhz, &new_mv)) {
        guard_stepped = true;
        guard_events++;
        ESP_LOGW(TAG, "temp guard: chip %.1f C (limit %.0f), regulator %.0f C (limit %.0f), %u MHz / %u mV -> %u MHz / %u mV (saved)",
                 chip, limit, vr, vr_limit, mhz, mv, new_mhz, new_mv);
    } else {
        ESP_LOGW(TAG, "temp guard: chip %.1f C (limit %.0f), regulator %.0f C (limit %.0f), already at the lowest frequency %u MHz",
                 chip, limit, vr, vr_limit, mhz);
    }
}

static void check_current_guard(GlobalState * g, int64_t now)
{
    float guard = current_guard_a(g);
    float iout = g->POWER_MANAGEMENT_MODULE.current / 1000.0f;
    if (guard <= 0.0f || iout <= guard) {
        current_samples = 0;
        return;
    }
    if (++current_samples < CURRENT_GUARD_SAMPLES) {
        return;
    }
    if (last_current_step_us && now - last_current_step_us < CURRENT_GUARD_HOLDOFF_US) {
        return;
    }
    last_current_step_us = now;
    current_samples = 0;

    uint16_t mhz = current_mhz(), mv = current_mv(), new_mhz, new_mv;
    if (lower_step(g, &new_mhz, &new_mv)) {
        guard_stepped = true;
        guard_events++;
        ESP_LOGW(TAG, "current guard: iout %.2f A above %.1f A, %u MHz / %u mV -> %u MHz / %u mV (saved)", iout, guard,
                 mhz, mv, new_mhz, new_mv);
    } else {
        ESP_LOGW(TAG, "current guard: iout %.2f A above %.1f A, already at the lowest frequency %u MHz", iout, guard, mhz);
    }
}

// The TPS546 shuts down at its over-current fault limit without retry: Vcore drops to
// 0 V and the miner idles until a restart. Save a lower step and restart.
static void check_vr_off(GlobalState * g, int64_t now)
{
    uint16_t mv = current_mv();
    if (mv < 500 || now - mining_since_us < VR_OFF_START_DELAY_US ||
        g->POWER_MANAGEMENT_MODULE.core_voltage >= VR_OFF_MV) {
        vr_off_samples = 0;
        return;
    }
    if (++vr_off_samples < VR_OFF_SAMPLES) {
        return;
    }
    vr_off_samples = 0;
    uint16_t mhz = current_mhz(), new_mhz, new_mv;
    bool lowered = lower_step(g, &new_mhz, &new_mv);
    guard_events++;
    ESP_LOGE(TAG, "current guard: regulator shut down at %u MHz (vout %.0f mV), %s", mhz,
             g->POWER_MANAGEMENT_MODULE.core_voltage,
             lowered ? "restarting one step lower" : "already at the lowest frequency");
    if (!lowered) {
        return;
    }
    if (nvs_config_get_bool(NVS_CONFIG_AUTO_OPTIMIZE)) {
        // the optimizer must not try this step again right after the restart
        nvs_config_set_u16(NVS_CONFIG_AUTO_OPTIMIZE_TRIP, mhz);
    }
    vTaskDelay(pdMS_TO_TICKS(1500)); // let the settings reach flash
    esp_restart();
}

// Highest step at or below the frequency, -1 if below all steps.
static int step_index(const TuneStep * steps, int n, uint16_t mhz)
{
    int idx = -1;
    for (int i = 0; i < n; i++) {
        if (steps[i].mhz <= mhz) {
            idx = i;
        }
    }
    return idx;
}

static void load_trims(void)
{
    for (int i = 0; i < AO_MAX_STEPS; i++) {
        trim_mv[i] = AO_TRIM_UNKNOWN;
    }
    memset(trim_failed, 0, sizeof(trim_failed));
    char * stored = nvs_config_get_string(NVS_CONFIG_AUTO_OPTIMIZE_TRIM);
    // "0,-25d,?,25u,..." one entry per step, "?" = not learned, suffix d/u = a probe with
    // less/more voltage failed
    const char * p = stored;
    for (int i = 0; p && *p && i < AO_MAX_STEPS; i++) {
        if (*p != '?') {
            int v = atoi(p);
            if (v >= -AO_TRIM_MAX_MV && v <= AO_TRIM_MAX_MV) {
                trim_mv[i] = (int16_t) v;
            }
        }
        for (const char * c = p; *c && *c != ','; c++) {
            if (*c == 'd') {
                trim_failed[i] |= TRIM_FAILED_DOWN;
            } else if (*c == 'u') {
                trim_failed[i] |= TRIM_FAILED_UP;
            }
        }
        p = strchr(p, ',');
        if (p) {
            p++;
        }
    }
    free(stored);
    trims_loaded = true;
}

static void save_trims(int n)
{
    char buf[AO_MAX_STEPS * 7 + 1];
    size_t len = 0;
    buf[0] = '\0';
    for (int i = 0; i < n && i < AO_MAX_STEPS; i++) {
        char value[8];
        if (trim_mv[i] == AO_TRIM_UNKNOWN) {
            strcpy(value, "?");
        } else {
            snprintf(value, sizeof(value), "%d", trim_mv[i]);
        }
        int w = snprintf(buf + len, sizeof(buf) - len, "%s%s%s%s", i ? "," : "", value,
                         (trim_failed[i] & TRIM_FAILED_DOWN) ? "d" : "", (trim_failed[i] & TRIM_FAILED_UP) ? "u" : "");
        if (w < 0 || (size_t) w >= sizeof(buf) - len) {
            break;
        }
        len += (size_t) w;
    }
    nvs_config_set_string(NVS_CONFIG_AUTO_OPTIMIZE_TRIM, buf);
}

// Voltage for a step: its measured voltage plus the learned offset, or for a step not
// learned yet the offset learned on the step below (a chip that needs less or more voltage
// tends to on the next step too). Kept within +-AO_TRIM_MAX_MV and the table's range.
static uint16_t step_mv(const TuneStep * steps, int n, int idx)
{
    if (idx < 0 || idx >= n) {
        return 0;
    }
    if (!trims_loaded) {
        load_trims();
    }
    int trim = trim_mv[idx];
    for (int i = idx - 1; trim == AO_TRIM_UNKNOWN && i >= 0; i--) {
        trim = trim_mv[i];
    }
    if (trim == AO_TRIM_UNKNOWN) {
        trim = 0;
    }
    int mv = steps[idx].mv + trim;
    int max_mv = steps[n - 1].mv;
    if (mv > max_mv) {
        mv = max_mv;
    }
    return (uint16_t) mv;
}

static void learn_trim(const TuneStep * steps, int n, int idx, uint16_t mv)
{
    if (idx < 0 || idx >= n || idx >= AO_MAX_STEPS) {
        return;
    }
    int trim = (int) mv - (int) steps[idx].mv;
    if (trim < -AO_TRIM_MAX_MV || trim > AO_TRIM_MAX_MV || trim_mv[idx] == trim) {
        return;
    }
    trim_mv[idx] = (int16_t) trim;
    trim_failed[idx] = 0; // a failed probe from the old offset says nothing about the new one
    save_trims(n);
}

// A voltage probe failed: hold that direction on this step for 12 h, also across restarts.
static void trim_probe_failed(int n, int idx, bool down, int64_t now)
{
    if (idx < 0 || idx >= n || idx >= AO_MAX_STEPS) {
        return;
    }
    int64_t * blocked = down ? ao.trim_down_blocked_until_us : ao.trim_up_blocked_until_us;
    blocked[idx] = now + AO_BLOCK_TRIM_US;
    uint8_t flag = down ? TRIM_FAILED_DOWN : TRIM_FAILED_UP;
    if (!(trim_failed[idx] & flag)) {
        trim_failed[idx] |= flag;
        save_trims(n);
    }
}

static void ao_set(uint16_t mhz, uint16_t mv)
{
    save_setting(mhz, mv);
    ao.last_mhz = mhz;
    ao.last_mv = mv;
}

static void ao_restart_window(int64_t now, bool settle)
{
    ao.phase_start_us = now;
    ao.settle_until_us = settle ? now + AO_SETTLE_US : now;
    ao.samples = 0;
    ao.hash_samples = 0;
    ao.hash_sum = 0;
    ao.err_sum = 0;
    ao.iout_max = 0;
    ao.temp_max = 0;
    ao.vr_max = 0;
    ao.vin_min = 1e9f;
    ao.power_max = 0;
    ao.supply_a_max = 0;
}

static void ao_block(int idx, int64_t now, int64_t for_us)
{
    if (idx >= 0 && idx < AO_MAX_STEPS && ao.blocked_until_us[idx] < now + for_us) {
        ao.blocked_until_us[idx] = now + for_us;
    }
}

// A failed probe leaves the step alone for 6 h, twice as long after each further
// failure. Returns the hours.
static int ao_fail(int idx, int64_t now)
{
    if (idx < 0 || idx >= AO_MAX_STEPS) {
        return 0;
    }
    int shift = ao.fails[idx] < AO_BLOCK_FAILED_MAX_SHIFT ? ao.fails[idx] : AO_BLOCK_FAILED_MAX_SHIFT;
    int hours = AO_BLOCK_FAILED_H << shift;
    if (ao.fails[idx] < 255) {
        ao.fails[idx]++;
    }
    ao_block(idx, now, SEC(3600LL * hours));
    return hours;
}

// Voltage fine-tuning on the current step at the end of a watching window: with many chip
// errors try 25 mV more (only with headroom), with almost none try 25 mV less (saves power,
// supply current and regulator heat, which can make room for the next step). True if a
// probe started.
static bool ao_try_trim(const TuneStep * steps, int n, int idx, uint16_t mhz, uint16_t mv, bool room, bool filled,
                        int64_t now)
{
    if (idx < 0 || idx >= AO_MAX_STEPS || !filled || ao.hash_samples == 0) {
        return false;
    }
    float err = (float) (ao.err_sum / ao.hash_samples);
    int trim = (int) mv - (int) steps[idx].mv;
    int max_mv = steps[n - 1].mv;
    ProbeKind kind;
    uint16_t new_mv;
    if (err > AO_TRIM_UP_ERROR_PCT && room && trim + AO_TRIM_MV <= AO_TRIM_MAX_MV && mv + AO_TRIM_MV <= max_mv &&
        now >= ao.trim_up_blocked_until_us[idx]) {
        kind = PROBE_TRIM_UP;
        new_mv = mv + AO_TRIM_MV;
    } else if (err < AO_TRIM_DOWN_ERROR_PCT && trim - AO_TRIM_MV >= -AO_TRIM_MAX_MV &&
               now >= ao.trim_down_blocked_until_us[idx]) {
        kind = PROBE_TRIM_DOWN;
        new_mv = mv - AO_TRIM_MV;
    } else {
        return false;
    }
    ao.baseline = (float) (ao.hash_sum / ao.hash_samples);
    ao.prev_mhz = mhz;
    ao.prev_mv = mv;
    ao.probe_idx = idx;
    ao.probe_kind = kind;
    ao.probing = true;
    ao.retried = true; // no extra voltage retry for a voltage probe
    ESP_LOGI(TAG, "autotune: trying %u MHz / %u mV (%+d mV; errors %.2f %%, now %.0f GH/s effective)", mhz, new_mv,
             (int) new_mv - (int) mv, err, ao.baseline);
    ao_set(mhz, new_mv);
    ao_restart_window(now, true);
    return true;
}

static void auto_optimize(GlobalState * g, bool mining_stopped, int64_t now)
{
    int n;
    const TuneStep * steps = board_steps(g, &n);

    if (!steps || n == 0 || !nvs_config_get_bool(NVS_CONFIG_AUTO_OPTIMIZE)) {
        if (ao.active) {
            ESP_LOGI(TAG, "autotune: off, staying at %u MHz / %u mV", current_mhz(), current_mv());
        }
        ao.active = false;
        guard_stepped = false;
        set_status("%s", steps && n ? "off" : "unsupported");
        return;
    }
    if (mining_stopped) {
        set_status("paused");
        if (ao.active) {
            ao_restart_window(now, true);
        }
        return;
    }

    uint16_t mhz = current_mhz();
    uint16_t mv = current_mv();
    PowerManagementModule * pm = &g->POWER_MANAGEMENT_MODULE;

    // just switched on or booted
    if (!ao.active) {
        memset(&ao, 0, sizeof(ao));
        ao.active = true;
        guard_stepped = false;
        ao.last_mhz = mhz;
        ao.last_mv = mv;
        uint16_t tripped = nvs_config_get_u16(NVS_CONFIG_AUTO_OPTIMIZE_TRIP);
        if (tripped) {
            for (int i = 0; i < n; i++) {
                if (steps[i].mhz == tripped) {
                    ao_block(i, now, AO_BLOCK_TRIP_US);
                }
            }
            nvs_config_set_u16(NVS_CONFIG_AUTO_OPTIMIZE_TRIP, 0);
            ESP_LOGW(TAG, "autotune: regulator shut down at %u MHz before the restart, not trying it for 24 h", tripped);
        }
        // voltage probes that failed before the restart wait their 12 h again
        if (!trims_loaded) {
            load_trims();
        }
        int held = 0;
        for (int i = 0; i < n && i < AO_MAX_STEPS; i++) {
            if (trim_failed[i] & TRIM_FAILED_DOWN) {
                ao.trim_down_blocked_until_us[i] = now + AO_BLOCK_TRIM_US;
                held++;
            }
            if (trim_failed[i] & TRIM_FAILED_UP) {
                ao.trim_up_blocked_until_us[i] = now + AO_BLOCK_TRIM_US;
                held++;
            }
        }
        if (held) {
            ESP_LOGI(TAG, "autotune: %d failed voltage probe(s) stored, not repeating them for 12 h", held);
        }
        ESP_LOGI(TAG, "autotune: on at %u MHz / %u mV", mhz, mv);
        ao_restart_window(now, true);
        return;
    }

    // changed by a guard or by hand (also the firmware's overheat stop, which the
    // guards normally pre-empt): only a guard's step down puts the left step on hold
    if (mhz != ao.last_mhz || mv != ao.last_mv) {
        bool by_guard = guard_stepped;
        guard_stepped = false;
        if (mhz < ao.last_mhz && by_guard) {
            int left = step_index(steps, n, ao.last_mhz);
            int hours = 2;
            if (ao.probing) {
                hours = ao_fail(left, now);
            } else {
                ao_block(left, now, AO_BLOCK_GUARD_US);
            }
            ESP_LOGW(TAG, "autotune: stepped down from %u MHz by a guard, not trying it for %d h", ao.last_mhz, hours);
        } else {
            ESP_LOGI(TAG, "autotune: setting changed to %u MHz / %u mV", mhz, mv);
            if (ao.probing) {
                // a probe interrupted by hand does not count as failed
                ESP_LOGI(TAG, "autotune: probe of %u MHz interrupted", ao.last_mhz);
            }
        }
        ao.probing = false;
        ao.last_mhz = mhz;
        ao.last_mv = mv;
        ao_restart_window(now, true);
        return;
    }

    // collect
    if (now >= ao.settle_until_us) {
        ao.samples++;
        float ghs = g->SYSTEM_MODULE.current_hashrate;
        if (ghs > 0.0f) {
            float err = g->SYSTEM_MODULE.error_percentage;
            if (err < 0.0f || err > 100.0f) {
                err = 0.0f;
            }
            ao.hash_samples++;
            ao.hash_sum += ghs * (1.0f - err / 100.0f);
            ao.err_sum += err;
        }
        float iout = pm->current / 1000.0f;
        float chip = chip_temp(g);
        float vin = pm->voltage / 1000.0f;
        if (iout > ao.iout_max) ao.iout_max = iout;
        if (chip > ao.temp_max) ao.temp_max = chip;
        if (pm->vr_temp > ao.vr_max) ao.vr_max = pm->vr_temp;
        if (vin > 0.5f && vin < ao.vin_min) ao.vin_min = vin;
        if (pm->power > ao.power_max) ao.power_max = pm->power;
        // current from the power supply: the TPS546 does not measure it; the dashboard power
        // (Vout x Iout + the family's offset for the rest of the board) divided by Vin
        if (vin > 0.5f && pm->power / vin > ao.supply_a_max) ao.supply_a_max = pm->power / vin;
    }

    float guard_a = current_guard_a(g);
    float nominal_v = g->DEVICE_CONFIG.family.nominal_voltage;
    float max_power = g->DEVICE_CONFIG.family.max_power;
    float psu_a = OSM_TUNER_psu_amps(g); // power supply rating, 0 = no limit
    bool filled = ao.samples > 0 && (float) ao.hash_samples >= AO_MIN_FILL * (float) ao.samples;
    unsigned minutes = (unsigned) ((now - ao.phase_start_us) / SEC(60));

    if (ao.probing) {
        int dmv = (int) mv - (int) ao.prev_mv;
        if (ao.probe_kind == PROBE_STEP) {
            set_status("trying %u/%u (%u of %d min)", mhz, mv, minutes, (int) (AO_PROBE_US / SEC(60)));
        } else {
            set_status("trying %u/%u (%+d mV, %u of %d min)", mhz, mv, dmv, minutes, (int) (AO_PROBE_US / SEC(60)));
        }
        if (now - ao.phase_start_us < AO_PROBE_US) {
            return;
        }
        if (!filled) {
            // no reliable hashrate (pool outage?): measure again
            ao_restart_window(now, false);
            return;
        }
        float mean = (float) (ao.hash_sum / ao.hash_samples);
        float err = (float) (ao.err_sum / ao.hash_samples);
        float gain = (float) mhz / (float) ao.prev_mhz - 1.0f;
        float need = ao.baseline * (1.0f + 0.5f * gain);
        bool current_ok = guard_a <= 0.0f || ao.iout_max <= guard_a - AO_KEEP_CURRENT_MARGIN_A;
        bool temp_ok = ao.temp_max <= AO_KEEP_CHIP_C && ao.vr_max <= AO_KEEP_VR_C;
        bool supply_ok = (nominal_v <= 0.0f || ao.vin_min >= nominal_v * AO_KEEP_VIN_FACTOR) &&
                         (max_power <= 0.0f || ao.power_max <= max_power) &&
                         (psu_a <= 0.0f || ao.supply_a_max <= psu_a);
        bool limits_ok = current_ok && temp_ok && supply_ok;
        uint16_t max_mv = steps[n - 1].mv;

        if (ao.probe_kind != PROBE_STEP) {
            // voltage fine-tuning on the same step
            bool down = ao.probe_kind == PROBE_TRIM_DOWN;
            bool keep = limits_ok && (down ? (err < AO_TRIM_DOWN_KEEP_ERROR_PCT &&
                                               mean >= ao.baseline * (1.0f - AO_TRIM_DOWN_MAX_LOSS))
                                            : mean >= ao.baseline * (1.0f + AO_TRIM_UP_MIN_GAIN));
            if (keep) {
                learn_trim(steps, n, ao.probe_idx, mv);
                ESP_LOGI(TAG,
                         "autotune: keeping %u MHz / %u mV (%+d mV): %.0f GH/s effective (before %.0f), errors %.2f %%, "
                         "power max %.1f W, supply %.2f of %.0f A, vr max %.0f C",
                         mhz, mv, dmv, mean, ao.baseline, err, ao.power_max, ao.supply_a_max, psu_a, ao.vr_max);
            } else {
                trim_probe_failed(n, ao.probe_idx, down, now);
                ESP_LOGI(TAG,
                         "autotune: back to %u MHz / %u mV: %u mV gave %.0f GH/s effective (before %.0f), errors %.2f %% "
                         "- not trying %s voltage on this step for 12 h",
                         ao.prev_mhz, ao.prev_mv, mv, mean, ao.baseline, err, down ? "a lower" : "a higher");
                ao_set(ao.prev_mhz, ao.prev_mv);
            }
            ao.probing = false;
            ao_restart_window(now, true);
            return;
        }

        if (mean >= need && limits_ok) {
            if (ao.probe_idx >= 0 && ao.probe_idx < AO_MAX_STEPS) {
                ao.fails[ao.probe_idx] = 0;
            }
            learn_trim(steps, n, ao.probe_idx, mv);
            ESP_LOGI(TAG,
                     "autotune: keeping %u MHz / %u mV: %.0f GH/s effective (before %.0f), errors %.2f %%, "
                     "iout max %.2f A, chip max %.1f C, vr max %.0f C, vin min %.2f V, supply %.2f of %.0f A",
                     mhz, mv, mean, ao.baseline, err, ao.iout_max, ao.temp_max, ao.vr_max, ao.vin_min, ao.supply_a_max,
                     psu_a);
        } else if (limits_ok && !ao.retried && err > AO_RETRY_ERROR_PCT && mv + AO_RETRY_MV <= max_mv) {
            // missed only because the chip makes too many errors at this voltage
            ESP_LOGI(TAG,
                     "autotune: %u MHz / %u mV gave %.0f GH/s effective (needed %.0f) with %.2f %% errors, "
                     "trying %u mV",
                     mhz, mv, mean, need, err, mv + AO_RETRY_MV);
            ao.retried = true;
            ao_set(mhz, mv + AO_RETRY_MV);
            ao_restart_window(now, true);
            return;
        } else {
            int hours = ao_fail(ao.probe_idx, now);
            ESP_LOGW(TAG,
                     "autotune: back to %u MHz / %u mV: %.0f GH/s effective (needed %.0f), errors %.2f %%, "
                     "iout max %.2f A, chip max %.1f C, vr max %.0f C, vin min %.2f V, supply %.2f of %.0f A - not trying "
                     "%u MHz for %d h",
                     ao.prev_mhz, ao.prev_mv, mean, need, err, ao.iout_max, ao.temp_max, ao.vr_max, ao.vin_min,
                     ao.supply_a_max, psu_a, mhz, hours);
            ao_set(ao.prev_mhz, ao.prev_mv);
        }
        ao.probing = false;
        ao_restart_window(now, true);
        return;
    }

    int idx = step_index(steps, n, mhz);
    int next = idx + 1;

    // a kept step that now draws more than the power supply is rated for (warmer room,
    // more leakage): one step down, and leave this step alone for a while
    if (now - ao.phase_start_us >= AO_STABLE_US && filled && psu_a > 0.0f &&
        ao.supply_a_max > psu_a * AO_PSU_OVER_FACTOR && idx >= 0) {
        int lower = steps[idx].mhz == mhz ? idx - 1 : idx;
        if (lower >= 0) {
            int hours = steps[idx].mhz == mhz ? ao_fail(idx, now) : 0;
            uint16_t lower_mv = step_mv(steps, n, lower);
            uint16_t lmv = lower_mv < mv ? lower_mv : mv;
            ESP_LOGW(TAG, "autotune: %u MHz / %u mV draws %.2f A from the %.0f A power supply, back to %u MHz / %u mV "
                     "(not trying %u MHz for %d h)", mhz, mv, ao.supply_a_max, psu_a, steps[lower].mhz, lmv, mhz, hours);
            ao_set(steps[lower].mhz, lmv);
            ao_restart_window(now, true);
            return;
        }
    }

    bool window_done = now - ao.phase_start_us >= AO_STABLE_US;
    bool room = filled && (guard_a <= 0.0f || ao.iout_max <= guard_a - AO_UP_CURRENT_MARGIN_A) &&
                ao.temp_max <= AO_UP_CHIP_C && ao.vr_max <= AO_UP_VR_C &&
                (nominal_v <= 0.0f || ao.vin_min >= nominal_v * AO_UP_VIN_FACTOR) &&
                (max_power <= 0.0f || ao.power_max <= max_power - AO_UP_POWER_MARGIN_W) &&
                (psu_a <= 0.0f || ao.supply_a_max <= psu_a - AO_UP_PSU_MARGIN_A);
    // voltage fine-tuning only on a measured step (not on a setting made by hand in between)
    int exact = (idx >= 0 && steps[idx].mhz == mhz) ? idx : -1;

    if (next >= n) {
        set_status("%u/%u: highest step", mhz, mv);
        if (window_done && !ao_try_trim(steps, n, exact, mhz, mv, room, filled, now)) {
            ao_restart_window(now, false);
        }
        return;
    }
    set_status("%u/%u: watching (%u of %d min)", mhz, mv, minutes, (int) (AO_STABLE_US / SEC(60)));
    if (!window_done) {
        return;
    }

    bool blocked = now < ao.blocked_until_us[next];
    if (blocked || !room) {
        // the next step is not possible now: maybe the voltage of this one can be better
        if (ao_try_trim(steps, n, exact, mhz, mv, room, filled, now)) {
            return;
        }
        ESP_LOGI(TAG,
                 "autotune: staying at %u MHz / %u mV (%s; iout max %.2f A, chip max %.1f C, vr max %.1f C, "
                 "vin min %.2f V, power max %.1f W, supply %.2f of %.0f A)",
                 mhz, mv, blocked ? "next step on hold" : (filled ? "no headroom" : "no hashrate"), ao.iout_max,
                 ao.temp_max, ao.vr_max, ao.vin_min, ao.power_max, ao.supply_a_max, psu_a);
        ao_restart_window(now, false);
        return;
    }

    uint16_t next_mv = step_mv(steps, n, next);
    ao.baseline = (float) (ao.hash_sum / ao.hash_samples);
    ao.prev_mhz = mhz;
    ao.prev_mv = mv;
    ao.probe_idx = next;
    ao.probe_kind = PROBE_STEP;
    ao.probing = true;
    ao.retried = false;
    ESP_LOGI(TAG, "autotune: trying %u MHz / %u mV (now %.0f GH/s effective, iout max %.2f A, chip max %.1f C)",
             steps[next].mhz, next_mv, ao.baseline, ao.iout_max, ao.temp_max);
    ao_set(steps[next].mhz, next_mv);
    ao_restart_window(now, true);
}

// The fan PID follows the chip temperature only. With a large cooler (Copper Pro on a
// Gamma) the chip stays below the 60 C target, the fan idles at its minimum, and the
// regulator, cooled by the same air, reached 90 C at 800 MHz (09.12.2026). On supported
// boards the PID input is the higher of the chip temperature and the regulator
// temperature minus FAN_VR_OFFSET_C: the regulator is held at the target + 20 C.
float OSM_TUNER_fan_input(GlobalState * GLOBAL_STATE, float chip_temp)
{
    if (!OSM_TUNER_supported(GLOBAL_STATE)) {
        return chip_temp;
    }
    float vr = GLOBAL_STATE->POWER_MANAGEMENT_MODULE.vr_temp;
    if (vr > 0.0f && vr - FAN_VR_OFFSET_C > chip_temp) {
        return vr - FAN_VR_OFFSET_C;
    }
    return chip_temp;
}

void OSM_TUNER_tick(GlobalState * GLOBAL_STATE, bool mining_stopped)
{
    int64_t now = esp_timer_get_time();
    if (last_tick_us && now - last_tick_us < TICK_US) {
        return;
    }
    last_tick_us = now;

    if (!OSM_TUNER_supported(GLOBAL_STATE)) {
        set_status("unsupported");
        return;
    }
    if (setting_pending(now)) {
        return;
    }

    bool mining = !mining_stopped && GLOBAL_STATE->ASIC_initalized && !GLOBAL_STATE->SELF_TEST_MODULE.is_active &&
                  !nvs_config_get_bool(NVS_CONFIG_OVERHEAT_MODE);
    if (mining && !was_mining) {
        mining_since_us = now;
    }
    was_mining = mining;

    if (mining) {
        check_vr_off(GLOBAL_STATE, now);
        check_current_guard(GLOBAL_STATE, now);
        check_temp_guard(GLOBAL_STATE, now);
    } else {
        temp_samples = 0;
        current_samples = 0;
        vr_off_samples = 0;
    }
    // a guard just saved a lower step: let it arrive before the optimizer looks again
    if (setting_pending(now)) {
        return;
    }
    // the burn-in test assesses the setting it started with: autotune waits, guards stay on
    if (OSM_BURNIN_active() && nvs_config_get_bool(NVS_CONFIG_AUTO_OPTIMIZE)) {
        set_status("paused for the test");
        if (ao.active) {
            ao_restart_window(now, true);
        }
        return;
    }
    auto_optimize(GLOBAL_STATE, !mining, now);
}
