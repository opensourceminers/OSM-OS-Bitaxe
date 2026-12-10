#ifndef OSM_TUNER_H_
#define OSM_TUNER_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct GlobalState GlobalState;

// OSM: temperature/current guards and autotune for boards with measured
// frequency/voltage steps (see osm_tuner.c). Called on every power management loop.
// mining_stopped: paused, hardware fault, self-test or ASIC not running.
void OSM_TUNER_tick(GlobalState * GLOBAL_STATE, bool mining_stopped);

// True if the board has measured steps (guards and autotune active).
bool OSM_TUNER_supported(GlobalState * GLOBAL_STATE);

// Fan PID input: the chip temperature, on supported boards at least the regulator
// temperature minus 20 C (keeps the regulator at the fan target + 20 C).
float OSM_TUNER_fan_input(GlobalState * GLOBAL_STATE, float chip_temp);

// Power supply rating in A (setting "psu_amps"; default 6 A on 5 V boards, 29 A on
// 12 V boards), 0 = no limit.
uint16_t OSM_TUNER_psu_amps(GlobalState * GLOBAL_STATE);

// Number of guard step downs and regulator restarts since boot (for the burn-in test).
uint32_t OSM_TUNER_guard_events(void);

// Copies the autotune status for the API ("off", "unsupported", "paused",
// "625/1200: watching (3 of 20 min)", ...).
void OSM_TUNER_get_status(char * buf, size_t len);

#endif
