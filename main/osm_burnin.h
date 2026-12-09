#ifndef OSM_BURNIN_H_
#define OSM_BURNIN_H_

#include <stdbool.h>
#include <stdint.h>

#include "cJSON.h"
#include "esp_err.h"

typedef struct GlobalState GlobalState;

// OSM: shop test mode / burn-in (osm_burnin.c). Runs the miner for a set time at its current
// setting, measures hashrate, errors, temperatures, fan, supply and shares, and stores a
// test report (pass / warning / fail per check) in NVS.

// Called on every power management loop. mining_stopped: paused, fault or ASIC not running.
void OSM_BURNIN_tick(GlobalState * GLOBAL_STATE, bool mining_stopped);

bool OSM_BURNIN_active(void);

// minutes: 5..240. ESP_ERR_INVALID_STATE if a test runs or mining is stopped.
esp_err_t OSM_BURNIN_start(GlobalState * GLOBAL_STATE, uint16_t minutes);

// Aborts a running test; the report is marked "aborted".
void OSM_BURNIN_stop(GlobalState * GLOBAL_STATE);

// Adds state, live values and the last report to root (GET /api/osm/burnin).
void OSM_BURNIN_add_json(cJSON * root, GlobalState * GLOBAL_STATE);

#endif
