#ifndef OSM_TUNER_H_
#define OSM_TUNER_H_

#include <stdbool.h>
#include <stddef.h>

typedef struct GlobalState GlobalState;

// OSM: temperature/current guards and auto-optimizer for boards with measured
// frequency/voltage steps (see osm_tuner.c). Called on every power management loop.
// mining_stopped: paused, hardware fault, self-test or ASIC not running.
void OSM_TUNER_tick(GlobalState * GLOBAL_STATE, bool mining_stopped);

// True if the board has measured steps (guards and auto-optimizer active).
bool OSM_TUNER_supported(GlobalState * GLOBAL_STATE);

// Copies the auto-optimizer status for the API ("off", "unsupported", "paused",
// "625/1200: watching (3 of 20 min)", ...).
void OSM_TUNER_get_status(char * buf, size_t len);

#endif
