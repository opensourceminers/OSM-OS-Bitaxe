#ifndef OSM_FAN_WATCH_H_
#define OSM_FAN_WATCH_H_

#include <stdbool.h>

typedef struct GlobalState GlobalState;

typedef enum {
    OSM_FAN_OK = 0,
    OSM_FAN_NO_SIGNAL, // driven, no speed signal, temperatures normal (fan without tach?)
    OSM_FAN_STOPPED,   // driven, no speed signal and getting hot: mining stopped
} OsmFanStatus;

// OSM: fan failure detection (osm_fan_watch.c). Called on every fan controller loop,
// after the fan speed was read.
void OSM_FAN_WATCH_tick(GlobalState * GLOBAL_STATE);

// True while mining is stopped because of the fan: the fan controller drives the fan at
// 100 % so that a fan that comes back is noticed.
bool OSM_FAN_WATCH_full_speed(void);

OsmFanStatus OSM_FAN_WATCH_status(void);
const char * OSM_FAN_WATCH_status_name(void);

#endif
