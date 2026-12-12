#ifndef OSM_TELEMETRY_H
#define OSM_TELEMETRY_H

// OSM: the miner reports its values to the bitaxe.de app service, so the app can
// show them away from home without a hub or VPN. Off by default, switched on per
// miner from the app (PATCH /api/system {"telemetry": true}).
//
// Identity: a random 32-byte secret S is created on the first switch-on and kept
// in NVS (survives OTA, a fresh flash creates a new one). From it:
//   id      = first 16 bytes of HMAC-SHA256(S, "id"), hex   (public)
//   postKey = HMAC-SHA256(S, "post"), hex                   (only sent to the service)
//   readKey = HMAC-SHA256(S, "read"), hex                   (only via GET /api/system/telemetry)
// Interface: docs/TELEMETRIE.md in the bitaxe-de-app repository.

#include "cJSON.h"
#include "global_state.h"

#define OSM_TELEMETRY_DEFAULT_URL "https://pool.bitaxe.de/api/app/v1/telemetry"
#define OSM_TELEMETRY_INTERVAL_MIN 30
#define OSM_TELEMETRY_INTERVAL_MAX 300
#define OSM_TELEMETRY_URL_MAX 160

// reads enabled/interval/url/secret from NVS (boot and after a settings change)
void OSM_TELEMETRY_load_settings(void);
// creates the secret on the first switch-on
void OSM_TELEMETRY_ensure_secret(void);
// starts the reporting task (after WiFi is up, not during the self-test)
void OSM_TELEMETRY_start(GlobalState *global_state);

// block for GET /api/system/info, without keys
void OSM_TELEMETRY_add_info(cJSON *root);
// object for GET /api/system/telemetry, with the readKey
cJSON *OSM_TELEMETRY_get_local_json(void);

#endif
