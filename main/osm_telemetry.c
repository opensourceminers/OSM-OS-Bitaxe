#include "osm_telemetry.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>

#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "psa/crypto.h"

#include "connect.h"
#include "nvs_config.h"

static const char *TAG = "telemetry";

#define PAYLOAD_LEN 1024
#define START_DELAY_MIN_S 5
#define START_DELAY_MAX_S 60
#define SWITCH_ON_DELAY_S 3
#define RETRY_AFTER_MAX_S 3600
#define HTTP_TIMEOUT_MS 10000

static GlobalState *GLOBAL_STATE = NULL;
static SemaphoreHandle_t s_mutex = NULL;

static bool s_enabled = false;
static uint16_t s_interval_s = 60;
static char s_url[OSM_TELEMETRY_URL_MAX];

static bool s_have_keys = false;
static char s_id[33];
static char s_post_key[65];
static char s_read_key[65];
static char s_read_key_hash[65];

static int64_t s_last_ok_us = 0;  // esp_timer time of the last accepted report, 0 = none yet
static char s_last_error[64];     // empty = no error
static int64_t s_next_post_us = 0;
static bool s_task_started = false;

static char *s_payload = NULL;

static void lock(void)
{
    if (!s_mutex) {
        s_mutex = xSemaphoreCreateMutex();
    }
    xSemaphoreTake(s_mutex, portMAX_DELAY);
}

static void unlock(void)
{
    xSemaphoreGive(s_mutex);
}

static void to_hex(const uint8_t *in, size_t len, char *out)
{
    static const char digits[] = "0123456789abcdef";
    for (size_t i = 0; i < len; i++) {
        out[2 * i] = digits[in[i] >> 4];
        out[2 * i + 1] = digits[in[i] & 0x0f];
    }
    out[2 * len] = '\0';
}

static bool from_hex(const char *in, uint8_t *out, size_t len)
{
    if (!in || strlen(in) != 2 * len) {
        return false;
    }
    for (size_t i = 0; i < len; i++) {
        unsigned int v;
        if (sscanf(in + 2 * i, "%2x", &v) != 1) {
            return false;
        }
        out[i] = (uint8_t) v;
    }
    return true;
}

static bool hmac_sha256(const uint8_t *key, size_t key_len, const char *msg, uint8_t out[32])
{
    psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_SIGN_MESSAGE);
    psa_set_key_algorithm(&attributes, PSA_ALG_HMAC(PSA_ALG_SHA_256));
    psa_set_key_type(&attributes, PSA_KEY_TYPE_HMAC);

    psa_key_id_t key_id = 0;
    psa_status_t status = psa_import_key(&attributes, key, key_len, &key_id);
    psa_reset_key_attributes(&attributes);

    size_t out_len = 0;
    if (status == PSA_SUCCESS) {
        status = psa_mac_compute(key_id, PSA_ALG_HMAC(PSA_ALG_SHA_256), (const uint8_t *) msg, strlen(msg), out, 32, &out_len);
    }
    if (key_id != 0) {
        psa_destroy_key(key_id);
    }
    if (status != PSA_SUCCESS || out_len != 32) {
        ESP_LOGE(TAG, "hmac failed: %ld", (long) status);
        return false;
    }
    return true;
}

static int64_t random_delay_us(int min_s, int max_s)
{
    return (int64_t) (min_s + esp_random() % (uint32_t) (max_s - min_s + 1)) * 1000000LL;
}

// with the lock held
static void derive_keys_locked(const char *secret_hex)
{
    uint8_t secret[32];
    uint8_t mac[32];
    size_t hash_len = 0;

    s_have_keys = false;
    if (!from_hex(secret_hex, secret, sizeof(secret))) {
        s_id[0] = s_post_key[0] = s_read_key[0] = s_read_key_hash[0] = '\0';
        return;
    }

    bool ok = hmac_sha256(secret, sizeof(secret), "id", mac);
    if (ok) to_hex(mac, 16, s_id);
    ok = ok && hmac_sha256(secret, sizeof(secret), "post", mac);
    if (ok) to_hex(mac, 32, s_post_key);
    ok = ok && hmac_sha256(secret, sizeof(secret), "read", mac);
    if (ok) to_hex(mac, 32, s_read_key);
    // the service stores sha256 over the readKey as the app sends it (64 hex characters)
    ok = ok && psa_hash_compute(PSA_ALG_SHA_256, (const uint8_t *) s_read_key, strlen(s_read_key), mac, sizeof(mac),
                                &hash_len) == PSA_SUCCESS && hash_len == 32;
    if (ok) to_hex(mac, 32, s_read_key_hash);

    memset(secret, 0, sizeof(secret));
    memset(mac, 0, sizeof(mac));
    s_have_keys = ok;
}

void OSM_TELEMETRY_load_settings(void)
{
    bool enabled = nvs_config_get_bool(NVS_CONFIG_TELEMETRY);
    uint16_t interval = nvs_config_get_u16(NVS_CONFIG_TELEMETRY_INTERVAL);
    if (interval < OSM_TELEMETRY_INTERVAL_MIN) interval = OSM_TELEMETRY_INTERVAL_MIN;
    if (interval > OSM_TELEMETRY_INTERVAL_MAX) interval = OSM_TELEMETRY_INTERVAL_MAX;
    char *url = nvs_config_get_string(NVS_CONFIG_TELEMETRY_URL);
    char *secret = nvs_config_get_string(NVS_CONFIG_TELEMETRY_SECRET);

    lock();
    bool switched_on = enabled && !s_enabled;
    s_enabled = enabled;
    s_interval_s = interval;
    strlcpy(s_url, (url && url[0]) ? url : OSM_TELEMETRY_DEFAULT_URL, sizeof(s_url));
    derive_keys_locked(secret);

    int64_t now = esp_timer_get_time();
    if (!s_enabled) {
        s_last_error[0] = '\0';
    } else if (switched_on && s_task_started) {
        // switched on from the app: report soon so the app can confirm it
        s_next_post_us = now + SWITCH_ON_DELAY_S * 1000000LL;
    } else if (s_next_post_us > now + (int64_t) s_interval_s * 1000000LL) {
        // shorter interval: don't wait for the old one
        s_next_post_us = now + (int64_t) s_interval_s * 1000000LL;
    }
    unlock();

    if (secret) {
        memset(secret, 0, strlen(secret));
    }
    free(url);
    free(secret);
}

void OSM_TELEMETRY_ensure_secret(void)
{
    char *secret = nvs_config_get_string(NVS_CONFIG_TELEMETRY_SECRET);
    uint8_t probe[32];
    bool valid = from_hex(secret, probe, sizeof(probe));
    memset(probe, 0, sizeof(probe));
    if (secret) {
        memset(secret, 0, strlen(secret));
    }
    free(secret);
    if (valid) {
        return;
    }

    uint8_t raw[32];
    char hex[65];
    esp_fill_random(raw, sizeof(raw));
    to_hex(raw, sizeof(raw), hex);
    nvs_config_set_string(NVS_CONFIG_TELEMETRY_SECRET, hex);
    memset(raw, 0, sizeof(raw));
    memset(hex, 0, sizeof(hex));
    ESP_LOGI(TAG, "created a new telemetry identity");
}

static void set_error(const char *msg)
{
    lock();
    bool changed = strncmp(s_last_error, msg, sizeof(s_last_error)) != 0;
    strlcpy(s_last_error, msg, sizeof(s_last_error));
    unlock();
    if (changed) {
        ESP_LOGW(TAG, "report failed: %s", msg);
    }
}

void OSM_TELEMETRY_add_info(cJSON *root)
{
    cJSON *obj = cJSON_CreateObject();
    if (!obj) return;

    lock();
    cJSON_AddBoolToObject(obj, "enabled", s_enabled);
    if (s_have_keys) {
        cJSON_AddStringToObject(obj, "id", s_id);
    } else {
        cJSON_AddNullToObject(obj, "id");
    }
    cJSON_AddNumberToObject(obj, "intervalS", s_interval_s);
    if (s_last_ok_us) {
        cJSON_AddNumberToObject(obj, "lastOkAgoS", (double) ((esp_timer_get_time() - s_last_ok_us) / 1000000LL));
    } else {
        cJSON_AddNullToObject(obj, "lastOkAgoS");
    }
    if (s_last_error[0]) {
        cJSON_AddStringToObject(obj, "lastError", s_last_error);
    } else {
        cJSON_AddNullToObject(obj, "lastError");
    }
    unlock();

    cJSON_AddItemToObject(root, "telemetry", obj);
}

cJSON *OSM_TELEMETRY_get_local_json(void)
{
    cJSON *obj = cJSON_CreateObject();
    if (!obj) return NULL;

    lock();
    cJSON_AddBoolToObject(obj, "enabled", s_enabled);
    if (s_have_keys) {
        cJSON_AddStringToObject(obj, "id", s_id);
        cJSON_AddStringToObject(obj, "readKey", s_read_key);
    } else {
        cJSON_AddNullToObject(obj, "id");
        cJSON_AddNullToObject(obj, "readKey");
    }
    unlock();
    return obj;
}

static bool build_report(char *buf, size_t len, const char *id, const char *read_key_hash)
{
    GlobalState *g = GLOBAL_STATE;
    cJSON *doc = cJSON_CreateObject();
    if (!doc) return false;

    time_t ts = time(NULL);

    cJSON_AddNumberToObject(doc, "v", 1);
    cJSON_AddStringToObject(doc, "id", id);
    cJSON_AddStringToObject(doc, "readKeyHash", read_key_hash);
    // the clock is set from the pool's job time, 0 before the first job
    cJSON_AddNumberToObject(doc, "ts", ts > 1609459200 ? (double) ts : 0);
    cJSON_AddStringToObject(doc, "model", g->DEVICE_CONFIG.family.name ? g->DEVICE_CONFIG.family.name : "");
    cJSON_AddStringToObject(doc, "board", g->DEVICE_CONFIG.board_version ? g->DEVICE_CONFIG.board_version : "");
    cJSON_AddStringToObject(doc, "asic", g->DEVICE_CONFIG.family.asic.name ? g->DEVICE_CONFIG.family.asic.name : "");
    cJSON_AddNumberToObject(doc, "asicCount", g->DEVICE_CONFIG.family.asic_count);
    cJSON_AddStringToObject(doc, "firmware", g->SYSTEM_MODULE.version ? g->SYSTEM_MODULE.version : "");
    cJSON_AddNumberToObject(doc, "uptimeS", (double) g->SYSTEM_MODULE.uptime_seconds);

    // H/s. The dashboard shows the effective hashrate (chip errors removed).
    cJSON_AddNumberToObject(doc, "hashrate", (double) g->SYSTEM_MODULE.osm_hashrate_effective * 1e9);
    cJSON_AddNumberToObject(doc, "hashrate1h", (double) g->SYSTEM_MODULE.osm_hashrate_effective_1h * 1e9);
    cJSON_AddNumberToObject(doc, "expectedHashrate", (double) g->POWER_MANAGEMENT_MODULE.expected_hashrate * 1e9);

    cJSON_AddNumberToObject(doc, "tempChip", g->POWER_MANAGEMENT_MODULE.chip_temp_avg);
    cJSON_AddNumberToObject(doc, "tempVr", g->POWER_MANAGEMENT_MODULE.vr_temp);
    cJSON_AddNumberToObject(doc, "powerW", g->POWER_MANAGEMENT_MODULE.power);
    cJSON_AddNumberToObject(doc, "fanPercent", g->POWER_MANAGEMENT_MODULE.fan_perc);
    cJSON_AddNumberToObject(doc, "fanRpm", g->POWER_MANAGEMENT_MODULE.fan_rpm);
    cJSON_AddNumberToObject(doc, "fan2Rpm", g->POWER_MANAGEMENT_MODULE.fan2_rpm);
    cJSON_AddNumberToObject(doc, "frequency", nvs_config_get_float(NVS_CONFIG_ASIC_FREQUENCY));
    cJSON_AddNumberToObject(doc, "coreVoltage", nvs_config_get_u16(NVS_CONFIG_ASIC_VOLTAGE));

    cJSON_AddNumberToObject(doc, "sharesAccepted", (double) g->SYSTEM_MODULE.shares_accepted);
    cJSON_AddNumberToObject(doc, "sharesRejected", (double) g->SYSTEM_MODULE.shares_rejected);
    cJSON_AddNumberToObject(doc, "bestDiff", (double) g->SYSTEM_MODULE.best_nonce_diff);
    cJSON_AddNumberToObject(doc, "bestSessionDiff", (double) g->SYSTEM_MODULE.best_session_nonce_diff);

    // the pool it is hashing on
    bool fallback = g->SYSTEM_MODULE.is_using_fallback;
    uint16_t idx = fallback ? g->SYSTEM_MODULE.secondary_pool_index : g->SYSTEM_MODULE.primary_pool_index;
    if (idx < MAX_POOLS) {
        PoolConfig *p = &g->SYSTEM_MODULE.pools[idx];
        cJSON *pool = cJSON_AddObjectToObject(doc, "pool");
        if (pool) {
            cJSON_AddStringToObject(pool, "host", p->url ? p->url : "");
            cJSON_AddNumberToObject(pool, "port", p->port);
            cJSON_AddStringToObject(pool, "user", p->user ? p->user : "");
            cJSON_AddBoolToObject(pool, "connected", g->transport != NULL);
            cJSON_AddBoolToObject(pool, "fallback", fallback);
        }
    }

    int8_t rssi = -90;
    get_wifi_current_rssi(&rssi);
    cJSON_AddNumberToObject(doc, "wifiRssi", rssi);

    bool ok = cJSON_PrintPreallocated(doc, buf, (int) len, false);
    cJSON_Delete(doc);
    if (!ok) {
        ESP_LOGE(TAG, "report does not fit into %u bytes", (unsigned) len);
    }
    return ok;
}

static esp_err_t http_event_handler(esp_http_client_event_t *evt)
{
    if (evt->event_id == HTTP_EVENT_ON_HEADER && evt->header_key && evt->header_value &&
        strcasecmp(evt->header_key, "Retry-After") == 0) {
        int *retry_after = (int *) evt->user_data;
        if (retry_after) {
            *retry_after = atoi(evt->header_value);
        }
    }
    return ESP_OK;
}

// returns the seconds until the next report
static int post_report(void)
{
    char url[OSM_TELEMETRY_URL_MAX];
    char id[33];
    char read_key_hash[65];
    char auth[7 + 64 + 1];
    int interval;

    lock();
    strlcpy(url, s_url, sizeof(url));
    strlcpy(id, s_id, sizeof(id));
    strlcpy(read_key_hash, s_read_key_hash, sizeof(read_key_hash));
    snprintf(auth, sizeof(auth), "Bearer %s", s_post_key);
    interval = s_interval_s;
    unlock();

    if (!build_report(s_payload, PAYLOAD_LEN, id, read_key_hash)) {
        set_error("report could not be built");
        memset(auth, 0, sizeof(auth));
        return interval;
    }

    int retry_after = 0;
    char user_agent[48];
    snprintf(user_agent, sizeof(user_agent), "OSM-OS/%s", GLOBAL_STATE->SYSTEM_MODULE.version ? GLOBAL_STATE->SYSTEM_MODULE.version : "");

    esp_http_client_config_t config = {
        .url = url,
        .method = HTTP_METHOD_POST,
        .timeout_ms = HTTP_TIMEOUT_MS,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .event_handler = http_event_handler,
        .user_data = &retry_after,
        .user_agent = user_agent,
        // never follow a redirect: it would carry the postKey to another address
        .disable_auto_redirect = true,
    };

    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (!client) {
        set_error("HTTP client could not be created");
        memset(auth, 0, sizeof(auth));
        return interval;
    }
    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_header(client, "Authorization", auth);
    esp_http_client_set_post_field(client, s_payload, strlen(s_payload));

    esp_err_t err = esp_http_client_perform(client);
    int status = (err == ESP_OK) ? esp_http_client_get_status_code(client) : 0;
    esp_http_client_cleanup(client);
    memset(auth, 0, sizeof(auth));

    char msg[64];
    if (err != ESP_OK) {
        snprintf(msg, sizeof(msg), "connection failed (%s)", esp_err_to_name(err));
        set_error(msg);
        return interval;
    }

    if (status >= 200 && status < 300) {
        lock();
        bool recovered = s_last_error[0] != '\0' || s_last_ok_us == 0;
        s_last_ok_us = esp_timer_get_time();
        s_last_error[0] = '\0';
        unlock();
        if (recovered) {
            ESP_LOGI(TAG, "report accepted (HTTP %d), next every %d s", status, interval);
        }
        return interval;
    }

    if (status == 401) {
        snprintf(msg, sizeof(msg), "HTTP 401 (key not accepted)");
    } else if (status == 429) {
        snprintf(msg, sizeof(msg), "HTTP 429 (too many reports)");
    } else {
        snprintf(msg, sizeof(msg), "HTTP %d", status);
    }
    set_error(msg);

    if (status == 429 && retry_after > interval) {
        return retry_after > RETRY_AFTER_MAX_S ? RETRY_AFTER_MAX_S : retry_after;
    }
    return interval;
}

static void telemetry_task(void *pv)
{
    s_payload = heap_caps_malloc(PAYLOAD_LEN, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_payload) {
        s_payload = malloc(PAYLOAD_LEN);
    }
    if (!s_payload) {
        ESP_LOGE(TAG, "no memory for the report buffer");
        vTaskDelete(NULL);
        return;
    }

    lock();
    // after a power cut many miners start at the same moment: spread the first report
    s_next_post_us = esp_timer_get_time() + random_delay_us(START_DELAY_MIN_S, START_DELAY_MAX_S);
    s_task_started = true;
    unlock();

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));

        lock();
        bool due = s_enabled && s_have_keys && esp_timer_get_time() >= s_next_post_us;
        unlock();
        if (!due) {
            continue;
        }

        int next_s = post_report();

        lock();
        // a switch-on or a shorter interval during the post already set an earlier time
        int64_t now = esp_timer_get_time();
        int64_t next = now + (int64_t) next_s * 1000000LL;
        if (s_next_post_us <= now || s_next_post_us > next) {
            s_next_post_us = next;
        }
        unlock();
    }
}

void OSM_TELEMETRY_start(GlobalState *global_state)
{
    GLOBAL_STATE = global_state;
    OSM_TELEMETRY_load_settings();
    // TLS needs a few KB of stack; the task never writes flash, so a PSRAM stack is fine
    if (xTaskCreateWithCaps(telemetry_task, "telemetry", 12288, NULL, 1, NULL, MALLOC_CAP_SPIRAM) != pdPASS) {
        ESP_LOGE(TAG, "Error creating telemetry task");
    }
}
