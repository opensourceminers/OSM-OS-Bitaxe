// OSM: drop results the ASIC reports twice.
//
// When the frequency changes (Autotune steps, guards, manual changes) the BM1370 can return
// the same nonce for the same job more than once. The firmware submitted each copy, and the
// pool rejected the repeats as "Duplicate" (09.12.2026: 11 in one second on a Gamma at the
// 750 -> 800 MHz switch). NerdOS filters these with a set of seen nonces; this does the same
// with a small ring of 64-bit fingerprints over everything that identifies a share.

#include <string.h>

#include "osm_share_filter.h"

#define RING_SIZE 128

static uint64_t ring[RING_SIZE];
static int ring_next;
static int ring_used;

// FNV-1a, 64 bit
static uint64_t fnv_bytes(uint64_t h, const void * data, size_t len)
{
    const uint8_t * p = data;
    for (size_t i = 0; i < len; i++) {
        h ^= p[i];
        h *= 0x100000001b3ULL;
    }
    return h;
}

static uint64_t fnv_str(uint64_t h, const char * s)
{
    if (s) {
        h = fnv_bytes(h, s, strlen(s));
    }
    // separator, so ("ab","c") and ("a","bc") differ
    return fnv_bytes(h, "\0", 1);
}

bool OSM_SHARE_FILTER_is_duplicate(const char * jobid, const char * extranonce2, uint32_t ntime, uint32_t version,
                                   uint32_t nonce)
{
    uint64_t h = 0xcbf29ce484222325ULL;
    h = fnv_str(h, jobid);
    h = fnv_str(h, extranonce2);
    h = fnv_bytes(h, &ntime, sizeof(ntime));
    h = fnv_bytes(h, &version, sizeof(version));
    h = fnv_bytes(h, &nonce, sizeof(nonce));

    for (int i = 0; i < ring_used; i++) {
        if (ring[i] == h) {
            return true;
        }
    }
    ring[ring_next] = h;
    ring_next = (ring_next + 1) % RING_SIZE;
    if (ring_used < RING_SIZE) {
        ring_used++;
    }
    return false;
}
