#ifndef OSM_SHARE_FILTER_H_
#define OSM_SHARE_FILTER_H_

#include <stdbool.h>
#include <stdint.h>

// OSM: true if this exact result (job, extranonce2, ntime, version, nonce) was already
// seen among the last results; records it otherwise. Only called from the ASIC result task.
bool OSM_SHARE_FILTER_is_duplicate(const char * jobid, const char * extranonce2, uint32_t ntime, uint32_t version,
                                   uint32_t nonce);

#endif
