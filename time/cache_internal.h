#ifndef RAMON_TIME_CACHE_INTERNAL_H
#define RAMON_TIME_CACHE_INTERNAL_H

#include "time/cache.h"
#include <pthread.h>

/**
 * Metadata header stored per ring-buffer snapshot slot.
 *
 * u64 tick    - simulation tick index for this snapshot
 * f32 simTime - accumulated simulation time in seconds
 * bytes len   - valid payload byte count copied into this slot
 * bool valid  - true once populated
 */
typedef struct TimeCacheSlot {
    u64 tick;
    f32 simTime;
    bytes len;
    bool valid;
} TimeCacheSlot;

/**
 * Thread-safe ring buffer of tick-indexed simulation snapshots.
 *
 * pthread_mutex_t lock   - guards concurrent background writes & main reads
 * TimeCacheSlot *slots   - array of maxTicks slot headers
 * u8 *payload            - contiguous arena buffer (maxTicks * slotBytes)
 * u32 capacity           - maximum snapshots retained in ring
 * bytes slotBytes        - byte stride per snapshot payload
 * u32 count              - number of valid snapshots currently stored
 * u64 oldestTick         - earliest tick currently retained
 * u64 newestTick         - latest tick currently retained
 */
struct TimeCacheData {
    pthread_mutex_t lock;
    TimeCacheSlot *slots;
    u8 *payload;
    u32 capacity;
    bytes slotBytes;
    u32 count;
    u64 oldestTick;
    u64 newestTick;
};

#endif
