#ifndef RAMON_TIME_CACHE_H
#define RAMON_TIME_CACHE_H

/**
 * ramon/time/cache.h -- tick-indexed ring-buffer snapshot cache for
 * deterministic backtracking, scrubbing, and rewind-resimulation.
 */

#include "vex.h"

;;CLASSNAME("TimeCache")
CLASS(TimeCache);

static inline TimeCache TimeCache_zero()
{
    TimeCache out;
    out.id = 0;
    out.pointer = nullptr;
    return out;
}

TimeCache TimeCache_2(u32 maxTicks, bytes slotBytes);
#define TimeCache(...) CONSTRUCTOR_DISPATCH(TimeCache, __VA_ARGS__)
fn TimeCache_destroy(TimeCache *cache);

bool TimeCache_record(TimeCache cache, u64 tick, f32 simTime,
                      const_any data, bytes len);
bool TimeCache_read(TimeCache cache, u64 tick, f32 *outSimTime,
                    any outData, bytes outCap, bytes *outLen);
bool TimeCache_readNearest(TimeCache cache, u64 tick, u64 *outTick,
                           f32 *outSimTime, any outData, bytes outCap,
                           bytes *outLen);
fn TimeCache_truncateAfter(TimeCache cache, u64 tick);
fn TimeCache_clear(TimeCache cache);

u32 TimeCache_count(TimeCache cache);
u32 TimeCache_capacity(TimeCache cache);
u64 TimeCache_oldestTick(TimeCache cache);
u64 TimeCache_newestTick(TimeCache cache);

#endif
