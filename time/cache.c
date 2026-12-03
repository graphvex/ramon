#include "vex.h"
#include "re/type/re_type.h"
#include "time/cache_internal.h"
#include "nio/ramon_memory.h"

#include <string.h>

;;DEFINITION
/**
 * ============================================================================
 * DEFINITION: TimeCache (graphvex/ramon/time/cache.c)
 * ============================================================================
 * Arena-backed, thread-safe ring buffer storing tick-indexed simulation
 * snapshots so callers can scrub backward, inspect prior ticks, or truncate
 * future history and resimulate deterministically.
 * ============================================================================
 */

;;OVERVIEW
/**
 * ============================================================================
 * CLASS: TimeCache (ramon/time/cache.c)
 * ============================================================================
 * Zero hot-path allocation snapshot ring buffer guarded by a mutex so the
 * background SimLoop thread can record ticks while UI/render threads read.
 *
 * --CONSTRUCTORS-------------------------
 * public   TimeCache_2(...)          allocates ring buffer for maxTicks slots
 *
 * --FUNCTIONS----------------------------
 * public   TimeCache_destroy(...)    releases slot headers, payload, and lock
 * public   TimeCache_record(...)     records a tick snapshot in O(1)
 * public   TimeCache_read(...)       reads an exact tick snapshot
 * public   TimeCache_readNearest(...) reads exact or nearest clamped tick
 * public   TimeCache_truncateAfter(...) invalidates ticks beyond rewind point
 * public   TimeCache_clear(...)      empties all retained snapshots
 *
 * --GETTERS------------------------------
 * public   TimeCache_count(...)      number of retained snapshots
 * public   TimeCache_capacity(...)   maximum retained snapshots
 * public   TimeCache_oldestTick(...) oldest retained tick
 * public   TimeCache_newestTick(...) newest retained tick
 * ============================================================================
 */

;;GETTER
private pthread_mutex_t *tcLock(TimeCache c)
{
    TimeCacheData *d = c.pointer;
    if (!d || d == FREED)
        return nullptr;

    return &(*d).lock;
}

;;GETTER
private TimeCacheSlot *tcSlots(TimeCache c)
{
    TimeCacheData *d = c.pointer;
    if (!d || d == FREED)
        return nullptr;

    return (*d).slots;
}

;;GETTER
private u8 *tcPayload(TimeCache c)
{
    TimeCacheData *d = c.pointer;
    if (!d || d == FREED)
        return nullptr;

    return (*d).payload;
}

;;GETTER
private u32 tcCap(TimeCache c)
{
    TimeCacheData *d = c.pointer;
    if (!d || d == FREED)
        return 0u;

    return (*d).capacity;
}

;;GETTER
private bytes tcSlotBytes(TimeCache c)
{
    TimeCacheData *d = c.pointer;
    if (!d || d == FREED)
        return 0u;

    return (*d).slotBytes;
}

;;GETTER
private u32 tcCount(TimeCache c)
{
    TimeCacheData *d = c.pointer;
    if (!d || d == FREED)
        return 0u;

    return (*d).count;
}

;;GETTER
private u64 tcOldest(TimeCache c)
{
    TimeCacheData *d = c.pointer;
    if (!d || d == FREED)
        return 0u;

    return (*d).oldestTick;
}

;;GETTER
private u64 tcNewest(TimeCache c)
{
    TimeCacheData *d = c.pointer;
    if (!d || d == FREED)
        return 0u;

    return (*d).newestTick;
}

;;SETTER
private fn tcSetBuffers(TimeCache c, TimeCacheSlot *slots, u8 *payload,
                        u32 cap, bytes slotBytes)
{
    TimeCacheData *d = c.pointer;
    if (!d || d == FREED)
        return;

    (*d).slots = slots;
    (*d).payload = payload;
    (*d).capacity = cap;
    (*d).slotBytes = slotBytes;
}

;;SETTER
private fn tcSetBounds(TimeCache c, u32 count, u64 oldest, u64 newest)
{
    TimeCacheData *d = c.pointer;
    if (!d || d == FREED)
        return;

    (*d).count = count;
    (*d).oldestTick = oldest;
    (*d).newestTick = newest;
}

;;GETTER
private u64 slotGetTick(const TimeCacheSlot *s)
{
    return s ? (*s).tick : 0u;
}

;;GETTER
private f32 slotGetSimTime(const TimeCacheSlot *s)
{
    return s ? (*s).simTime : 0.0f;
}

;;GETTER
private bytes slotGetLen(const TimeCacheSlot *s)
{
    return s ? (*s).len : 0u;
}

;;GETTER
private bool slotGetValid(const TimeCacheSlot *s)
{
    return s ? (*s).valid : false;
}

;;SETTER
private fn slotSetAll(TimeCacheSlot *s, u64 tick, f32 simTime, bytes len, bool valid)
{
    if (!s)
        return;

    (*s).tick = tick;
    (*s).simTime = simTime;
    (*s).len = len;
    (*s).valid = valid;
}

;;CONSTRUCTOR
TimeCache TimeCache_2(u32 maxTicks, bytes slotBytes)
{
    if (maxTicks == 0u || slotBytes == 0u)
        return TimeCache_zero();

    MemoryArena *arena = Ramon_arena();
    TimeCacheData *d = (TimeCacheData*) MemoryArena_alloc(
        arena, TYPE_BYTE_ARRAY, sizeof(TimeCacheData));
    if (!d)
        return TimeCache_zero();

    memset(d, 0, sizeof(TimeCacheData));
    TimeCacheSlot *slots = (TimeCacheSlot*) MemoryArena_alloc(
        arena, TYPE_BYTE_ARRAY, (bytes) maxTicks * sizeof(TimeCacheSlot));
    u8 *payload = (u8*) MemoryArena_alloc(
        arena, TYPE_BYTE_ARRAY, (bytes) maxTicks * slotBytes);
    if (!slots || !payload) {
        if (slots)
            MemoryArena_free(arena, slots);
        if (payload)
            MemoryArena_free(arena, payload);
        MemoryArena_free(arena, d);
        return TimeCache_zero();
    }

    memset(slots, 0, (bytes) maxTicks * sizeof(TimeCacheSlot));
    memset(payload, 0, (bytes) maxTicks * slotBytes);
    TimeCache c = TimeCache_zero();
    c.id = TYPE_BYTE_ARRAY;
    c.pointer = d;
    pthread_mutex_init(tcLock(c), nullptr);
    tcSetBuffers(c, slots, payload, maxTicks, slotBytes);
    tcSetBounds(c, 0u, 0u, 0u);
    return c;
}

;;DECONSTRUCT
fn TimeCache_destroy(TimeCache *cache)
{
    if (!cache)
        return;

    TimeCache h = *cache;
    if (!h.pointer || h.pointer == FREED)
        return;

    MemoryArena *arena = Ramon_arena();
    pthread_mutex_destroy(tcLock(*cache));
    if (tcSlots(*cache))
        MemoryArena_free(arena, tcSlots(*cache));
    if (tcPayload(*cache))
        MemoryArena_free(arena, tcPayload(*cache));
    (discard) Object_free(*cache);
}

bool TimeCache_record(TimeCache cache, u64 tick, f32 simTime,
                      const_any data, bytes len)
{
    if (!cache.pointer || cache.pointer == FREED || !data || len == 0u || len > tcSlotBytes(cache))
        return false;

    pthread_mutex_lock(tcLock(cache));
    u32 cap = tcCap(cache);
    u32 idx = (u32) (tick % (u64) cap);
    TimeCacheSlot *slots = tcSlots(cache);
    u8 *dst = tcPayload(cache) + (bytes) idx * tcSlotBytes(cache);

    memcpy(dst, data, len);
    slotSetAll(&slots[idx], tick, simTime, len, true);

    u32 cnt = tcCount(cache);
    u64 oldest = tcOldest(cache);
    u64 newest = tcNewest(cache);
    if (cnt == 0u) {
        cnt = 1u;
        oldest = tick;
        newest = tick;
    } else {
        if (tick > newest)
            newest = tick;
        if (tick < oldest)
            oldest = tick;
        if (newest >= oldest + (u64) cap)
            oldest = newest - (u64) cap + 1u;
        u64 span = newest - oldest + 1u;
        cnt = span > (u64) cap ? cap : (u32) span;
    }
    tcSetBounds(cache, cnt, oldest, newest);
    pthread_mutex_unlock(tcLock(cache));
    return true;
}

private bool readLocked(TimeCache cache, u64 tick, f32 *outSimTime,
                        any outData, bytes outCap, bytes *outLen)
{
    u32 cap = tcCap(cache);
    if (tcCount(cache) == 0u || cap == 0u)
        return false;

    u32 idx = (u32) (tick % (u64) cap);
    const TimeCacheSlot *slot = &tcSlots(cache)[idx];
    if (!slotGetValid(slot) || slotGetTick(slot) != tick)
        return false;

    bytes len = slotGetLen(slot);
    if (outSimTime)
        *outSimTime = slotGetSimTime(slot);
    if (outLen)
        *outLen = len;
    if (outData && outCap >= len) {
        const u8 *src = tcPayload(cache) + (bytes) idx * tcSlotBytes(cache);
        memcpy(outData, src, len);
    }
    return true;
}

bool TimeCache_read(TimeCache cache, u64 tick, f32 *outSimTime,
                    any outData, bytes outCap, bytes *outLen)
{
    if (!cache.pointer || cache.pointer == FREED)
        return false;

    pthread_mutex_lock(tcLock(cache));
    bool ok = readLocked(cache, tick, outSimTime, outData, outCap, outLen);
    pthread_mutex_unlock(tcLock(cache));
    return ok;
}

bool TimeCache_readNearest(TimeCache cache, u64 tick, u64 *outTick,
                           f32 *outSimTime, any outData, bytes outCap,
                           bytes *outLen)
{
    if (!cache.pointer || cache.pointer == FREED)
        return false;

    pthread_mutex_lock(tcLock(cache));
    if (tcCount(cache) == 0u) {
        pthread_mutex_unlock(tcLock(cache));
        return false;
    }

    u64 target = tick;
    if (target < tcOldest(cache))
        target = tcOldest(cache);
    if (target > tcNewest(cache))
        target = tcNewest(cache);

    bool ok = readLocked(cache, target, outSimTime, outData, outCap, outLen);
    if (ok && outTick)
        *outTick = target;
    pthread_mutex_unlock(tcLock(cache));
    return ok;
}

fn TimeCache_truncateAfter(TimeCache cache, u64 tick)
{
    if (!cache.pointer || cache.pointer == FREED)
        return;

    pthread_mutex_lock(tcLock(cache));
    u32 cap = tcCap(cache);
    TimeCacheSlot *slots = tcSlots(cache);
    for (u32 i = 0u; i < cap; i++) {
        if (slotGetValid(&slots[i]) && slotGetTick(&slots[i]) > tick)
            slotSetAll(&slots[i], 0u, 0.0f, 0u, false);
    }
    if (tcCount(cache) > 0u) {
        if (tick < tcOldest(cache)) {
            tcSetBounds(cache, 0u, 0u, 0u);
        } else if (tick < tcNewest(cache)) {
            u64 span = tick - tcOldest(cache) + 1u;
            tcSetBounds(cache, (u32) span, tcOldest(cache), tick);
        }
    }
    pthread_mutex_unlock(tcLock(cache));
}

fn TimeCache_clear(TimeCache cache)
{
    if (!cache.pointer || cache.pointer == FREED)
        return;

    pthread_mutex_lock(tcLock(cache));
    u32 cap = tcCap(cache);
    TimeCacheSlot *slots = tcSlots(cache);
    for (u32 i = 0u; i < cap; i++)
        slotSetAll(&slots[i], 0u, 0.0f, 0u, false);
    tcSetBounds(cache, 0u, 0u, 0u);
    pthread_mutex_unlock(tcLock(cache));
}

u32 TimeCache_count(TimeCache cache)
{
    if (!cache.pointer || cache.pointer == FREED)
        return 0u;

    pthread_mutex_lock(tcLock(cache));
    u32 n = tcCount(cache);
    pthread_mutex_unlock(tcLock(cache));
    return n;
}

u32 TimeCache_capacity(TimeCache cache)
{
    return tcCap(cache);
}

u64 TimeCache_oldestTick(TimeCache cache)
{
    if (!cache.pointer || cache.pointer == FREED)
        return 0u;

    pthread_mutex_lock(tcLock(cache));
    u64 t = tcOldest(cache);
    pthread_mutex_unlock(tcLock(cache));
    return t;
}

u64 TimeCache_newestTick(TimeCache cache)
{
    if (!cache.pointer || cache.pointer == FREED)
        return 0u;

    pthread_mutex_lock(tcLock(cache));
    u64 t = tcNewest(cache);
    pthread_mutex_unlock(tcLock(cache));
    return t;
}
