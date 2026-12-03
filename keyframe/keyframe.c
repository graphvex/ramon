#include "vex.h"
#include "re/type/re_type.h"
#include "keyframe/keyframe_internal.h"
#include "nio/ramon_memory.h"

#include <math.h>
#include <string.h>

;;DEFINITION
/**
 * ============================================================================
 * DEFINITION: Track (graphvex/ramon/keyframe/keyframe.c)
 * ============================================================================
 * Multi-stop Keyframe Track supporting per-segment Curve (7x3), RGBA8 color
 * stops, background SimLoop stepping, and tick-indexed TimeCache recording so
 * callers can backtrack or scrub to any recorded tick.
 * ============================================================================
 */

;;OVERVIEW
/**
 * ============================================================================
 * CLASS: Track (ramon/keyframe/keyframe.c)
 * ============================================================================
 * Sorted keyframe stop evaluator with thread-safe snapshot publishing and
 * optional TimeCache history ring buffer.
 *
 * --CONSTRUCTORS-------------------------
 * public   Track_0(...)              creates an empty Track * --FUNCTIONS----------------------------
 * public   Track_destroy(...)        detaches, frees cache and Track public   Track_addKeyframe(...)    inserts stop sorted by timeSec
 * public   Track_attach(...)         attaches stepper to background SimLoop public   Track_enableCache(...)    allocates TimeCache for backtracking
 * public   Track_backtrack(...)      restores exact cached state at tick
 * public   Track_step(...)           advances track and records snapshot
 * public   Track_seek(...)           scrubs deterministically to timeSec
 * ============================================================================
 */

;;GETTER
static pthread_mutex_t *trLock(Track t)
{
    TrackData *d = t.pointer;
    if (!d || d == FREED)
        return nullptr;

    return &(*d).lock;
}

;;GETTER
static SimLoop trLoop(Track t)
{
    TrackData *d = t.pointer;
    if (!d || d == FREED)
        return SimLoop_zero();

    return (*d).loop;
}

;;GETTER
static i32 trLoopSlot(Track t)
{
    TrackData *d = t.pointer;
    if (!d || d == FREED)
        return -1;

    return (*d).loopSlot;
}

;;SETTER
static fn trSetLoopBinding(Track t, SimLoop loop, i32 slot)
{
    TrackData *d = t.pointer;
    if (!d || d == FREED)
        return;

    (*d).loop = loop;
    (*d).loopSlot = slot;
}

;;GETTER
static TimeCache trCache(Track t)
{
    TrackData *d = t.pointer;
    if (!d || d == FREED)
        return TimeCache_zero();

    return (*d).cache;
}

;;SETTER
static fn trSetCache(Track t, TimeCache cache)
{
    TrackData *d = t.pointer;
    if (d && d != FREED)
        (*d).cache = cache;
}

;;GETTER
static u32 trKeyCount(Track t)
{
    TrackData *d = t.pointer;
    if (!d || d == FREED)
        return 0u;

    return (*d).keyCount;
}

;;SETTER
static fn trSetKeyCount(Track t, u32 n)
{
    TrackData *d = t.pointer;
    if (d && d != FREED)
        (*d).keyCount = n;
}

;;GETTER
static Keyframe *trKeyAt(Track t, u32 idx)
{
    TrackData *d = t.pointer;
    if (!d || d == FREED || idx >= TRACK_MAX_KEYFRAMES)
        return nullptr;

    return &(*d).keys[idx];
}

;;GETTER
static const Keyframe *trKeyConstAt(Track t, u32 idx)
{
    TrackData *d = t.pointer;
    if (!d || d == FREED || idx >= TRACK_MAX_KEYFRAMES)
        return nullptr;

    return &(*d).keys[idx];
}

;;GETTER
static f32 trCurrentTime(Track t)
{
    TrackData *d = t.pointer;
    if (!d || d == FREED)
        return 0.0f;

    return (*d).currentTime;
}

;;SETTER
static fn trSetCurrentTime(Track t, f32 timeSec)
{
    TrackData *d = t.pointer;
    if (d && d != FREED)
        (*d).currentTime = timeSec;
}

;;GETTER
static bool trLoopEnabled(Track t)
{
    TrackData *d = t.pointer;
    if (!d || d == FREED)
        return false;

    return (*d).loopEnabled;
}

;;SETTER
static fn trSetLoopEnabled(Track t, bool loop)
{
    TrackData *d = t.pointer;
    if (d && d != FREED)
        (*d).loopEnabled = loop;
}

;;GETTER
static bool trPingPong(Track t)
{
    TrackData *d = t.pointer;
    if (!d || d == FREED)
        return false;

    return (*d).pingPong;
}

;;SETTER
static fn trSetPingPongFlag(Track t, bool pp)
{
    TrackData *d = t.pointer;
    if (d && d != FREED)
        (*d).pingPong = pp;
}

;;GETTER
static bool trReversed(Track t)
{
    TrackData *d = t.pointer;
    if (!d || d == FREED)
        return false;

    return (*d).reversed;
}

;;SETTER
static fn trSetReversed(Track t, bool rev)
{
    TrackData *d = t.pointer;
    if (d && d != FREED)
        (*d).reversed = rev;
}

;;GETTER
static AnimState trState(Track t)
{
    TrackData *d = t.pointer;
    if (!d || d == FREED)
        return ANIM_STATE_IDLE;

    return (*d).state;
}

;;SETTER
static fn trSetState(Track t, AnimState st)
{
    TrackData *d = t.pointer;
    if (d && d != FREED)
        (*d).state = st;
}

;;GETTER
static TrackSnapshot trSnap(Track t)
{
    TrackData *d = t.pointer;
    TrackSnapshot empty;
    memset(&empty, 0, sizeof(TrackSnapshot));
    if (!d || d == FREED)
        return empty;

    return (*d).snap;
}

;;SETTER
static fn trSetSnap(Track t, TrackSnapshot snap)
{
    TrackData *d = t.pointer;
    if (d && d != FREED)
        (*d).snap = snap;
}

;;GETTER
static f32 kfTime(const Keyframe *k)
{
    return k ? (*k).timeSec : 0.0f;
}

;;GETTER
static f32 kfVal(const Keyframe *k)
{
    return k ? (*k).value : 0.0f;
}

;;GETTER
static u32 kfColor(const Keyframe *k)
{
    return k ? (*k).colorRGBA : 0u;
}

;;GETTER
static CurveKind kfCurve(const Keyframe *k)
{
    return k ? (*k).curve : CURVE_NORMAL;
}

;;GETTER
static CurveDir kfDir(const Keyframe *k)
{
    return k ? (*k).dir : CURVE_OUT;
}

;;SETTER
static fn kfSetAll(Keyframe *k, f32 timeSec, f32 val, u32 colorRGBA,
                   CurveKind curve, CurveDir dir)
{
    if (!k)
        return;

    (*k).timeSec = timeSec;
    (*k).value = val;
    (*k).colorRGBA = colorRGBA;
    (*k).curve = curve;
    (*k).dir = dir;
}

;;GETTER
static f32 tsnapTime(const TrackSnapshot *s)
{
    return s ? (*s).timeSec : 0.0f;
}

;;GETTER
static f32 tsnapVal(const TrackSnapshot *s)
{
    return s ? (*s).value : 0.0f;
}

;;GETTER
static f32 tsnapVel(const TrackSnapshot *s)
{
    return s ? (*s).velocity : 0.0f;
}

;;GETTER
static u32 tsnapColor(const TrackSnapshot *s)
{
    return s ? (*s).colorRGBA : 0u;
}

;;GETTER
static AnimState tsnapState(const TrackSnapshot *s)
{
    return s ? (*s).state : ANIM_STATE_IDLE;
}

;;SETTER
static fn tsnapSetAll(TrackSnapshot *s, f32 timeSec, f32 val, f32 vel,
                      u32 colorRGBA, AnimState state)
{
    if (!s)
        return;

    (*s).timeSec = timeSec;
    (*s).value = val;
    (*s).velocity = vel;
    (*s).colorRGBA = colorRGBA;
    (*s).state = state;
}

static fn evaluateLocked(Track t)
{
    u32 n = trKeyCount(t);
    TrackSnapshot snap;
    memset(&snap, 0, sizeof(TrackSnapshot));
    if (n == 0u) {
        tsnapSetAll(&snap, trCurrentTime(t), 0.0f, 0.0f, 0u, trState(t));
        trSetSnap(t, snap);
        return;
    }

    f32 cur = trCurrentTime(t);
    const Keyframe *first = trKeyConstAt(t, 0u);
    const Keyframe *last = trKeyConstAt(t, n - 1u);
    if (n == 1u || cur <= kfTime(first)) {
        tsnapSetAll(&snap, cur, kfVal(first), 0.0f, kfColor(first), trState(t));
        trSetSnap(t, snap);
        return;
    }
    if (cur >= kfTime(last)) {
        tsnapSetAll(&snap, cur, kfVal(last), 0.0f, kfColor(last), trState(t));
        trSetSnap(t, snap);
        return;
    }

    u32 seg = 0u;
    for (u32 i = 0u; i + 1u < n; i++) {
        if (cur >= kfTime(trKeyConstAt(t, i)) && cur <= kfTime(trKeyConstAt(t, i + 1u))) {
            seg = i;
            break;
        }
    }

    const Keyframe *k0 = trKeyConstAt(t, seg);
    const Keyframe *k1 = trKeyConstAt(t, seg + 1u);
    f32 span = kfTime(k1) - kfTime(k0);
    f32 localT = span > 0.0001f ? (cur - kfTime(k0)) / span : 1.0f;
    f32 eased = Curve_eval(kfCurve(k0), kfDir(k0), localT);
    f32 velNorm = Curve_vel(kfCurve(k0), kfDir(k0), localT);
    f32 val = kfVal(k0) + (kfVal(k1) - kfVal(k0)) * eased;
    f32 vel = span > 0.0001f ? ((kfVal(k1) - kfVal(k0)) * velNorm / span) : 0.0f;
    if (trReversed(t))
        vel = -vel;
    u32 col = Curve_lerpRGBA(kfColor(k0), kfColor(k1), eased);

    tsnapSetAll(&snap, cur, val, vel, col, trState(t));
    trSetSnap(t, snap);
}

static bool trackLoopStep(u64 tick, f32 dtSeconds, any ud)
{
    TrackData *td = (TrackData*) ud;
    if (!td || td == FREED)
        return false;
    Track t = Track_zero();
    t.id = TYPE_BYTE_ARRAY;
    t.pointer = td;
    return Track_step(t, tick, dtSeconds);
}

static fn wakeTrackLoop(Track t)
{
    SimLoop loop = trLoop(t);
    if (loop.pointer && loop.pointer != FREED)
        SimLoop_wake(loop);
}

;;CONSTRUCTOR
Track Track_0()
{
    TrackData *d = (TrackData*) MemoryArena_alloc(Ramon_arena(), TYPE_BYTE_ARRAY, sizeof(TrackData));
    if (!d)
        return Track_zero();

    memset(d, 0, sizeof(TrackData));
    Track t = Track_zero();
    t.id = TYPE_BYTE_ARRAY;
    t.pointer = d;
    pthread_mutex_init(trLock(t), nullptr);
    trSetLoopBinding(t, SimLoop_zero(), -1);
    trSetCache(t, TimeCache_zero());
    trSetKeyCount(t, 0u);
    trSetCurrentTime(t, 0.0f);
    trSetState(t, ANIM_STATE_IDLE);
    return t;
}

;;DECONSTRUCT
fn Track_destroy(Track *track)
{
    if (!track)
        return;

    Track h = *track;
    if (!h.pointer || h.pointer == FREED)
        return;

    Track_detach(*track);
    TimeCache c = trCache(*track);
    if (c.pointer && c.pointer != FREED)
        TimeCache_destroy(&c);
    pthread_mutex_destroy(trLock(*track));
    (discard) Object_free(*track);
}

bool Track_addKeyframe(Track track, f32 timeSec, f32 value, u32 colorRGBA,
                       CurveKind curve, CurveDir dir)
{
    if (!track.pointer || track.pointer == FREED || timeSec < 0.0f)
        return false;

    pthread_mutex_lock(trLock(track));
    u32 n = trKeyCount(track);
    if (n >= TRACK_MAX_KEYFRAMES) {
        pthread_mutex_unlock(trLock(track));
        return false;
    }

    u32 pos = n;
    for (u32 i = 0u; i < n; i++) {
        if (timeSec < kfTime(trKeyConstAt(track, i))) {
            pos = i;
            break;
        }
    }
    for (u32 j = n; j > pos; j--)
        *trKeyAt(track, j) = *trKeyConstAt(track, j - 1u);

    kfSetAll(trKeyAt(track, pos), timeSec, value, colorRGBA, curve, dir);
    trSetKeyCount(track, n + 1u);
    evaluateLocked(track);
    pthread_mutex_unlock(trLock(track));
    return true;
}

fn Track_clearKeyframes(Track track)
{
    if (!track.pointer || track.pointer == FREED)
        return;

    pthread_mutex_lock(trLock(track));
    trSetKeyCount(track, 0u);
    trSetCurrentTime(track, 0.0f);
    evaluateLocked(track);
    pthread_mutex_unlock(trLock(track));
}

u32 Track_keyframeCount(Track track)
{
    if (!track.pointer || track.pointer == FREED)
        return 0u;

    pthread_mutex_lock(trLock(track));
    u32 n = trKeyCount(track);
    pthread_mutex_unlock(trLock(track));
    return n;
}

bool Track_attach(Track track, SimLoop loop)
{
    if (!track.pointer || track.pointer == FREED || !loop.pointer || loop.pointer == FREED)
        return false;

    Track_detach(track);
    i32 slot = SimLoop_register(loop, trackLoopStep, track.pointer);
    if (slot < 0)
        return false;

    pthread_mutex_lock(trLock(track));
    trSetLoopBinding(track, loop, slot);
    pthread_mutex_unlock(trLock(track));
    return true;
}

fn Track_detach(Track track)
{
    if (!track.pointer || track.pointer == FREED)
        return;

    pthread_mutex_lock(trLock(track));
    SimLoop loop = trLoop(track);
    i32 slot = trLoopSlot(track);
    trSetLoopBinding(track, SimLoop_zero(), -1);
    pthread_mutex_unlock(trLock(track));

    if (loop.pointer && loop.pointer != FREED && slot >= 0)
        SimLoop_unregister(loop, slot);
}

bool Track_enableCache(Track track, u32 maxTicks)
{
    if (!track.pointer || track.pointer == FREED || maxTicks == 0u)
        return false;

    TimeCache next = TimeCache(maxTicks, sizeof(TrackSnapshot));
    if (!next.pointer)
        return false;

    pthread_mutex_lock(trLock(track));
    TimeCache old = trCache(track);
    trSetCache(track, next);
    pthread_mutex_unlock(trLock(track));

    if (old.pointer && old.pointer != FREED)
        TimeCache_destroy(&old);
    return true;
}

bool Track_backtrack(Track track, u64 tick)
{
    if (!track.pointer || track.pointer == FREED)
        return false;

    pthread_mutex_lock(trLock(track));
    TimeCache c = trCache(track);
    if (!c.pointer || c.pointer == FREED) {
        pthread_mutex_unlock(trLock(track));
        return false;
    }

    TrackSnapshot restored;
    memset(&restored, 0, sizeof(TrackSnapshot));
    u64 matchedTick = 0u;
    bytes outLen = 0u;
    bool ok = TimeCache_readNearest(c, tick, &matchedTick, nullptr,
                                    &restored, sizeof(TrackSnapshot), &outLen);
    if (ok && outLen == sizeof(TrackSnapshot)) {
        trSetCurrentTime(track, tsnapTime(&restored));
        trSetState(track, ANIM_STATE_PAUSED);
        tsnapSetAll(&restored, tsnapTime(&restored), tsnapVal(&restored),
                    0.0f, tsnapColor(&restored), ANIM_STATE_PAUSED);
        trSetSnap(track, restored);
    } else {
        ok = false;
    }
    pthread_mutex_unlock(trLock(track));
    return ok;
}

u64 Track_oldestCachedTick(Track track)
{
    TimeCache c = trCache(track);
    return (c.pointer && c.pointer != FREED) ? TimeCache_oldestTick(c) : 0u;
}

u64 Track_newestCachedTick(Track track)
{
    TimeCache c = trCache(track);
    return (c.pointer && c.pointer != FREED) ? TimeCache_newestTick(c) : 0u;
}

u32 Track_cachedCount(Track track)
{
    TimeCache c = trCache(track);
    return (c.pointer && c.pointer != FREED) ? TimeCache_count(c) : 0u;
}

fn Track_setLoop(Track track, bool loop)
{
    if (!track.pointer || track.pointer == FREED)
        return;

    pthread_mutex_lock(trLock(track));
    trSetLoopEnabled(track, loop);
    pthread_mutex_unlock(trLock(track));
}

fn Track_setPingPong(Track track, bool pingPong)
{
    if (!track.pointer || track.pointer == FREED)
        return;

    pthread_mutex_lock(trLock(track));
    trSetPingPongFlag(track, pingPong);
    pthread_mutex_unlock(trLock(track));
}

fn Track_start(Track track)
{
    if (!track.pointer || track.pointer == FREED)
        return;

    pthread_mutex_lock(trLock(track));
    trSetCurrentTime(track, 0.0f);
    trSetReversed(track, false);
    trSetState(track, ANIM_STATE_RUNNING);
    if (trCache(track).pointer && trCache(track).pointer != FREED)
        TimeCache_clear(trCache(track));
    evaluateLocked(track);
    pthread_mutex_unlock(trLock(track));
    wakeTrackLoop(track);
}

fn Track_restart(Track track)
{
    Track_start(track);
}

fn Track_pause(Track track)
{
    if (!track.pointer || track.pointer == FREED)
        return;

    pthread_mutex_lock(trLock(track));
    if (trState(track) == ANIM_STATE_RUNNING) {
        trSetState(track, ANIM_STATE_PAUSED);
        evaluateLocked(track);
    }
    pthread_mutex_unlock(trLock(track));
}

fn Track_resume(Track track)
{
    if (!track.pointer || track.pointer == FREED)
        return;

    pthread_mutex_lock(trLock(track));
    if (trState(track) == ANIM_STATE_PAUSED)
        trSetState(track, ANIM_STATE_RUNNING);
    pthread_mutex_unlock(trLock(track));
    wakeTrackLoop(track);
}

fn Track_stop(Track track)
{
    if (!track.pointer || track.pointer == FREED)
        return;

    pthread_mutex_lock(trLock(track));
    trSetState(track, ANIM_STATE_IDLE);
    trSetCurrentTime(track, 0.0f);
    evaluateLocked(track);
    pthread_mutex_unlock(trLock(track));
}

fn Track_seek(Track track, f32 timeSec)
{
    if (!track.pointer || track.pointer == FREED)
        return;

    pthread_mutex_lock(trLock(track));
    f32 clamped = timeSec < 0.0f ? 0.0f : timeSec;
    trSetCurrentTime(track, clamped);
    evaluateLocked(track);
    pthread_mutex_unlock(trLock(track));
}

bool Track_step(Track track, u64 tick, f32 dtSeconds)
{
    if (!track.pointer || track.pointer == FREED)
        return false;

    pthread_mutex_lock(trLock(track));
    if (trState(track) != ANIM_STATE_RUNNING || trKeyCount(track) == 0u) {
        pthread_mutex_unlock(trLock(track));
        return false;
    }

    f32 dur = kfTime(trKeyConstAt(track, trKeyCount(track) - 1u));
    if (dur <= 0.0001f) {
        trSetState(track, ANIM_STATE_FINISHED);
        evaluateLocked(track);
        pthread_mutex_unlock(trLock(track));
        return false;
    }

    f32 dt = dtSeconds;
    if (dt < 0.0f)
        dt = 0.0f;
    if (dt > 0.1f)
        dt = 0.1f;

    f32 cur = trCurrentTime(track) + (trReversed(track) ? -dt : dt);
    bool done = false;

    if (!trReversed(track) && cur >= dur) {
        if (trPingPong(track)) {
            cur = dur - (cur - dur);
            if (cur < 0.0f)
                cur = 0.0f;
            trSetReversed(track, true);
        } else if (trLoopEnabled(track)) {
            cur = fmodf(cur, dur);
        } else {
            cur = dur;
            done = true;
        }
    } else if (trReversed(track) && cur <= 0.0f) {
        if (trPingPong(track)) {
            cur = -cur;
            if (cur > dur)
                cur = dur;
            trSetReversed(track, false);
        } else if (trLoopEnabled(track)) {
            cur = dur;
        } else {
            cur = 0.0f;
            done = true;
        }
    }

    trSetCurrentTime(track, cur);
    if (done)
        trSetState(track, ANIM_STATE_FINISHED);
    evaluateLocked(track);

    TimeCache c = trCache(track);
    if (c.pointer && c.pointer != FREED) {
        TrackSnapshot s = trSnap(track);
        (discard) TimeCache_record(c, tick, cur, &s, sizeof(TrackSnapshot));
    }

    pthread_mutex_unlock(trLock(track));
    return !done;
}

TrackSnapshot Track_readSnapshot(Track track)
{
    TrackSnapshot out;
    memset(&out, 0, sizeof(TrackSnapshot));
    if (!track.pointer || track.pointer == FREED)
        return out;

    pthread_mutex_lock(trLock(track));
    out = trSnap(track);
    pthread_mutex_unlock(trLock(track));
    return out;
}

f32 Track_value(Track track)
{
    TrackSnapshot s = Track_readSnapshot(track);
    return tsnapVal(&s);
}

f32 Track_velocity(Track track)
{
    TrackSnapshot s = Track_readSnapshot(track);
    return tsnapVel(&s);
}

u32 Track_color(Track track)
{
    TrackSnapshot s = Track_readSnapshot(track);
    return tsnapColor(&s);
}

f32 Track_time(Track track)
{
    TrackSnapshot s = Track_readSnapshot(track);
    return tsnapTime(&s);
}

f32 Track_duration(Track track)
{
    if (!track.pointer || track.pointer == FREED)
        return 0.0f;

    pthread_mutex_lock(trLock(track));
    u32 n = trKeyCount(track);
    f32 d = n > 0u ? kfTime(trKeyConstAt(track, n - 1u)) : 0.0f;
    pthread_mutex_unlock(trLock(track));
    return d;
}

AnimState Track_state(Track track)
{
    TrackSnapshot s = Track_readSnapshot(track);
    return tsnapState(&s);
}
