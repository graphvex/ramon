#include "vex.h"
#include "time/loop_internal.h"
#include "nio/ramon_memory.h"

#include <string.h>
#include <time.h>

;;DEFINITION
/**
 * ============================================================================
 * DEFINITION: SimLoop (graphvex/ramon/time/loop.c)
 * ============================================================================
 * Dedicated off-main-thread fixed-timestep simulation loop for ramon.
 * Executes registered Anim, Keyframe/Track, and physics steppers on its own
 * background pthread, parks on a condition variable (0% CPU) whenever every
 * stepper settles, and wakes immediately on command.
 * ============================================================================
 */

;;OVERVIEW
/**
 * ============================================================================
 * CLASS: SimLoop (ramon/time/loop.c)
 * ============================================================================
 * Fixed-timestep background worker loop + deterministic manual step entry.
 *
 * --CONSTRUCTORS-------------------------
 * public   SimLoop_0(...)            creates 60 Hz simulation loop
 * public   SimLoop_1(...)            creates loop at custom tickRateHz
 *
 * --FUNCTIONS----------------------------
 * public   SimLoop_destroy(...)      stops thread and frees loop
 * public   SimLoop_default(...)      returns/starts default 60 Hz loop
 * public   SimLoop_shutdownDefault(...) shuts down default background loop
 * public   SimLoop_start(...)        spawns background pthread
 * public   SimLoop_stop(...)         signals stop and joins pthread
 * public   SimLoop_wake(...)         marks active and wakes parked thread
 * public   SimLoop_register(...)     registers a stepper callback
 * public   SimLoop_unregister(...)   removes a stepper callback
 * public   SimLoop_setPaused(...)    freezes or resumes background stepping
 * public   SimLoop_setTimeScale(...) sets time multiplier
 * public   SimLoop_stepOnce(...)     runs one deterministic fixed step
 * public   SimLoop_rewindTick(...)   rewinds tick counter and simTime
 * ============================================================================
 */

static SimLoop *s_defaultLoop = nullptr;

;;GETTER
static pthread_mutex_t *slLock(SimLoop *l)
{
    return l ? &(*l).lock : nullptr;
}

;;GETTER
static pthread_cond_t *slCond(SimLoop *l)
{
    return l ? &(*l).wakeCond : nullptr;
}

;;GETTER
static pthread_t *slThread(SimLoop *l)
{
    return l ? &(*l).thread : nullptr;
}

;;GETTER
static SimStepper *slStepperAt(SimLoop *l, u32 idx)
{
    return (l && idx < SIM_LOOP_MAX_STEPPERS) ? &(*l).steppers[idx] : nullptr;
}

;;GETTER
static f32 slFixedDt(const SimLoop *l)
{
    return l ? (*l).fixedDt : (1.0f / 60.0f);
}

;;GETTER
static f32 slTimeScale(const SimLoop *l)
{
    return l ? (*l).timeScale : 1.0f;
}

;;GETTER
static f32 slSimTime(const SimLoop *l)
{
    return l ? (*l).simTime : 0.0f;
}

;;GETTER
static u64 slTick(const SimLoop *l)
{
    return l ? (*l).tick : 0u;
}

;;GETTER
static bool slThreadStarted(const SimLoop *l)
{
    return l ? (*l).threadStarted : false;
}

;;GETTER
static bool slStopRequested(const SimLoop *l)
{
    return l ? (*l).stopRequested : true;
}

;;GETTER
static bool slPaused(const SimLoop *l)
{
    return l ? (*l).paused : false;
}

;;GETTER
static bool slActive(const SimLoop *l)
{
    return l ? (*l).active : false;
}

;;SETTER
static fn slSetTiming(SimLoop *l, f32 fixedDt, f32 timeScale)
{
    if (!l)
        return;

    (*l).fixedDt = fixedDt;
    (*l).timeScale = timeScale;
}

;;SETTER
static fn slSetClockState(SimLoop *l, u64 tick, f32 simTime)
{
    if (!l)
        return;

    (*l).tick = tick;
    (*l).simTime = simTime;
}

;;SETTER
static fn slSetFlags(SimLoop *l, bool started, bool stopReq, bool paused, bool active)
{
    if (!l)
        return;

    (*l).threadStarted = started;
    (*l).stopRequested = stopReq;
    (*l).paused = paused;
    (*l).active = active;
}

;;SETTER
static fn slSetActive(SimLoop *l, bool active)
{
    if (!l)
        return;

    (*l).active = active;
}

;;SETTER
static fn slSetPausedFlag(SimLoop *l, bool paused)
{
    if (!l)
        return;

    (*l).paused = paused;
}

;;SETTER
static fn slSetStopFlag(SimLoop *l, bool stopReq)
{
    if (!l)
        return;

    (*l).stopRequested = stopReq;
}

;;SETTER
static fn slSetStartedFlag(SimLoop *l, bool started)
{
    if (!l)
        return;

    (*l).threadStarted = started;
}

;;GETTER
static bool stOccupied(const SimStepper *s)
{
    return s ? (*s).occupied : false;
}

;;GETTER
static SimStepFn stFn(const SimStepper *s)
{
    return s ? (*s).fn : nullptr;
}

;;GETTER
static any stUserdata(const SimStepper *s)
{
    return s ? (*s).userdata : nullptr;
}

;;SETTER
static fn stSet(SimStepper *s, SimStepFn fnCb, any ud, bool occ)
{
    if (!s)
        return;

    (*s).fn = fnCb;
    (*s).userdata = ud;
    (*s).occupied = occ;
}

static bool runOneTickLocked(SimLoop *loop)
{
    f32 dt = slFixedDt(loop) * slTimeScale(loop);
    u64 nextTick = slTick(loop) + 1u;
    f32 nextTime = slSimTime(loop) + dt;
    slSetClockState(loop, nextTick, nextTime);

    bool anyActive = false;
    for (u32 i = 0u; i < SIM_LOOP_MAX_STEPPERS; i++) {
        SimStepper *st = slStepperAt(loop, i);
        if (!stOccupied(st))
            continue;
        SimStepFn fnCb = stFn(st);
        if (fnCb && fnCb(nextTick, dt, stUserdata(st)))
            anyActive = true;
    }

    slSetActive(loop, anyActive);
    return anyActive;
}

static any simLoopWorker(any arg)
{
    SimLoop *loop = (SimLoop*) arg;
    if (!loop)
        return nullptr;

    pthread_mutex_lock(slLock(loop));
    while (!slStopRequested(loop)) {
        if (slPaused(loop) || !slActive(loop)) {
            pthread_cond_wait(slCond(loop), slLock(loop));
            continue;
        }

        (discard) runOneTickLocked(loop);
        if (slStopRequested(loop))
            break;

        f32 sleepSec = slFixedDt(loop);
        if (sleepSec < 0.001f)
            sleepSec = 0.001f;

        struct timespec ts;
        memset(&ts, 0, sizeof(ts));
        clock_gettime(CLOCK_REALTIME, &ts);
        i64 addNs = (i64) (sleepSec * 1000000000.0f);
        i64 totalNs = (i64) ts.tv_nsec + addNs;
        ts.tv_sec += (time_t) (totalNs / 1000000000ll);
        ts.tv_nsec = (long) (totalNs % 1000000000ll);
        pthread_cond_timedwait(slCond(loop), slLock(loop), &ts);
    }
    pthread_mutex_unlock(slLock(loop));
    return nullptr;
}

;;CONSTRUCTOR
SimLoop *SimLoop_1(f32 tickRateHz)
{
    f32 hz = tickRateHz > 1.0f ? tickRateHz : 60.0f;
    SimLoop *l = (SimLoop*) MemoryArena_alloc(Ramon_arena(), 0, sizeof(SimLoop));
    if (!l)
        return nullptr;

    memset(l, 0, sizeof(SimLoop));
    pthread_mutex_init(slLock(l), nullptr);
    pthread_cond_init(slCond(l), nullptr);
    slSetTiming(l, 1.0f / hz, 1.0f);
    slSetClockState(l, 0u, 0.0f);
    slSetFlags(l, false, false, false, false);
    return l;
}

;;CONSTRUCTOR
SimLoop *SimLoop_0()
{
    return SimLoop_1(60.0f);
}

;;DECONSTRUCT
fn SimLoop_destroy(SimLoop *loop)
{
    if (!loop)
        return;

    SimLoop_stop(loop);
    pthread_cond_destroy(slCond(loop));
    pthread_mutex_destroy(slLock(loop));
    MemoryArena_free(Ramon_arena(), loop);
}

SimLoop *SimLoop_default()
{
    if (s_defaultLoop == nullptr) {
        s_defaultLoop = SimLoop_1(60.0f);
        if (s_defaultLoop)
            (discard) SimLoop_start(s_defaultLoop);
    }
    return s_defaultLoop;
}

fn SimLoop_shutdownDefault()
{
    if (s_defaultLoop != nullptr) {
        SimLoop_destroy(s_defaultLoop);
        s_defaultLoop = nullptr;
    }
}

bool SimLoop_start(SimLoop *loop)
{
    if (!loop)
        return false;

    pthread_mutex_lock(slLock(loop));
    if (slThreadStarted(loop)) {
        pthread_mutex_unlock(slLock(loop));
        return true;
    }
    slSetStopFlag(loop, false);
    i32 rc = pthread_create(slThread(loop), nullptr, simLoopWorker, loop);
    if (rc == 0)
        slSetStartedFlag(loop, true);
    pthread_mutex_unlock(slLock(loop));
    return rc == 0;
}

fn SimLoop_stop(SimLoop *loop)
{
    if (!loop)
        return;

    pthread_mutex_lock(slLock(loop));
    bool started = slThreadStarted(loop);
    slSetStopFlag(loop, true);
    pthread_cond_broadcast(slCond(loop));
    pthread_mutex_unlock(slLock(loop));

    if (started) {
        pthread_join(*slThread(loop), nullptr);
        pthread_mutex_lock(slLock(loop));
        slSetStartedFlag(loop, false);
        pthread_mutex_unlock(slLock(loop));
    }
}

fn SimLoop_wake(SimLoop *loop)
{
    if (!loop)
        return;

    pthread_mutex_lock(slLock(loop));
    slSetActive(loop, true);
    pthread_cond_signal(slCond(loop));
    pthread_mutex_unlock(slLock(loop));
}

i32 SimLoop_register(SimLoop *loop, SimStepFn stepFn, any userdata)
{
    if (!loop || !stepFn)
        return -1;

    pthread_mutex_lock(slLock(loop));
    i32 found = -1;
    for (u32 i = 0u; i < SIM_LOOP_MAX_STEPPERS; i++) {
        SimStepper *st = slStepperAt(loop, i);
        if (!stOccupied(st)) {
            stSet(st, stepFn, userdata, true);
            found = (i32) i;
            break;
        }
    }
    if (found >= 0) {
        slSetActive(loop, true);
        pthread_cond_signal(slCond(loop));
    }
    pthread_mutex_unlock(slLock(loop));
    return found;
}

fn SimLoop_unregister(SimLoop *loop, i32 slotId)
{
    if (!loop || slotId < 0 || slotId >= SIM_LOOP_MAX_STEPPERS)
        return;

    pthread_mutex_lock(slLock(loop));
    SimStepper *st = slStepperAt(loop, (u32) slotId);
    stSet(st, nullptr, nullptr, false);
    pthread_mutex_unlock(slLock(loop));
}

fn SimLoop_setPaused(SimLoop *loop, bool paused)
{
    if (!loop)
        return;

    pthread_mutex_lock(slLock(loop));
    slSetPausedFlag(loop, paused);
    if (!paused && slActive(loop))
        pthread_cond_signal(slCond(loop));
    pthread_mutex_unlock(slLock(loop));
}

fn SimLoop_setTimeScale(SimLoop *loop, f32 scale)
{
    if (!loop)
        return;

    f32 clamped = scale < 0.0f ? 0.0f : scale;
    pthread_mutex_lock(slLock(loop));
    slSetTiming(loop, slFixedDt(loop), clamped);
    pthread_mutex_unlock(slLock(loop));
}

bool SimLoop_stepOnce(SimLoop *loop)
{
    if (!loop)
        return false;

    pthread_mutex_lock(slLock(loop));
    bool anyActive = runOneTickLocked(loop);
    pthread_mutex_unlock(slLock(loop));
    return anyActive;
}

fn SimLoop_rewindTick(SimLoop *loop, u64 tick, f32 simTime)
{
    if (!loop)
        return;

    pthread_mutex_lock(slLock(loop));
    slSetClockState(loop, tick, simTime);
    pthread_mutex_unlock(slLock(loop));
}

bool SimLoop_isRunning(const SimLoop *loop)
{
    if (!loop)
        return false;

    SimLoop *mut = (SimLoop*) loop;
    pthread_mutex_lock(slLock(mut));
    bool r = slThreadStarted(loop) && !slStopRequested(loop);
    pthread_mutex_unlock(slLock(mut));
    return r;
}

bool SimLoop_isPaused(const SimLoop *loop)
{
    if (!loop)
        return false;

    SimLoop *mut = (SimLoop*) loop;
    pthread_mutex_lock(slLock(mut));
    bool p = slPaused(loop);
    pthread_mutex_unlock(slLock(mut));
    return p;
}

bool SimLoop_hasActive(const SimLoop *loop)
{
    if (!loop)
        return false;

    SimLoop *mut = (SimLoop*) loop;
    pthread_mutex_lock(slLock(mut));
    bool a = slActive(loop);
    pthread_mutex_unlock(slLock(mut));
    return a;
}

u64 SimLoop_tick(const SimLoop *loop)
{
    if (!loop)
        return 0u;

    SimLoop *mut = (SimLoop*) loop;
    pthread_mutex_lock(slLock(mut));
    u64 t = slTick(loop);
    pthread_mutex_unlock(slLock(mut));
    return t;
}

f32 SimLoop_simTime(const SimLoop *loop)
{
    if (!loop)
        return 0.0f;

    SimLoop *mut = (SimLoop*) loop;
    pthread_mutex_lock(slLock(mut));
    f32 s = slSimTime(loop);
    pthread_mutex_unlock(slLock(mut));
    return s;
}

f32 SimLoop_fixedDt(const SimLoop *loop)
{
    return slFixedDt(loop);
}

f32 SimLoop_timeScale(const SimLoop *loop)
{
    if (!loop)
        return 1.0f;

    SimLoop *mut = (SimLoop*) loop;
    pthread_mutex_lock(slLock(mut));
    f32 sc = slTimeScale(loop);
    pthread_mutex_unlock(slLock(mut));
    return sc;
}
