#include "vex.h"
#include "time/loop_internal.h"
#include "nio/ramon_memory.h"

#include <math.h>
#include <string.h>

;;DEFINITION
/**
 * ============================================================================
 * DEFINITION: SimLoop (graphvex/ramon/time/loop.c)
 * ============================================================================
 * Dedicated off-main-thread simulation and animation loop for ramon backed by
 * vexspoke's Timer (thread + owned nanosecond Clock). Provides two distinct
 * default timelines: SimLoop_physics (60 Hz fixed-step deterministic physics)
 * and SimLoop_animation (120 Hz continuous linear dt for color shifts, opacity,
 * and tweens). Parks at 0% CPU when every registered stepper settles.
 * ============================================================================
 */

;;OVERVIEW
/**
 * ============================================================================
 * CLASS: SimLoop (ramon/time/loop.c)
 * ============================================================================
 * Timer-backed background worker loop + deterministic manual step entry.
 *
 * --CONSTRUCTORS-------------------------
 * public   SimLoop_0(...)            creates 60 Hz fixed-step simulation loop
 * public   SimLoop_1(...)            creates loop at custom tickRateHz
 *
 * --FUNCTIONS----------------------------
 * public   SimLoop_destroy(...)      stops Timer and frees loop
 * public   SimLoop_default(...)      returns/starts default 60 Hz physics loop
 * public   SimLoop_physics(...)      alias for default 60 Hz physics loop
 * public   SimLoop_shutdownDefault   shuts down default physics loop
 * public   SimLoop_animation(...)    returns/starts 120 Hz linear animation loop
 * public   SimLoop_shutdownAnimation shuts down default animation loop
 * public   SimLoop_start(...)        starts owned Timer thread
 * public   SimLoop_stop(...)         stops owned Timer thread (bounded wait)
 * public   SimLoop_wake(...)         marks active and wakes Timer
 * public   SimLoop_register(...)     registers a stepper callback
 * public   SimLoop_unregister(...)   removes a stepper callback
 * public   SimLoop_stepOnce(...)     runs one deterministic fixed step
 * public   SimLoop_rewindTick(...)   rewinds tick counter and simTime
 *
 * --GETTERS------------------------------
 * public   SimLoop_timer(...)        returns owned vexspoke Timer
 * public   SimLoop_clock(...)        returns Timer's owned Clock
 * public   SimLoop_isRunning(...)    reports Timer running state
 * public   SimLoop_isPaused(...)     reports paused state
 * public   SimLoop_isFixedStep(...)  reports fixed vs continuous dt mode
 * public   SimLoop_hasActive(...)    reports active stepper flag
 * public   SimLoop_tick(...)         monotonic tick count
 * public   SimLoop_simTime(...)      accumulated virtual seconds
 * public   SimLoop_fixedDt(...)      configured fixed step seconds
 * public   SimLoop_timeScale(...)    configured virtual timescale
 *
 * --SETTERS------------------------------
 * public   SimLoop_setPaused(...)    pauses/resumes Timer and Clock
 * public   SimLoop_setTimeScale(...) updates timescale on loop and Clock
 * public   SimLoop_setFixedStep(...) toggles fixed vs continuous dt
 * ============================================================================
 */

static SimLoop *s_defaultLoop = nullptr;
static SimLoop *s_animationLoop = nullptr;

;;GETTER
static Timer *slTimer(const SimLoop *l)
{
    if (!l)
        return nullptr;

    return (*l).timer;
}

;;SETTER
static fn slSetTimer(SimLoop *l, Timer *t)
{
    if (!l)
        return;

    (*l).timer = t;
}

;;GETTER
static pthread_mutex_t *slLock(SimLoop *l)
{
    if (!l)
        return nullptr;

    return &(*l).lock;
}

;;GETTER
static SimStepper *slStepperAt(SimLoop *l, u32 idx)
{
    if (!l || idx >= SIM_LOOP_MAX_STEPPERS)
        return nullptr;

    return &(*l).steppers[idx];
}

;;GETTER
static f32 slFixedDt(const SimLoop *l)
{
    if (!l)
        return 1.0f / 60.0f;

    return (*l).fixedDt;
}

;;GETTER
static f32 slTimeScale(const SimLoop *l)
{
    if (!l)
        return 1.0f;

    return (*l).timeScale;
}

;;GETTER
static f32 slSimTime(const SimLoop *l)
{
    if (!l)
        return 0.0f;

    return (*l).simTime;
}

;;GETTER
static u64 slTick(const SimLoop *l)
{
    if (!l)
        return 0u;

    return (*l).tick;
}

;;GETTER
static bool slFixedStep(const SimLoop *l)
{
    if (!l)
        return true;

    return (*l).fixedStep;
}

;;SETTER
static fn slSetFixedStepFlag(SimLoop *l, bool fixed)
{
    if (!l)
        return;

    (*l).fixedStep = fixed;
}

;;GETTER
static bool slPaused(const SimLoop *l)
{
    if (!l)
        return false;

    return (*l).paused;
}

;;GETTER
static bool slActive(const SimLoop *l)
{
    if (!l)
        return false;

    return (*l).active;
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

;;GETTER
static bool stOccupied(const SimStepper *s)
{
    if (!s)
        return false;

    return (*s).occupied;
}

;;GETTER
static SimStepFn stFn(const SimStepper *s)
{
    if (!s)
        return nullptr;

    return (*s).fn;
}

;;GETTER
static any stUserdata(const SimStepper *s)
{
    if (!s)
        return nullptr;

    return (*s).userdata;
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

static bool runOneStepLocked(SimLoop *loop, f32 dt)
{
    if (!isfinite(dt) || dt < 0.0f)
        dt = 0.0f;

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

static bool simLoopOnTimerTick(Timer *timer, d64 dtSeconds, u64 tickIndex, any userdata)
{
    (discard) timer;
    (discard) tickIndex;
    SimLoop *loop = (SimLoop*) userdata;
    if (!loop)
        return false;

    pthread_mutex_lock(slLock(loop));
    if (slPaused(loop) || !slActive(loop)) {
        pthread_mutex_unlock(slLock(loop));
        return false;
    }

    f32 dt = 0.0f;
    if (slFixedStep(loop)) {
        dt = slFixedDt(loop) * slTimeScale(loop);
    } else {
        dt = (f32) dtSeconds;
        if (dt > 0.1f)
            dt = 0.1f;

        if (dt <= 0.0f)
            dt = slFixedDt(loop) * slTimeScale(loop);
    }

    bool keepGoing = runOneStepLocked(loop, dt);
    pthread_mutex_unlock(slLock(loop));
    return keepGoing;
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
    slSetTiming(l, 1.0f / hz, 1.0f);
    slSetClockState(l, 0u, 0.0f);
    slSetFixedStepFlag(l, true);
    slSetPausedFlag(l, false);
    slSetActive(l, false);

    Timer *t = Timer((d64) hz, simLoopOnTimerTick, l);
    if (!t) {
        pthread_mutex_destroy(slLock(l));
        MemoryArena_free(Ramon_arena(), l);
        return nullptr;
    }
    slSetTimer(l, t);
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

    Timer *t = slTimer(loop);
    slSetTimer(loop, nullptr);
    if (t)
        Timer_destroy(t);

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

SimLoop *SimLoop_physics()
{
    return SimLoop_default();
}

fn SimLoop_shutdownDefault()
{
    if (s_defaultLoop != nullptr) {
        SimLoop_destroy(s_defaultLoop);
        s_defaultLoop = nullptr;
    }
}

SimLoop *SimLoop_animation()
{
    if (s_animationLoop == nullptr) {
        s_animationLoop = SimLoop_1(120.0f);
        if (s_animationLoop) {
            SimLoop_setFixedStep(s_animationLoop, false);
            (discard) SimLoop_start(s_animationLoop);
        }
    }
    return s_animationLoop;
}

fn SimLoop_shutdownAnimation()
{
    if (s_animationLoop != nullptr) {
        SimLoop_destroy(s_animationLoop);
        s_animationLoop = nullptr;
    }
}

bool SimLoop_start(SimLoop *loop)
{
    if (!loop)
        return false;

    return Timer_start(slTimer(loop));
}

fn SimLoop_stop(SimLoop *loop)
{
    if (!loop)
        return;

    Timer_stop(slTimer(loop));
}

fn SimLoop_wake(SimLoop *loop)
{
    if (!loop)
        return;

    pthread_mutex_lock(slLock(loop));
    slSetActive(loop, true);
    pthread_mutex_unlock(slLock(loop));
    Timer_wake(slTimer(loop));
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
    if (found >= 0)
        slSetActive(loop, true);

    pthread_mutex_unlock(slLock(loop));
    if (found >= 0)
        Timer_wake(slTimer(loop));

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
    bool shouldWake = !paused && slActive(loop);
    pthread_mutex_unlock(slLock(loop));
    Timer_setPaused(slTimer(loop), paused);
    if (shouldWake)
        Timer_wake(slTimer(loop));
}

fn SimLoop_setTimeScale(SimLoop *loop, f32 scale)
{
    if (!loop)
        return;

    f32 clamped = (isfinite(scale) && scale >= 0.0f) ? scale : 0.0f;
    pthread_mutex_lock(slLock(loop));
    slSetTiming(loop, slFixedDt(loop), clamped);
    pthread_mutex_unlock(slLock(loop));
    Timer_setTimeScale(slTimer(loop), (d64) clamped);
}

fn SimLoop_setFixedStep(SimLoop *loop, bool fixedStep)
{
    if (!loop)
        return;

    pthread_mutex_lock(slLock(loop));
    slSetFixedStepFlag(loop, fixedStep);
    pthread_mutex_unlock(slLock(loop));
}

bool SimLoop_stepOnce(SimLoop *loop)
{
    if (!loop)
        return false;

    pthread_mutex_lock(slLock(loop));
    f32 dt = slFixedDt(loop) * slTimeScale(loop);
    bool anyActive = runOneStepLocked(loop, dt);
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

Timer *SimLoop_timer(SimLoop *loop)
{
    return slTimer(loop);
}

Clock *SimLoop_clock(SimLoop *loop)
{
    return Timer_clock(slTimer(loop));
}

bool SimLoop_isRunning(const SimLoop *loop)
{
    if (!loop)
        return false;

    return Timer_isRunning(slTimer(loop));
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

bool SimLoop_isFixedStep(const SimLoop *loop)
{
    if (!loop)
        return true;

    SimLoop *mut = (SimLoop*) loop;
    pthread_mutex_lock(slLock(mut));
    bool f = slFixedStep(loop);
    pthread_mutex_unlock(slLock(mut));
    return f;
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
