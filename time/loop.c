#include "vex.h"
#include "re/type/re_type.h"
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

private SimLoop s_defaultLoop = { 0 };
private SimLoop s_animationLoop = { 0 };

;;GETTER
private Timer slTimer(SimLoop l)
{
    SimLoopData *d = l.pointer;
    if (!d || d == FREED)
        return Timer_zero();

    return (*d).timer;
}

;;SETTER
private fn slSetTimer(SimLoop l, Timer t)
{
    SimLoopData *d = l.pointer;
    if (!d || d == FREED)
        return;

    (*d).timer = t;
}

;;GETTER
private pthread_mutex_t *slLock(SimLoop l)
{
    SimLoopData *d = l.pointer;
    if (!d || d == FREED)
        return nullptr;

    return &(*d).lock;
}

;;GETTER
private SimStepper *slStepperAt(SimLoop l, u32 idx)
{
    SimLoopData *d = l.pointer;
    if (!d || d == FREED || idx >= SIM_LOOP_MAX_STEPPERS)
        return nullptr;

    return &(*d).steppers[idx];
}

;;GETTER
private f32 slFixedDt(SimLoop l)
{
    SimLoopData *d = l.pointer;
    if (!d || d == FREED)
        return 1.0f / 60.0f;

    return (*d).fixedDt;
}

;;GETTER
private f32 slTimeScale(SimLoop l)
{
    SimLoopData *d = l.pointer;
    if (!d || d == FREED)
        return 1.0f;

    return (*d).timeScale;
}

;;GETTER
private f32 slSimTime(SimLoop l)
{
    SimLoopData *d = l.pointer;
    if (!d || d == FREED)
        return 0.0f;

    return (*d).simTime;
}

;;GETTER
private u64 slTick(SimLoop l)
{
    SimLoopData *d = l.pointer;
    if (!d || d == FREED)
        return 0u;

    return (*d).tick;
}

;;GETTER
private bool slFixedStep(SimLoop l)
{
    SimLoopData *d = l.pointer;
    if (!d || d == FREED)
        return true;

    return (*d).fixedStep;
}

;;SETTER
private fn slSetFixedStepFlag(SimLoop l, bool fixed)
{
    SimLoopData *d = l.pointer;
    if (!d || d == FREED)
        return;

    (*d).fixedStep = fixed;
}

;;GETTER
private bool slPaused(SimLoop l)
{
    SimLoopData *d = l.pointer;
    if (!d || d == FREED)
        return false;

    return (*d).paused;
}

;;GETTER
private bool slActive(SimLoop l)
{
    SimLoopData *d = l.pointer;
    if (!d || d == FREED)
        return false;

    return (*d).active;
}

;;SETTER
private fn slSetTiming(SimLoop l, f32 fixedDt, f32 timeScale)
{
    SimLoopData *d = l.pointer;
    if (!d || d == FREED)
        return;

    (*d).fixedDt = fixedDt;
    (*d).timeScale = timeScale;
}

;;SETTER
private fn slSetClockState(SimLoop l, u64 tick, f32 simTime)
{
    SimLoopData *d = l.pointer;
    if (!d || d == FREED)
        return;

    (*d).tick = tick;
    (*d).simTime = simTime;
}

;;SETTER
private fn slSetActive(SimLoop l, bool active)
{
    SimLoopData *d = l.pointer;
    if (!d || d == FREED)
        return;

    (*d).active = active;
}

;;SETTER
private fn slSetPausedFlag(SimLoop l, bool paused)
{
    SimLoopData *d = l.pointer;
    if (!d || d == FREED)
        return;

    (*d).paused = paused;
}

;;GETTER
private bool stOccupied(const SimStepper *s)
{
    if (!s)
        return false;

    return (*s).occupied;
}

;;GETTER
private SimStepFn stFn(const SimStepper *s)
{
    if (!s)
        return nullptr;

    return (*s).fn;
}

;;GETTER
private any stUserdata(const SimStepper *s)
{
    if (!s)
        return nullptr;

    return (*s).userdata;
}

;;SETTER
private fn stSet(SimStepper *s, SimStepFn fnCb, any ud, bool occ)
{
    if (!s)
        return;

    (*s).fn = fnCb;
    (*s).userdata = ud;
    (*s).occupied = occ;
}

private bool runOneStepLocked(SimLoop loop, f32 dt)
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

private bool simLoopOnTimerTick(Timer timer, d64 dtSeconds, u64 tickIndex, any userdata)
{
    (discard) timer;
    (discard) tickIndex;
    SimLoopData *ld = (SimLoopData*) userdata;
    if (!ld || ld == FREED)
        return false;

    SimLoop loop = SimLoop_zero();
    loop.id = TYPE_BYTE_ARRAY;
    loop.pointer = ld;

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
SimLoop SimLoop_1(f32 tickRateHz)
{
    f32 hz = tickRateHz > 1.0f ? tickRateHz : 60.0f;
    SimLoopData *d = (SimLoopData*) MemoryArena_alloc(
        Ramon_arena(), TYPE_BYTE_ARRAY, sizeof(SimLoopData));
    if (!d)
        return SimLoop_zero();

    memset(d, 0, sizeof(SimLoopData));
    SimLoop l = SimLoop_zero();
    l.id = TYPE_BYTE_ARRAY;
    l.pointer = d;

    pthread_mutex_init(slLock(l), nullptr);
    slSetTiming(l, 1.0f / hz, 1.0f);
    slSetClockState(l, 0u, 0.0f);
    slSetFixedStepFlag(l, true);
    slSetPausedFlag(l, false);
    slSetActive(l, false);

    Timer t = Timer((d64) hz, simLoopOnTimerTick, d);
    if (!t.pointer) {
        pthread_mutex_destroy(slLock(l));
        MemoryArena_free(Ramon_arena(), d);
        return SimLoop_zero();
    }
    slSetTimer(l, t);
    return l;
}

;;CONSTRUCTOR
SimLoop SimLoop_0()
{
    return SimLoop_1(60.0f);
}

;;DECONSTRUCT
fn SimLoop_destroy(SimLoop *loop)
{
    if (!loop)
        return;

    SimLoop h = *loop;
    if (!h.pointer || h.pointer == FREED)
        return;

    Timer t = slTimer(*loop);
    slSetTimer(*loop, Timer_zero());
    if (t.pointer && t.pointer != FREED)
        (discard) Timer_destroy(t);

    pthread_mutex_destroy(slLock(*loop));
    (discard) Object_free(*loop);
}

SimLoop SimLoop_default()
{
    if (!s_defaultLoop.pointer || s_defaultLoop.pointer == FREED) {
        s_defaultLoop = SimLoop_1(60.0f);
        if (s_defaultLoop.pointer)
            (discard) SimLoop_start(s_defaultLoop);
    }
    return s_defaultLoop;
}

SimLoop SimLoop_physics()
{
    return SimLoop_default();
}

fn SimLoop_shutdownDefault()
{
    if (s_defaultLoop.pointer && s_defaultLoop.pointer != FREED) {
        SimLoop_destroy(&s_defaultLoop);
        s_defaultLoop = SimLoop_zero();
    }
}

SimLoop SimLoop_animation()
{
    if (!s_animationLoop.pointer || s_animationLoop.pointer == FREED) {
        s_animationLoop = SimLoop_1(120.0f);
        if (s_animationLoop.pointer) {
            SimLoop_setFixedStep(s_animationLoop, false);
            (discard) SimLoop_start(s_animationLoop);
        }
    }
    return s_animationLoop;
}

fn SimLoop_shutdownAnimation()
{
    if (s_animationLoop.pointer && s_animationLoop.pointer != FREED) {
        SimLoop_destroy(&s_animationLoop);
        s_animationLoop = SimLoop_zero();
    }
}

bool SimLoop_start(SimLoop loop)
{
    if (!loop.pointer || loop.pointer == FREED)
        return false;

    return Timer_start(slTimer(loop));
}

fn SimLoop_stop(SimLoop loop)
{
    if (!loop.pointer || loop.pointer == FREED)
        return;

    Timer_stop(slTimer(loop));
}

fn SimLoop_wake(SimLoop loop)
{
    if (!loop.pointer || loop.pointer == FREED)
        return;

    pthread_mutex_lock(slLock(loop));
    slSetActive(loop, true);
    pthread_mutex_unlock(slLock(loop));
    Timer_wake(slTimer(loop));
}

i32 SimLoop_register(SimLoop loop, SimStepFn stepFn, any userdata)
{
    if (!loop.pointer || loop.pointer == FREED || !stepFn)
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

fn SimLoop_unregister(SimLoop loop, i32 slotId)
{
    if (!loop.pointer || loop.pointer == FREED || slotId < 0 || slotId >= SIM_LOOP_MAX_STEPPERS)
        return;

    pthread_mutex_lock(slLock(loop));
    SimStepper *st = slStepperAt(loop, (u32) slotId);
    stSet(st, nullptr, nullptr, false);
    pthread_mutex_unlock(slLock(loop));
}

fn SimLoop_setPaused(SimLoop loop, bool paused)
{
    if (!loop.pointer || loop.pointer == FREED)
        return;

    pthread_mutex_lock(slLock(loop));
    slSetPausedFlag(loop, paused);
    bool shouldWake = !paused && slActive(loop);
    pthread_mutex_unlock(slLock(loop));
    Timer_setPaused(slTimer(loop), paused);
    if (shouldWake)
        Timer_wake(slTimer(loop));
}

fn SimLoop_setTimeScale(SimLoop loop, f32 scale)
{
    if (!loop.pointer || loop.pointer == FREED)
        return;

    f32 clamped = (isfinite(scale) && scale >= 0.0f) ? scale : 0.0f;
    pthread_mutex_lock(slLock(loop));
    slSetTiming(loop, slFixedDt(loop), clamped);
    pthread_mutex_unlock(slLock(loop));
    Timer_setTimeScale(slTimer(loop), (d64) clamped);
}

fn SimLoop_setFixedStep(SimLoop loop, bool fixedStep)
{
    if (!loop.pointer || loop.pointer == FREED)
        return;

    pthread_mutex_lock(slLock(loop));
    slSetFixedStepFlag(loop, fixedStep);
    pthread_mutex_unlock(slLock(loop));
}

bool SimLoop_stepOnce(SimLoop loop)
{
    if (!loop.pointer || loop.pointer == FREED)
        return false;

    pthread_mutex_lock(slLock(loop));
    f32 dt = slFixedDt(loop) * slTimeScale(loop);
    bool anyActive = runOneStepLocked(loop, dt);
    pthread_mutex_unlock(slLock(loop));
    return anyActive;
}

fn SimLoop_rewindTick(SimLoop loop, u64 tick, f32 simTime)
{
    if (!loop.pointer || loop.pointer == FREED)
        return;

    pthread_mutex_lock(slLock(loop));
    slSetClockState(loop, tick, simTime);
    pthread_mutex_unlock(slLock(loop));
}

Timer SimLoop_timer(SimLoop loop)
{
    return slTimer(loop);
}

Clock *SimLoop_clock(SimLoop loop)
{
    return Timer_clock(slTimer(loop));
}

bool SimLoop_isRunning(SimLoop loop)
{
    if (!loop.pointer || loop.pointer == FREED)
        return false;

    return Timer_isRunning(slTimer(loop));
}

bool SimLoop_isPaused(SimLoop loop)
{
    if (!loop.pointer || loop.pointer == FREED)
        return false;

    pthread_mutex_lock(slLock(loop));
    bool p = slPaused(loop);
    pthread_mutex_unlock(slLock(loop));
    return p;
}

bool SimLoop_isFixedStep(SimLoop loop)
{
    if (!loop.pointer || loop.pointer == FREED)
        return true;

    pthread_mutex_lock(slLock(loop));
    bool f = slFixedStep(loop);
    pthread_mutex_unlock(slLock(loop));
    return f;
}

bool SimLoop_hasActive(SimLoop loop)
{
    if (!loop.pointer || loop.pointer == FREED)
        return false;

    pthread_mutex_lock(slLock(loop));
    bool a = slActive(loop);
    pthread_mutex_unlock(slLock(loop));
    return a;
}

u64 SimLoop_tick(SimLoop loop)
{
    if (!loop.pointer || loop.pointer == FREED)
        return 0u;

    pthread_mutex_lock(slLock(loop));
    u64 t = slTick(loop);
    pthread_mutex_unlock(slLock(loop));
    return t;
}

f32 SimLoop_simTime(SimLoop loop)
{
    if (!loop.pointer || loop.pointer == FREED)
        return 0.0f;

    pthread_mutex_lock(slLock(loop));
    f32 s = slSimTime(loop);
    pthread_mutex_unlock(slLock(loop));
    return s;
}

f32 SimLoop_fixedDt(SimLoop loop)
{
    return slFixedDt(loop);
}

f32 SimLoop_timeScale(SimLoop loop)
{
    if (!loop.pointer || loop.pointer == FREED)
        return 1.0f;

    pthread_mutex_lock(slLock(loop));
    f32 sc = slTimeScale(loop);
    pthread_mutex_unlock(slLock(loop));
    return sc;
}
