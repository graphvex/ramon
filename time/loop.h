#ifndef RAMON_TIME_LOOP_H
#define RAMON_TIME_LOOP_H

/**
 * ramon/time/loop.h -- dedicated background simulation and animation loops
 * backed by vexspoke's Timer (thread + owned Clock).
 *
 * Ramon ships two distinct timelines:
 * - Physics loop (SimLoop_physics / SimLoop_default): fixed-timestep (60 Hz
 *   default) deterministic calculations for gravity, bounds, and bodies.
 * - Animation loop (SimLoop_animation): continuous refresh-rate (120 Hz
 *   default) linear interpolation for color shifts, opacity, and tweens.
 */

#include "vex.h"
#include "vexspoke/time/timer.h"

;;CLASSNAME("SimLoop")
CLASS(SimLoop);

static inline SimLoop SimLoop_zero()
{
    SimLoop out;
    out.id = 0;
    out.pointer = nullptr;
    return out;
}

typedef bool (*SimStepFn)(u64 tick, f32 dtSeconds, any userdata);

SimLoop SimLoop_0();
SimLoop SimLoop_1(f32 tickRateHz);
#define SimLoop(...) CONSTRUCTOR_DISPATCH(SimLoop, __VA_ARGS__)
fn SimLoop_destroy(SimLoop *loop);

/** Lazy process-wide default physics simulation loop (60 Hz fixed step). */
SimLoop SimLoop_default();
SimLoop SimLoop_physics();
fn SimLoop_shutdownDefault();

/** Lazy process-wide animation loop (120 Hz continuous linear dt). */
SimLoop SimLoop_animation();
fn SimLoop_shutdownAnimation();

/** Thread lifecycle & wakeup */
bool SimLoop_start(SimLoop loop);
fn SimLoop_stop(SimLoop loop);
fn SimLoop_wake(SimLoop loop);

/** Registration (returns slot id >= 0 or -1 if full) */
i32 SimLoop_register(SimLoop loop, SimStepFn stepFn, any userdata);
fn SimLoop_unregister(SimLoop loop, i32 slotId);

/** Playback, fixed vs continuous mode, & deterministic stepping */
fn SimLoop_setPaused(SimLoop loop, bool paused);
fn SimLoop_setTimeScale(SimLoop loop, f32 scale);
fn SimLoop_setFixedStep(SimLoop loop, bool fixedStep);
bool SimLoop_stepOnce(SimLoop loop);
fn SimLoop_rewindTick(SimLoop loop, u64 tick, f32 simTime);

/** Borrowed Timer and owned Clock accessors */
Timer SimLoop_timer(SimLoop loop);
Clock *SimLoop_clock(SimLoop loop);

/** Queries */
bool SimLoop_isRunning(SimLoop loop);
bool SimLoop_isPaused(SimLoop loop);
bool SimLoop_isFixedStep(SimLoop loop);
bool SimLoop_hasActive(SimLoop loop);
u64 SimLoop_tick(SimLoop loop);
f32 SimLoop_simTime(SimLoop loop);
f32 SimLoop_fixedDt(SimLoop loop);
f32 SimLoop_timeScale(SimLoop loop);

#endif
