#ifndef RAMON_TIME_LOOP_H
#define RAMON_TIME_LOOP_H

/**
 * ramon/time/loop.h -- dedicated background fixed-timestep simulation loop.
 * Runs all registered Anim, Keyframe/Track, and physics steppers off the main
 * thread, parks at 0% CPU when every stepper is idle/settled, and supports
 * deterministic manual stepping and tick rewind.
 */

#include "vex.h"

;;CLASSNAME("SimLoop")

typedef struct SimLoop SimLoop;
typedef bool (*SimStepFn)(u64 tick, f32 dtSeconds, any userdata);

SimLoop *SimLoop_0();
SimLoop *SimLoop_1(f32 tickRateHz);
#define SimLoop(...) CONSTRUCTOR_DISPATCH(SimLoop, __VA_ARGS__)
fn SimLoop_destroy(SimLoop *loop);

/** Lazy process-wide default background simulation loop (60 Hz). */
SimLoop *SimLoop_default();
fn SimLoop_shutdownDefault();

/** Thread lifecycle & wakeup */
bool SimLoop_start(SimLoop *loop);
fn SimLoop_stop(SimLoop *loop);
fn SimLoop_wake(SimLoop *loop);

/** Registration (returns slot id >= 0 or -1 if full) */
i32 SimLoop_register(SimLoop *loop, SimStepFn stepFn, any userdata);
fn SimLoop_unregister(SimLoop *loop, i32 slotId);

/** Playback & deterministic stepping */
fn SimLoop_setPaused(SimLoop *loop, bool paused);
fn SimLoop_setTimeScale(SimLoop *loop, f32 scale);
bool SimLoop_stepOnce(SimLoop *loop);
fn SimLoop_rewindTick(SimLoop *loop, u64 tick, f32 simTime);

/** Queries */
bool SimLoop_isRunning(const SimLoop *loop);
bool SimLoop_isPaused(const SimLoop *loop);
bool SimLoop_hasActive(const SimLoop *loop);
u64 SimLoop_tick(const SimLoop *loop);
f32 SimLoop_simTime(const SimLoop *loop);
f32 SimLoop_fixedDt(const SimLoop *loop);
f32 SimLoop_timeScale(const SimLoop *loop);

#endif
