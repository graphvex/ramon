#ifndef RAMON_TIME_LOOP_INTERNAL_H
#define RAMON_TIME_LOOP_INTERNAL_H

#include "time/loop.h"
#include <pthread.h>

enum {
    SIM_LOOP_MAX_STEPPERS = 256
};

/**
 * One registered stepper entry inside SimLoop.
 *
 * SimStepFn fn  - callback invoked on the background loop thread
 * any userdata  - caller-owned context pointer
 * bool occupied - true while slot is registered
 */
typedef struct SimStepper {
    SimStepFn fn;
    any userdata;
    bool occupied;
} SimStepper;

/**
 * Dedicated background simulation/animation loop state backed by vexspoke Timer.
 *
 * Timer timer                              - owned vexspoke Timer (thread + Clock)
 * pthread_mutex_t lock                     - guards stepper table and state
 * SimStepper steppers[SIM_LOOP_MAX_STEPPERS] - fixed-capacity stepper registry
 * f32 fixedDt                              - fixed simulation step (seconds)
 * f32 timeScale                            - virtual timescale multiplier
 * f32 simTime                              - accumulated simulation time
 * u64 tick                                 - monotonic simulation tick count
 * bool fixedStep                           - true = fixedDt * scale, false = Timer Clock dt
 * bool paused                              - true while simulation is frozen
 * bool active                              - true while any stepper needs ticks
 */
struct SimLoopData {
    Timer timer;
    pthread_mutex_t lock;
    SimStepper steppers[SIM_LOOP_MAX_STEPPERS];
    f32 fixedDt;
    f32 timeScale;
    f32 simTime;
    u64 tick;
    bool fixedStep;
    bool paused;
    bool active;
};

#endif
