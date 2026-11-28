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
 * Dedicated background fixed-timestep simulation loop state.
 *
 * pthread_t thread                         - background simulation thread
 * pthread_mutex_t lock                     - guards stepper table and state
 * pthread_cond_t wakeCond                  - parks thread at 0% CPU when idle
 * SimStepper steppers[SIM_LOOP_MAX_STEPPERS] - fixed-capacity stepper registry
 * f32 fixedDt                              - fixed simulation step (seconds)
 * f32 timeScale                            - virtual timescale multiplier
 * f32 simTime                              - accumulated simulation time
 * u64 tick                                 - monotonic simulation tick count
 * bool threadStarted                       - true while pthread is alive
 * bool stopRequested                       - true when shutdown is requested
 * bool paused                              - true while simulation is frozen
 * bool active                              - true while any stepper needs ticks
 */
struct SimLoop {
    pthread_t thread;
    pthread_mutex_t lock;
    pthread_cond_t wakeCond;
    SimStepper steppers[SIM_LOOP_MAX_STEPPERS];
    f32 fixedDt;
    f32 timeScale;
    f32 simTime;
    u64 tick;
    bool threadStarted;
    bool stopRequested;
    bool paused;
    bool active;
};

#endif
