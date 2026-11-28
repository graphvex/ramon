#ifndef RAMON_MOVE_BODY_INTERNAL_H
#define RAMON_MOVE_BODY_INTERNAL_H

#include "move/body.h"
#include <pthread.h>

/**
 * Private state of a 2D/3D Body.
 *
 * pthread_mutex_t lock - synchronizes World background ticks & main reads
 * BodyKind kind        - STATIC, KINEMATIC, or DYNAMIC
 * Bound bound          - local collision bound
 * vec3f position       - current world position
 * vec3f velocity       - current linear velocity
 * vec3f forceAccum     - accumulated external force for next step
 * f32 mass             - body mass (0 for static/kinematic)
 * f32 invMass          - 1 / mass (0 for static/kinematic)
 * f32 restitution      - bounciness [0, 1]
 * f32 friction         - surface friction [0, 1]
 * f32 sleepTimer       - seconds spent below sleep velocity threshold
 * bool is2D            - true to clamp Z axis to 0
 * bool sleeping        - true when settled at rest
 * BodySnapshot snap    - latest published snapshot
 */
struct Body {
    pthread_mutex_t lock;
    BodyKind kind;
    Bound bound;
    vec3f position;
    vec3f velocity;
    vec3f forceAccum;
    f32 mass;
    f32 invMass;
    f32 restitution;
    f32 friction;
    f32 sleepTimer;
    bool is2D;
    bool sleeping;
    BodySnapshot snap;
};

/** Internal World-only integration helpers (called on SimLoop thread). */
fn Body_internalStepPrep(Body *b, vec3f fieldAccel, f32 dt);
fn Body_internalApplyCorrection(Body *b, vec3f posDelta, vec3f velDelta);
fn Body_internalUpdateSleep(Body *b, f32 dt);
fn Body_internalPublish(Body *b);
fn Body_internalRestore(Body *b, const BodySnapshot *snap);

#endif
