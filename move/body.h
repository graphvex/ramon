#ifndef RAMON_MOVE_BODY_H
#define RAMON_MOVE_BODY_H

/**
 * ramon/move/body.h -- 2D and 3D rigid body (STATIC, KINEMATIC, DYNAMIC)
 * with collision Bound, restitution/friction, sleep state, and thread-safe
 * BodySnapshot reads for UI/3D consumers.
 */

#include "vex.h"
#include "vector/vector.h"
#include "bound/bound.h"

;;CLASSNAME("BodyKind")

/**
 * Motion policy of a Body inside a World.
 *
 * BODY_STATIC    - immovable, infinite mass
 * BODY_KINEMATIC - moved by velocity/animation, infinite mass, pushes dynamic bodies
 * BODY_DYNAMIC   - integrated by gravity, forces, impulses, and collisions
 */
typedef enum BodyKind {
    BODY_STATIC    = 0,
    BODY_KINEMATIC = 1,
    BODY_DYNAMIC   = 2
} BodyKind;

;;CLASSNAME("BodySnapshot")

/**
 * Immutable thread-safe snapshot published by a Body for render/UI reads
 * and TimeCache backtracking.
 *
 * vec3f position - world position
 * vec3f velocity - linear velocity
 * bool sleeping  - true when body has settled to rest
 */
typedef struct BodySnapshot {
    vec3f position;
    vec3f velocity;
    bool sleeping;
} BodySnapshot;

;;CLASSNAME("Body")

typedef struct Body Body;

Body *Body_static(vec3f position, Bound bound);
Body *Body_kinematic(vec3f position, Bound bound);
Body *Body_dynamic(vec3f position, f32 mass, Bound bound);
fn Body_destroy(Body *body);

/** Configuration & impulses */
fn Body_set2D(Body *body, bool is2D);
fn Body_setPosition(Body *body, vec3f position);
fn Body_setVelocity(Body *body, vec3f velocity);
fn Body_applyForce(Body *body, vec3f force);
fn Body_applyImpulse(Body *body, vec3f impulse);
fn Body_setRestitution(Body *body, f32 restitution);
fn Body_setFriction(Body *body, f32 friction);
fn Body_setBound(Body *body, Bound bound);
fn Body_wake(Body *body);

/** Thread-safe reads */
BodySnapshot Body_readSnapshot(const Body *body);
vec3f Body_position(const Body *body);
vec3f Body_velocity(const Body *body);
bool Body_isSleeping(const Body *body);
bool Body_is2D(const Body *body);
BodyKind Body_kind(const Body *body);
Bound Body_bound(const Body *body);
f32 Body_mass(const Body *body);
f32 Body_invMass(const Body *body);
f32 Body_restitution(const Body *body);
f32 Body_friction(const Body *body);

#endif
