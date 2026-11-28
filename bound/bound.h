#ifndef RAMON_BOUND_BOUND_H
#define RAMON_BOUND_BOUND_H

/**
 * ramon/bound/bound.h -- 2D and 3D collision bounds (Circle, AABB2D, Sphere,
 * Box3D) and narrowphase contact manifold tests built on lib/vector/vector.h.
 */

#include "vex.h"
#include "vector/vector.h"

;;CLASSNAME("BoundKind")

/**
 * Collision shape kind (2D or 3D).
 */
typedef enum BoundKind {
    BOUND_NONE   = 0,
    BOUND_CIRCLE = 1,
    BOUND_AABB2D = 2,
    BOUND_SPHERE = 3,
    BOUND_BOX3D  = 4
} BoundKind;

;;CLASSNAME("Bound")

/**
 * Local-space collision bound attached to a Body.
 *
 * BoundKind kind    - shape kind
 * vec3f halfExtents - half-width/height/depth (circle/sphere uses x as radius)
 * vec3f offset      - local offset from body position
 */
typedef struct Bound {
    BoundKind kind;
    vec3f halfExtents;
    vec3f offset;
} Bound;

;;CLASSNAME("BoundContact")

/**
 * Narrowphase overlap result between two Positioned Bounds (A and B).
 *
 * bool hit     - true when overlapping
 * vec3f normal - unit separation normal pointing from A toward B
 * f32 depth    - penetration depth (>= 0)
 * vec3f point  - approximate world-space contact point
 */
typedef struct BoundContact {
    bool hit;
    vec3f normal;
    f32 depth;
    vec3f point;
} BoundContact;

Bound Bound_circle(f32 radius);
Bound Bound_aabb2d(f32 halfW, f32 halfH);
Bound Bound_sphere(f32 radius);
Bound Bound_box3d(f32 halfX, f32 halfY, f32 halfZ);
Bound Bound_withOffset(Bound b, vec3f offset);

BoundContact Bound_test(Bound a, vec3f posA, Bound b, vec3f posB);
bool Bound_containsPoint(Bound b, vec3f pos, vec3f point);

BoundKind Bound_kind(Bound b);
vec3f Bound_halfExtents(Bound b);
f32 Bound_radius(Bound b);

#endif
