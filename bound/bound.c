#include "vex.h"
#include "bound/bound.h"

#include <math.h>
#include <string.h>

;;DEFINITION
/**
 * ============================================================================
 * DEFINITION: Bound (graphvex/ramon/bound/bound.c)
 * ============================================================================
 * Stateless 2D and 3D narrowphase collision tests for Circle, AABB2D, Sphere,
 * and Box3D shapes using lib/vector/vector.h value types.
 * ============================================================================
 */

;;OVERVIEW
/**
 * ============================================================================
 * MODULE: Bound (ramon/bound/bound.c)
 * ============================================================================
 * Value constructors and pairwise narrowphase contact generators returning
 * unit separation normal, penetration depth, and world contact point.
 *
 * --FUNCTIONS----------------------------
 * public   Bound_circle(...)        2D circle bound
 * public   Bound_aabb2d(...)        2D axis-aligned box bound
 * public   Bound_sphere(...)        3D sphere bound
 * public   Bound_box3d(...)         3D axis-aligned box bound
 * public   Bound_withOffset(...)    applies local center offset
 * public   Bound_test(...)          computes BoundContact between A and B
 * public   Bound_containsPoint(...) point-in-shape containment test
 * ============================================================================
 */

;;GETTER
static BoundKind bndKind(const Bound *b)
{
    return b ? (*b).kind : BOUND_NONE;
}

;;GETTER
static vec3f bndHalf(const Bound *b)
{
    return b ? (*b).halfExtents : vec3f(0.0f, 0.0f, 0.0f);
}

;;GETTER
static vec3f bndOffset(const Bound *b)
{
    return b ? (*b).offset : vec3f(0.0f, 0.0f, 0.0f);
}

;;SETTER
static fn bndSet(Bound *b, BoundKind kind, vec3f halfExtents, vec3f offset)
{
    if (!b)
        return;

    (*b).kind = kind;
    (*b).halfExtents = halfExtents;
    (*b).offset = offset;
}

;;SETTER
static fn contactSet(BoundContact *c, bool hit, vec3f normal, f32 depth, vec3f pt)
{
    if (!c)
        return;

    (*c).hit = hit;
    (*c).normal = normal;
    (*c).depth = depth;
    (*c).point = pt;
}

static f32 clampF(f32 v, f32 lo, f32 hi)
{
    if (v < lo)
        return lo;
    if (v > hi)
        return hi;

    return v;
}

static f32 absF(f32 v)
{
    return v < 0.0f ? -v : v;
}

Bound Bound_circle(f32 radius)
{
    Bound b;
    memset(&b, 0, sizeof(Bound));
    f32 r = radius > 0.0f ? radius : 0.0f;
    bndSet(&b, BOUND_CIRCLE, vec3f(r, r, 0.0f), vec3f(0.0f, 0.0f, 0.0f));
    return b;
}

Bound Bound_aabb2d(f32 halfW, f32 halfH)
{
    Bound b;
    memset(&b, 0, sizeof(Bound));
    bndSet(&b, BOUND_AABB2D,
           vec3f(halfW > 0.0f ? halfW : 0.0f, halfH > 0.0f ? halfH : 0.0f, 0.0f),
           vec3f(0.0f, 0.0f, 0.0f));
    return b;
}

Bound Bound_sphere(f32 radius)
{
    Bound b;
    memset(&b, 0, sizeof(Bound));
    f32 r = radius > 0.0f ? radius : 0.0f;
    bndSet(&b, BOUND_SPHERE, vec3f(r, r, r), vec3f(0.0f, 0.0f, 0.0f));
    return b;
}

Bound Bound_box3d(f32 halfX, f32 halfY, f32 halfZ)
{
    Bound b;
    memset(&b, 0, sizeof(Bound));
    bndSet(&b, BOUND_BOX3D,
           vec3f(halfX > 0.0f ? halfX : 0.0f,
                 halfY > 0.0f ? halfY : 0.0f,
                 halfZ > 0.0f ? halfZ : 0.0f),
           vec3f(0.0f, 0.0f, 0.0f));
    return b;
}

Bound Bound_withOffset(Bound b, vec3f offset)
{
    bndSet(&b, bndKind(&b), bndHalf(&b), offset);
    return b;
}

static BoundContact testSphereSphere(vec3f cA, f32 rA, vec3f cB, f32 rB, bool is2d)
{
    BoundContact out;
    memset(&out, 0, sizeof(BoundContact));

    vec3f d = vec3f_sub(cB, cA);
    if (is2d)
        vec3f_setZ(&d, 0.0f);

    f32 rSum = rA + rB;
    f32 distSq = vec3f_lengthSquared(d);
    if (distSq >= rSum * rSum)
        return out;

    f32 dist = sqrtf(distSq);
    vec3f n = dist > 0.0001f ? vec3f_scale(d, 1.0f / dist) : vec3f(1.0f, 0.0f, 0.0f);
    f32 depth = rSum - dist;
    vec3f pt = vec3f_add(cA, vec3f_scale(n, rA));
    contactSet(&out, true, n, depth, pt);
    return out;
}

static BoundContact testBoxBox(vec3f cA, vec3f hA, vec3f cB, vec3f hB, bool is2d)
{
    BoundContact out;
    memset(&out, 0, sizeof(BoundContact));

    f32 dx = vec3f_x(cB) - vec3f_x(cA);
    f32 dy = vec3f_y(cB) - vec3f_y(cA);
    f32 dz = is2d ? 0.0f : (vec3f_z(cB) - vec3f_z(cA));

    f32 px = (vec3f_x(hA) + vec3f_x(hB)) - absF(dx);
    if (px <= 0.0f)
        return out;
    f32 py = (vec3f_y(hA) + vec3f_y(hB)) - absF(dy);
    if (py <= 0.0f)
        return out;

    f32 pz = 1e9f;
    if (!is2d) {
        pz = (vec3f_z(hA) + vec3f_z(hB)) - absF(dz);
        if (pz <= 0.0f)
            return out;
    }

    vec3f n = vec3f(0.0f, 0.0f, 0.0f);
    f32 depth = px;
    if (px <= py && px <= pz) {
        n = vec3f(dx < 0.0f ? -1.0f : 1.0f, 0.0f, 0.0f);
        depth = px;
    } else if (py <= pz) {
        n = vec3f(0.0f, dy < 0.0f ? -1.0f : 1.0f, 0.0f);
        depth = py;
    } else {
        n = vec3f(0.0f, 0.0f, dz < 0.0f ? -1.0f : 1.0f);
        depth = pz;
    }

    vec3f mid = vec3f_scale(vec3f_add(cA, cB), 0.5f);
    contactSet(&out, true, n, depth, mid);
    return out;
}

static BoundContact testSphereBox(vec3f cS, f32 rS, vec3f cB, vec3f hB,
                                  bool is2d, bool flipNormal)
{
    BoundContact out;
    memset(&out, 0, sizeof(BoundContact));

    f32 clX = clampF(vec3f_x(cS), vec3f_x(cB) - vec3f_x(hB), vec3f_x(cB) + vec3f_x(hB));
    f32 clY = clampF(vec3f_y(cS), vec3f_y(cB) - vec3f_y(hB), vec3f_y(cB) + vec3f_y(hB));
    f32 clZ = is2d ? vec3f_z(cB)
                   : clampF(vec3f_z(cS), vec3f_z(cB) - vec3f_z(hB), vec3f_z(cB) + vec3f_z(hB));
    vec3f closest = vec3f(clX, clY, clZ);

    vec3f diff = vec3f_sub(closest, cS);
    if (is2d)
        vec3f_setZ(&diff, 0.0f);

    f32 distSq = vec3f_lengthSquared(diff);
    if (distSq >= rS * rS)
        return out;

    f32 dist = sqrtf(distSq);
    vec3f n = dist > 0.0001f ? vec3f_scale(diff, 1.0f / dist) : vec3f(0.0f, 1.0f, 0.0f);
    f32 depth = rS - dist;
    if (flipNormal)
        n = vec3f_neg(n);

    contactSet(&out, true, n, depth, closest);
    return out;
}

BoundContact Bound_test(Bound a, vec3f posA, Bound b, vec3f posB)
{
    BoundContact empty;
    memset(&empty, 0, sizeof(BoundContact));

    BoundKind ka = bndKind(&a);
    BoundKind kb = bndKind(&b);
    if (ka == BOUND_NONE || kb == BOUND_NONE)
        return empty;

    vec3f cA = vec3f_add(posA, bndOffset(&a));
    vec3f cB = vec3f_add(posB, bndOffset(&b));
    vec3f hA = bndHalf(&a);
    vec3f hB = bndHalf(&b);
    bool is2d = (ka == BOUND_CIRCLE || ka == BOUND_AABB2D) &&
                (kb == BOUND_CIRCLE || kb == BOUND_AABB2D);

    bool aSphere = (ka == BOUND_CIRCLE || ka == BOUND_SPHERE);
    bool bSphere = (kb == BOUND_CIRCLE || kb == BOUND_SPHERE);

    if (aSphere && bSphere)
        return testSphereSphere(cA, vec3f_x(hA), cB, vec3f_x(hB), is2d);
    if (!aSphere && !bSphere)
        return testBoxBox(cA, hA, cB, hB, is2d);
    if (aSphere)
        return testSphereBox(cA, vec3f_x(hA), cB, hB, is2d, false);

    return testSphereBox(cB, vec3f_x(hB), cA, hA, is2d, true);
}

bool Bound_containsPoint(Bound b, vec3f pos, vec3f point)
{
    BoundKind k = bndKind(&b);
    if (k == BOUND_NONE)
        return false;

    vec3f c = vec3f_add(pos, bndOffset(&b));
    vec3f h = bndHalf(&b);
    vec3f d = vec3f_sub(point, c);

    if (k == BOUND_CIRCLE) {
        vec3f_setZ(&d, 0.0f);
        f32 r = vec3f_x(h);
        return vec3f_lengthSquared(d) <= r * r;
    }
    if (k == BOUND_SPHERE) {
        f32 r = vec3f_x(h);
        return vec3f_lengthSquared(d) <= r * r;
    }
    if (k == BOUND_AABB2D) {
        return absF(vec3f_x(d)) <= vec3f_x(h) && absF(vec3f_y(d)) <= vec3f_y(h);
    }
    if (k == BOUND_BOX3D) {
        return absF(vec3f_x(d)) <= vec3f_x(h) &&
               absF(vec3f_y(d)) <= vec3f_y(h) &&
               absF(vec3f_z(d)) <= vec3f_z(h);
    }
    return false;
}

BoundKind Bound_kind(Bound b)
{
    return bndKind(&b);
}

vec3f Bound_halfExtents(Bound b)
{
    return bndHalf(&b);
}

f32 Bound_radius(Bound b)
{
    return vec3f_x(bndHalf(&b));
}
