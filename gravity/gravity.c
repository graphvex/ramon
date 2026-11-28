#include "vex.h"
#include "gravity/gravity.h"

#include <math.h>
#include <string.h>

;;DEFINITION
/**
 * ============================================================================
 * DEFINITION: GravityField (graphvex/ramon/gravity/gravity.c)
 * ============================================================================
 * Stateless acceleration/force-field evaluators for uniform gravity,
 * softened inverse-distance point attractors, and linear velocity drag.
 * ============================================================================
 */

;;OVERVIEW
/**
 * ============================================================================
 * MODULE: GravityField (ramon/gravity/gravity.c)
 * ============================================================================
 * Value constructors and acceleration evaluation on lib vec3f.
 *
 * --FUNCTIONS----------------------------
 * public   GravityField_uniform(...) uniform acceleration vector
 * public   GravityField_point(...)   radial attractor or repulsor
 * public   GravityField_drag(...)    linear velocity drag
 * public   GravityField_eval(...)    evaluates acceleration for a body
 * ============================================================================
 */

;;GETTER
static GravityKind gfKind(const GravityField *f)
{
    return f ? (*f).kind : GRAVITY_UNIFORM;
}

;;GETTER
static vec3f gfVector(const GravityField *f)
{
    return f ? (*f).vector : vec3f(0.0f, 0.0f, 0.0f);
}

;;GETTER
static vec3f gfCenter(const GravityField *f)
{
    return f ? (*f).center : vec3f(0.0f, 0.0f, 0.0f);
}

;;GETTER
static f32 gfStrength(const GravityField *f)
{
    return f ? (*f).strength : 0.0f;
}

;;GETTER
static f32 gfMinRadius(const GravityField *f)
{
    return f ? (*f).minRadius : 1.0f;
}

;;GETTER
static f32 gfMaxRadius(const GravityField *f)
{
    return f ? (*f).maxRadius : 0.0f;
}

;;GETTER
static bool gfEnabled(const GravityField *f)
{
    return f ? (*f).enabled : false;
}

;;SETTER
static fn gfSetAll(GravityField *f, GravityKind kind, vec3f vec, vec3f center,
                   f32 strength, f32 minR, f32 maxR, bool enabled)
{
    if (!f)
        return;

    (*f).kind = kind;
    (*f).vector = vec;
    (*f).center = center;
    (*f).strength = strength;
    (*f).minRadius = minR;
    (*f).maxRadius = maxR;
    (*f).enabled = enabled;
}

GravityField GravityField_uniform(vec3f accel)
{
    GravityField f;
    memset(&f, 0, sizeof(GravityField));
    gfSetAll(&f, GRAVITY_UNIFORM, accel, vec3f(0.0f, 0.0f, 0.0f),
             0.0f, 0.0f, 0.0f, true);
    return f;
}

GravityField GravityField_point(vec3f center, f32 strength, f32 minRadius, f32 maxRadius)
{
    GravityField f;
    memset(&f, 0, sizeof(GravityField));
    f32 minR = minRadius > 1.0f ? minRadius : 1.0f;
    f32 maxR = maxRadius > 0.0f ? maxRadius : 0.0f;
    gfSetAll(&f, GRAVITY_POINT, vec3f(0.0f, 0.0f, 0.0f), center,
             strength, minR, maxR, true);
    return f;
}

GravityField GravityField_drag(f32 coefficient)
{
    GravityField f;
    memset(&f, 0, sizeof(GravityField));
    f32 c = coefficient > 0.0f ? coefficient : 0.0f;
    gfSetAll(&f, GRAVITY_DRAG, vec3f(0.0f, 0.0f, 0.0f), vec3f(0.0f, 0.0f, 0.0f),
             c, 0.0f, 0.0f, true);
    return f;
}

vec3f GravityField_eval(const GravityField *field, vec3f position, vec3f velocity)
{
    if (!field || !gfEnabled(field))
        return vec3f(0.0f, 0.0f, 0.0f);

    GravityKind k = gfKind(field);
    if (k == GRAVITY_UNIFORM)
        return gfVector(field);

    if (k == GRAVITY_DRAG)
        return vec3f_scale(velocity, -gfStrength(field));

    if (k == GRAVITY_POINT) {
        vec3f toCenter = vec3f_sub(gfCenter(field), position);
        f32 distSq = vec3f_lengthSquared(toCenter);
        f32 maxR = gfMaxRadius(field);
        if (maxR > 0.0f && distSq > maxR * maxR)
            return vec3f(0.0f, 0.0f, 0.0f);

        f32 minR = gfMinRadius(field);
        f32 clampedSq = distSq < minR * minR ? minR * minR : distSq;
        f32 dist = sqrtf(distSq);
        if (dist <= 0.0001f)
            return vec3f(0.0f, 0.0f, 0.0f);

        vec3f dir = vec3f_scale(toCenter, 1.0f / dist);
        f32 mag = gfStrength(field) / clampedSq;
        return vec3f_scale(dir, mag);
    }

    return vec3f(0.0f, 0.0f, 0.0f);
}
