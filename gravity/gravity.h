#ifndef RAMON_GRAVITY_GRAVITY_H
#define RAMON_GRAVITY_GRAVITY_H

/**
 * ramon/gravity/gravity.h -- uniform gravity, radial point attractors,
 * and linear drag fields evaluated in lib vec3f space.
 */

#include "vex.h"
#include "vector/vector.h"

;;CLASSNAME("GravityKind")

/**
 * Force-field kind applied to dynamic bodies during World integration.
 */
typedef enum GravityKind {
    GRAVITY_UNIFORM = 0,
    GRAVITY_POINT   = 1,
    GRAVITY_DRAG    = 2
} GravityKind;

;;CLASSNAME("GravityField")

/**
 * Value-type force/acceleration field.
 *
 * GravityKind kind - uniform vector, radial attractor, or velocity drag
 * vec3f vector     - constant acceleration (GRAVITY_UNIFORM)
 * vec3f center     - world center (GRAVITY_POINT)
 * f32 strength     - attractor strength (positive attracts, negative repels) or drag coeff
 * f32 minRadius    - softening radius floor for point attractors
 * f32 maxRadius    - cutoff radius (0 = infinite)
 * bool enabled     - active toggle
 */
typedef struct GravityField {
    GravityKind kind;
    vec3f vector;
    vec3f center;
    f32 strength;
    f32 minRadius;
    f32 maxRadius;
    bool enabled;
} GravityField;

GravityField GravityField_uniform(vec3f accel);
GravityField GravityField_point(vec3f center, f32 strength, f32 minRadius, f32 maxRadius);
GravityField GravityField_drag(f32 coefficient);

vec3f GravityField_eval(const GravityField *field, vec3f position, vec3f velocity);

#endif
