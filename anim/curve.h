#ifndef RAMON_ANIM_CURVE_H
#define RAMON_ANIM_CURVE_H

/**
 * ramon/anim/curve.h -- unified easing curve evaluator and velocity derivative
 * across 7 families (NORMAL, EASE, SINE, EXPONENTIAL, ELASTIC, BACK, BOUNCE)
 * x 3 directions (IN, OUT, IN_OUT merged), plus RGBA8 and lib vector lerps.
 */

#include "vex.h"
#include "vector/vector.h"

;;CLASSNAME("CurveKind")

/**
 * Seven canonical motion curve families.
 *
 * CURVE_NORMAL      - constant speed (linear position)
 * CURVE_EASE        - linear acceleration ramp (quadratic position)
 * CURVE_SINE        - smooth sinusoidal velocity bell
 * CURVE_EXPONENTIAL - steep pow(2, ...) acceleration spike
 * CURVE_ELASTIC     - damped oscillatory arc
 * CURVE_BACK        - anticipation / overshoot curve
 * CURVE_BOUNCE      - damped impact bounce arches
 */
typedef enum CurveKind {
    CURVE_NORMAL      = 0,
    CURVE_EASE        = 1,
    CURVE_SINE        = 2,
    CURVE_EXPONENTIAL = 3,
    CURVE_ELASTIC     = 4,
    CURVE_BACK        = 5,
    CURVE_BOUNCE      = 6,
    CURVE_KIND_COUNT  = 7
} CurveKind;

;;CLASSNAME("CurveDir")

/**
 * Curve direction policy (in, out, or merged in-out).
 *
 * CURVE_IN     - accelerates from rest
 * CURVE_OUT    - decelerates to rest
 * CURVE_IN_OUT - mirrored in + out merged at midpoint
 */
typedef enum CurveDir {
    CURVE_IN     = 0,
    CURVE_OUT    = 1,
    CURVE_IN_OUT = 2
} CurveDir;

f32 Curve_eval(CurveKind kind, CurveDir dir, f32 t);
f32 Curve_vel(CurveKind kind, CurveDir dir, f32 t);

u32 Curve_lerpRGBA(u32 fromRGBA, u32 toRGBA, f32 t);
vec2f Curve_lerpVec2(vec2f a, vec2f b, f32 t);
vec3f Curve_lerpVec3(vec3f a, vec3f b, f32 t);
vec4f Curve_lerpVec4(vec4f a, vec4f b, f32 t);

string Curve_kindName(CurveKind kind);
string Curve_dirName(CurveDir dir);

#endif
