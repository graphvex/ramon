#include "vex.h"
#include "anim/curve.h"

#include <math.h>

;;DEFINITION
/**
 * ============================================================================
 * DEFINITION: Curve (graphvex/ramon/anim/curve.c)
 * ============================================================================
 * Pure stateless curve evaluator and velocity derivative covering 7 families
 * (NORMAL, EASE, SINE, EXPONENTIAL, ELASTIC, BACK, BOUNCE) x 3 directions
 * (IN, OUT, IN_OUT), plus RGBA8 and lib vector interpolation helpers.
 * ============================================================================
 */

;;OVERVIEW
/**
 * ============================================================================
 * MODULE: Curve (ramon/anim/curve.c)
 * ============================================================================
 * Zero-allocation math functions shared by Anim, Keyframe/Track, and physics
 * kinematic handoffs.
 *
 * --FUNCTIONS----------------------------
 * public   Curve_eval(...)       evaluates normalized position for t in [0, 1]
 * public   Curve_vel(...)        evaluates instantaneous velocity derivative
 * public   Curve_lerpRGBA(...)   linearly interpolates packed RGBA8 colors
 * public   Curve_lerpVec2(...)   linearly interpolates lib vec2f
 * public   Curve_lerpVec3(...)   linearly interpolates lib vec3f
 * public   Curve_lerpVec4(...)   linearly interpolates lib vec4f
 * public   Curve_kindName(...)   returns human-readable family name
 * public   Curve_dirName(...)    returns human-readable direction name
 * ============================================================================
 */

static const f32 CURVE_PI = 3.14159265358979323846f;

static f32 clamp01(f32 t)
{
    if (t <= 0.0f)
        return 0.0f;
    if (t >= 1.0f)
        return 1.0f;

    return t;
}

static f32 evalBounceOut(f32 t)
{
    f32 n1 = 7.5625f;
    f32 d1 = 2.75f;
    if (t < 1.0f / d1)
        return n1 * t * t;
    if (t < 2.0f / d1) {
        t -= 1.5f / d1;
        return n1 * t * t + 0.75f;
    }
    if (t < 2.5f / d1) {
        t -= 2.25f / d1;
        return n1 * t * t + 0.9375f;
    }
    t -= 2.625f / d1;
    return n1 * t * t + 0.984375f;
}

static f32 evalElasticIn(f32 t)
{
    if (t <= 0.0f)
        return 0.0f;
    if (t >= 1.0f)
        return 1.0f;

    f32 c4 = (2.0f * CURVE_PI) / 3.0f;
    return -powf(2.0f, 10.0f * t - 10.0f) * sinf((t * 10.0f - 10.75f) * c4);
}

static f32 evalElasticOut(f32 t)
{
    if (t <= 0.0f)
        return 0.0f;
    if (t >= 1.0f)
        return 1.0f;

    f32 c4 = (2.0f * CURVE_PI) / 3.0f;
    return powf(2.0f, -10.0f * t) * sinf((t * 10.0f - 0.75f) * c4) + 1.0f;
}

static f32 evalElasticInOut(f32 t)
{
    if (t <= 0.0f)
        return 0.0f;
    if (t >= 1.0f)
        return 1.0f;

    f32 c5 = (2.0f * CURVE_PI) / 4.5f;
    if (t < 0.5f) {
        return -(powf(2.0f, 20.0f * t - 10.0f) * sinf((20.0f * t - 11.125f) * c5)) * 0.5f;
    }
    return (powf(2.0f, -20.0f * t + 10.0f) * sinf((20.0f * t - 11.125f) * c5)) * 0.5f + 1.0f;
}

static f32 evalBackIn(f32 t)
{
    f32 c1 = 1.70158f;
    f32 c3 = c1 + 1.0f;
    return c3 * t * t * t - c1 * t * t;
}

static f32 evalBackOut(f32 t)
{
    f32 c1 = 1.70158f;
    f32 c3 = c1 + 1.0f;
    f32 u = t - 1.0f;
    return 1.0f + c3 * u * u * u + c1 * u * u;
}

static f32 evalBackInOut(f32 t)
{
    f32 c1 = 1.70158f;
    f32 c2 = c1 * 1.525f;
    if (t < 0.5f) {
        f32 a = 2.0f * t;
        return (a * a * ((c2 + 1.0f) * 2.0f * t - c2)) * 0.5f;
    }
    f32 b = 2.0f * t - 2.0f;
    return (b * b * ((c2 + 1.0f) * (t * 2.0f - 2.0f) + c2) + 2.0f) * 0.5f;
}

static f32 evalExpoIn(f32 t)
{
    if (t <= 0.0f)
        return 0.0f;

    return powf(2.0f, 10.0f * t - 10.0f);
}

static f32 evalExpoOut(f32 t)
{
    if (t >= 1.0f)
        return 1.0f;

    return 1.0f - powf(2.0f, -10.0f * t);
}

static f32 evalExpoInOut(f32 t)
{
    if (t <= 0.0f)
        return 0.0f;
    if (t >= 1.0f)
        return 1.0f;
    if (t < 0.5f)
        return powf(2.0f, 20.0f * t - 10.0f) * 0.5f;

    return (2.0f - powf(2.0f, -20.0f * t + 10.0f)) * 0.5f;
}

f32 Curve_eval(CurveKind kind, CurveDir dir, f32 t)
{
    f32 x = clamp01(t);

    if (kind == CURVE_NORMAL)
        return x;

    if (kind == CURVE_EASE) {
        if (dir == CURVE_IN)
            return x * x;
        if (dir == CURVE_OUT) {
            f32 inv = 1.0f - x;
            return 1.0f - inv * inv;
        }
        if (x < 0.5f)
            return 2.0f * x * x;
        f32 u = -2.0f * x + 2.0f;
        return 1.0f - (u * u) * 0.5f;
    }

    if (kind == CURVE_SINE) {
        if (dir == CURVE_IN)
            return 1.0f - cosf((x * CURVE_PI) * 0.5f);
        if (dir == CURVE_OUT)
            return sinf((x * CURVE_PI) * 0.5f);
        return -(cosf(CURVE_PI * x) - 1.0f) * 0.5f;
    }

    if (kind == CURVE_EXPONENTIAL) {
        if (dir == CURVE_IN)
            return evalExpoIn(x);
        if (dir == CURVE_OUT)
            return evalExpoOut(x);
        return evalExpoInOut(x);
    }

    if (kind == CURVE_ELASTIC) {
        if (dir == CURVE_IN)
            return evalElasticIn(x);
        if (dir == CURVE_OUT)
            return evalElasticOut(x);
        return evalElasticInOut(x);
    }

    if (kind == CURVE_BACK) {
        if (dir == CURVE_IN)
            return evalBackIn(x);
        if (dir == CURVE_OUT)
            return evalBackOut(x);
        return evalBackInOut(x);
    }

    if (kind == CURVE_BOUNCE) {
        if (dir == CURVE_IN)
            return 1.0f - evalBounceOut(1.0f - x);
        if (dir == CURVE_OUT)
            return evalBounceOut(x);
        if (x < 0.5f)
            return (1.0f - evalBounceOut(1.0f - 2.0f * x)) * 0.5f;
        return (1.0f + evalBounceOut(2.0f * x - 1.0f)) * 0.5f;
    }

    return x;
}

f32 Curve_vel(CurveKind kind, CurveDir dir, f32 t)
{
    f32 x = clamp01(t);
    f32 eps = 0.001f;
    f32 a = x - eps < 0.0f ? 0.0f : x - eps;
    f32 b = x + eps > 1.0f ? 1.0f : x + eps;
    f32 span = b - a;
    if (span <= 0.0f)
        return 0.0f;

    return (Curve_eval(kind, dir, b) - Curve_eval(kind, dir, a)) / span;
}

static u8 clampByte(f32 v)
{
    if (v <= 0.0f)
        return 0u;
    if (v >= 255.0f)
        return 255u;

    return (u8) (v + 0.5f);
}

u32 Curve_lerpRGBA(u32 fromRGBA, u32 toRGBA, f32 t)
{
    f32 r0 = (f32) ((fromRGBA >> 24u) & 0xFFu);
    f32 g0 = (f32) ((fromRGBA >> 16u) & 0xFFu);
    f32 b0 = (f32) ((fromRGBA >> 8u) & 0xFFu);
    f32 a0 = (f32) (fromRGBA & 0xFFu);

    f32 r1 = (f32) ((toRGBA >> 24u) & 0xFFu);
    f32 g1 = (f32) ((toRGBA >> 16u) & 0xFFu);
    f32 b1 = (f32) ((toRGBA >> 8u) & 0xFFu);
    f32 a1 = (f32) (toRGBA & 0xFFu);

    u8 r = clampByte(r0 + (r1 - r0) * t);
    u8 g = clampByte(g0 + (g1 - g0) * t);
    u8 b = clampByte(b0 + (b1 - b0) * t);
    u8 a = clampByte(a0 + (a1 - a0) * t);

    return ((u32) r << 24u) | ((u32) g << 16u) | ((u32) b << 8u) | (u32) a;
}

vec2f Curve_lerpVec2(vec2f a, vec2f b, f32 t)
{
    vec2f d = vec2f_sub(b, a);
    return vec2f_add(a, vec2f_scale(d, t));
}

vec3f Curve_lerpVec3(vec3f a, vec3f b, f32 t)
{
    vec3f d = vec3f_sub(b, a);
    return vec3f_add(a, vec3f_scale(d, t));
}

vec4f Curve_lerpVec4(vec4f a, vec4f b, f32 t)
{
    vec4f d = vec4f_sub(b, a);
    return vec4f_add(a, vec4f_scale(d, t));
}

string Curve_kindName(CurveKind kind)
{
    if (kind == CURVE_NORMAL)
        return "Normal";
    if (kind == CURVE_EASE)
        return "Ease";
    if (kind == CURVE_SINE)
        return "Sine";
    if (kind == CURVE_EXPONENTIAL)
        return "Exponential";
    if (kind == CURVE_ELASTIC)
        return "Elastic";
    if (kind == CURVE_BACK)
        return "Back";
    if (kind == CURVE_BOUNCE)
        return "Bounce";

    return "Normal";
}

string Curve_dirName(CurveDir dir)
{
    if (dir == CURVE_IN)
        return "In";
    if (dir == CURVE_OUT)
        return "Out";

    return "In-Out";
}
