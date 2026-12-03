#include "vex.h"
#include "re/type/re_type.h"
#include "move/world_internal.h"
#include "nio/ramon_memory.h"

#include <string.h>

;;DEFINITION
/**
 * ============================================================================
 * DEFINITION: World (graphvex/ramon/move/world.c)
 * ============================================================================
 * 2D/3D physics simulation World executing on ramon's background SimLoop thread. Evaluates GravityFields, integrates dynamic/kinematic bodies,
 * resolves pairwise Bound collisions and arena wall bounces, puts settled
 * bodies to sleep (0% CPU idle), and records tick snapshots in TimeCache.
 * ============================================================================
 */

;;OVERVIEW
/**
 * ============================================================================
 * CLASS: World (ramon/move/world.c)
 * ============================================================================
 * Deterministic fixed-step physics world with SimLoop background attachment
 * and TimeCache backtracking.
 *
 * --CONSTRUCTORS-------------------------
 * public   World_0(...)              creates an empty physics World * --FUNCTIONS----------------------------
 * public   World_destroy(...)        detaches and frees World + TimeCache public   World_attach(...)         registers World on background SimLoop public   World_enableCache(...)    allocates TimeCache for tick rewind
 * public   World_backtrack(...)      restores all bodies to cached tick
 * public   World_addBody(...)        registers a Body in the World public   World_addField(...)       adds a GravityField
 * public   World_setBounds2D(...)    enables 2D bounding walls
 * public   World_setBounds3D(...)    enables 3D bounding walls
 * public   World_step(...)           advances physics by dtSeconds
 * ============================================================================
 */

;;GETTER
static pthread_mutex_t *wdLock(World w)
{
    WorldData *d = w.pointer;
    if (!d || d == FREED)
        return nullptr;

    return &(*d).lock;
}

;;GETTER
static SimLoop wdLoop(World w)
{
    WorldData *d = w.pointer;
    if (!d || d == FREED)
        return SimLoop_zero();

    return (*d).loop;
}

;;GETTER
static i32 wdLoopSlot(World w)
{
    WorldData *d = w.pointer;
    if (!d || d == FREED)
        return -1;

    return (*d).loopSlot;
}

;;SETTER
static fn wdSetLoopBinding(World w, SimLoop loop, i32 slot)
{
    WorldData *d = w.pointer;
    if (!d || d == FREED)
        return;

    (*d).loop = loop;
    (*d).loopSlot = slot;
}

;;GETTER
static TimeCache wdCache(World w)
{
    WorldData *d = w.pointer;
    if (!d || d == FREED)
        return TimeCache_zero();

    return (*d).cache;
}

;;SETTER
static fn wdSetCache(World w, TimeCache cache)
{
    WorldData *d = w.pointer;
    if (d && d != FREED)
        (*d).cache = cache;
}

;;GETTER
static u32 wdBodyCount(World w)
{
    WorldData *d = w.pointer;
    if (!d || d == FREED)
        return 0u;

    return (*d).bodyCount;
}

;;SETTER
static fn wdSetBodyCount(World w, u32 n)
{
    WorldData *d = w.pointer;
    if (d && d != FREED)
        (*d).bodyCount = n;
}

;;GETTER
static Body wdBodyAt(World w, u32 idx)
{
    WorldData *d = w.pointer;
    if (!d || d == FREED || idx >= WORLD_MAX_BODIES)
        return Body_zero();

    return (*d).bodies[idx];
}

;;SETTER
static fn wdSetBodyAt(World w, u32 idx, Body b)
{
    WorldData *d = w.pointer;
    if (d && d != FREED && idx < WORLD_MAX_BODIES)
        (*d).bodies[idx] = b;
}

;;GETTER
static u32 wdFieldCount(World w)
{
    WorldData *d = w.pointer;
    if (!d || d == FREED)
        return 0u;

    return (*d).fieldCount;
}

;;SETTER
static fn wdSetFieldCount(World w, u32 n)
{
    WorldData *d = w.pointer;
    if (d && d != FREED)
        (*d).fieldCount = n;
}

;;GETTER
static const GravityField *wdFieldAt(World w, u32 idx)
{
    WorldData *d = w.pointer;
    if (!d || d == FREED || idx >= WORLD_MAX_FIELDS)
        return nullptr;

    return &(*d).fields[idx];
}

;;SETTER
static fn wdSetFieldAt(World w, u32 idx, GravityField f)
{
    WorldData *d = w.pointer;
    if (d && d != FREED && idx < WORLD_MAX_FIELDS)
        (*d).fields[idx] = f;
}

;;GETTER
static bool wdHasBounds(World w)
{
    WorldData *d = w.pointer;
    if (!d || d == FREED)
        return false;

    return (*d).hasBounds;
}

;;GETTER
static bool wdBounds2D(World w)
{
    WorldData *d = w.pointer;
    if (!d || d == FREED)
        return false;

    return (*d).bounds2D;
}

;;GETTER
static vec3f wdBoundsMin(World w)
{
    WorldData *d = w.pointer;
    if (!d || d == FREED)
        return vec3f(0.0f, 0.0f, 0.0f);

    return (*d).boundsMin;
}

;;GETTER
static vec3f wdBoundsMax(World w)
{
    WorldData *d = w.pointer;
    if (!d || d == FREED)
        return vec3f(0.0f, 0.0f, 0.0f);

    return (*d).boundsMax;
}

;;SETTER
static fn wdSetBoundsFields(World w, bool has, bool is2D, vec3f minC, vec3f maxC)
{
    WorldData *d = w.pointer;
    if (!d || d == FREED)
        return;

    (*d).hasBounds = has;
    (*d).bounds2D = is2D;
    (*d).boundsMin = minC;
    (*d).boundsMax = maxC;
}

;;GETTER
static u32 wsnapCount(const WorldSnapshot *s)
{
    return s ? (*s).bodyCount : 0u;
}

;;SETTER
static fn wsnapSetCount(WorldSnapshot *s, u32 n)
{
    if (s)
        (*s).bodyCount = n;
}

;;GETTER
static const BodySnapshot *wsnapBodyAt(const WorldSnapshot *s, u32 idx)
{
    return (s && idx < WORLD_MAX_BODIES) ? &(*s).bodies[idx] : nullptr;
}

;;SETTER
static fn wsnapSetBodyAt(WorldSnapshot *s, u32 idx, BodySnapshot bs)
{
    if (s && idx < WORLD_MAX_BODIES)
        (*s).bodies[idx] = bs;
}

;;GETTER
static bool contactHit(const BoundContact *c)
{
    return c ? (*c).hit : false;
}

;;GETTER
static vec3f contactNormal(const BoundContact *c)
{
    return c ? (*c).normal : vec3f(0.0f, 0.0f, 0.0f);
}

;;GETTER
static f32 contactDepth(const BoundContact *c)
{
    return c ? (*c).depth : 0.0f;
}

static fn wakeWorldLoop(World w)
{
    SimLoop loop = wdLoop(w);
    if (loop.pointer && loop.pointer != FREED)
        SimLoop_wake(loop);
}

static fn resolveWallAxis(f32 *p, f32 *v, f32 halfExt, f32 lo, f32 hi,
                          f32 rest, f32 damp)
{
    if (*p - halfExt < lo) {
        *p = lo + halfExt;
        if (*v < 0.0f)
            *v = (*v > -28.0f) ? 0.0f : (-(*v) * rest);
    } else if (*p + halfExt > hi) {
        *p = hi - halfExt;
        if (*v > 0.0f)
            *v = (*v < 28.0f) ? 0.0f : (-(*v) * rest);
    } else {
        return;
    }
    if (damp < 1.0f && (*v > -6.0f && *v < 6.0f))
        *v = 0.0f;
}

static fn resolveArenaWalls(World w, Body b)
{
    if (!wdHasBounds(w) || Body_kind(b) != BODY_DYNAMIC || Body_isSleeping(b))
        return;

    vec3f pos = Body_position(b);
    vec3f vel = Body_velocity(b);
    vec3f half = Bound_halfExtents(Body_bound(b));
    vec3f bMin = wdBoundsMin(w);
    vec3f bMax = wdBoundsMax(w);
    f32 rest = Body_restitution(b);
    f32 fric = 1.0f - Body_friction(b) * 0.25f;

    f32 px = vec3f_x(pos);
    f32 py = vec3f_y(pos);
    f32 pz = vec3f_z(pos);
    f32 vx = vec3f_x(vel);
    f32 vy = vec3f_y(vel);
    f32 vz = vec3f_z(vel);
    f32 oldVy = vy;

    resolveWallAxis(&px, &vx, vec3f_x(half), vec3f_x(bMin), vec3f_x(bMax), rest, fric);
    resolveWallAxis(&py, &vy, vec3f_y(half), vec3f_y(bMin), vec3f_y(bMax), rest, fric);
    if (!wdBounds2D(w) && !Body_is2D(b))
        resolveWallAxis(&pz, &vz, vec3f_z(half), vec3f_z(bMin), vec3f_z(bMax), rest, fric);

    if (vy != oldVy)
        vx *= fric;

    vec3f nextPos = vec3f(px, py, pz);
    vec3f nextVel = vec3f(vx, vy, vz);
    Body_internalApplyCorrection(b, vec3f_sub(nextPos, pos), vec3f_sub(nextVel, vel));
}

static fn resolvePair(Body a, Body b)
{
    f32 invA = Body_invMass(a);
    f32 invB = Body_invMass(b);
    f32 invSum = invA + invB;
    if (invSum <= 0.0f)
        return;
    if (Body_isSleeping(a) && Body_isSleeping(b))
        return;

    BoundContact c = Bound_test(Body_bound(a), Body_position(a),
                                Body_bound(b), Body_position(b));
    if (!contactHit(&c))
        return;

    vec3f n = contactNormal(&c);
    f32 depth = contactDepth(&c);
    vec3f corr = vec3f_scale(n, depth / invSum);
    vec3f posDeltaA = vec3f_scale(corr, -invA);
    vec3f posDeltaB = vec3f_scale(corr, invB);

    vec3f rv = vec3f_sub(Body_velocity(b), Body_velocity(a));
    f32 velAlongNormal = vec3f_dot(rv, n);
    vec3f velDeltaA = vec3f(0.0f, 0.0f, 0.0f);
    vec3f velDeltaB = vec3f(0.0f, 0.0f, 0.0f);

    if (velAlongNormal < 0.0f) {
        f32 eA = Body_restitution(a);
        f32 eB = Body_restitution(b);
        f32 e = eA < eB ? eA : eB;
        f32 j = -(1.0f + e) * velAlongNormal / invSum;
        vec3f impulse = vec3f_scale(n, j);
        velDeltaA = vec3f_scale(impulse, -invA);
        velDeltaB = vec3f_scale(impulse, invB);
    }

    if (invA > 0.0f)
        Body_internalApplyCorrection(a, posDeltaA, velDeltaA);
    if (invB > 0.0f)
        Body_internalApplyCorrection(b, posDeltaB, velDeltaB);
}

static bool worldLoopStep(u64 tick, f32 dtSeconds, any ud)
{
    WorldData *wd = (WorldData*) ud;
    if (!wd || wd == FREED)
        return false;
    World w = World_zero();
    w.id = TYPE_BYTE_ARRAY;
    w.pointer = wd;
    return World_step(w, tick, dtSeconds);
}

;;CONSTRUCTOR
World World_0()
{
    WorldData *d = (WorldData*) MemoryArena_alloc(Ramon_arena(), TYPE_BYTE_ARRAY, sizeof(WorldData));
    if (!d)
        return World_zero();

    memset(d, 0, sizeof(WorldData));
    World w = World_zero();
    w.id = TYPE_BYTE_ARRAY;
    w.pointer = d;
    pthread_mutex_init(wdLock(w), nullptr);
    wdSetLoopBinding(w, SimLoop_zero(), -1);
    return w;
}

;;DECONSTRUCT
fn World_destroy(World *world)
{
    if (!world)
        return;

    World h = *world;
    if (!h.pointer || h.pointer == FREED)
        return;

    World_detach(*world);
    TimeCache c = wdCache(*world);
    if (c.pointer && c.pointer != FREED)
        TimeCache_destroy(&c);
    pthread_mutex_destroy(wdLock(*world));
    (discard) Object_free(*world);
}

bool World_attach(World world, SimLoop loop)
{
    if (!world.pointer || world.pointer == FREED || !loop.pointer || loop.pointer == FREED)
        return false;

    World_detach(world);
    i32 slot = SimLoop_register(loop, worldLoopStep, world.pointer);
    if (slot < 0)
        return false;

    pthread_mutex_lock(wdLock(world));
    wdSetLoopBinding(world, loop, slot);
    pthread_mutex_unlock(wdLock(world));
    return true;
}

fn World_detach(World world)
{
    if (!world.pointer || world.pointer == FREED)
        return;

    pthread_mutex_lock(wdLock(world));
    SimLoop loop = wdLoop(world);
    i32 slot = wdLoopSlot(world);
    wdSetLoopBinding(world, SimLoop_zero(), -1);
    pthread_mutex_unlock(wdLock(world));

    if (loop.pointer && loop.pointer != FREED && slot >= 0)
        SimLoop_unregister(loop, slot);
}

bool World_enableCache(World world, u32 maxTicks)
{
    if (!world.pointer || world.pointer == FREED || maxTicks == 0u)
        return false;

    TimeCache next = TimeCache(maxTicks, sizeof(WorldSnapshot));
    if (!next.pointer)
        return false;

    pthread_mutex_lock(wdLock(world));
    TimeCache old = wdCache(world);
    wdSetCache(world, next);
    pthread_mutex_unlock(wdLock(world));

    if (old.pointer && old.pointer != FREED)
        TimeCache_destroy(&old);
    return true;
}

bool World_backtrack(World world, u64 tick)
{
    if (!world.pointer || world.pointer == FREED)
        return false;

    pthread_mutex_lock(wdLock(world));
    TimeCache c = wdCache(world);
    if (!c.pointer || c.pointer == FREED) {
        pthread_mutex_unlock(wdLock(world));
        return false;
    }

    WorldSnapshot ws;
    memset(&ws, 0, sizeof(WorldSnapshot));
    u64 matched = 0u;
    bytes outLen = 0u;
    bool ok = TimeCache_readNearest(c, tick, &matched, nullptr,
                                    &ws, sizeof(WorldSnapshot), &outLen);
    if (ok && outLen == sizeof(WorldSnapshot)) {
        u32 n = wdBodyCount(world);
        u32 saved = wsnapCount(&ws);
        u32 lim = n < saved ? n : saved;
        for (u32 i = 0u; i < lim; i++)
            Body_internalRestore(wdBodyAt(world, i), wsnapBodyAt(&ws, i));
        TimeCache_truncateAfter(c, matched);
    } else {
        ok = false;
    }
    pthread_mutex_unlock(wdLock(world));
    return ok;
}

u64 World_oldestCachedTick(World world)
{
    TimeCache c = wdCache(world);
    return (c.pointer && c.pointer != FREED) ? TimeCache_oldestTick(c) : 0u;
}

u64 World_newestCachedTick(World world)
{
    TimeCache c = wdCache(world);
    return (c.pointer && c.pointer != FREED) ? TimeCache_newestTick(c) : 0u;
}

u32 World_cachedCount(World world)
{
    TimeCache c = wdCache(world);
    return (c.pointer && c.pointer != FREED) ? TimeCache_count(c) : 0u;
}

bool World_addBody(World world, Body body)
{
    if (!world.pointer || world.pointer == FREED || !body.pointer || body.pointer == FREED)
        return false;

    pthread_mutex_lock(wdLock(world));
    u32 n = wdBodyCount(world);
    if (n >= WORLD_MAX_BODIES) {
        pthread_mutex_unlock(wdLock(world));
        return false;
    }
    wdSetBodyAt(world, n, body);
    wdSetBodyCount(world, n + 1u);
    pthread_mutex_unlock(wdLock(world));
    wakeWorldLoop(world);
    return true;
}

fn World_removeBody(World world, Body body)
{
    if (!world.pointer || world.pointer == FREED || !body.pointer || body.pointer == FREED)
        return;

    pthread_mutex_lock(wdLock(world));
    u32 n = wdBodyCount(world);
    for (u32 i = 0u; i < n; i++) {
        if (wdBodyAt(world, i).pointer == body.pointer) {
            for (u32 j = i; j + 1u < n; j++)
                wdSetBodyAt(world, j, wdBodyAt(world, j + 1u));
            wdSetBodyAt(world, n - 1u, Body_zero());
            wdSetBodyCount(world, n - 1u);
            break;
        }
    }
    pthread_mutex_unlock(wdLock(world));
}

u32 World_bodyCount(World world)
{
    if (!world.pointer || world.pointer == FREED)
        return 0u;

    pthread_mutex_lock(wdLock(world));
    u32 n = wdBodyCount(world);
    pthread_mutex_unlock(wdLock(world));
    return n;
}

bool World_addField(World world, GravityField field)
{
    if (!world.pointer || world.pointer == FREED)
        return false;

    pthread_mutex_lock(wdLock(world));
    u32 n = wdFieldCount(world);
    if (n >= WORLD_MAX_FIELDS) {
        pthread_mutex_unlock(wdLock(world));
        return false;
    }
    wdSetFieldAt(world, n, field);
    wdSetFieldCount(world, n + 1u);
    pthread_mutex_unlock(wdLock(world));
    return true;
}

fn World_clearFields(World world)
{
    if (!world.pointer || world.pointer == FREED)
        return;

    pthread_mutex_lock(wdLock(world));
    wdSetFieldCount(world, 0u);
    pthread_mutex_unlock(wdLock(world));
}

fn World_setBounds2D(World world, f32 minX, f32 minY, f32 maxX, f32 maxY)
{
    if (!world.pointer || world.pointer == FREED)
        return;

    pthread_mutex_lock(wdLock(world));
    wdSetBoundsFields(world, true, true,
                      vec3f(minX, minY, -1.0f),
                      vec3f(maxX, maxY, 1.0f));
    pthread_mutex_unlock(wdLock(world));
}

fn World_setBounds3D(World world, vec3f minCorner, vec3f maxCorner)
{
    if (!world.pointer || world.pointer == FREED)
        return;

    pthread_mutex_lock(wdLock(world));
    wdSetBoundsFields(world, true, false, minCorner, maxCorner);
    pthread_mutex_unlock(wdLock(world));
}

fn World_clearBounds(World world)
{
    if (!world.pointer || world.pointer == FREED)
        return;

    pthread_mutex_lock(wdLock(world));
    wdSetBoundsFields(world, false, true, vec3f(0.0f, 0.0f, 0.0f), vec3f(0.0f, 0.0f, 0.0f));
    pthread_mutex_unlock(wdLock(world));
}

fn World_wakeAll(World world)
{
    if (!world.pointer || world.pointer == FREED)
        return;

    pthread_mutex_lock(wdLock(world));
    u32 n = wdBodyCount(world);
    for (u32 i = 0u; i < n; i++)
        Body_wake(wdBodyAt(world, i));
    pthread_mutex_unlock(wdLock(world));
    wakeWorldLoop(world);
}

bool World_step(World world, u64 tick, f32 dtSeconds)
{
    if (!world.pointer || world.pointer == FREED)
        return false;

    f32 dt = dtSeconds;
    if (dt <= 0.0f)
        return false;
    if (dt > 0.05f)
        dt = 0.05f;

    pthread_mutex_lock(wdLock(world));
    u32 n = wdBodyCount(world);
    u32 fnCount = wdFieldCount(world);

    for (u32 i = 0u; i < n; i++) {
        Body b = wdBodyAt(world, i);
        if (!b.pointer || b.pointer == FREED || Body_kind(b) == BODY_STATIC || Body_isSleeping(b))
            continue;

        vec3f accel = vec3f(0.0f, 0.0f, 0.0f);
        if (Body_kind(b) == BODY_DYNAMIC) {
            vec3f pos = Body_position(b);
            vec3f vel = Body_velocity(b);
            for (u32 f = 0u; f < fnCount; f++)
                accel = vec3f_add(accel, GravityField_eval(wdFieldAt(world, f), pos, vel));
        }
        Body_internalStepPrep(b, accel, dt);
        Body_internalPublish(b);
    }

    for (u32 i = 0u; i < n; i++) {
        Body a = wdBodyAt(world, i);
        if (!a.pointer || a.pointer == FREED)
            continue;
        for (u32 j = i + 1u; j < n; j++) {
            Body b = wdBodyAt(world, j);
            if (b.pointer && b.pointer != FREED)
                resolvePair(a, b);
        }
        resolveArenaWalls(world, a);
    }

    u32 awake = 0u;
    for (u32 i = 0u; i < n; i++) {
        Body b = wdBodyAt(world, i);
        if (!b.pointer || b.pointer == FREED)
            continue;
        Body_internalUpdateSleep(b, dt);
        Body_internalPublish(b);
        if (Body_kind(b) != BODY_STATIC && !Body_isSleeping(b))
            awake++;
    }

    TimeCache c = wdCache(world);
    if (c.pointer && c.pointer != FREED && n > 0u) {
        WorldSnapshot ws;
        memset(&ws, 0, sizeof(WorldSnapshot));
        wsnapSetCount(&ws, n);
        for (u32 i = 0u; i < n; i++)
            wsnapSetBodyAt(&ws, i, Body_readSnapshot(wdBodyAt(world, i)));
        (discard) TimeCache_record(c, tick, (f32) tick * dt, &ws, sizeof(WorldSnapshot));
    }

    pthread_mutex_unlock(wdLock(world));
    return awake > 0u;
}

u32 World_awakeCount(World world)
{
    if (!world.pointer || world.pointer == FREED)
        return 0u;

    pthread_mutex_lock(wdLock(world));
    u32 n = wdBodyCount(world);
    u32 awake = 0u;
    for (u32 i = 0u; i < n; i++) {
        Body b = wdBodyAt(world, i);
        if (b.pointer && b.pointer != FREED && Body_kind(b) != BODY_STATIC && !Body_isSleeping(b))
            awake++;
    }
    pthread_mutex_unlock(wdLock(world));
    return awake;
}
