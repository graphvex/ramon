#include "vex.h"
#include "ramon.h"
#include "nio/ramon_memory.h"
#include "test/edge_exhaust.h"
#include "test/edge_matrix_vectors.h"
#include "re/nio/mem.h"
#include "re/primitive/vex-string.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#if !defined(VEX_PLATFORM_WINDOWS_X86_64) && !defined(VEX_PLATFORM_WINDOWS_ARM64)
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

;;DEFINITION
/**
 * ============================================================================
 * DEFINITION: RamonEdgeExhaust
 * ============================================================================
 * 4-tier (2 + e)^k combinatorial exhaustion, poison-value, seeded chaos, and
 * CVE memory-fault verification harness for vex/graphvex/ramon (vec3f math,
 * Bound collision, Anim timelines, Keyframe tracks, Body/World physics, and
 * Ramon_arena).
 * ============================================================================
 */

;;OVERVIEW
/**
 * ============================================================================
 * MODULE: RamonEdgeExhaust (vex/graphvex/ramon/test/edge_exhaust.c)
 * ============================================================================
 * --FUNCTIONS----------------------------
 * public   RamonEdgeExhaust_runAll(...)    executes all 4 exhaustion tiers
 * private  rmEdgeRandU32(...)              deterministic xorshift64 PRNG
 * private  rmEdgeRunVector(...)            verifies one 5-axis feature vector
 * private  rmEdgeTestPoisonSweeps()        runs Tier 2 domain poison sweeps
 * private  rmEdgeAssertAbortWithTip(...)   fork() SIGABRT + tip: CVE death test
 * private  rmEdgeTestCveProbes()           runs Tier 4 CVE memory-fault probes
 * private  rmEdgeParseSeed(...)            parses --edge-seed CLI override
 * ============================================================================
 */

/**
 * Deterministic xorshift64* PRNG for reproducible Tier 3 chaos sampling.
 * @param state pointer to 64-bit PRNG state
 * @return next 32-bit pseudorandom value
 */
static u32 rmEdgeRandU32(u64 *state)
{
    u64 x = *state;

    if(x == 0u)
        x = 0x9E3779B97F4A7C15ull;

    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    *state = x;

    return (u32) ((x * 0x2545F4914F6CDD1Dull) >> 32);
}

/**
 * Executes one 5-axis combinatorial vector across vec3f math, Bound, Anim,
 * Keyframe, and Body physics.
 * @param vecM   math_vec state index (0..4)
 * @param boundM bound_box state index (0..4)
 * @param animM  anim_time state index (0..4)
 * @param kfM    keyframe state index (0..3)
 * @param physM  physics_step state index (0..4)
 * @return true when all invariants hold
 */
static bool rmEdgeRunVector(u8 vecM, u8 boundM, u8 animM, u8 kfM, u8 physM)
{
    vec3f p = vec3f_3(0.0f, 0.0f, 0.0f);
    if(vecM == 1u)
        p = vec3f_3(1.0f, 0.0f, 0.0f);
    else if(vecM == 2u)
        p = vec3f_3(NAN, 1.0f, 0.0f);
    else if(vecM == 3u)
        p = vec3f_3(INFINITY, -INFINITY, 0.0f);
    else if(vecM == 4u)
        p = vec3f_3(-0.0f, -0.0f, -0.0f);

    Bound b = Bound_box3d(1.0f, 1.0f, 1.0f);
    if(boundM == 1u)
        b = Bound_withOffset(Bound_sphere(2.0f), vec3f_3(1.0f, 2.0f, 0.0f));
    else if(boundM == 2u)
        b = Bound_box3d(-2.0f, -1.0f, -3.0f);
    else if(boundM == 3u)
        b = Bound_aabb2d(0.0f, 0.0f);
    else if(boundM == 4u)
        b = Bound_circle(NAN);

    Bound unit = Bound_sphere(1.5f);
    BoundContact ct = Bound_test(b, p, unit, vec3f_3(0.0f, 0.0f, 0.0f));
    (discard) Bound_containsPoint(b, p, vec3f_3(0.0f, 0.0f, 0.0f));
    if(vecM < 2u && boundM < 4u && ct.hit && (!isfinite(ct.depth) || ct.depth < 0.0f))
        return false;

    Anim anim = Anim(0.0f, 100.0f, 1.0f, CURVE_EASE, CURVE_IN_OUT);
    if(!anim.pointer)
        return false;

    Anim_start(anim);
    if(animM == 0u)
        (discard) Anim_step(anim, 0.0f);
    else if(animM == 1u)
        (discard) Anim_step(anim, 0.5f);
    else if(animM == 2u)
        (discard) Anim_step(anim, 2.5f);
    else if(animM == 3u)
        (discard) Anim_step(anim, -0.25f);
    else
        (discard) Anim_step(anim, NAN);

    f32 aval = Anim_value(anim);
    Anim_destroy(&anim);
    if(!isfinite(aval))
        return false;

    if(kfM > 0u)
    {
        Track tr = Track();
        if(!tr.pointer)
            return false;
        if(kfM == 1u)
        {
            (discard) Track_addKeyframe(tr, 0.0f, 0.0f, 0xFFFFFFFFu, CURVE_NORMAL, CURVE_IN);
            (discard) Track_addKeyframe(tr, 1.0f, 10.0f, 0xFFFFFFFFu, CURVE_NORMAL, CURVE_OUT);
        }
        else if(kfM == 2u)
        {
            (discard) Track_addKeyframe(tr, 0.5f, 1.0f, 0xFFFFFFFFu, CURVE_NORMAL, CURVE_IN);
            (discard) Track_addKeyframe(tr, 0.5f, 2.0f, 0xFFFFFFFFu, CURVE_NORMAL, CURVE_OUT);
        }
        else
        {
            (discard) Track_addKeyframe(tr, 2.0f, 20.0f, 0xFFFFFFFFu, CURVE_NORMAL, CURVE_IN);
            (discard) Track_addKeyframe(tr, 0.5f, 5.0f, 0xFFFFFFFFu, CURVE_NORMAL, CURVE_OUT);
        }
        Track_seek(tr, 0.5f);
        f32 tv = Track_value(tr);
        Track_destroy(&tr);
        if(!isfinite(tv))
            return false;
    }

    if(physM > 0u)
    {
        f32 mass = 1.0f;
        if(physM == 2u)
            mass = 0.0f;
        Body body = Body_dynamic(vec3f_3(0.0f, 10.0f, 0.0f), mass, Bound_sphere(1.0f));
        if(!body.pointer)
            return false;
        if(physM == 4u)
            Body_setVelocity(body, vec3f_3(NAN, INFINITY, -INFINITY));
        else
            Body_applyForce(body, vec3f_3(0.0f, -9.81f, 0.0f));
        vec3f pos = Body_position(body);
        Body_destroy(&body);
        if(!isfinite(pos.x) || !isfinite(pos.y) || !isfinite(pos.z))
            return false;
    }

    return true;
}

/**
 * Executes Tier 2 poison-value sweeps across Anim, Track, and Body.
 * @return true when all poison checks pass
 */
static bool rmEdgeTestPoisonSweeps()
{
    if(Anim_step(Anim_zero(), 0.016f))
        return false;

    if(Anim_value(Anim_zero()) != 0.0f)
        return false;

    Anim_destroy(nullptr);
    Track_destroy(nullptr);
    Body_destroy(nullptr);

    if(!isfinite(Curve_eval(CURVE_NORMAL, CURVE_IN, NAN)))
        return false;

    if(!isfinite(Curve_eval(CURVE_ELASTIC, CURVE_OUT, INFINITY)))
        return false;

    if(!isfinite(Curve_eval(CURVE_BOUNCE, CURVE_IN, -INFINITY)))
        return false;

    return true;
}

/**
 * Forks a child under default MEMORY_FAULT_ABORT to verify double-free or
 * FREED sentinel misuse on Ramon_arena emits FATAL MEMORY FAULT + tip:
 * and dies with SIGABRT.
 * @param useFreedSentinel true to free FREED sentinel, false to double-free block
 * @return true when child terminates with SIGABRT and expected diagnostics
 */
static bool rmEdgeAssertAbortWithTip(bool useFreedSentinel)
{
#if defined(VEX_PLATFORM_WINDOWS_X86_64) || defined(VEX_PLATFORM_WINDOWS_ARM64)
    (discard) useFreedSentinel;
    return true;
#else
    i32 pipeFd[2] = { -1, -1 };
    if(pipe(pipeFd) != 0)
        return false;

    pid_t pid = fork();
    if(pid < 0)
    {
        close(pipeFd[0]);
        close(pipeFd[1]);
        return false;
    }

    if(pid == 0)
    {
        close(pipeFd[0]);
        (discard) dup2(pipeFd[1], STDERR_FILENO);
        close(pipeFd[1]);
        Memory_setFaultPolicy(MEMORY_FAULT_ABORT);

        if(useFreedSentinel)
        {
            (discard) MemoryArena_free(Ramon_arena(), FREED);
            _exit(0);
        }

        any blk = MemoryArena_alloc(Ramon_arena(), 0x601u, 64u);
        any keep = MemoryArena_alloc(Ramon_arena(), 0x601u, 64u);
        (discard) keep;
        (discard) MemoryArena_free(Ramon_arena(), blk);
        (discard) MemoryArena_free(Ramon_arena(), blk);
        _exit(0);
    }

    close(pipeFd[1]);

    utf8 dump[4096];
    memset(dump, 0, sizeof(dump));
    bytes total = 0u;

    while(total + 1u < sizeof(dump))
    {
        i64 n = (i64) read(pipeFd[0], dump + total, sizeof(dump) - 1u - total);
        if(n <= 0)
            break;
        total += (bytes) n;
    }

    close(pipeFd[0]);

    i32 status = 0;
    if(waitpid(pid, &status, 0) != pid)
        return false;

    if(!WIFSIGNALED(status) || WTERMSIG(status) != SIGABRT)
        return false;

    return string_contains(dump, "FATAL MEMORY FAULT")
        && string_contains(dump, "double-free")
        && string_contains(dump, "tip:");
#endif
}

/**
 * Executes Tier 4 CVE memory-fault probes on Ramon_arena.
 * @return true when death tests, UAF checks, and scoped fault policy pass
 */
static bool rmEdgeTestCveProbes()
{
    if(Memory_faultPolicy() != MEMORY_FAULT_ABORT)
        return false;

    if(!rmEdgeAssertAbortWithTip(false) || !rmEdgeAssertAbortWithTip(true))
        return false;

    any blk = MemoryArena_alloc(Ramon_arena(), 0x602u, 64u);
    any anchor = MemoryArena_alloc(Ramon_arena(), 0x602u, 64u);
    if(!blk || !anchor)
    {
        (discard) MemoryArena_free(Ramon_arena(), blk);
        (discard) MemoryArena_free(Ramon_arena(), anchor);
        return false;
    }

    if(!MemoryArena_free(Ramon_arena(), blk))
        return false;

    if(!Memory_isFreed(blk))
        return false;

    if(Memory_safeHeader(blk) != nullptr || Memory_type(blk) != 0u || Memory_length(blk) != 0u)
        return false;

    if(Memory_realloc(blk, 128u) != nullptr)
        return false;

    Memory_setFaultPolicy(MEMORY_FAULT_RETURN_FALSE);
    bool dfBlk = MemoryArena_free(Ramon_arena(), blk);
    bool dfSent = MemoryArena_free(Ramon_arena(), FREED);
    Memory_setFaultPolicy(MEMORY_FAULT_ABORT);

    if(dfBlk || dfSent || Memory_faultPolicy() != MEMORY_FAULT_ABORT)
        return false;

    if(!MemoryArena_free(Ramon_arena(), anchor))
        return false;

    return true;
}

/**
 * Runs all 4 exhaustion tiers for vex/graphvex/ramon.
 * @param seed deterministic PRNG seed for Tier 3 chaos sampling
 * @return true on pass
 */
bool RamonEdgeExhaust_runAll(u64 seed)
{
    if(!Memory_init(0u))
        return false;

    for(u32 mask = 0u; mask < 32u; mask++)
    {
        u8 a0 = (u8) ((mask >> 0u) & 1u);
        u8 a1 = (u8) ((mask >> 1u) & 1u);
        u8 a2 = (u8) ((mask >> 2u) & 1u);
        u8 a3 = (u8) ((mask >> 3u) & 1u);
        u8 a4 = (u8) ((mask >> 4u) & 1u);
        if(!rmEdgeRunVector(a0, a1, a2, a3, a4))
        {
            fprint(stderr, "RamonEdgeExhaust: FAIL 2^5 mask=", mask);
            return false;
        }
    }

    for(u32 i = 0u; i < EDGE_RAMON_PAIRWISE_COUNT; i++)
    {
        RamonEdgeVector v = g_ramonEdgePairwise[i];
        if(!rmEdgeRunVector(v.mathVecMode, v.boundBoxMode, v.animTimeMode,
                            v.keyframeMode, v.physicsStepMode))
        {
            fprint(stderr, "RamonEdgeExhaust: FAIL pairwise idx=", i);
            return false;
        }
    }

    if(!rmEdgeTestPoisonSweeps())
    {
        fprint(stderr, "RamonEdgeExhaust: FAIL poison sweeps");
        return false;
    }

    u64 prng = seed;
    for(u32 i = 0u; i < 64u; i++)
    {
        u8 a0 = (u8) (rmEdgeRandU32(&prng) % 5u);
        u8 a1 = (u8) (rmEdgeRandU32(&prng) % 5u);
        u8 a2 = (u8) (rmEdgeRandU32(&prng) % 5u);
        u8 a3 = (u8) (rmEdgeRandU32(&prng) % 4u);
        u8 a4 = (u8) (rmEdgeRandU32(&prng) % 5u);
        if(!rmEdgeRunVector(a0, a1, a2, a3, a4))
        {
            fprint(stderr, "RamonEdgeExhaust: FAIL chaos seed=", seed, " iter=", i);
            return false;
        }
    }

    if(!rmEdgeTestCveProbes())
    {
        fprint(stderr, "RamonEdgeExhaust: FAIL CVE probes");
        return false;
    }

    return true;
}

#if defined(EDGE_EXHAUST_STANDALONE)
/**
 * Parses --edge-seed <u64> from command line arguments.
 * @param argc argument count
 * @param argv argument vector
 * @return parsed seed or default seed
 */
static u64 rmEdgeParseSeed(i32 argc, utf8 **argv)
{
    u64 seed = 20261126ull;

    for(i32 i = 1; i + 1 < argc; i++)
    {
        if(string_equals(argv[i], "--edge-seed"))
            seed = (u64) strtoull(argv[i + 1], nullptr, 10);
    }

    return seed;
}

/**
 * Standalone entry point for vex/graphvex/ramon edge exhaustion harness.
 * @param argc argument count
 * @param argv argument vector
 * @return 0 on pass, 1 on failure
 */
i32 main(i32 argc, utf8 **argv)
{
    u64 seed = rmEdgeParseSeed(argc, argv);

    if(!RamonEdgeExhaust_runAll(seed))
        return 1;

    print("graphvex/ramon edge_exhaust: PASS (seed=", seed, ")");
    return 0;
}
#endif
