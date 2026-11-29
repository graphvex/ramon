# ramon

Dedicated off-main-thread animation, keyframe, and 2D/3D rigid-body physics
engine for the `graphvex` stack.

a little cheeky nod to Ramon Santamaria, the creator of Raylib and r* Library Stack

```bash
# Build and run DarlingDemo (which compiles and exercises graphvex/ramon) from worktree/
./tools/shell/build_darling_demo.sh --headless
```

```text
lib + re -> ramon (SimLoop, TimeCache, Curve, Anim, Track, Bound, GravityField, Body, World) -> darling | meld
```

## Problem and Purpose

UI animations, multi-stop keyframe tracks, and rigid-body physics should not
block the window/compositor thread or scatter ad-hoc timers across widgets.
`ramon` runs all registered steppers on a dedicated fixed-timestep background
`SimLoop` that parks at 0% CPU when every stepper is idle or settled, publishes
immutable thread-safe snapshots (`AnimSnapshot`, `TrackSnapshot`,
`BodySnapshot`) for UI and 3D consumers to read without stalling, and records
tick-indexed `TimeCache` ring-buffer snapshots for deterministic scrubbing and
rewind-resimulation.

## Architecture and Seams

- **`ramon.h`** -- Public umbrella header re-exporting `time/`, `anim/`,
  `keyframe/`, `bound/`, `gravity/`, and `move/`.
- **`nio/ramon_memory.{h,c}`** -- Lazy per-library `MemoryArena` owner
  (`Ramon_arena()`, `Ramon_arenaShutdown()`) backed by `re`'s `MemoryPool`,
  starting at zero OS pages and growing on demand.
- **`time/loop.{h,c}`** -- Dedicated background fixed-timestep `SimLoop`
  (with lazy 60 Hz `SimLoop_default()`), thread lifecycle/wakeups, pause and
  time-scale controls, deterministic `SimLoop_stepOnce`, and
  `SimLoop_rewindTick`.
- **`time/cache.{h,c}`** -- Tick-indexed ring-buffer `TimeCache` supporting
  exact reads, nearest-tick lookup, and post-rewind truncation.
- **`anim/curve.{h,c}`** -- Unified easing evaluator (`Curve_eval`) and
  velocity derivative (`Curve_vel`) across 7 families (`NORMAL`, `EASE`,
  `SINE`, `EXPONENTIAL`, `ELASTIC`, `BACK`, `BOUNCE`) x 3 directions (`IN`,
  `OUT`, `IN_OUT`), plus RGBA8 and `lib` `vec2f`/`vec3f`/`vec4f` lerps.
- **`anim/anim.{h,c}`** -- UI-agnostic, thread-safe `Anim` property timeline
  for scalar `f32`, `vec2f`, `vec3f`, and RGBA8 color with 7x3 curves, damped
  spring physics, delay/loop/ping-pong controls, `SimLoop` attachment, and
  `AnimSnapshot` restore.
- **`keyframe/keyframe.{h,c}`** -- Multi-stop `Keyframe` and `Track` timelines
  (up to `TRACK_MAX_KEYFRAMES = 32`, kept sorted by timestamp) with per-segment
  curves, `SimLoop` attachment, and `TimeCache` backtracking.
- **`bound/bound.{h,c}`** -- 2D and 3D local-space collision bounds
  (`BOUND_CIRCLE`, `BOUND_AABB2D`, `BOUND_SPHERE`, `BOUND_BOX3D`), narrowphase
  contact manifold tests (`Bound_test` returning `BoundContact`), and point
  containment (`Bound_containsPoint`).
- **`gravity/gravity.{h,c}`** -- Value-type `GravityField` evaluators for
  uniform acceleration (`GRAVITY_UNIFORM`), radial point attractors/repulsors
  (`GRAVITY_POINT`), and linear velocity drag (`GRAVITY_DRAG`).
- **`move/body.{h,c}`** -- 2D/3D rigid `Body` (`BODY_STATIC`,
  `BODY_KINEMATIC`, `BODY_DYNAMIC`) with collision `Bound`, restitution,
  friction, impulses/forces, automatic sleep state, and `BodySnapshot` reads.
- **`move/world.{h,c}`** -- 2D/3D physics `World` (up to `WORLD_MAX_BODIES = 64`
  and `WORLD_MAX_FIELDS = 16`) executing on `SimLoop` with `GravityField`s,
  pairwise `Bound` collision resolution, 2D/3D arena boundary walls, automatic
  body sleep, and `TimeCache` tick backtracking.

## Future Work

- Populate the reserved `math/` and `physics/` subdirectories as broader
  kinematics, constraints, and solver passes are added.
- Add a dedicated standalone headless test suite under `tests/` alongside the
  existing `DarlingDemo` animation integration (`darling/move/element_move.h`
  and `darling/test/pages/animations/`).

## Scope and Limitations

- **Scope:** Off-main-thread simulation timing, snapshot backtracking, easing
  curves, property animations, keyframe tracks, collision bounds, force fields,
  and 2D/3D rigid-body motion.
- **Deliberately not covered:** No rendering, GPU resources, compositing, or UI
  widget ownership (those belong to `graphvex/api`, `collage`, `meld`, and
  `darling`). Dependencies point downward only to `lib` and `vex/re`.
- **Known limits:** Fixed inline capacities (`TRACK_MAX_KEYFRAMES = 32`,
  `WORLD_MAX_BODIES = 64`, `WORLD_MAX_FIELDS = 16`); `math/` and `physics/` are
  empty placeholder directories. Currently compiled and exercised on macOS
  arm64 through `DarlingDemo`.
