#ifndef RAMON_TEST_EDGE_MATRIX_VECTORS_H
#define RAMON_TEST_EDGE_MATRIX_VECTORS_H

#include "vex.h"

#define EDGE_RAMON_PAIRWISE_COUNT 40u

/**
 * Generated t=2 pairwise covering array for preset 'ramon'.
 * Full (2+e)^k space: 2500 | 2^k core: 32 | pairwise vectors: 40.
 *
 * u8 mathVecMode     - 0=off_zero, 1=on_unit, 2=nan_vec, 3=inf_vec, 4=neg_zero
 * u8 boundBoxMode    - 0=off_unit, 1=on_offset, 2=inverted_min_max, 3=zero_extents, 4=nan_bounds
 * u8 animTimeMode    - 0=off_0, 1=on_mid, 2=over_duration, 3=neg_dt, 4=nan_dt
 * u8 keyframeMode    - 0=off_0_keys, 1=on_multi_keys, 2=duplicate_t, 3=unsorted_t
 * u8 physicsStepMode - 0=off_rest, 1=on_gravity, 2=zero_mass, 3=huge_dt, 4=nan_vel
 */
typedef struct RamonEdgeVector {
    u8 mathVecMode;
    u8 boundBoxMode;
    u8 animTimeMode;
    u8 keyframeMode;
    u8 physicsStepMode;
} RamonEdgeVector;

/**
 * Covering array of 40 t=2 pairwise vectors for preset 'ramon'.
 */
static const RamonEdgeVector g_ramonEdgePairwise[EDGE_RAMON_PAIRWISE_COUNT] = {
    { 3, 3, 0, 0, 2 },
    { 4, 1, 4, 0, 0 },
    { 3, 4, 4, 2, 3 },
    { 2, 2, 1, 1, 0 },
    { 0, 3, 2, 3, 3 },
    { 4, 4, 3, 3, 1 },
    { 1, 0, 2, 2, 2 },
    { 1, 3, 4, 1, 1 },
    { 1, 2, 3, 0, 3 },
    { 3, 0, 1, 0, 4 },
    { 2, 1, 3, 1, 4 },
    { 3, 2, 2, 3, 4 },
    { 2, 1, 0, 3, 2 },
    { 0, 4, 0, 1, 2 },
    { 0, 3, 1, 2, 4 },
    { 2, 4, 2, 2, 0 },
    { 2, 0, 0, 0, 1 },
    { 3, 2, 0, 2, 1 },
    { 3, 1, 1, 1, 3 },
    { 0, 1, 3, 2, 0 },
    { 4, 0, 4, 1, 4 },
    { 4, 3, 0, 3, 0 },
    { 4, 2, 4, 0, 2 },
    { 1, 0, 0, 3, 0 },
    { 4, 1, 2, 1, 3 },
    { 0, 2, 4, 0, 1 },
    { 1, 1, 2, 1, 1 },
    { 1, 4, 4, 2, 4 },
    { 3, 0, 3, 1, 2 },
    { 2, 3, 1, 3, 2 },
    { 2, 0, 1, 1, 3 },
    { 4, 4, 1, 2, 3 },
    { 1, 3, 1, 1, 1 },
    { 3, 2, 2, 0, 0 },
    { 3, 4, 0, 0, 0 },
    { 0, 0, 3, 1, 2 },
    { 1, 0, 0, 3, 4 },
    { 0, 3, 3, 2, 4 },
    { 2, 0, 4, 3, 2 },
    { 3, 3, 0, 2, 3 }
};

#endif
