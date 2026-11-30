#ifndef RAMON_TEST_EDGE_EXHAUST_H
#define RAMON_TEST_EDGE_EXHAUST_H

#include "vex.h"

/**
 * Executes the 4-tier (2 + e)^k combinatorial exhaustion, poison-value,
 * seeded chaos, and CVE memory-fault suite for vex/graphvex/ramon.
 * @param seed deterministic PRNG seed for Tier 3 chaos sampling
 * @return true when all 4 tiers pass
 */
bool RamonEdgeExhaust_runAll(u64 seed);

#endif
