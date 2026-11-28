#include "vex.h"
#include "nio/ramon_memory.h"

;;DEFINITION
/**
 * ============================================================================
 * DEFINITION: RamonMemory (graphvex/ramon/nio/ramon_memory.c)
 * ============================================================================
 * Per-library MemoryArena owner for graphvex/ramon, backed by Relational
 * Engine's MemoryPool. Starts at zero OS pages and grows on demand.
 * ============================================================================
 */

;;OVERVIEW
/**
 * ============================================================================
 * MODULE: RamonMemory (nio/ramon_memory)
 * ============================================================================
 * Lazily creates and shuts down ramon's dedicated MemoryArena.
 *
 * --FUNCTIONS----------------------------
 * public   Ramon_arena(...)          returns or lazily creates the arena
 * public   Ramon_arenaShutdown(...)  destroys the arena and returns pages
 * ============================================================================
 */

static MemoryArena *s_ramonArena = nullptr;

/** Lazily create and return ramon's page-pooled MemoryArena. */
MemoryArena *Ramon_arena()
{
    if (s_ramonArena == nullptr)
        s_ramonArena = MemoryArena();

    return s_ramonArena;
}

/** Destroy ramon's MemoryArena and return all pages to MemoryPool. */
fn Ramon_arenaShutdown()
{
    if (s_ramonArena != nullptr) {
        MemoryArena_destroy(s_ramonArena);
        s_ramonArena = nullptr;
    }
}
