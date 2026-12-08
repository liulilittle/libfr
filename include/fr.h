#ifndef FR_H
#define FR_H

/*
 * libfr - grid pathfinding.
 *
 * Movement model: eight-connected, a diagonal step requires both adjacent
 * orthogonal cells to be free (no corner cutting). FR_JPS is the documented
 * exception: it follows the paper's model, where a diagonal step needs at
 * least one of the two orthogonal cells free.
 *
 * Step costs: orthogonal 1, diagonal sqrt(2). FR_ASTAR16 adds knight steps
 * (2,1) and (1,2) at cost sqrt(5). All costs are Euclidean distances.
 *
 * Threading: a fr_grid may be read by any number of threads while another
 * thread writes it; a fr_solver must be used by one thread at a time.
 * fr_find_batch is the only entry point that starts threads.
 *
 * Memory: every object is owned by its creator. fr_grid_destroy and
 * fr_solver_destroy release everything the object allocated; fr_path_release
 * releases the path buffer but leaves the struct usable for reuse.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FR_VERSION_MAJOR 1
#define FR_VERSION_MINOR 0
#define FR_VERSION_PATCH 0

/* Algorithms accepted by fr_solver_create and fr_find_batch. */
enum fr_algo {
    FR_DIJKSTRA = 0, /* eight-way, no heuristic, optimal */
    FR_ASTAR8 = 1,   /* eight-way A*, octile heuristic, optimal */
    FR_ASTAR16 = 2,  /* adds knight moves, optimal for the 16-way graph */
    FR_THETA = 3,    /* any-angle relaxation through line of sight */
    FR_JPS = 4,      /* jump point search, optimal, allows corner cutting */
    FR_BFS = 5,      /* four-way breadth first, unit cost */
    FR_DFS = 6,      /* eight-way depth first, no optimality claim */
    FR_GREEDY = 7,   /* greedy best first on the heuristic */
    FR_BIDIR = 8,    /* bidirectional A*, optimal */
    FR_BSTAR = 9,    /* Berliner interval search, optimal */
    FR_CSTAR = 10,   /* heading state with a turn penalty, optimal */
    FR_DSTAR = 11,   /* D* Lite, incremental replanning, optimal */
    FR_ALGO_COUNT = 12
};
typedef enum fr_algo fr_algo;

/* Status codes returned by the entry points. Positive values are conditions,
 * negative values are argument or resource failures. */
enum fr_status {
    FR_OK = 0,
    FR_ENOPATH = 1,
    FR_ESTALE = 2,
    FR_EBUSY = 3,
    FR_EINVAL = -1,
    FR_ENOMEM = -2
};
typedef enum fr_status fr_status;

typedef struct fr_grid fr_grid;
typedef struct fr_solver fr_solver;

/* A path is a flat coordinate array: x0, y0, x1, y1, ... and the number of
 * cells. cost is the accumulated step cost. The buffer is owned by the path
 * and grown on demand. */
typedef struct fr_path {
    int32_t *pts;
    size_t count;
    size_t cap;
    double cost;
} fr_path;

typedef struct fr_query {
    int32_t sx;
    int32_t sy;
    int32_t gx;
    int32_t gy;
} fr_query;

/* Per-solver counters. expanded and generated reset at the start of each
 * fr_find call, so they describe the most recent query. */
typedef struct fr_stats {
    uint64_t expanded;
    uint64_t generated;
    uint64_t retries;
    uint64_t queries;
    double last_ms;
    double total_ms;
} fr_stats;

const char *fr_version(void);
const char *fr_algo_name(fr_algo algo);
const char *fr_status_text(int status);

/* -------------------------------------------------------------------------
 * Grid
 *
 * The occupancy store is one atomic bit per cell, packed into 64-bit words
 * with a row stride of whole words. Blocking updates are serialised by a
 * short spin lock among writers; readers never take the lock and always see
 * either the old or the new state of a cell.
 *
 * Every effective change bumps a version counter and appends the cell index
 * to a ring buffer, which D* Lite consumes to repair its state.
 * ------------------------------------------------------------------------- */

/* Allocates a grid. A new grid is fully walkable. Returns NULL for a
 * non-positive size, more than INT32_MAX cells, or allocation failure. */
fr_grid *fr_grid_create(int32_t width, int32_t height);

/* Releases the grid and its bitmap. */
void fr_grid_destroy(fr_grid *grid);

int32_t fr_grid_width(const fr_grid *grid);
int32_t fr_grid_height(const fr_grid *grid);
size_t fr_grid_cells(const fr_grid *grid);

/* Monotonic change counter; incremented once per effective blocking change
 * or one per fr_grid_clear that altered at least one cell. */
uint64_t fr_grid_version(const fr_grid *grid);

/* Bounds test for a coordinate. */
bool fr_grid_in_bounds(const fr_grid *grid, int32_t x, int32_t y);

/* Returns 1 when blocked, 0 when free, FR_EINVAL when out of bounds. */
int fr_grid_blocked(const fr_grid *grid, int32_t x, int32_t y);

/* Sets one cell. Setting a cell to the value it already has is a no-op and
 * does not bump the version. FR_EINVAL for a null grid or out-of-range cell. */
int fr_grid_set_blocked(fr_grid *grid, int32_t x, int32_t y, bool blocked);

/* Sets count cells given as pairs in xy (x0, y0, x1, y1, ...). The whole
 * array is validated before any cell changes. */
int fr_grid_set_blocked_many(fr_grid *grid, const int32_t *xy, size_t count, bool blocked);

/* Sets every cell to the same state. */
int fr_grid_clear(fr_grid *grid, bool blocked);

/* -------------------------------------------------------------------------
 * Solver
 *
 * A solver owns reusable work space (arena, queues, path scratch) sized to
 * the largest grid it has seen. Creating one per thread and reusing it
 * across queries removes almost all per-query allocation.
 * ------------------------------------------------------------------------- */

/* Returns NULL for an unknown algorithm or allocation failure. */
fr_solver *fr_solver_create(fr_algo algo);

/* Releases the solver and every buffer it owns. */
void fr_solver_destroy(fr_solver *solver);

/* Switches the algorithm. Any incremental state (D* Lite) is discarded. */
int fr_solver_set_algo(fr_solver *solver, fr_algo algo);
fr_algo fr_solver_algo(const fr_solver *solver);
fr_stats fr_solver_stats(const fr_solver *solver);

/* Retries applied when a query returns FR_ESTALE because the grid changed
 * during the search. Default 3. */
void fr_solver_set_max_retries(fr_solver *solver, unsigned retries);

/* Extra cost added whenever the heading changes. Used by FR_CSTAR only.
 * Default 0.5. Values below zero are clamped to zero at query time. */
void fr_solver_set_turn_cost(fr_solver *solver, double turn_cost);

/* -------------------------------------------------------------------------
 * Queries
 * ------------------------------------------------------------------------- */

/* Finds a path from (sx, sy) to (gx, gy). On FR_OK, path holds the cells
 * and cost. On FR_ENOPATH the goal cannot be reached. FR_ESTALE means the
 * grid changed faster than the retry budget; the result is unusable.
 * FR_EINVAL covers a null argument, an out-of-range coordinate, or a grid
 * larger than the algorithm supports. */
int fr_find(fr_solver *solver, const fr_grid *grid, int32_t sx, int32_t sy,
            int32_t gx, int32_t gy, fr_path *path);

/* Runs one query per goal and returns the cheapest result. gxy holds
 * goal_count coordinate pairs. goal_index receives the winning index when
 * it is non-null. */
int fr_find_multi(fr_solver *solver, const fr_grid *grid, int32_t sx, int32_t sy,
                  const int32_t *gxy, size_t goal_count, fr_path *path,
                  size_t *goal_index);

/* Solves count queries in parallel. threads == 0 uses every hardware thread;
 * the value is clamped to the query count. status[i] receives the per-query
 * return code and paths[i] the result. The caller owns both arrays and must
 * release each path. One solver per worker thread, created and destroyed by
 * the call. */
int fr_find_batch(const fr_grid *grid, fr_algo algo, const fr_query *queries,
                  size_t count, fr_path *paths, int *status, unsigned threads);

/* -------------------------------------------------------------------------
 * Paths
 * ------------------------------------------------------------------------- */

/* Initialises a path to empty. Must be called before the first fr_find. */
void fr_path_init(fr_path *path);

/* Releases the buffer and resets the struct. Safe on a zeroed struct. */
void fr_path_release(fr_path *path);

/* Structural check: every consecutive pair must be a legal step for the
 * algorithm's movement model, and every cell must be free. */
bool fr_path_valid(const fr_grid *grid, const fr_path *path, fr_algo algo);

/* Milliseconds from a monotonic clock. */
double fr_now_ms(void);

/* Number of hardware threads this process may use. */
unsigned fr_cpu_count(void);

#ifdef __cplusplus
}
#endif

#endif

