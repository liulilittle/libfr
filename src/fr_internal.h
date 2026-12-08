#ifndef FR_INTERNAL_H
#define FR_INTERNAL_H

#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif

#include "../include/fr.h"

#include <math.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#if defined(_WIN32)
#include <windows.h>
#else
#include <pthread.h>
#include <unistd.h>
#include <time.h>
#endif

#define FR_SQRT2 1.41421356237309504880168872420969808
#define FR_SQRT5 2.23606797749978969640917366873127624
#define FR_INF 1e300
#define FR_CHANGE_CAP 65536u
#define FR_TURN_NONE 8
#define FR_CSTAR_MAX_CELLS (1u << 22)
#define FR_BSTAR_MAX_ARCS 16

enum { FR_KIND_ORTHO = 0, FR_KIND_DIAG = 1, FR_KIND_KNIGHT = 2 };

typedef struct fr_dir {
    int8_t dx;
    int8_t dy;
    uint8_t kind;
    double cost;
} fr_dir;

extern const fr_dir fr_dirs8[8];
extern const fr_dir fr_dirs16[16];

struct fr_grid {
    int32_t w;
    int32_t h;
    int32_t words;
    uint64_t cells;
    _Atomic uint64_t *bits;
    _Atomic int lock;
    _Atomic uint64_t seq;
    _Atomic uint64_t head;
    _Atomic uint64_t version;
    _Atomic uint32_t log[FR_CHANGE_CAP];
};


static inline int32_t fr_x(const fr_grid *g, int32_t id) { return id % g->w; }
static inline int32_t fr_y(const fr_grid *g, int32_t id) { return id / g->w; }

static inline bool fr_in_bounds(const fr_grid *g, int32_t x, int32_t y) {
    return (uint32_t)x < (uint32_t)g->w && (uint32_t)y < (uint32_t)g->h;
}

static inline bool fr_blocked_raw(const fr_grid *g, int32_t x, int32_t y) {
    uint64_t word = atomic_load_explicit(
        &g->bits[(size_t)y * (size_t)g->words + ((size_t)x >> 6)],
        memory_order_relaxed);
    return ((word >> ((uint32_t)x & 63u)) & 1u) != 0u;
}

static inline bool fr_free(const fr_grid *g, int32_t x, int32_t y) {
    return fr_in_bounds(g, x, y) && !fr_blocked_raw(g, x, y);
}

static inline bool fr_version_is(const fr_grid *g, uint64_t v) {
    return atomic_load_explicit(&g->version, memory_order_acquire) == v;
}

static inline double fr_octile(int32_t dx, int32_t dy) {
    int32_t ax = dx < 0 ? -dx : dx;
    int32_t ay = dy < 0 ? -dy : dy;
    int32_t mn = ax < ay ? ax : ay;
    int32_t mx = ax < ay ? ay : ax;
    return (double)(mx - mn) + FR_SQRT2 * (double)mn;
}

static inline double fr_euclid(int32_t dx, int32_t dy) {
    return sqrt((double)dx * (double)dx + (double)dy * (double)dy);
}

typedef struct fr_arena {
    double *g;
    double *f;
    int32_t *parent;
    uint32_t *mark;
    uint32_t *state;
    int32_t *pos;
    uint64_t cells;
    uint32_t stamp;
} fr_arena;

typedef struct fr_heap {
    int32_t *ids;
    size_t len;
    size_t cap;
} fr_heap;

typedef struct fr_dq {
    int32_t *ids;
    double *k1;
    double *k2;
    size_t len;
    size_t cap;
} fr_dq;

struct fr_solver {
    fr_algo algo;
    const fr_grid *grid;
    fr_arena a;
    fr_heap heap;
    fr_arena b;
    fr_heap heapb;
    double *rhs;
    uint64_t rhs_cap;
    struct fr_dq dq;
    int32_t *dpos;
    uint64_t dpos_cap;
    uint64_t dver;
    uint64_t dhead;
    int32_t dgoal;
    int32_t dlast;
    const fr_grid *dgrid;
    int dstate;
    double km;
    int32_t dstart;
    double turn_cost;
    unsigned max_retries;
    uint64_t expanded;
    uint64_t generated;
    uint64_t queries;
    double last_ms;
    double total_ms;
    uint64_t retries;
    uint64_t guard;
    uint32_t fast_tag;
};

int fr_arena_reserve(fr_arena *a, uint64_t cells, bool reset);
void fr_arena_release(fr_arena *a);
int fr_heap_reserve(fr_heap *h, size_t want);
void fr_heap_release(fr_heap *h);
void fr_heap_clear(fr_heap *h);
void fr_heap_push(fr_solver *s, fr_heap *h, fr_arena *a, int32_t id, double key);
void fr_heap_decrease(fr_solver *s, fr_heap *h, fr_arena *a, int32_t id, double key);
int32_t fr_heap_pop(fr_solver *s, fr_heap *h, fr_arena *a);
uint32_t fr_stamp_next(fr_arena *a);

int fr_path_reserve(fr_path *p, size_t want);
int fr_path_push(fr_path *p, int32_t x, int32_t y);
int fr_path_from_parents(fr_solver *s, int32_t goal, fr_path *out);
int fr_path_from_parents_los(fr_solver *s, int32_t goal, fr_path *out);
int fr_emit_line(const fr_grid *g, int32_t x0, int32_t y0, int32_t x1, int32_t y1, fr_path *out);
int fr_emit_octile(const fr_grid *g, int32_t x0, int32_t y0, int32_t x1, int32_t y1, fr_path *out);
int fr_path_from_parents_octile(fr_solver *s, int32_t goal, fr_path *out);

static inline bool fr_move_legal(const fr_grid *g, int32_t x, int32_t y, const fr_dir *d,
                                 _Atomic uint64_t *bits, int32_t words) {
    int32_t nx = x + d->dx;
    int32_t ny = y + d->dy;
    uint64_t w = atomic_load_explicit(&bits[(size_t)ny * (size_t)words + ((size_t)nx >> 6)],
                                      memory_order_relaxed);
    if (((w >> ((uint32_t)nx & 63u)) & 1u) != 0u) return false;
    if (d->kind == FR_KIND_DIAG) {
        int32_t ax = x + d->dx;
        uint64_t w1 = atomic_load_explicit(&bits[(size_t)y * (size_t)words + ((size_t)ax >> 6)],
                                           memory_order_relaxed);
        if (((w1 >> ((uint32_t)ax & 63u)) & 1u) != 0u) return false;
        int32_t ay = y + d->dy;
        uint64_t w2 = atomic_load_explicit(&bits[(size_t)ay * (size_t)words + ((size_t)x >> 6)],
                                           memory_order_relaxed);
        if (((w2 >> ((uint32_t)x & 63u)) & 1u) != 0u) return false;
    } else if (d->kind == FR_KIND_KNIGHT) {
        int32_t ox;
        int32_t oy;
        if (d->dx == 2 || d->dx == -2) {
            ox = x + (d->dx > 0 ? 1 : -1);
            oy = y;
        } else {
            ox = x;
            oy = y + (d->dy > 0 ? 1 : -1);
        }
        uint64_t wo = atomic_load_explicit(&bits[(size_t)oy * (size_t)words + ((size_t)ox >> 6)],
                                           memory_order_relaxed);
        if (((wo >> ((uint32_t)ox & 63u)) & 1u) != 0u) return false;
    }
    (void)g;
    return true;
}

bool fr_los(const fr_grid *g, int32_t x0, int32_t y0, int32_t x1, int32_t y1);
bool fr_step_legal(const fr_grid *g, int32_t x0, int32_t y0, int32_t x1, int32_t y1, fr_algo algo);
double fr_step_cost(const fr_grid *g, int32_t x0, int32_t y0, int32_t x1, int32_t y1, fr_algo algo);

int fr_run_astar(fr_solver *s, const fr_grid *g, int32_t sx, int32_t sy, int32_t gx, int32_t gy, fr_algo algo, fr_path *out);
int fr_run_greedy(fr_solver *s, const fr_grid *g, int32_t sx, int32_t sy, int32_t gx, int32_t gy, fr_path *out);
int fr_run_bfs(fr_solver *s, const fr_grid *g, int32_t sx, int32_t sy, int32_t gx, int32_t gy, fr_path *out);
int fr_run_dfs(fr_solver *s, const fr_grid *g, int32_t sx, int32_t sy, int32_t gx, int32_t gy, fr_path *out);
int fr_run_jps(fr_solver *s, const fr_grid *g, int32_t sx, int32_t sy, int32_t gx, int32_t gy, fr_path *out);
int fr_run_bidir(fr_solver *s, const fr_grid *g, int32_t sx, int32_t sy, int32_t gx, int32_t gy, fr_path *out);
int fr_run_cstar(fr_solver *s, const fr_grid *g, int32_t sx, int32_t sy, int32_t gx, int32_t gy, fr_path *out);
int fr_run_dstar(fr_solver *s, const fr_grid *g, int32_t sx, int32_t sy, int32_t gx, int32_t gy, fr_path *out);
int fr_run_bstar(fr_solver *s, const fr_grid *g, int32_t sx, int32_t sy, const int32_t *gxy, size_t goal_count, fr_path *out, size_t *goal_index);
int fr_run_astar_fast(fr_solver *s, const fr_grid *g, int32_t sx, int32_t sy, int32_t gx, int32_t gy, fr_algo algo, fr_path *out);

typedef void (*fr_task_fn)(void *arg);
int fr_thread_start(fr_task_fn fn, void *arg, void **handle_out);
void fr_thread_join(void *handle);

#endif
