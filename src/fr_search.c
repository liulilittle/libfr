#include "fr_internal.h"

/*
 * General search routines: the eight-way family (Dijkstra, A*8, A*16, Theta*)
 * plus the uninformed and greedy variants. The eight-way family also has a
 * specialised fast path in fr_fast.c; this file keeps the general version for
 * grids wider or taller than 65535 cells and as the reference implementation
 * the fast path must agree with.
 *
 * Movement directions and the heuristic are selected by fr_mode_cfg so one
 * expansion loop serves four algorithms without duplicating the neighbour
 * logic four times.
 */

/* Per-algorithm movement configuration. */
typedef struct fr_mode_cfg {
    int ndirs;           /* number of directions to try */
    const fr_dir *dirs;  /* direction table */
    int heur;            /* which heuristic to evaluate */
} fr_mode_cfg;

enum { FR_H_NONE = 0, FR_H_OCTILE = 1, FR_H_EUCLID = 2, FR_H_OCTILE16 = 3 };

/*
 * Admissible heuristic for the 16-way move set (orthogonal, diagonal and
 * knight steps). The two candidate linear forms are the two ways a knight
 * step can be combined with cheaper moves; the maximum is the tightest
 * admissible combination. Both are relaxed distances, so the maximum stays
 * admissible.
 */
static double fr_h16(int32_t dx, int32_t dy) {
    int32_t ax = dx < 0 ? -dx : dx;
    int32_t ay = dy < 0 ? -dy : dy;
    double a = (double)(ax > ay ? ax : ay);
    double b = (double)(ax > ay ? ay : ax);
    double k1 = a + (FR_SQRT5 - 2.0) * b;
    double k2 = (FR_SQRT5 - FR_SQRT2) * a + (2.0 * FR_SQRT2 - FR_SQRT5) * b;
    double best = k1 > k2 ? k1 : k2;
    return best;
}

/* Fills cfg for the given algorithm. Returns 0 for an unknown algorithm. */
static int fr_cfg_for(fr_algo algo, fr_mode_cfg *cfg) {
    switch (algo) {
    case FR_ASTAR16:
        cfg->ndirs = 16;
        cfg->dirs = fr_dirs16;
        cfg->heur = FR_H_OCTILE16;
        return 1;
    case FR_DIJKSTRA:
        cfg->ndirs = 8;
        cfg->dirs = fr_dirs8;
        cfg->heur = FR_H_NONE;
        return 1;
    case FR_THETA:
        cfg->ndirs = 8;
        cfg->dirs = fr_dirs8;
        cfg->heur = FR_H_EUCLID;
        return 1;
    default:
        cfg->ndirs = 8;
        cfg->dirs = fr_dirs8;
        cfg->heur = FR_H_OCTILE;
        return 1;
    }
}

/* Evaluates the configured heuristic without a switch in the hot loop. */
static inline double fr_cfg_h(const fr_mode_cfg *cfg, int32_t dx, int32_t dy) {
    if (cfg->heur == FR_H_NONE) return 0.0;
    if (cfg->heur == FR_H_EUCLID) return fr_euclid(dx, dy);
    if (cfg->heur == FR_H_OCTILE16) return fr_h16(dx, dy);
    return fr_octile(dx, dy);
}

/*
 * A* over the configured move set.
 *
 * The same loop serves Dijkstra (h = 0), A*8 (octile h), A*16 (16-way h) and
 * Theta* (Euclidean h plus line-of-sight relaxation through the grandparent).
 * Duplicate queue entries are avoided by the in-heap position array: a node
 * that is still open is decreased in place, a node that was closed is not
 * pushed again.
 */
int fr_run_astar(fr_solver *s, const fr_grid *g, int32_t sx, int32_t sy, int32_t gx, int32_t gy,
                 fr_algo algo, fr_path *out) {
    fr_mode_cfg cfg;
    if (!fr_cfg_for(algo, &cfg)) return FR_EINVAL;
    if (!fr_free(g, sx, sy) || !fr_free(g, gx, gy)) return FR_ENOPATH;
    int rc = fr_arena_reserve(&s->a, g->cells, false);
    if (rc != FR_OK) return rc;
    fr_heap_clear(&s->heap);
    rc = fr_heap_reserve(&s->heap, 1024);
    if (rc != FR_OK) return rc;
    s->grid = g;
    fr_arena *a = &s->a;
    uint32_t stamp = fr_stamp_next(a);
    int32_t sid = sy * g->w + sx;
    int32_t gid = gy * g->w + gx;
    a->g[sid] = 0.0;
    a->parent[sid] = sid;
    a->mark[sid] = stamp;
    fr_heap_push(s, &s->heap, a, sid, fr_cfg_h(&cfg, gx - sx, gy - sy));
    int32_t w = g->w;
    int32_t h = g->h;
    int32_t words = g->words;
    _Atomic uint64_t *bits = g->bits;
    uint64_t expanded = 0;
    int los_mode = (algo == FR_THETA);
    while (s->heap.len) {
        int32_t u = fr_heap_pop(s, &s->heap, a);
        if (u == gid) {
            s->expanded += expanded + 1u;
            rc = los_mode ? fr_path_from_parents_los(s, gid, out) : fr_path_from_parents(s, gid, out);
            if (rc != FR_OK) return rc;
            out->cost = a->g[gid];
            return FR_OK;
        }
        double gu = a->g[u];
        int32_t ux = u % w;
        int32_t uy = u / w;
        int32_t pu = a->parent[u];
        for (int k = 0; k < cfg.ndirs; k++) {
            const fr_dir *d = &cfg.dirs[k];
            int32_t nx = ux + d->dx;
            int32_t ny = uy + d->dy;
            if ((uint32_t)nx >= (uint32_t)w || (uint32_t)ny >= (uint32_t)h) continue;
            if (!fr_move_legal(g, ux, uy, d, bits, words)) continue;
            int32_t v = ny * w + nx;
            int32_t from = u;
            double tentative = gu + d->cost;
            if (los_mode && pu != u) {
                int32_t pux = pu % w;
                int32_t puy = pu / w;
                if (fr_los(g, pux, puy, nx, ny)) {
                    double alt = a->g[pu] + fr_euclid(nx - pux, ny - puy);
                    if (alt < tentative) {
                        tentative = alt;
                        from = pu;
                    }
                }
            }
            if (a->mark[v] != stamp) {
                a->mark[v] = stamp;
                a->g[v] = tentative;
                a->parent[v] = from;
                fr_heap_push(s, &s->heap, a, v, tentative + fr_cfg_h(&cfg, gx - nx, gy - ny));
                s->generated++;
            } else if (tentative + 1e-12 < a->g[v]) {
                a->g[v] = tentative;
                a->parent[v] = from;
                if (a->pos[v] >= 0) {
                    fr_heap_decrease(s, &s->heap, a, v, tentative + fr_cfg_h(&cfg, gx - nx, gy - ny));
                } else {
                    a->mark[v] = stamp;
                    a->pos[v] = -1;
                    fr_heap_push(s, &s->heap, a, v, tentative + fr_cfg_h(&cfg, gx - nx, gy - ny));
                }
            }
        }
        expanded++;
        if ((expanded & 1023u) == 0u && !fr_version_is(g, s->dver)) {
            s->expanded += expanded;
            return FR_ESTALE;
        }
    }
    s->expanded += expanded;
    return FR_ENOPATH;
}

/*
 * Greedy best-first search. Ordering is by the heuristic alone, so the first
 * path found is usually not the shortest; the routine exists for comparison
 * and for callers that explicitly ask for it.
 */
int fr_run_greedy(fr_solver *s, const fr_grid *g, int32_t sx, int32_t sy, int32_t gx, int32_t gy,
                  fr_path *out) {
    int rc = fr_arena_reserve(&s->a, g->cells, false);
    if (rc != FR_OK) return rc;
    fr_heap_clear(&s->heap);
    rc = fr_heap_reserve(&s->heap, 1024);
    if (rc != FR_OK) return rc;
    s->grid = g;
    fr_arena *a = &s->a;
    uint32_t stamp = fr_stamp_next(a);
    int32_t sid = sy * g->w + sx;
    int32_t gid = gy * g->w + gx;
    a->g[sid] = 0.0;
    a->parent[sid] = sid;
    a->mark[sid] = stamp;
    fr_heap_push(s, &s->heap, a, sid, fr_octile(gx - sx, gy - sy));
    int32_t w = g->w;
    int32_t h = g->h;
    int32_t words = g->words;
    _Atomic uint64_t *bits = g->bits;
    uint64_t expanded = 0;
    while (s->heap.len) {
        int32_t u = fr_heap_pop(s, &s->heap, a);
        if (u == gid) {
            s->expanded += expanded + 1u;
            rc = fr_path_from_parents(s, gid, out);
            if (rc != FR_OK) return rc;
            out->cost = a->g[gid];
            return FR_OK;
        }
        int32_t ux = u % w;
        int32_t uy = u / w;
        for (int k = 0; k < 8; k++) {
            const fr_dir *d = &fr_dirs8[k];
            int32_t nx = ux + d->dx;
            int32_t ny = uy + d->dy;
            if ((uint32_t)nx >= (uint32_t)w || (uint32_t)ny >= (uint32_t)h) continue;
            int32_t v = ny * w + nx;
            if (a->mark[v] == stamp) continue;
            if (!fr_move_legal(g, ux, uy, d, bits, words)) continue;
            a->mark[v] = stamp;
            a->g[v] = a->g[u] + d->cost;
            a->parent[v] = u;
            fr_heap_push(s, &s->heap, a, v, fr_octile(gx - nx, gy - ny));
            s->generated++;
        }
        expanded++;
        if ((expanded & 1023u) == 0u && !fr_version_is(g, s->dver)) {
            s->expanded += expanded;
            return FR_ESTALE;
        }
    }
    s->expanded += expanded;
    return FR_ENOPATH;
}

typedef struct fr_fifo {
    int32_t *ids;
    size_t head;
    size_t tail;
    size_t cap;
} fr_fifo;

static int fr_fifo_push(fr_fifo *q, int32_t id) {
    if (q->tail == q->cap) {
        if (q->head > 0) {
            memmove(q->ids, q->ids + q->head, (q->tail - q->head) * sizeof(int32_t));
            q->tail -= q->head;
            q->head = 0;
        } else {
            size_t cap = q->cap ? q->cap * 2u : 1024u;
            if (cap > SIZE_MAX / sizeof(int32_t)) return FR_ENOMEM;
            int32_t *ids = (int32_t *)realloc(q->ids, cap * sizeof(int32_t));
            if (!ids) return FR_ENOMEM;
            q->ids = ids;
            q->cap = cap;
        }
    }
    q->ids[q->tail++] = id;
    return FR_OK;
}

/*
 * Breadth-first search over four-way moves. Every step costs one, so the
 * first time the goal is reached the path is optimal in step count. The queue
 * is a growable ring; the head index compacts the buffer when it reaches the
 * end so the queue never moves more than once per doubling.
 */
int fr_run_bfs(fr_solver *s, const fr_grid *g, int32_t sx, int32_t sy, int32_t gx, int32_t gy,
               fr_path *out) {
    int rc = fr_arena_reserve(&s->a, g->cells, false);
    if (rc != FR_OK) return rc;
    s->grid = g;
    fr_arena *a = &s->a;
    uint32_t stamp = fr_stamp_next(a);
    fr_fifo q;
    memset(&q, 0, sizeof(q));
    int32_t sid = sy * g->w + sx;
    int32_t gid = gy * g->w + gx;
    a->parent[sid] = sid;
    a->mark[sid] = stamp;
    a->g[sid] = 0.0;
    static const int8_t dxs[4] = {1, -1, 0, 0};
    static const int8_t dys[4] = {0, 0, 1, -1};
    int32_t w = g->w;
    int32_t h = g->h;
    int32_t words = g->words;
    _Atomic uint64_t *bits = g->bits;
    uint64_t expanded = 0;
    rc = fr_fifo_push(&q, sid);
    if (rc == FR_OK) {
        while (q.head < q.tail) {
            int32_t u = q.ids[q.head++];
            if (u == gid) break;
            int32_t ux = u % w;
            int32_t uy = u / w;
            for (int k = 0; k < 4; k++) {
                int32_t nx = ux + dxs[k];
                int32_t ny = uy + dys[k];
                if ((uint32_t)nx >= (uint32_t)w || (uint32_t)ny >= (uint32_t)h) continue;
                int32_t v = ny * w + nx;
                if (a->mark[v] == stamp) continue;
                uint64_t word = atomic_load_explicit(
                    &bits[(size_t)ny * (size_t)words + ((size_t)nx >> 6)], memory_order_relaxed);
                if (((word >> ((uint32_t)nx & 63u)) & 1u) != 0u) continue;
                a->mark[v] = stamp;
                a->parent[v] = u;
                a->g[v] = a->g[u] + 1.0;
                rc = fr_fifo_push(&q, v);
                if (rc != FR_OK) break;
                s->generated++;
            }
            if (rc != FR_OK) break;
            expanded++;
            if ((expanded & 1023u) == 0u && !fr_version_is(g, s->dver)) {
                rc = FR_ESTALE;
                break;
            }
        }
    }
    free(q.ids);
    s->expanded += expanded;
    if (rc != FR_OK) return rc;
    if (a->mark[gid] != stamp) return FR_ENOPATH;
    rc = fr_path_from_parents(s, gid, out);
    if (rc != FR_OK) return rc;
    out->cost = a->g[gid];
    return FR_OK;
}

/*
 * Depth-first search over eight-way moves. The stack is a flat array sized to
 * the cell count, so the routine needs no recursion and cannot overflow the
 * process stack. The result makes no optimality claim.
 */
int fr_run_dfs(fr_solver *s, const fr_grid *g, int32_t sx, int32_t sy, int32_t gx, int32_t gy,
               fr_path *out) {
    int rc = fr_arena_reserve(&s->a, g->cells, false);
    if (rc != FR_OK) return rc;
    s->grid = g;
    fr_arena *a = &s->a;
    uint32_t stamp = fr_stamp_next(a);
    int32_t sid = sy * g->w + sx;
    int32_t gid = gy * g->w + gx;
    a->parent[sid] = sid;
    a->mark[sid] = stamp;
    a->g[sid] = 0.0;
    int32_t *stack = (int32_t *)malloc((size_t)g->cells * sizeof(int32_t));
    if (!stack) return FR_ENOMEM;
    size_t len = 0;
    stack[len++] = sid;
    int32_t w = g->w;
    int32_t h = g->h;
    int32_t words = g->words;
    _Atomic uint64_t *bits = g->bits;
    uint64_t expanded = 0;
    int found = 0;
    while (len) {
        int32_t u = stack[--len];
        expanded++;
        if (u == gid) {
            found = 1;
            break;
        }
        int32_t ux = u % w;
        int32_t uy = u / w;
        for (int k = 7; k >= 0; k--) {
            const fr_dir *d = &fr_dirs8[k];
            int32_t nx = ux + d->dx;
            int32_t ny = uy + d->dy;
            if ((uint32_t)nx >= (uint32_t)w || (uint32_t)ny >= (uint32_t)h) continue;
            int32_t v = ny * w + nx;
            if (a->mark[v] == stamp) continue;
            if (!fr_move_legal(g, ux, uy, d, bits, words)) continue;
            a->mark[v] = stamp;
            a->parent[v] = u;
            a->g[v] = a->g[u] + d->cost;
            stack[len++] = v;
            s->generated++;
        }
        if ((expanded & 1023u) == 0u && !fr_version_is(g, s->dver)) {
            free(stack);
            s->expanded += expanded;
            return FR_ESTALE;
        }
    }
    free(stack);
    s->expanded += expanded;
    if (!found) return FR_ENOPATH;
    rc = fr_path_from_parents(s, gid, out);
    if (rc != FR_OK) return rc;
    out->cost = a->g[gid];
    return FR_OK;
}




