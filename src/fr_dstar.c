#include "fr_internal.h"

/*
 * D* Lite after Koenig & Likhachev (AAAI 2002), transcribed from the final
 * pseudo-code in Figure 6 of the paper.
 *
 *   CalculateKey(s)  = [min(g(s), rhs(s)) + h(s_start, s) + km, min(g, rhs)]
 *   Initialize()     U = empty; km = 0; for all s: rhs = g = inf;
 *                    rhs(s_goal) = 0; U.Insert(s_goal, CalculateKey(s_goal))
 *   UpdateVertex(u)  if u != s_goal: rhs(u) = min over successors
 *                      (c(u,s') + g(s'))
 *                    if u in U: U.Remove(u)
 *                    if g(u) != rhs(u): U.Insert(u, CalculateKey(u))
 *   ComputeShortestPath():
 *     while U.TopKey() < CalculateKey(s_start) or rhs(s_start) != g(s_start)
 *       k_old = U.TopKey(); u = U.Pop()
 *       if k_old < CalculateKey(u): U.Insert(u, CalculateKey(u))
 *       else if g(u) > rhs(u):  g(u) = rhs(u)
 *                               for s in Pred(u): UpdateVertex(s)
 *       else:                   g_old = g(u); g(u) = inf
 *                               for s in Pred(u) + {u}:
 *                                 if rhs(s) == c(s,u) + g_old: recompute rhs(s)
 *                                 UpdateVertex(s)
 *
 * The queue is a binary heap keyed by (k1, k2). Entries are inserted lazily
 * exactly as in the pseudo-code's U.Update path: an already-present vertex is
 * removed first (U.Remove) and inserted again, so the heap may hold one entry
 * per vertex at a time, which is what the paper's queue contract requires.
 *
 * The grid supplies the change log; a full clear or an overflow of the log
 * forces re-initialisation.
 */

/* Two-part queue key: primary sort key and the g/rhs tie-breaker. */
typedef struct fr_dk {
    double k1;
    double k2;
} fr_dk;

/* Lexicographic strict comparison of two (k1, k2) keys. */
static inline bool fr_key_lt(double a1, double a2, double b1, double b2) {
    if (a1 < b1) return true;
    if (a1 > b1) return false;
    return a2 < b2;
}


/* Grows the queue, keeping ids and both key arrays the same length. */
static int fr_dq_reserve(fr_dq *q, size_t want) {
    if (want <= q->cap) return FR_OK;
    size_t cap = q->cap ? q->cap : 4096u;
    while (cap < want) {
        if (cap > SIZE_MAX / 2u) return FR_ENOMEM;
        cap *= 2u;
    }
    int32_t *ids = (int32_t *)realloc(q->ids, cap * sizeof(int32_t));
    if (!ids) return FR_ENOMEM;
    q->ids = ids;
    double *k1 = (double *)realloc(q->k1, cap * sizeof(double));
    if (!k1) return FR_ENOMEM;
    q->k1 = k1;
    double *k2 = (double *)realloc(q->k2, cap * sizeof(double));
    if (!k2) return FR_ENOMEM;
    q->k2 = k2;
    q->cap = cap;
    return FR_OK;
}

/* Compares two queue slots by their keys. */
static inline bool fr_dq_less(const fr_dq *q, size_t a, size_t b) {
    return fr_key_lt(q->k1[a], q->k2[a], q->k1[b], q->k2[b]);
}

/*
 * The paper's queue supports membership tests and removal by vertex. The
 * solver keeps one position slot per cell, allocated with the arena so its
 * lifetime and size follow the grid.
 */

/*
 * Allocates the membership index. slot[cell] is the queue position of that
 * cell or -1 when the cell is not queued, which gives O(1) membership tests
 * and O(1) removal, as the paper's U.Remove requires.
 */
static int fr_dpos_reserve(fr_solver *s, uint64_t cells) {
    if (s->dpos && s->dpos_cap >= cells) return FR_OK;
    int32_t *slot = (int32_t *)malloc((size_t)cells * sizeof(int32_t));
    if (!slot) return FR_ENOMEM;
    for (uint64_t i = 0; i < cells; i++) slot[i] = -1;
    free(s->dpos);
    s->dpos = slot;
    s->dpos_cap = cells;
    return FR_OK;
}

/* Exchanges two slots and repairs the index for both. */
static void fr_dq_swap(fr_dq *q, int32_t *slot, size_t i, size_t j) {
    int32_t ti = q->ids[i];
    q->ids[i] = q->ids[j];
    q->ids[j] = ti;
    double t = q->k1[i];
    q->k1[i] = q->k1[j];
    q->k1[j] = t;
    t = q->k2[i];
    q->k2[i] = q->k2[j];
    q->k2[j] = t;
    slot[q->ids[i]] = (int32_t)i;
    slot[q->ids[j]] = (int32_t)j;
}

/* Restores heap order upward from position i. */
static void fr_dq_fix_up(fr_dq *q, int32_t *slot, size_t i) {
    while (i > 0u) {
        size_t p = (i - 1u) / 2u;
        if (!fr_dq_less(q, i, p)) break;
        fr_dq_swap(q, slot, i, p);
        i = p;
    }
}

/* Restores heap order downward from position i. */
static void fr_dq_fix_down(fr_dq *q, int32_t *slot, size_t i) {
    for (;;) {
        size_t l = i * 2u + 1u;
        size_t r = l + 1u;
        size_t m = i;
        if (l < q->len && fr_dq_less(q, l, m)) m = l;
        if (r < q->len && fr_dq_less(q, r, m)) m = r;
        if (m == i) break;
        fr_dq_swap(q, slot, i, m);
        i = m;
    }
}

/* Inserts a vertex and records its position in the index. */
static int fr_dq_insert_tracked(fr_dq *q, int32_t *slot, int32_t id, double k1, double k2) {
    int rc = fr_dq_reserve(q, q->len + 1u);
    if (rc != FR_OK) return rc;
    size_t i = q->len++;
    q->ids[i] = id;
    q->k1[i] = k1;
    q->k2[i] = k2;
    slot[id] = (int32_t)i;
    fr_dq_fix_up(q, slot, i);
    return FR_OK;
}

/*
 * Removes a vertex by id. The last entry is moved into the hole and sifted in
 * whichever direction its key requires. A vertex that is not queued is a
 * no-op, which is what lets UpdateVertex call this unconditionally.
 */
static void fr_dq_remove_tracked(fr_dq *q, int32_t *slot, int32_t id) {
    int32_t at = slot[id];
    if (at < 0) return;
    size_t i = (size_t)at;
    slot[id] = -1;
    q->len--;
    if (i == q->len) return;
    q->ids[i] = q->ids[q->len];
    q->k1[i] = q->k1[q->len];
    q->k2[i] = q->k2[q->len];
    slot[q->ids[i]] = (int32_t)i;
    if (i > 0u && fr_dq_less(q, i, (i - 1u) / 2u)) {
        fr_dq_fix_up(q, slot, i);
    } else {
        fr_dq_fix_down(q, slot, i);
    }
}

/* Removes the minimum and returns its id and key. False when empty. */
static bool fr_dq_pop_tracked(fr_dq *q, int32_t *slot, int32_t *id, double *k1, double *k2) {
    if (q->len == 0) return false;
    *id = q->ids[0];
    *k1 = q->k1[0];
    *k2 = q->k2[0];
    slot[*id] = -1;
    q->len--;
    if (q->len) {
        q->ids[0] = q->ids[q->len];
        q->k1[0] = q->k1[q->len];
        q->k2[0] = q->k2[q->len];
        slot[q->ids[0]] = 0;
        fr_dq_fix_down(q, slot, 0);
    }
    return true;
}

/*
 * Cost of the directed edge a->b, or FR_INF when the edge does not exist.
 * Both endpoints must be free; a diagonal edge additionally requires both
 * orthogonal cells of the corner to be free, matching the library move model.
 */
static double fr_dstar_edge(const fr_grid *g, int32_t a, int32_t b) {
    int32_t ax = fr_x(g, a);
    int32_t ay = fr_y(g, a);
    int32_t bx = fr_x(g, b);
    int32_t by = fr_y(g, b);
    if (!fr_in_bounds(g, ax, ay) || !fr_in_bounds(g, bx, by)) return FR_INF;
    if (!fr_free(g, ax, ay) || !fr_free(g, bx, by)) return FR_INF;
    int32_t dx = bx - ax;
    int32_t dy = by - ay;
    int32_t adx = dx < 0 ? -dx : dx;
    int32_t ady = dy < 0 ? -dy : dy;
    if (adx == 0 && ady == 0) return FR_INF;
    if (adx > 1 || ady > 1) return FR_INF;
    if (adx == 1 && ady == 1) {
        if (!fr_free(g, ax + dx, ay) || !fr_free(g, ax, ay + dy)) return FR_INF;
        return FR_SQRT2;
    }
    return 1.0;
}

/* CalculateKey from the paper, using this solver's accumulated km. */
static fr_dk fr_dstar_key(const fr_solver *s, int32_t id) {
    fr_dk k;
    const fr_grid *g = s->dgrid;
    double gv = s->a.g[id];
    double rv = s->rhs[id];
    double mn = gv < rv ? gv : rv;
    k.k1 = mn + s->km + fr_octile(fr_x(g, s->dstart) - fr_x(g, id),
                                  fr_y(g, s->dstart) - fr_y(g, id));
    k.k2 = mn;
    return k;
}

/*
 * One-step lookahead: the cheapest cost reachable from id in one legal move
 * plus the successor's g-value. The goal is always 0; an unusable cell is
 * infinity.
 */
static double fr_dstar_rhs(const fr_solver *s, int32_t id, int32_t goal) {
    const fr_grid *g = s->dgrid;
    if (id == goal) return 0.0;
    int32_t x = fr_x(g, id);
    int32_t y = fr_y(g, id);
    if (!fr_free(g, x, y)) return FR_INF;
    double best = FR_INF;
    for (int k = 0; k < 8; k++) {
        int32_t nx = x + fr_dirs8[k].dx;
        int32_t ny = y + fr_dirs8[k].dy;
        if ((uint32_t)nx >= (uint32_t)g->w || (uint32_t)ny >= (uint32_t)g->h) continue;
        int32_t v = ny * g->w + nx;
        double c = fr_dstar_edge(g, id, v);
        if (c >= FR_INF) continue;
        double gv = s->a.g[v];
        if (gv < FR_INF && c + gv < best) best = c + gv;
    }
    return best;
}

/*
 * UpdateVertex from the paper. The vertex is removed from the queue first and
 * re-inserted only while it is inconsistent, so exactly one queue entry per
 * inconsistent vertex exists.
 */
static void fr_dstar_update_vertex(fr_solver *s, int32_t id, int32_t goal) {
    if (id != goal) s->rhs[id] = fr_dstar_rhs(s, id, goal);
    fr_dq_remove_tracked(&s->dq, s->dpos, id);
    if (s->a.g[id] != s->rhs[id]) {
        fr_dk k = fr_dstar_key(s, id);
        (void)fr_dq_insert_tracked(&s->dq, s->dpos, id, k.k1, k.k2);
    }
}

/*
 * Initialize() from the paper: every g and rhs becomes infinite, the queue is
 * emptied, km resets, and the goal enters with rhs 0. Used for the first query
 * and whenever the change window cannot be replayed exactly.
 */
static int fr_dstar_initialize(fr_solver *s, const fr_grid *g, int32_t goal, int32_t start) {
    if (s->rhs_cap < g->cells) return FR_ENOMEM;
    int rc = fr_dpos_reserve(s, g->cells);
    if (rc != FR_OK) return rc;
    for (uint64_t i = 0; i < g->cells; i++) {
        s->a.g[i] = FR_INF;
        s->rhs[i] = FR_INF;
        s->dpos[i] = -1;
    }
    s->dq.len = 0;
    s->km = 0.0;
    s->dgoal = goal;
    s->dstart = start;
    s->dlast = start;
    s->rhs[goal] = 0.0;
    fr_dk k = fr_dstar_key(s, goal);
    return fr_dq_insert_tracked(&s->dq, s->dpos, goal, k.k1, k.k2);
}

/*
 * ComputeShortestPath() from the paper, with two additions.
 *
 * The guard bounds the number of iterations: a wave that never settles would
 * otherwise spin forever, and the guard converts that into a stale result the
 * caller retries.
 *
 * The version check every 512 expansions is the second: a concurrent mutation
 * outside the replayed window invalidates the whole computation.
 *
 * The termination test itself is the subtle part, so it is spelled out here.
 *
 * The paper stops when the start is consistent and its key is no larger than
 * the queue top. That test is correct for a search that started from an empty
 * queue, where every queue entry was produced by the insertion and decrease
 * rules of this run.
 *
 * After a change replay the queue also holds entries created by the previous
 * run. A cell that used to lie on the optimal path and has just lost an edge
 * keeps its stale g-value; its key is computed from that stale g, so it can be
 * exactly the start's key. Stopping on equality returns the old path, and the
 * start's rhs has not been recomputed yet, so the staleness is not visible
 * from the start alone. Therefore when a replay happened, the loop runs until
 * the queue drains of every entry that is not strictly larger than the start's
 * key, which settles the raise wave. Each pop either settles a g-value or
 * re-inserts the cell with a strictly larger key, so the extra work is bounded.
 */
static int fr_dstar_compute(fr_solver *s, int32_t goal, uint64_t ver, uint64_t *expanded,
                            int replayed) {
    fr_arena *a = &s->a;
    const fr_grid *g = s->dgrid;
    fr_dq *q = &s->dq;
    int32_t *slot = s->dpos;
    uint64_t guard = 0;
    uint64_t guard_max = (uint64_t)g->cells * 4096u + 4096u;
    for (;;) {
        if (++guard > guard_max) return FR_ESTALE;
        if (q->len == 0) break;
        fr_dk sk = fr_dstar_key(s, s->dstart);
        double t1 = q->k1[0];
        double t2 = q->k2[0];
        bool start_consistent = (s->rhs[s->dstart] == a->g[s->dstart]);
        if (start_consistent && !fr_key_lt(t1, t2, sk.k1, sk.k2)) {
            /*
             * The queue top is no better than the start.
             *
             * A fresh search can stop here: every queue entry was produced by
             * this run, so the paper's test is exact and stopping keeps the
             * expansion count at the heuristic level instead of draining the
             * grid.
             *
             * After a change replay the queue also holds entries from the
             * earlier run, whose keys were computed from g-values the change
             * may have invalidated. The start can look consistent while such a
             * stale entry still hides a raise wave, so stopping on the start's
             * key alone would return the old path.
             *
             * The discriminator is the queue top's own state. A settled cell
             * has g == rhs, which means its stored g is the true cost of
             * getting from it to the goal, so no neighbour can still need to
             * learn a smaller value from it and its key is final. An
             * inconsistent cell is exactly one whose raise wave has not been
             * propagated yet. Continuing while the top is inconsistent drains
             * only the wave, not the whole queue, and the loop still
             * terminates because every inconsistent pop either settles its
             * g-value or re-inserts the cell with a strictly larger key.
             */
            if (!replayed) break;
            int32_t top = q->ids[0];
            if (a->g[top] == s->rhs[top]) break;
        }
        int32_t u = 0;
        double k_old1 = 0.0;
        double k_old2 = 0.0;
        (void)fr_dq_pop_tracked(q, slot, &u, &k_old1, &k_old2);
        fr_dk ku = fr_dstar_key(s, u);
        if (fr_key_lt(k_old1, k_old2, ku.k1, ku.k2)) {
            (void)fr_dq_insert_tracked(q, slot, u, ku.k1, ku.k2);
            continue;
        }
        int32_t ux = fr_x(g, u);
        int32_t uy = fr_y(g, u);
        if (a->g[u] > s->rhs[u]) {
            a->g[u] = s->rhs[u];
            for (int k = 0; k < 8; k++) {
                int32_t px = ux + fr_dirs8[k].dx;
                int32_t py = uy + fr_dirs8[k].dy;
                if ((uint32_t)px >= (uint32_t)g->w || (uint32_t)py >= (uint32_t)g->h) continue;
                int32_t p = py * g->w + px;
                if (fr_dstar_edge(g, p, u) >= FR_INF) continue;
                fr_dstar_update_vertex(s, p, goal);
            }
        } else {
            double g_old = a->g[u];
            a->g[u] = FR_INF;
            fr_dstar_update_vertex(s, u, goal);
            for (int k = 0; k < 8; k++) {
                int32_t px = ux + fr_dirs8[k].dx;
                int32_t py = uy + fr_dirs8[k].dy;
                if ((uint32_t)px >= (uint32_t)g->w || (uint32_t)py >= (uint32_t)g->h) continue;
                int32_t p = py * g->w + px;
                double c = fr_dstar_edge(g, p, u);
                if (c >= FR_INF) continue;
                if (s->rhs[p] == c + g_old) fr_dstar_update_vertex(s, p, goal);
            }
        }
        (*expanded)++;
        if ((*expanded & 511u) == 0u && !fr_version_is(g, ver)) return FR_ESTALE;
    }
    return FR_OK;
}

/*
 * Incremental query.
 *
 * The first query of a goal, a goal change, or a rebuild clears the state and
 * runs Initialize. Later queries replay the grid change log from the last
 * consumed position: each changed cell first has its g-value invalidated, then
 * its neighbours are updated, then the cell itself. That order is what lets the
 * raise wave reach the start.
 *
 * A start that moved between queries accumulates the distance into km instead
 * of rebuilding; km keeps the keys of the old search comparable with the new
 * start position.
 *
 * The path is produced by walking forward from the start, always choosing the
 * successor that minimises c + g. Since g was just computed by the shortest path
 * computation, that greedy walk is a shortest path.
 */
int fr_run_dstar(fr_solver *s, const fr_grid *g, int32_t sx, int32_t sy, int32_t gx, int32_t gy,
                 fr_path *out) {
    if (!fr_free(g, sx, sy) || !fr_free(g, gx, gy)) return FR_ENOPATH;
    int rc = fr_arena_reserve(&s->a, g->cells, false);
    if (rc != FR_OK) return rc;
    if (!s->rhs || s->rhs_cap < g->cells) {
        double *rhs = (double *)realloc(s->rhs, (size_t)g->cells * sizeof(double));
        if (!rhs) return FR_ENOMEM;
        s->rhs = rhs;
        s->rhs_cap = g->cells;
        s->dstate = 0;
    }
    s->grid = g;
    s->dgrid = g;
    int32_t goal = gy * g->w + gx;
    int32_t start = sy * g->w + sx;
    uint64_t ver = fr_grid_version(g);
    uint64_t head = atomic_load_explicit(&g->head, memory_order_acquire);
    uint64_t expanded = 0;
    int full = (s->dstate != 1 || s->dgoal != goal) ? 1 : 0;
    int replayed = 0;
    if (!full) {
        if (head - s->dhead > FR_CHANGE_CAP) {
            full = 1;
        } else {
            for (uint64_t h = s->dhead; h < head; h++) {
                uint32_t e = atomic_load_explicit(&g->log[h & (FR_CHANGE_CAP - 1u)],
                                                  memory_order_acquire);
                if (e == UINT32_MAX) {
                    full = 1;
                    break;
                }
                int32_t cell = (int32_t)(e & 0x7FFFFFFFu);
                int32_t cx = cell % g->w;
                int32_t cy = cell / g->w;
                /*
                 * A changed cell may have become impassable. Its own g-value
                 * is stale the moment the edge set changed: every neighbour
                 * that used it as a predecessor must see infinity, otherwise
                 * the recomputed rhs keeps the old route and the repair never
                 * propagates towards the start. Invalidating g here, before
                 * the neighbour updates, is what makes the raise cascade
                 * reach the start in one pass.
                 */
                s->a.g[cell] = FR_INF;
                for (int k = 0; k < 8; k++) {
                    int32_t px = cx + fr_dirs8[k].dx;
                    int32_t py = cy + fr_dirs8[k].dy;
                    if ((uint32_t)px >= (uint32_t)g->w || (uint32_t)py >= (uint32_t)g->h) continue;
                    fr_dstar_update_vertex(s, py * g->w + px, goal);
                }
                fr_dstar_update_vertex(s, cell, goal);
            }
            /* A replay happened; the queue now holds entries from the earlier
             * run, so the strict termination test cannot be trusted. See the
             * note on fr_dstar_compute. */
            replayed = (head > s->dhead);
        }
    }
    if (full) {
        rc = fr_dstar_initialize(s, g, goal, start);
        if (rc != FR_OK) return rc;
        s->dstate = 1;
    } else if (start != s->dlast) {
        s->km += fr_octile(fr_x(g, s->dlast) - fr_x(g, start), fr_y(g, s->dlast) - fr_y(g, start));
        s->dlast = start;
        s->dstart = start;
    } else {
        s->dstart = start;
    }
    s->dhead = head;
    rc = fr_dstar_compute(s, goal, ver, &expanded, replayed);
    s->expanded += expanded;
    if (rc != FR_OK) return rc;
    fr_arena *a = &s->a;
    if (a->g[start] >= FR_INF) return FR_ENOPATH;
    out->count = 0;
    int32_t cur = start;
    rc = fr_path_push(out, fr_x(g, cur), fr_y(g, cur));
    if (rc != FR_OK) return rc;
    uint64_t steps = 0;
    while (cur != goal) {
        if (++steps > g->cells) return FR_ESTALE;
        int32_t cx = fr_x(g, cur);
        int32_t cy = fr_y(g, cur);
        int32_t best_id = -1;
        double best = FR_INF;
        for (int k = 0; k < 8; k++) {
            int32_t nx = cx + fr_dirs8[k].dx;
            int32_t ny = cy + fr_dirs8[k].dy;
            if ((uint32_t)nx >= (uint32_t)g->w || (uint32_t)ny >= (uint32_t)g->h) continue;
            int32_t v = ny * g->w + nx;
            double c = fr_dstar_edge(g, cur, v);
            if (c >= FR_INF) continue;
            double total = c + a->g[v];
            if (total < best) {
                best = total;
                best_id = v;
            }
        }
        if (best_id < 0) return FR_ENOPATH;
        cur = best_id;
        rc = fr_path_push(out, fr_x(g, cur), fr_y(g, cur));
        if (rc != FR_OK) return rc;
    }
    out->cost = a->g[start];
    return FR_OK;
}








