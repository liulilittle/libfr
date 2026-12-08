#include "fr_internal.h"

/*
 * B* after Berliner (1979), specialised to single-agent shortest paths.
 *
 * Berliner's B* is a proof procedure over a search tree. Each expanded node
 * carries two values: an optimistic one (a lower bound on the best solution
 * reachable below it) and a pessimistic one (the cost of the best solution
 * actually found below it). The search stops when one arc at the root is
 * separated: its pessimistic value is no larger than the optimistic value of
 * every other arc. At that point the arc is proven optimal, and the solution
 * found under it is returned as the answer.
 *
 * On a shortest-path graph the root arcs are the legal first moves out of the
 * start cell. For an arc a the two values are
 *
 *   optimistic  the smallest f = g + h among cells of a that are generated but
 *               not yet expanded, i.e. the live frontier of that arc. Every
 *               path through a still in contention crosses one of those cells,
 *               so the minimum f over them bounds the cost through a;
 *   pessimistic the cost of the cheapest complete path found through a.
 *
 * The search keeps one A* run and attributes every generated cell to the root
 * arc it descends from, so the per-arc frontier minimum needs no separate
 * expansion. A goal found through arc a is a candidate, and a candidate is only
 * accepted once separation holds against the other arcs' live frontiers.
 *
* With a consistent heuristic separation succeeds exactly when A* would pop a
 * goal, so the search expands the same cells as A*; the difference is that the
 * result carries a checked proof instead of an assumed one. When the frontier
 * of some other arc is empty (exhausted without reaching a goal) that arc
 * cannot produce a better path, so it does not block separation.
 *
 * The optimistic value is only a true lower bound while the heuristic remains
 * admissible. With an inadmissible heuristic (e.g. a weight > 1) the f-values
 * lose their lower-bound guarantee, separation no longer proves optimality,
 * and the result degrades to plain best-first, exactly like A*. Callers who
 * weight h must accept that the "proven optimal" contract no longer holds.
 */

/* Value of arc_of for the start cell, which descends from no arc. */
#define FR_BSTAR_ROOT 0xFEu
/* Value of arc_of for a cell that has not been generated. */
#define FR_BSTAR_NONE 0xFFu

/* One root arc, i.e. one legal first move out of the start cell. */
typedef struct fr_bstar_arc {
    double optimistic;   /* smallest live frontier f through this arc */
    double pessimistic;  /* cheapest complete path found through this arc */
    int32_t first;       /* first cell of the arc, -1 when the arc is unusable */
    int reachable;       /* set once any cell of the arc has been generated */
} fr_bstar_arc;

/*
 * Recomputes arcs[k].optimistic from the live frontier.
 *
 * A cell belongs to the frontier when it is generated, not yet expanded, and
 * still in the open list. Its stored f is the key it was pushed with, and a
 * decrease-key updates that same slot, so the scan reads exact values.
 *
 * The scan is linear in the open list, and it runs once per popped cell. That
 * is more work than maintaining the minimum incrementally, but it is exact:
 * an incremental minimum cannot be restored after the cell that produced it is
 * expanded, and keeping a stale minimum is what lets a wrong arc look better
 * than it is.
 */
static void fr_bstar_refresh(fr_solver *s, fr_arena *a, const uint8_t *arc_of, fr_bstar_arc *arcs,
                             int narcs) {
    for (int k = 0; k < narcs; k++) arcs[k].optimistic = FR_INF;
    fr_heap *h = &s->heap;
    for (size_t i = 0; i < h->len; i++) {
        int32_t id = h->ids[i];
        uint8_t arc = arc_of[id];
        if (arc >= (uint8_t)narcs) continue;
        double f = a->f[id];
        if (f < arcs[arc].optimistic) arcs[arc].optimistic = f;
    }
}

/*
 * B* over one or more goals.
 *
 * goal_count is usually one; a list of goals lets the caller ask "which of
 * these is cheapest" while still proving the result by separation rather than
 * by popping a goal and trusting the heuristic. The heuristic used for keys is
 * the minimum octile distance to any goal, which stays admissible for the set.
 */
int fr_run_bstar(fr_solver *s, const fr_grid *g, int32_t sx, int32_t sy, const int32_t *gxy,
                 size_t goal_count, fr_path *out, size_t *goal_index) {
    if (!fr_free(g, sx, sy)) return FR_ENOPATH;
    if (!gxy || goal_count == 0) return FR_EINVAL;
    for (size_t i = 0; i < goal_count; i++) {
        if (!fr_in_bounds(g, gxy[i * 2], gxy[i * 2 + 1])) return FR_EINVAL;
        if (!fr_free(g, gxy[i * 2], gxy[i * 2 + 1])) return FR_ENOPATH;
    }
    int rc = fr_arena_reserve(&s->a, g->cells, false);
    if (rc != FR_OK) return rc;
    fr_heap_clear(&s->heap);
    rc = fr_heap_reserve(&s->heap, 1024);
    if (rc != FR_OK) return rc;
    s->grid = g;
    fr_arena *a = &s->a;
    uint32_t stamp = fr_stamp_next(a);
    int32_t w = g->w;
    int32_t h = g->h;
    int32_t words = g->words;
    _Atomic uint64_t *bits = g->bits;
    int32_t sid = sy * w + sx;

    /* The start may already be a goal, in which case the cost is zero. */
    for (size_t i = 0; i < goal_count; i++) {
        if (gxy[i * 2] == sx && gxy[i * 2 + 1] == sy) {
            out->count = 0;
            rc = fr_path_push(out, sx, sy);
            if (rc != FR_OK) return rc;
            out->cost = 0.0;
            if (goal_index) *goal_index = i;
            return FR_OK;
        }
    }

    fr_bstar_arc arcs[8];
    for (int k = 0; k < 8; k++) {
        arcs[k].optimistic = FR_INF;
        arcs[k].pessimistic = FR_INF;
        arcs[k].first = -1;
        arcs[k].reachable = 0;
    }

    /* arc_of is one byte per cell; calloc plus an explicit fill keeps every
     * entry at FR_BSTAR_NONE without depending on the zero value. */
    uint8_t *arc_of = (uint8_t *)malloc((size_t)g->cells);
    if (!arc_of) return FR_ENOMEM;
    memset(arc_of, FR_BSTAR_NONE, (size_t)g->cells);

    a->g[sid] = 0.0;
    a->parent[sid] = sid;
    a->mark[sid] = stamp;
    double h0 = FR_INF;
    for (size_t i = 0; i < goal_count; i++) {
        double hv = fr_octile(gxy[i * 2] - sx, gxy[i * 2 + 1] - sy);
        if (hv < h0) h0 = hv;
    }
    fr_heap_push(s, &s->heap, a, sid, h0);

    uint64_t expanded = 0;
    int32_t found = -1;
    size_t found_goal = 0;

    /*
     * Best complete path found so far, kept even when it is not yet proven.
     * A goal that pops without separation is a real path, just not yet
     * proven cheapest; discarding it would turn a reachable query into
     * FR_ENOPATH once the queue drains. When the queue does drain, every cell
     * of every arc has been expanded, so no cheaper path exists and the
     * candidate is optimal.
     */
    int32_t cand_cell = -1;
    size_t cand_goal = 0;

    while (s->heap.len) {
        int32_t u = fr_heap_pop(s, &s->heap, a);
        uint8_t au = arc_of[u];

        int32_t ux = fr_x(g, u);
        int32_t uy = fr_y(g, u);
        size_t gi = 0;
        int is_goal = 0;
        for (size_t i = 0; i < goal_count; i++) {
            if (gxy[i * 2] == ux && gxy[i * 2 + 1] == uy) {
                is_goal = 1;
                gi = i;
                break;
            }
        }

        if (is_goal) {
            /*
             * A goal reached through the start itself (au == FR_BSTAR_ROOT)
             * only happens when the start is a goal, which was handled above.
             * Any other goal is a candidate for its arc: refresh the live
             * frontiers, then test separation against every other arc that can
             * still produce a path.
             */
            double pess = a->g[u];
            if (au < 8) arcs[au].pessimistic = pess;
            if (cand_cell < 0 || pess < a->g[cand_cell]) {
                cand_cell = u;
                cand_goal = gi;
            }
            fr_bstar_refresh(s, a, arc_of, arcs, 8);
            int separated = 1;
            for (int k = 0; k < 8; k++) {
                if ((uint8_t)k == au) continue;
                /* An arc that never generated anything cannot beat this cost,
                 * because every path through it would start with a legal move
                 * from the start, and generating that move is what creates the
                 * arc. */
                if (arcs[k].first < 0) continue;
                if (arcs[k].optimistic < pess - 1e-9) {
                    separated = 0;
                    break;
                }
            }
            if (separated) {
                found = u;
                found_goal = gi;
                break;
            }
            /* Not separated: another arc still has a cheaper live frontier, so
             * this goal is only a candidate. The cell is closed and not
             * expanded further, which is correct because a goal has no
             * successors to relax. */
            expanded++;
            if ((expanded & 1023u) == 0u && !fr_version_is(g, s->dver)) {
                free(arc_of);
                s->expanded += expanded;
                return FR_ESTALE;
            }
            continue;
        }


        for (int k = 0; k < 8; k++) {
            const fr_dir *d = &fr_dirs8[k];
            int32_t nx = ux + d->dx;
            int32_t ny = uy + d->dy;
            if ((uint32_t)nx >= (uint32_t)w || (uint32_t)ny >= (uint32_t)h) continue;
            if (!fr_move_legal(g, ux, uy, d, bits, words)) continue;
            int32_t v = ny * w + nx;
            double tentative = a->g[u] + d->cost;

            /* The root's successors open a new arc each; anything deeper
             * inherits the arc of its parent. */
            uint8_t arcv;
            if (au == FR_BSTAR_ROOT) {
                arcv = (uint8_t)k;
                arcs[k].first = v;
                arcs[k].reachable = 1;
            } else {
                arcv = au;
            }

            if (a->mark[v] != stamp) {
                a->mark[v] = stamp;
                a->g[v] = tentative;
                a->parent[v] = u;
                arc_of[v] = arcv;
                double hv = FR_INF;
                for (size_t i = 0; i < goal_count; i++) {
                    double cand = fr_octile(gxy[i * 2] - nx, gxy[i * 2 + 1] - ny);
                    if (cand < hv) hv = cand;
                }
                fr_heap_push(s, &s->heap, a, v, tentative + hv);
                s->generated++;
            } else if (tentative + 1e-12 < a->g[v]) {
                a->g[v] = tentative;
                a->parent[v] = u;
                arc_of[v] = arcv;
                if (a->pos[v] >= 0) {
                    double hv = FR_INF;
                    for (size_t i = 0; i < goal_count; i++) {
                        double cand = fr_octile(gxy[i * 2] - nx, gxy[i * 2 + 1] - ny);
                        if (cand < hv) hv = cand;
                    }
                    fr_heap_decrease(s, &s->heap, a, v, tentative + hv);
                } else {
                    /* The cell was closed under a worse cost. Reopening is not
                     * needed with a consistent heuristic, so this case cannot
                     * arise for octile distance on an eight-way grid. */
                    double hv2 = FR_INF;
                    for (size_t i = 0; i < goal_count; i++) {
                        double cand = fr_octile(gxy[i * 2] - nx, gxy[i * 2 + 1] - ny);
                        if (cand < hv2) hv2 = cand;
                    }
                    fr_heap_push(s, &s->heap, a, v, tentative + hv2);
                }
            }
        }

        expanded++;
        if ((expanded & 1023u) == 0u && !fr_version_is(g, s->dver)) {
            free(arc_of);
            s->expanded += expanded;
            return FR_ESTALE;
        }
    }

    s->expanded += expanded;
    if (found < 0) {
        /*
         * The queue drained without separation. Every cell reachable through
         * any arc has been expanded, so the cheapest path found is optimal;
         * if none was found the goals are unreachable.
         */
        if (cand_cell < 0) {
            free(arc_of);
            return FR_ENOPATH;
        }
        found = cand_cell;
        found_goal = cand_goal;
    }
    rc = fr_path_from_parents(s, found, out);
    free(arc_of);
    if (rc != FR_OK) return rc;
    out->cost = a->g[found];
    if (goal_index) *goal_index = found_goal;
    return FR_OK;
}



