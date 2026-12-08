#include "fr_internal.h"

/*
 * C* - constrained search with a heading state.
 *
 * The state is (cell, heading) where heading is the direction used to enter
 * the cell, or FR_TURN_NONE for the start. Moving into a cell along the same
 * heading costs the step cost; changing heading adds the turn penalty from
 * fr_solver_set_turn_cost. The search is A* over that product space with the
 * octile heuristic on the cell part, so the result is optimal for the chosen
 * turn cost.
 *
 * The product space is nine times the grid (eight headings plus "none"), so
 * the arena must be sized accordingly and grids beyond FR_CSTAR_MAX_CELLS are
 * rejected rather than silently truncated.
 */

int fr_run_cstar(fr_solver *s, const fr_grid *g, int32_t sx, int32_t sy, int32_t gx, int32_t gy,
                 fr_path *out) {
    if (!fr_free(g, sx, sy) || !fr_free(g, gx, gy)) return FR_ENOPATH;

    /* Size check before any multiplication that could overflow. */
    uint64_t states = g->cells;
    if (states > (uint64_t)FR_CSTAR_MAX_CELLS) return FR_EINVAL;
    if (states > UINT64_MAX / 9u) return FR_ENOMEM;
    uint64_t states9 = states * 9u;
    if (states9 > (uint64_t)(SIZE_MAX / sizeof(double))) return FR_ENOMEM;
    if (states9 > (uint64_t)(SIZE_MAX / sizeof(int32_t))) return FR_ENOMEM;
    if (states9 > (uint64_t)(SIZE_MAX / sizeof(uint32_t))) return FR_ENOMEM;

    int rc = fr_arena_reserve(&s->a, states9, false);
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

    /* Product-space index: (cell * 9) + heading. */
    int32_t sid = (sy * w + sx) * 9 + FR_TURN_NONE;
    int32_t gid_cell = gy * w + gx;
    a->g[sid] = 0.0;
    a->parent[sid] = sid;
    a->mark[sid] = stamp;
    fr_heap_push(s, &s->heap, a, sid, fr_octile(gx - sx, gy - sy));

    double turn = s->turn_cost < 0.0 ? 0.0 : s->turn_cost;
    uint64_t expanded = 0;
    int found = 0;
    while (s->heap.len) {
        int32_t u = fr_heap_pop(s, &s->heap, a);
        int32_t cell = u / 9;
        int32_t dir_prev = u % 9;
        if (cell == gid_cell) {
            found = 1;
            break;
        }
        int32_t ux = cell % w;
        int32_t uy = cell / w;
        double gu = a->g[u];
        for (int k = 0; k < 8; k++) {
            const fr_dir *d = &fr_dirs8[k];
            int32_t nx = ux + d->dx;
            int32_t ny = uy + d->dy;
            if ((uint32_t)nx >= (uint32_t)w || (uint32_t)ny >= (uint32_t)h) continue;
            if (!fr_move_legal(g, ux, uy, d, bits, words)) continue;
            /* First move has no previous heading, so it pays no turn cost. */
            double step = d->cost;
            if (dir_prev != FR_TURN_NONE && dir_prev != k) step += turn;
            int32_t v = (ny * w + nx) * 9 + k;
            double tentative = gu + step;
            if (a->mark[v] != stamp) {
                a->mark[v] = stamp;
                a->g[v] = tentative;
                a->parent[v] = u;
                fr_heap_push(s, &s->heap, a, v, tentative + fr_octile(gx - nx, gy - ny));
                s->generated++;
            } else if (tentative + 1e-12 < a->g[v]) {
                a->g[v] = tentative;
                a->parent[v] = u;
                if (a->pos[v] >= 0) {
                    fr_heap_decrease(s, &s->heap, a, v, tentative + fr_octile(gx - nx, gy - ny));
                } else {
                    fr_heap_push(s, &s->heap, a, v, tentative + fr_octile(gx - nx, gy - ny));
                }
            }
        }
        expanded++;
        if ((expanded & 511u) == 0u && !fr_version_is(g, s->dver)) {
            s->expanded += expanded;
            return FR_ESTALE;
        }
    }
    s->expanded += expanded;
    if (!found) return FR_ENOPATH;

    /* Several headings can reach the goal cell; pick the cheapest. */
    int32_t best_end = -1;
    double best_g = FR_INF;
    for (int d = 0; d < 9; d++) {
        int32_t id = gid_cell * 9 + d;
        if (a->mark[id] == stamp && a->g[id] < best_g) {
            best_g = a->g[id];
            best_end = id;
        }
    }
    if (best_end < 0) return FR_ESTALE;

    size_t len = 0;
    int32_t cur = best_end;
    for (;;) {
        len++;
        if (cur == a->parent[cur]) break;
        cur = a->parent[cur];
        if (len > states9) return FR_ESTALE;
    }
    rc = fr_path_reserve(out, len);
    if (rc != FR_OK) return rc;
    out->count = len;
    cur = best_end;
    for (size_t i = 0; i < len; i++) {
        size_t idx = len - 1u - i;
        int32_t cell = cur / 9;
        out->pts[idx * 2u] = cell % w;
        out->pts[idx * 2u + 1u] = cell / w;
        if (cur == a->parent[cur]) break;
        cur = a->parent[cur];
    }
    out->cost = best_g;
    return FR_OK;
}

