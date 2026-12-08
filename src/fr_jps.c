#include "fr_internal.h"

/*
 * Jump Point Search. The jump and neighbour procedures below are a
 * transcription of the reference "diagonal only when no obstacles" variant
 * (PathFinding.js JPFMoveDiagonallyIfNoObstacles, derived from Harabor &
 * Grastien 2011/2012). A diagonal step requires both adjacent orthogonal
 * cells to be free, which matches the movement model of the rest of the
 * library. Paths between consecutive jump points are emitted diagonal-first,
 * as in the reference backtrace.
 */

/* Free and inside the grid. Used by the jump rules themselves. */
static inline bool fr_walk(const fr_grid *g, int32_t x, int32_t y) {
    return fr_in_bounds(g, x, y) && !fr_blocked_raw(g, x, y);
}

/*
 * Jump from (px,py) to (x,y) and keep going in the same direction until the
 * goal, a forced neighbour or a wall stops the walk. Returns true and writes
 * the jump point into out when one exists.
 *
 * The depth argument bounds the recursion by the grid diameter; without it a
 * degenerate wall layout could recurse without progress. Diagonal jumps
 * require both orthogonal cells of the next diagonal step to be free, which
 * is the no-corner-cutting rule of the rest of the library.
 *
 * A horizontal or vertical jump stops at a cell whose side neighbour is free
 * while the cell diagonally behind that neighbour is blocked: the classic
 * forced neighbour of JPS, and the only place a better path can leave the
 * straight line.
 */
static bool fr_jps_jump(const fr_grid *g, int32_t x, int32_t y, int32_t px, int32_t py,
                        int32_t gx, int32_t gy, int32_t *out, int32_t depth) {
    int32_t dx = x - px;
    int32_t dy = y - py;
    if (depth > g->w + g->h + 2) return false;
    if (!fr_walk(g, x, y)) return false;
    if (x == gx && y == gy) {
        *out = y * g->w + x;
        return true;
    }
    if (dx != 0 && dy != 0) {
        int32_t t = 0;
        if (fr_jps_jump(g, x + dx, y, x, y, gx, gy, &t, depth + 1)) {
            *out = y * g->w + x;
            return true;
        }
        if (fr_jps_jump(g, x, y + dy, x, y, gx, gy, &t, depth + 1)) {
            *out = y * g->w + x;
            return true;
        }
    } else if (dx != 0) {
        if ((fr_walk(g, x, y - 1) && !fr_walk(g, x - dx, y - 1)) ||
            (fr_walk(g, x, y + 1) && !fr_walk(g, x - dx, y + 1))) {
            *out = y * g->w + x;
            return true;
        }
    } else if (dy != 0) {
        if ((fr_walk(g, x - 1, y) && !fr_walk(g, x - 1, y - dy)) ||
            (fr_walk(g, x + 1, y) && !fr_walk(g, x + 1, y - dy))) {
            *out = y * g->w + x;
            return true;
        }
    }
    if (fr_walk(g, x + dx, y) && fr_walk(g, x, y + dy)) {
        return fr_jps_jump(g, x + dx, y + dy, x, y, gx, gy, out, depth + 1);
    }
    return false;
}

/* One candidate direction out of a jump point. */
typedef struct fr_cand4 {
    int8_t dx;
    int8_t dy;
} fr_cand4;

/*
 * Successors of an expanded jump point, pruned by the direction of arrival.
 *
 * At the start (px < 0) every legal first move is a candidate. With a
 * diagonal arrival only the same diagonal and its two components survive;
 * with a straight arrival the same direction survives plus the two side
 * moves, but the side moves are only offered when the cell ahead is free,
 * because otherwise they cannot lead anywhere new. The final straight
 * continuation is filtered by fr_jps_jump, which detects walls.
 *
 * Returns the number of directions written to out.
 */
static int fr_jps_neighbors(const fr_grid *g, int32_t x, int32_t y, int32_t px, int32_t py,
                            fr_cand4 *out) {
    int n = 0;
    if (px < 0) {
        for (int i = 0; i < 8; i++) {
            int32_t nx = x + fr_dirs8[i].dx;
            int32_t ny = y + fr_dirs8[i].dy;
            if (!fr_walk(g, nx, ny)) continue;
            if (fr_dirs8[i].kind == FR_KIND_DIAG) {
                int32_t ax = x + fr_dirs8[i].dx;
                int32_t ay = y + fr_dirs8[i].dy;
                if (!fr_walk(g, ax, y) || !fr_walk(g, x, ay)) continue;
            }
            out[n].dx = fr_dirs8[i].dx;
            out[n].dy = fr_dirs8[i].dy;
            n++;
        }
        return n;
    }
    int32_t dx = (x > px) - (x < px);
    int32_t dy = (y > py) - (y < py);
    if (dx != 0 && dy != 0) {
        bool vertical = fr_walk(g, x, y + dy);
        bool horizontal = fr_walk(g, x + dx, y);
        if (vertical) {
            out[n].dx = 0;
            out[n].dy = (int8_t)dy;
            n++;
        }
        if (horizontal) {
            out[n].dx = (int8_t)dx;
            out[n].dy = 0;
            n++;
        }
        if (vertical && horizontal) {
            out[n].dx = (int8_t)dx;
            out[n].dy = (int8_t)dy;
            n++;
        }
        return n;
    }
    if (dx != 0) {
        bool next = fr_walk(g, x + dx, y);
        bool top = fr_walk(g, x, y + 1);
        bool bottom = fr_walk(g, x, y - 1);
        if (next) {
            out[n].dx = (int8_t)dx;
            out[n].dy = 0;
            n++;
            if (top && fr_walk(g, x + dx, y + 1)) {
                out[n].dx = (int8_t)dx;
                out[n].dy = 1;
                n++;
            }
            if (bottom && fr_walk(g, x + dx, y - 1)) {
                out[n].dx = (int8_t)dx;
                out[n].dy = -1;
                n++;
            }
        }
        if (top) {
            out[n].dx = 0;
            out[n].dy = 1;
            n++;
        }
        if (bottom) {
            out[n].dx = 0;
            out[n].dy = -1;
            n++;
        }
        return n;
    }
    bool nextv = fr_walk(g, x, y + dy);
    bool right = fr_walk(g, x + 1, y);
    bool left = fr_walk(g, x - 1, y);
    if (nextv) {
        out[n].dx = 0;
        out[n].dy = (int8_t)dy;
        n++;
        if (right && fr_walk(g, x + 1, y + dy)) {
            out[n].dx = 1;
            out[n].dy = (int8_t)dy;
            n++;
        }
        if (left && fr_walk(g, x - 1, y + dy)) {
            out[n].dx = -1;
            out[n].dy = (int8_t)dy;
            n++;
        }
    }
    if (right) {
        out[n].dx = 1;
        out[n].dy = 0;
        n++;
    }
    if (left) {
        out[n].dx = -1;
        out[n].dy = 0;
        n++;
    }
    return n;
}

/*
 * A* over jump points. Expanding a jump point asks each pruned direction for
 * the next jump point and relaxes the edge directly to it; the cost of the
 * edge is the octile distance between the two points, which equals the sum of
 * the unit steps along the straight segment.
 *
 * The parent chain is a chain of jump points, so path reconstruction walks
 * every cell between consecutive points (fr_path_from_parents_octile).
 */
int fr_run_jps(fr_solver *s, const fr_grid *g, int32_t sx, int32_t sy, int32_t gx, int32_t gy,
               fr_path *out) {
    if (!fr_free(g, sx, sy) || !fr_free(g, gx, gy)) return FR_ENOPATH;
    if (sx == gx && sy == gy) {
        out->count = 0;
        int rc0 = fr_path_push(out, sx, sy);
        if (rc0 != FR_OK) return rc0;
        out->cost = 0.0;
        return FR_OK;
    }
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
    a->mark[sid] = stamp;
    a->parent[sid] = sid;
    a->g[sid] = 0.0;
    fr_heap_push(s, &s->heap, a, sid, fr_octile(gx - sx, gy - sy));
    uint64_t expanded = 0;
    while (s->heap.len) {
        int32_t u = fr_heap_pop(s, &s->heap, a);
        if (u == gid) {
            s->expanded += expanded + 1u;
            rc = fr_path_from_parents_octile(s, gid, out);
            if (rc != FR_OK) return rc;
            out->cost = a->g[gid];
            return FR_OK;
        }
        int32_t ux = u % g->w;
        int32_t uy = u / g->w;
        int32_t pid = a->parent[u];
        int32_t px = -1;
        int32_t py = -1;
        if (pid != u) {
            px = pid % g->w;
            py = pid / g->w;
        }
        fr_cand4 cand[8];
        int nc = fr_jps_neighbors(g, ux, uy, px, py, cand);
        for (int i = 0; i < nc; i++) {
            int32_t jx = 0;
            if (!fr_jps_jump(g, ux + cand[i].dx, uy + cand[i].dy, ux, uy, gx, gy, &jx, 0)) continue;
            int32_t jxx = jx % g->w;
            int32_t jyy = jx / g->w;
            double ng = a->g[u] + fr_octile(jxx - ux, jyy - uy);
            if (a->mark[jx] != stamp) {
                a->mark[jx] = stamp;
                a->g[jx] = ng;
                a->parent[jx] = u;
                fr_heap_push(s, &s->heap, a, jx, ng + fr_octile(gx - jxx, gy - jyy));
                s->generated++;
            } else if (a->pos[jx] >= 0 && ng + 1e-12 < a->g[jx]) {
                a->g[jx] = ng;
                a->parent[jx] = u;
                fr_heap_decrease(s, &s->heap, a, jx, ng + fr_octile(gx - jxx, gy - jyy));
            }
        }
        expanded++;
        if ((expanded & 255u) == 0u && !fr_version_is(g, s->dver)) {
            s->expanded += expanded;
            return FR_ESTALE;
        }
    }
    s->expanded += expanded;
    return FR_ENOPATH;
}

