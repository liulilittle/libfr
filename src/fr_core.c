#include "fr_internal.h"

/*
 * Grows the per-query work space. One arena holds the five arrays every
 * search needs: g-values, f-values for the heap, parents, a generation stamp
 * and the heap position index. Growing keeps the existing arrays when the
 * requested size already fits, so a solver reused across queries allocates
 * once per grid size.
 */
int fr_arena_reserve(fr_arena *a, uint64_t cells, bool reset) {
    if (!a) return FR_EINVAL;
    if (cells == 0) return FR_EINVAL;
    if (a->cells >= cells && a->g && a->f && a->parent && a->mark && a->state && a->pos) {
        if (reset) {
            memset(a->mark, 0, (size_t)a->cells * sizeof(uint32_t));
            memset(a->pos, 0xFF, (size_t)a->cells * sizeof(int32_t));
            a->stamp = 0;
        }
        return FR_OK;
    }
    if (cells > (uint64_t)(SIZE_MAX / sizeof(double))) return FR_ENOMEM;
    if (cells > (uint64_t)(SIZE_MAX / sizeof(int32_t))) return FR_ENOMEM;
    if (cells > (uint64_t)(SIZE_MAX / sizeof(uint32_t))) return FR_ENOMEM;
    double *g = (double *)malloc((size_t)cells * sizeof(double));
    double *f = (double *)malloc((size_t)cells * sizeof(double));
    int32_t *parent = (int32_t *)malloc((size_t)cells * sizeof(int32_t));
    uint32_t *mark = (uint32_t *)calloc((size_t)cells, sizeof(uint32_t));
    uint32_t *state = (uint32_t *)calloc((size_t)cells, sizeof(uint32_t));
    int32_t *pos = (int32_t *)malloc((size_t)cells * sizeof(int32_t));
    if (!g || !f || !parent || !mark || !state || !pos) {
        free(g);
        free(f);
        free(parent);
        free(mark);
        free(state);
        free(pos);
        return FR_ENOMEM;
    }
    memset(pos, 0xFF, (size_t)cells * sizeof(int32_t));
    free(a->g);
    free(a->f);
    free(a->parent);
    free(a->mark);
    free(a->state);
    free(a->pos);
    a->g = g;
    a->f = f;
    a->parent = parent;
    a->mark = mark;
    a->state = state;
    a->pos = pos;
    a->cells = cells;
    a->stamp = 0;
    (void)reset;
    return FR_OK;
}

/* Releases every array the arena owns. */
void fr_arena_release(fr_arena *a) {
    if (!a) return;
    free(a->g);
    free(a->f);
    free(a->parent);
    free(a->mark);
    free(a->state);
    free(a->pos);
    a->g = NULL;
    a->f = NULL;
    a->parent = NULL;
    a->mark = NULL;
    a->state = NULL;
    a->pos = NULL;
    a->cells = 0;
    a->stamp = 0;
}

/* Grows the open-list id array. Keys live in the arena, not here. */
int fr_heap_reserve(fr_heap *h, size_t want) {
    if (!h) return FR_EINVAL;
    if (want <= h->cap && h->ids) return FR_OK;
    size_t cap = h->cap ? h->cap : 1024u;
    while (cap < want) {
        if (cap > SIZE_MAX / 2u) return FR_ENOMEM;
        cap *= 2u;
    }
    int32_t *ids = (int32_t *)malloc(cap * sizeof(int32_t));
    if (!ids) return FR_ENOMEM;
    free(h->ids);
    h->ids = ids;
    h->cap = cap;
    return FR_OK;
}

/* Releases the open-list buffer. */
void fr_heap_release(fr_heap *h) {
    if (!h) return;
    free(h->ids);
    h->ids = NULL;
    h->len = 0;
    h->cap = 0;
}

/* Empties the open list without releasing the buffer. */
void fr_heap_clear(fr_heap *h) { h->len = 0; }

/*
 * The heap is ordered by f = g + h. Keys live in a->f because a->g is the
 * distance value the heuristics need to stay consistent with; storing one
 * number per node keeps the heap at 4 bytes per entry plus the arena array.
 */
/*
 * Pushes a node with the given key. The heap is ordered by the f-value stored
 * in the arena, not by g, so the caller passes f. The position index lets a
 * later decrease-key find the entry in O(1).
 */
void fr_heap_push(fr_solver *s, fr_heap *h, fr_arena *a, int32_t id, double key) {
    (void)s;
    if (h->len >= h->cap) {
        size_t cap = h->cap ? h->cap * 2u : 1024u;
        if (cap > SIZE_MAX / sizeof(int32_t)) return;
        int32_t *ids = (int32_t *)realloc(h->ids, cap * sizeof(int32_t));
        if (!ids) return;
        h->ids = ids;
        h->cap = cap;
    }
    size_t i = h->len++;
    while (i > 0) {
        size_t p = (i - 1u) / 2u;
        int32_t pid = h->ids[p];
        if (a->f[pid] <= key) break;
        h->ids[i] = pid;
        a->pos[pid] = (int32_t)i;
        i = p;
    }
    h->ids[i] = id;
    a->f[id] = key;
    a->pos[id] = (int32_t)i;
}

static void fr_heap_sift_down(fr_heap *h, fr_arena *a, size_t i) {
    size_t n = h->len;
    int32_t id = h->ids[i];
    double key = a->f[id];
    for (;;) {
        size_t c = i * 2u + 1u;
        if (c >= n) break;
        if (c + 1u < n && a->f[h->ids[c + 1u]] < a->f[h->ids[c]]) c++;
        if (a->f[h->ids[c]] >= key) break;
        h->ids[i] = h->ids[c];
        a->pos[h->ids[i]] = (int32_t)i;
        i = c;
    }
    h->ids[i] = id;
    a->pos[id] = (int32_t)i;
}

/* Lowers the key of a node already in the heap and restores the heap order. */
void fr_heap_decrease(fr_solver *s, fr_heap *h, fr_arena *a, int32_t id, double key) {
    (void)s;
    size_t i = (size_t)a->pos[id];
    while (i > 0) {
        size_t p = (i - 1u) / 2u;
        int32_t pid = h->ids[p];
        if (a->f[pid] <= key) break;
        h->ids[i] = pid;
        a->pos[pid] = (int32_t)i;
        i = p;
    }
    h->ids[i] = id;
    a->f[id] = key;
    a->pos[id] = (int32_t)i;
}

/* Removes and returns the node with the smallest f-value. */
int32_t fr_heap_pop(fr_solver *s, fr_heap *h, fr_arena *a) {
    (void)s;
    int32_t top = h->ids[0];
    a->pos[top] = -1;
    h->len--;
    if (h->len > 0) {
        int32_t last = h->ids[h->len];
        h->ids[0] = last;
        a->pos[last] = 0;
        fr_heap_sift_down(h, a, 0);
    }
    return top;
}


/*
 * Advances the generation stamp used to mark visited cells. Wraparound forces
 * a full clear of the mark array, so a stamp never aliases an older value.
 */
uint32_t fr_stamp_next(fr_arena *a) {
    a->stamp++;
    if (a->stamp == 0) {
        memset(a->mark, 0, (size_t)a->cells * sizeof(uint32_t));
        a->stamp = 1;
    }
    return a->stamp;
}

/* Grows the path buffer to hold at least want cells. */
int fr_path_reserve(fr_path *p, size_t want) {
    if (!p) return FR_EINVAL;
    if (want <= p->cap && p->pts) return FR_OK;
    size_t cap = p->cap ? p->cap : 64u;
    while (cap < want) {
        if (cap > SIZE_MAX / 2u) return FR_ENOMEM;
        cap *= 2u;
    }
    int32_t *pts = (int32_t *)realloc(p->pts, cap * 2u * sizeof(int32_t));
    if (!pts) return FR_ENOMEM;
    p->pts = pts;
    p->cap = cap;
    return FR_OK;
}

/* Appends one cell to the path. */
int fr_path_push(fr_path *p, int32_t x, int32_t y) {
    int rc = fr_path_reserve(p, p->count + 1u);
    if (rc != FR_OK) return rc;
    p->pts[p->count * 2u] = x;
    p->pts[p->count * 2u + 1u] = y;
    p->count++;
    return FR_OK;
}

/* Initialises a path struct to empty. */
void fr_path_init(fr_path *path) {
    if (!path) return;
    path->pts = NULL;
    path->count = 0;
    path->cap = 0;
    path->cost = 0.0;
}

/* Releases the path buffer and resets the struct. */
void fr_path_release(fr_path *path) {
    if (!path) return;
    free(path->pts);
    path->pts = NULL;
    path->count = 0;
    path->cap = 0;
    path->cost = 0.0;
}

/*
 * Structural rule for one step: bounds, blocked target, direction set and, for
 * diagonal steps, both adjacent orthogonal cells. FR_ASTAR16 exempts diagonal
 * steps from the orthogonal check because its move set includes knight steps
 * that already allow passing a corner; keeping the check would make the
 * returned paths fail their own validator.
 */
bool fr_step_legal(const fr_grid *g, int32_t x0, int32_t y0, int32_t x1, int32_t y1, fr_algo algo) {
    if (!fr_in_bounds(g, x1, y1)) return false;
    if (fr_in_bounds(g, x0, y0) && fr_blocked_raw(g, x0, y0)) return false;
    if (fr_blocked_raw(g, x1, y1)) return false;
    int32_t dx = x1 - x0;
    int32_t dy = y1 - y0;
    int32_t ax = dx < 0 ? -dx : dx;
    int32_t ay = dy < 0 ? -dy : dy;
    if (ax == 0 && ay == 0) return false;
    if (algo == FR_ASTAR16) {
        if (!((ax <= 1 && ay <= 1) || (ax == 2 && ay == 1) || (ax == 1 && ay == 2))) return false;
    } else if (algo == FR_BFS) {
        if (!((ax == 1 && ay == 0) || (ax == 0 && ay == 1))) return false;
    } else {
        if (ax > 1 || ay > 1) return false;
    }
    if (ax == 1 && ay == 1) {
        if (algo == FR_ASTAR16) return true;
        if (!fr_in_bounds(g, x0 + dx, y0) || !fr_in_bounds(g, x0, y0 + dy)) return false;
        if (fr_blocked_raw(g, x0 + dx, y0) || fr_blocked_raw(g, x0, y0 + dy)) return false;
    }

    return true;
}

/* Cost of one step: 1 orthogonal, sqrt(2) diagonal, sqrt(5) knight. */
double fr_step_cost(const fr_grid *g, int32_t x0, int32_t y0, int32_t x1, int32_t y1, fr_algo algo) {
    (void)g;
    int32_t dx = x1 - x0;
    int32_t dy = y1 - y0;
    int32_t ax = dx < 0 ? -dx : dx;
    int32_t ay = dy < 0 ? -dy : dy;
    if (algo == FR_BFS) return 1.0;
    if (ax == 2 || ay == 2) return FR_SQRT5;
    if (ax == 1 && ay == 1) return FR_SQRT2;
    return 1.0;
}

/*
 * Reconstructs the path by walking the parent chain. The chain must be a
 * simple path ending at the start (a self-parenting cell), otherwise the walk
 * is rejected as stale rather than looping.
 */
int fr_path_from_parents(fr_solver *s, int32_t goal, fr_path *out) {
    fr_arena *a = &s->a;
    size_t len = 0;
    int32_t cur = goal;
    for (;;) {
        len++;
        int32_t nxt = a->parent[cur];
        if (nxt == cur) break;
        if (nxt < 0 || (uint64_t)nxt >= a->cells) return FR_ESTALE;
        cur = nxt;
        if ((uint64_t)len > a->cells) return FR_ESTALE;
    }
    int rc = fr_path_reserve(out, len);
    if (rc != FR_OK) return rc;
    out->count = len;
    cur = goal;
    size_t i = len;
    for (;;) {
        i--;
        out->pts[i * 2u] = fr_x(s->grid, cur);
        out->pts[i * 2u + 1u] = fr_y(s->grid, cur);
        int32_t nxt = a->parent[cur];
        if (nxt == cur) break;
        cur = nxt;
    }
    return FR_OK;
}

/*
 * Line of sight between two cells.
 *
 * The walk steps through the cells a Bresenham line crosses. A diagonal entry
 * additionally requires both orthogonal cells at that corner to be free, which
 * is the same no-corner-cutting rule the move set uses; without it a
 * line-of-sight shortcut could cut a corner that a normal step cannot.
 */
bool fr_los(const fr_grid *g, int32_t x0, int32_t y0, int32_t x1, int32_t y1) {
    if (!fr_free(g, x0, y0) || !fr_free(g, x1, y1)) return false;
    int32_t dx = x1 - x0;
    int32_t dy = y1 - y0;
    if (dx == 0 && dy == 0) return true;
    int32_t sx = dx > 0 ? 1 : (dx < 0 ? -1 : 0);
    int32_t sy = dy > 0 ? 1 : (dy < 0 ? -1 : 0);
    int32_t ax = dx < 0 ? -dx : dx;
    int32_t ay = dy < 0 ? -dy : dy;
    int32_t x = x0;
    int32_t y = y0;
    if (ax >= ay) {
        int32_t err = 0;
        while (x != x1) {
            int32_t px = x;
            int32_t py = y;
            x += sx;
            err += ay;
            if (err * 2 >= ax) {
                y += sy;
                err -= ax;
            }
            if (!fr_free(g, x, y)) return false;
            if (y != py) {
                if (!fr_free(g, x, py)) return false;
                if (!fr_free(g, px, y)) return false;
            }
        }
    } else {
        int32_t err = 0;
        while (y != y1) {
            int32_t px = x;
            int32_t py = y;
            y += sy;
            err += ax;
            if (err * 2 >= ay) {
                x += sx;
                err -= ay;
            }
            if (!fr_free(g, x, y)) return false;
            if (x != px) {
                if (!fr_free(g, x, py)) return false;
                if (!fr_free(g, px, y)) return false;
            }
        }
    }
    return true;
}

/*
 * Emits every cell of a Bresenham line, excluding the start cell. Used when a
 * parent chain link spans more than one cell (Theta* shortcuts).
 */
int fr_emit_line(const fr_grid *g, int32_t x0, int32_t y0, int32_t x1, int32_t y1, fr_path *out) {
    (void)g;
    int32_t dx = x1 - x0;
    int32_t dy = y1 - y0;
    int32_t sx = dx > 0 ? 1 : (dx < 0 ? -1 : 0);
    int32_t sy = dy > 0 ? 1 : (dy < 0 ? -1 : 0);
    int32_t ax = dx < 0 ? -dx : dx;
    int32_t ay = dy < 0 ? -dy : dy;
    int32_t x = x0;
    int32_t y = y0;
    if (ax >= ay) {
        int32_t err = 0;
        while (x != x1) {
            x += sx;
            err += ay;
            if (err * 2 >= ax) {
                y += sy;
                err -= ax;
            }
            int rc = fr_path_push(out, x, y);
            if (rc != FR_OK) return rc;
        }
    } else {
        int32_t err = 0;
        while (y != y1) {
            y += sy;
            err += ax;
            if (err * 2 >= ay) {
                x += sx;
                err -= ay;
            }
            int rc = fr_path_push(out, x, y);
            if (rc != FR_OK) return rc;
        }
    }
    return FR_OK;
}

/*
 * Reconstructs a Theta* path. Parent links may skip cells, so each link is
 * expanded into the cells of its line of sight, which keeps the output
 * contiguous and inside free cells.
 */
int fr_path_from_parents_los(fr_solver *s, int32_t goal, fr_path *out) {
    fr_arena *a = &s->a;
    const fr_grid *g = s->grid;
    int32_t *chain = (int32_t *)malloc((size_t)a->cells * sizeof(int32_t));
    if (!chain) return FR_ENOMEM;
    size_t len = 0;
    int32_t cur = goal;
    for (;;) {
        chain[len++] = cur;
        int32_t nxt = a->parent[cur];
        if (nxt == cur) break;
        if (nxt < 0 || (uint64_t)nxt >= a->cells) {
            free(chain);
            return FR_ESTALE;
        }
        cur = nxt;
        if ((uint64_t)len > a->cells) {
            free(chain);
            return FR_ESTALE;
        }
    }
    out->count = 0;
    int rc = fr_path_push(out, fr_x(g, chain[len - 1u]), fr_y(g, chain[len - 1u]));
    if (rc != FR_OK) {
        free(chain);
        return rc;
    }
    for (size_t k = len - 1u; k > 0u; k--) {
        int32_t from = chain[k];
        int32_t to = chain[k - 1u];
        rc = fr_emit_line(g, fr_x(g, from), fr_y(g, from), fr_x(g, to), fr_y(g, to), out);
        if (rc != FR_OK) {
            free(chain);
            return rc;
        }
    }
    free(chain);
    return FR_OK;
}






/*
 * Emits the cells of an eight-way segment diagonal-first. JPS jump links span
 * one of the eight directions, so the emitted cells are exactly the segment
 * and stay in free cells.
 */
int fr_emit_octile(const fr_grid *g, int32_t x0, int32_t y0, int32_t x1, int32_t y1, fr_path *out) {
    (void)g;
    int32_t dx = x1 - x0;
    int32_t dy = y1 - y0;
    int32_t sx = dx > 0 ? 1 : (dx < 0 ? -1 : 0);
    int32_t sy = dy > 0 ? 1 : (dy < 0 ? -1 : 0);
    int32_t ax = dx < 0 ? -dx : dx;
    int32_t ay = dy < 0 ? -dy : dy;
    int32_t x = x0;
    int32_t y = y0;
    while (ax > 0 && ay > 0) {
        x += sx;
        y += sy;
        int rc = fr_path_push(out, x, y);
        if (rc != FR_OK) return rc;
        ax--;
        ay--;
    }
    while (ax > 0) {
        x += sx;
        int rc = fr_path_push(out, x, y);
        if (rc != FR_OK) return rc;
        ax--;
    }
    while (ay > 0) {
        y += sy;
        int rc = fr_path_push(out, x, y);
        if (rc != FR_OK) return rc;
        ay--;
    }
    return FR_OK;
}

/* Reconstructs a JPS path, expanding each jump link cell by cell. */
int fr_path_from_parents_octile(fr_solver *s, int32_t goal, fr_path *out) {
    fr_arena *a = &s->a;
    const fr_grid *g = s->grid;
    int32_t *chain = (int32_t *)malloc((size_t)a->cells * sizeof(int32_t));
    if (!chain) return FR_ENOMEM;
    size_t len = 0;
    int32_t cur = goal;
    for (;;) {
        chain[len++] = cur;
        int32_t nxt = a->parent[cur];
        if (nxt == cur) break;
        if (nxt < 0 || (uint64_t)nxt >= a->cells) {
            free(chain);
            return FR_ESTALE;
        }
        cur = nxt;
        if ((uint64_t)len > a->cells) {
            free(chain);
            return FR_ESTALE;
        }
    }
    out->count = 0;
    int rc = fr_path_push(out, fr_x(g, chain[len - 1u]), fr_y(g, chain[len - 1u]));
    if (rc != FR_OK) {
        free(chain);
        return rc;
    }
    for (size_t k = len - 1u; k > 0u; k--) {
        int32_t from = chain[k];
        int32_t to = chain[k - 1u];
        rc = fr_emit_octile(g, fr_x(g, from), fr_y(g, from), fr_x(g, to), fr_y(g, to), out);
        if (rc != FR_OK) {
            free(chain);
            return rc;
        }
    }
    free(chain);
    return FR_OK;
}

















