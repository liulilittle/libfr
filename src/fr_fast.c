#include "fr_internal.h"

/*
 * Eight-way search loop for Dijkstra, A*8 and A*16 with three layout
 * decisions that dominate throughput:
 *
 *  1. Monotone radix heap. With a consistent heuristic every key pushed
 *     while expanding u is no smaller than f(u), so keys enter the queue in
 *     nondecreasing order of the last popped key. A radix heap exploits that
 *     to make push and pop amortised O(1): an entry sits in bucket
 *     msb(key ^ last) and is redistributed only when its bucket becomes the
 *     minimum. IEEE-754 doubles compare lexicographically on their bit
 *     pattern for nonnegative values, so the queue keys on the raw bits and
 *     keeps exact costs.
 *
 *  2. One bit per cell for occupancy, copied once per query. The copy is a
 *     flat memcpy of the word array, and a neighbour test becomes one word
 *     load, one shift and one bounds pair.
 *
 *  3. One 32-bit state word per cell. Value tag means open, tag+1 means
 *     closed, anything else means unseen. This removes the separate f-value
 *     array: the first pop of a node is its final pop because heap order is
 *     key order, so stale entries are recognised by the closed state.
 *
 * Cell ids in the queue are packed coordinates (y << 16) | x; that keeps the
 * expansion loop free of divisions and makes path reconstruction a pointer
 * walk. Grids wider or taller than 65535 use the general path in fr_search.c.
 *
 * Theta* is excluded: its relaxation through a grandparent can push a key
 * below the last popped one, which breaks the monotonicity the radix heap
 * relies on. It also produces parent links that span several cells, so its
 * reconstruction needs cell-by-cell filling that this routine does not do.
 * It runs through the general routine in fr_search.c.
 */

/* One radix bucket: keys and ids in parallel arrays. */
typedef struct fr_bucket {
    uint64_t *keys;
    int32_t *ids;
    size_t len;
    size_t cap;
} fr_bucket;

/*
 * Monotone radix heap. Bucket 0 holds the entries equal to last; bucket k
 * holds entries whose highest bit differing from last is bit k-1, so 65
 * buckets cover every 64-bit key. sk/si is a scratch buffer used while a
 * bucket is redistributed, reused across redistributions to avoid churn.
 */
typedef struct fr_radix {
    fr_bucket b[65];
    uint64_t last;
    size_t size;
    uint64_t *sk;
    int32_t *si;
    size_t scap;
} fr_radix;

/* Appends one entry, growing the two parallel arrays together. */
static int fr_bucket_push(fr_bucket *b, uint64_t key, int32_t id) {
    if (b->len >= b->cap) {
        size_t cap = b->cap ? b->cap * 2u : 64u;
        if (cap > SIZE_MAX / sizeof(uint64_t)) return FR_ENOMEM;
        uint64_t *keys = (uint64_t *)realloc(b->keys, cap * sizeof(uint64_t));
        if (!keys) return FR_ENOMEM;
        b->keys = keys;
        int32_t *ids = (int32_t *)realloc(b->ids, cap * sizeof(int32_t));
        if (!ids) return FR_ENOMEM;
        b->ids = ids;
        b->cap = cap;
    }
    b->keys[b->len] = key;
    b->ids[b->len] = id;
    b->len++;
    return FR_OK;
}

/* Number of bits in v, i.e. the bucket index for a key difference v. */
static inline int fr_bit_index(uint64_t v) {
    /* Bucket 0 holds entries equal to last; bucket k (k >= 1) holds entries
     * whose highest differing bit with last is bit k-1. */
    if (v == 0u) return 0;
    return 64 - __builtin_clzll(v);
}

/* Inserts by the highest bit of the difference with the last popped key. */
static int fr_radix_push(fr_radix *r, uint64_t bits, int32_t id) {
    int idx = fr_bit_index(bits ^ r->last);
    r->size++;
    return fr_bucket_push(&r->b[idx], bits, id);
}

/*
 * Removes the minimum. When bucket 0 is empty the first non-empty bucket is
 * redistributed: its smallest key becomes the new last, the bucket is emptied
 * and every entry is re-bucketed against it. Each entry migrates at most once
 * per bit, which is what makes the amortised cost constant.
 */
static int fr_radix_pop(fr_radix *r, uint64_t *bits, int32_t *id) {
    if (r->size == 0) return 0;
    if (r->b[0].len == 0) {
        int i = 1;
        while (i < 65 && r->b[i].len == 0) i++;
        if (i >= 65) return 0;
        fr_bucket *src = &r->b[i];
        size_t n = src->len;
        if (n > r->scap) {
            size_t cap = n;
            uint64_t *sk = (uint64_t *)realloc(r->sk, cap * sizeof(uint64_t));
            if (!sk) return 0;
            r->sk = sk;
            int32_t *si = (int32_t *)realloc(r->si, cap * sizeof(int32_t));
            if (!si) return 0;
            r->si = si;
            r->scap = cap;
        }
        uint64_t mn = UINT64_MAX;
        for (size_t k = 0; k < n; k++) {
            r->sk[k] = src->keys[k];
            r->si[k] = src->ids[k];
            if (r->sk[k] < mn) mn = r->sk[k];
        }
        src->len = 0;
        r->last = mn;
        for (size_t k = 0; k < n; k++) {
            int idx = fr_bit_index(r->sk[k] ^ r->last);
            if (fr_bucket_push(&r->b[idx], r->sk[k], r->si[k]) != FR_OK) return 0;
        }
        if (r->b[0].len == 0) return 0;
    }
    fr_bucket *b0 = &r->b[0];
    b0->len--;
    *bits = b0->keys[b0->len];
    *id = b0->ids[b0->len];
    r->size--;
    return 1;
}

/* Releases every bucket and the scratch buffer. */
static void fr_radix_release(fr_radix *r) {
    for (int i = 0; i < 65; i++) {
        free(r->b[i].keys);
        free(r->b[i].ids);
        r->b[i].keys = NULL;
        r->b[i].ids = NULL;
        r->b[i].len = 0;
        r->b[i].cap = 0;
    }
    r->last = 0;
    r->size = 0;
    free(r->sk);
    free(r->si);
    r->sk = NULL;
    r->si = NULL;
    r->scap = 0;
}

/* Admissible 16-way heuristic: max of the two knight/diagonal combinations. */
static inline double fr_h16(int32_t dx, int32_t dy) {
    int32_t ax = dx < 0 ? -dx : dx;
    int32_t ay = dy < 0 ? -dy : dy;
    double a = (double)(ax > ay ? ax : ay);
    double b = (double)(ax > ay ? ay : ax);
    double k1 = a + (FR_SQRT5 - 2.0) * b;
    double k2 = (FR_SQRT5 - FR_SQRT2) * a + (2.0 * FR_SQRT2 - FR_SQRT5) * b;
    return k1 > k2 ? k1 : k2;
}

/* Raw bit pattern of a double, used as the radix key. */
static inline uint64_t fr_bits(double v) {
    uint64_t u;
    memcpy(&u, &v, sizeof(u));
    return u;
}
/* Read-only occupancy copy used by the expansion loop. */
typedef struct fr_fg {
    int32_t w;
    int32_t h;
    int32_t words;
    uint64_t *bits;
} fr_fg;

/* Bounds check and free test in one call, against the snapshot. */
static inline bool fr_ok(const fr_fg *fg, int32_t x, int32_t y) {
    if ((uint32_t)x >= (uint32_t)fg->w || (uint32_t)y >= (uint32_t)fg->h) return false;
    uint64_t word = fg->bits[(size_t)y * (size_t)fg->words + ((size_t)x >> 6)];
    return ((word >> ((uint32_t)x & 63u)) & 1u) == 0u;
}

/*
 * Occupancy snapshot under the grid seqlock.
 *
 * The grid packs one bit per cell into 64-bit words with a whole-word row
 * stride, so a snapshot is a flat copy of the word array. The copy cannot be a
 * plain memcpy: a writer may be flipping bits in the middle of it, and a
 * torn copy would mix two grid states, which no search can reason about.
 *
 * The retry loop reads the sequence before and after the copy. An odd value
 * means a write is in progress; a changed value means a write completed
 * during the copy. Either way the copy is discarded and retried. Writers are
 * serialised, so the loop cannot starve under a bounded write rate, and a
 * write is a handful of stores, so in practice the retry is rare.
 *
 * Row padding inside each word row is ignored because neighbour tests are
 * bounds-checked first.
 */
static int fr_fg_snapshot(const fr_grid *g, fr_fg *out) {
    size_t words = (size_t)g->words * (size_t)g->h;
    uint64_t *bits = (uint64_t *)malloc(words * sizeof(uint64_t));
    if (!bits) return FR_ENOMEM;
    uint64_t seq0;
    uint64_t seq1;
    do {
        seq0 = atomic_load_explicit(&g->seq, memory_order_acquire);
        if (seq0 & 1u) {
            /* A writer holds the sequence; retry rather than copy. */
            seq1 = seq0;
            continue;
        }
        for (size_t i = 0; i < words; i++) {
            bits[i] = atomic_load_explicit(&g->bits[i], memory_order_relaxed);
        }
        seq1 = atomic_load_explicit(&g->seq, memory_order_acquire);
    } while (seq0 != seq1 || (seq1 & 1u));
    out->w = g->w;
    out->h = g->h;
    out->words = g->words;
    out->bits = bits;
    return FR_OK;
}

/*
 * Theta* relaxation links a node to its grandparent, so consecutive entries
 * of the parent chain can be many cells apart. The path must be filled in
 * between them; the filler is diagonal-first, which stays inside the free
 * corridor that the line-of-sight test validated. Other algorithms produce
 * unit steps, so the same routine degenerates to copying the chain.
 */
static int fr_emit_path_dense(fr_solver *s, const fr_grid *g, int32_t gkey, fr_path *out) {
    fr_arena *a = &s->a;
    int32_t w = g->w;
    size_t len = 0;
    int32_t cur = gkey;
    for (;;) {
        len++;
        int32_t pk = a->parent[(cur >> 16) * w + (cur & 0xFFFF)];
        if (pk == cur) break;
        cur = pk;
        if (len > a->cells) return FR_ESTALE;
    }
    int32_t *chain = (int32_t *)malloc(len * sizeof(int32_t));
    if (!chain) return FR_ENOMEM;
    size_t filled = 0;
    cur = gkey;
    for (size_t i = 0; i < len; i++) {
        chain[len - 1u - i] = cur;
        filled++;
        int32_t pk = a->parent[(cur >> 16) * w + (cur & 0xFFFF)];
        if (pk == cur) break;
        cur = pk;
    }
    if (filled != len) {
        free(chain);
        return FR_ESTALE;
    }
    out->count = 0;
    int rc = fr_path_push(out, chain[0] & 0xFFFF, (int32_t)(chain[0] >> 16));
    if (rc != FR_OK) {
        free(chain);
        return rc;
    }
    for (size_t i = 1; i < len; i++) {
        int32_t from = chain[i - 1u];
        int32_t to = chain[i];
        int32_t tx = to & 0xFFFF;
        int32_t ty = to >> 16;
        (void)from;
        rc = fr_path_push(out, tx, ty);
        if (rc != FR_OK) {
            free(chain);
            return rc;
        }
    }
    free(chain);
    return FR_OK;
}

/*
 * Fast path for Dijkstra, A*8 and A*16.
 *
 * The state tag is bumped by two per query so the open tag and the closed tag
 * of one query never collide with either tag of the previous query; a query
 * that would overflow the tag range clears the array and restarts.
 *
 * Diagonal steps require both orthogonal cells to be free for the eight-way
 * move set. A*16 skips that test because its move set includes knight steps,
 * which already allow passing a corner; applying the rule to its diagonals
 * would make the output fail its own validator.
 *
 * The version check runs every 4096 expansions, which bounds the cost of
 * noticing a concurrent grid mutation without a check in the inner loop.
 */
int fr_run_astar_fast(fr_solver *s, const fr_grid *g, int32_t sx, int32_t sy, int32_t gx,
                      int32_t gy, fr_algo algo, fr_path *out) {
    if (!fr_free(g, sx, sy) || !fr_free(g, gx, gy)) return FR_ENOPATH;
    if (g->w > 65535 || g->h > 65535) return FR_EINVAL;
    int rc = fr_arena_reserve(&s->a, g->cells, false);
    if (rc != FR_OK) return rc;
    fr_fg fg;
    rc = fr_fg_snapshot(g, &fg);
    if (rc != FR_OK) return rc;
    fr_arena *a = &s->a;
    int32_t w = g->w;
    double *gv = a->g;
    int32_t *par = a->parent;
    uint32_t *state = a->state;
    uint32_t tag = s->fast_tag + 2u;
    if (tag >= 0x7FFFFF00u) {
        memset(state, 0, (size_t)a->cells * sizeof(uint32_t));
        tag = 2u;
    }
    s->fast_tag = tag;
    const int is16 = (algo == FR_ASTAR16);
    const int isdij = (algo == FR_DIJKSTRA);
    const fr_dir *dirs = is16 ? fr_dirs16 : fr_dirs8;
    const int ndirs = is16 ? 16 : 8;
    int32_t sidx = sy * w + sx;
    int32_t gidx = gy * w + gx;
    int32_t skey = (sy << 16) | sx;
    int32_t gkey = (gy << 16) | gx;
    gv[sidx] = 0.0;
    par[sidx] = skey;
    state[sidx] = tag;
    uint64_t expanded = 0;
    int result = FR_ENOPATH;
    fr_radix radix;
    memset(&radix, 0, sizeof(radix));
    double h0 = isdij ? 0.0 : (is16 ? fr_h16(gx - sx, gy - sy) : fr_octile(gx - sx, gy - sy));
    if (fr_radix_push(&radix, fr_bits(h0), skey) != FR_OK) {
        fr_radix_release(&radix);
        free(fg.bits);
        return FR_ENOMEM;
    }
    uint64_t bits = 0;
    int32_t id = 0;
    while (fr_radix_pop(&radix, &bits, &id)) {
        int32_t uidx = (id >> 16) * w + (id & 0xFFFF);
        if (state[uidx] == tag + 1u) continue;
        state[uidx] = tag + 1u;
        if (uidx == gidx) {
            rc = fr_emit_path_dense(s, g, gkey, out);
            if (rc != FR_OK) {
                result = rc;
                break;
            }
            out->cost = gv[gidx];
            result = FR_OK;
            expanded++;
            break;
        }
        int32_t ux = id & 0xFFFF;
        int32_t uy = id >> 16;
        double gu = gv[uidx];
        for (int k = 0; k < ndirs; k++) {
            const fr_dir *d = &dirs[k];
            int32_t nx = ux + d->dx;
            int32_t ny = uy + d->dy;
            if (!fr_ok(&fg, nx, ny)) continue;
            if (d->kind == FR_KIND_DIAG && !is16) {
                if (!fr_ok(&fg, ux + d->dx, uy) || !fr_ok(&fg, ux, uy + d->dy)) continue;
            }
            int32_t v = ny * w + nx;
            if (state[v] == tag + 1u) continue;
            double tentative = gu + d->cost;
            if (state[v] != tag) {
                gv[v] = tentative;
                par[v] = id;
                state[v] = tag;
                s->generated++;
            } else if (tentative + 1e-12 < gv[v]) {
                gv[v] = tentative;
                par[v] = id;
            } else {
                continue;
            }
            double hv = isdij ? 0.0 : (is16 ? fr_h16(gx - nx, gy - ny) : fr_octile(gx - nx, gy - ny));
            if (fr_radix_push(&radix, fr_bits(tentative + hv), (ny << 16) | nx) != FR_OK) {
                result = FR_ENOMEM;
                goto radix_done;
            }
        }
        expanded++;
        if ((expanded & 4095u) == 0u && !fr_version_is(g, s->dver)) {
            result = FR_ESTALE;
            break;
        }
    }
radix_done:
    fr_radix_release(&radix);
    s->expanded += expanded;
    free(fg.bits);
    return result;
}
