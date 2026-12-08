#include "../include/fr.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_fail = 0;
static int g_checks = 0;

#define CHECK(cond, msg)                                                                  \
    do {                                                                                  \
        g_checks++;                                                                       \
        if (!(cond)) {                                                                    \
            printf("FAIL: %s (line %d)\n", msg, __LINE__);                                \
            g_fail++;                                                                     \
        }                                                                                 \
    } while (0)

static uint64_t g_rng = 0x9E3779B97F4A7C15ull;

static uint32_t rnd(void) {
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 7;
    g_rng ^= g_rng << 17;
    return (uint32_t)(g_rng >> 32);
}

/*
 * Independent reference: Dijkstra over the same 8-connected, no-corner-cutting
 * movement model the optimal algorithms use. Deliberately simple (linear scan
 * of the heap is avoided; a binary heap is used, but nothing is shared with the
 * library) so that it can serve as an oracle.
 */
static double ref_dijkstra(const fr_grid *g, int32_t sx, int32_t sy, int32_t gx, int32_t gy) {
    int32_t w = fr_grid_width(g);
    int32_t h = fr_grid_height(g);
    size_t n = (size_t)w * (size_t)h;
    double *dist = (double *)malloc(n * sizeof(double));
    int32_t *pos = (int32_t *)malloc(n * sizeof(int32_t));
    int32_t *heap = (int32_t *)malloc(n * sizeof(int32_t));
    if (!dist || !pos || !heap) {
        free(dist);
        free(pos);
        free(heap);
        return -1.0;
    }
    for (size_t i = 0; i < n; i++) {
        dist[i] = INFINITY;
        pos[i] = -1;
    }
    size_t hn = 0;
    int32_t sid = sy * w + sx;
    int32_t gid = gy * w + gx;
    dist[sid] = 0.0;
    heap[hn] = sid;
    pos[sid] = 0;
    hn++;
    while (hn) {
        int32_t u = heap[0];
        double d = dist[u];
        hn--;
        pos[u] = -2;
        if (hn) {
            heap[0] = heap[hn];
            pos[heap[0]] = 0;
            size_t i = 0;
            for (;;) {
                size_t l = i * 2u + 1u, r = l + 1u, m = i;
                if (l < hn && dist[heap[l]] < dist[heap[m]]) m = l;
                if (r < hn && dist[heap[r]] < dist[heap[m]]) m = r;
                if (m == i) break;
                int32_t tv = heap[i];
                heap[i] = heap[m];
                heap[m] = tv;
                pos[heap[i]] = (int32_t)i;
                pos[heap[m]] = (int32_t)m;
                i = m;
            }
        }
        if (u == gid) {
            free(dist);
            free(pos);
            free(heap);
            return d;
        }
        int32_t ux = u % w;
        int32_t uy = u / w;
        for (int dy = -1; dy <= 1; dy++) {
            for (int dx = -1; dx <= 1; dx++) {
                if (!dx && !dy) continue;
                int32_t nx = ux + dx;
                int32_t ny = uy + dy;
                if (!fr_grid_in_bounds(g, nx, ny)) continue;
                if (fr_grid_blocked(g, nx, ny) != 0) continue;
                if (dx && dy) {
                    if (!fr_grid_in_bounds(g, ux + dx, uy)) continue;
                    if (!fr_grid_in_bounds(g, ux, uy + dy)) continue;
                    if (fr_grid_blocked(g, ux + dx, uy) != 0) continue;
                    if (fr_grid_blocked(g, ux, uy + dy) != 0) continue;
                }
                int32_t v = ny * w + nx;
                if (pos[v] == -2) continue;
                double nd = d + ((dx && dy) ? sqrt(2.0) : 1.0);
                if (!(nd < dist[v])) continue;
                dist[v] = nd;
                size_t i;
                if (pos[v] < 0) {
                    i = hn++;
                    heap[i] = v;
                } else {
                    i = (size_t)pos[v];
                }
                pos[v] = (int32_t)i;
                while (i > 0) {
                    size_t p = (i - 1u) / 2u;
                    if (!(dist[heap[i]] < dist[heap[p]])) break;
                    int32_t tv = heap[i];
                    heap[i] = heap[p];
                    heap[p] = tv;
                    pos[heap[i]] = (int32_t)i;
                    pos[heap[p]] = (int32_t)p;
                    i = p;
                }
            }
        }
    }
    free(dist);
    free(pos);
    free(heap);
    return INFINITY;
}

static void fill_random_obstacles(fr_grid *g, int pct) {
    int32_t w = fr_grid_width(g);
    int32_t h = fr_grid_height(g);
    for (int32_t y = 1; y < h - 1; y++) {
        for (int32_t x = 1; x < w - 1; x++) {
            if ((int)(rnd() % 100u) < pct) fr_grid_set_blocked(g, x, y, true);
        }
    }
}

static void pick_free(const fr_grid *g, int32_t *x, int32_t *y) {
    int32_t w = fr_grid_width(g);
    int32_t h = fr_grid_height(g);
    for (;;) {
        int32_t cx = (int32_t)(rnd() % (uint32_t)w);
        int32_t cy = (int32_t)(rnd() % (uint32_t)h);
        if (fr_grid_blocked(g, cx, cy) == 0) {
            *x = cx;
            *y = cy;
            return;
        }
    }
}

static void test_basic(void) {
    fr_grid *g = fr_grid_create(16, 16);
    fr_solver *s = fr_solver_create(FR_ASTAR8);
    fr_path p;
    fr_path_init(&p);
    CHECK(g && s, "create");
    CHECK(fr_find(s, g, 0, 0, 15, 15, &p) == FR_OK, "open grid path");
    CHECK(p.count == 16, "open grid diagonal count");
    CHECK(fabs(p.cost - 15.0 * sqrt(2.0)) < 1e-9, "open grid cost");
    CHECK(fr_path_valid(g, &p, FR_ASTAR8), "open grid valid");
    fr_path_release(&p);

    fr_grid_clear(g, true);
    CHECK(fr_find(s, g, 0, 0, 15, 15, &p) == FR_ENOPATH, "full block no path");
    fr_grid_clear(g, false);

    for (int32_t y = 0; y < 16; y++) {
        if (y == 7) continue;
        fr_grid_set_blocked(g, 8, y, true);
    }
    double ref = ref_dijkstra(g, 0, 0, 15, 15);
    const fr_algo optimal[] = {FR_DIJKSTRA, FR_ASTAR8, FR_BIDIR, FR_JPS, FR_THETA, FR_BSTAR};
    for (size_t i = 0; i < sizeof(optimal) / sizeof(optimal[0]); i++) {
        fr_solver_set_algo(s, optimal[i]);
        int rc = fr_find(s, g, 0, 0, 15, 15, &p);
        CHECK(rc == FR_OK, fr_algo_name(optimal[i]));
        CHECK(fr_path_valid(g, &p, optimal[i]), "wall path valid");
        if (optimal[i] == FR_THETA) {
            CHECK(p.cost <= ref + 1e-6, "theta no longer than grid optimum");
        } else {
            if (!(fabs(p.cost - ref) < 1e-6)) {
                printf("  wall algo=%s got=%.9f ref=%.9f\n", fr_algo_name(optimal[i]), p.cost, ref);
            }
            CHECK(fabs(p.cost - ref) < 1e-6, "wall cost optimal");
        }
        fr_path_release(&p);
    }
    const fr_algo rest[] = {FR_ASTAR16, FR_BFS, FR_DFS, FR_GREEDY, FR_CSTAR, FR_DSTAR};
    for (size_t i = 0; i < sizeof(rest) / sizeof(rest[0]); i++) {
        fr_solver_set_algo(s, rest[i]);
        int rc = fr_find(s, g, 0, 0, 15, 15, &p);
        CHECK(rc == FR_OK, fr_algo_name(rest[i]));
        fr_path_release(&p);
    }
    fr_solver_destroy(s);
    fr_grid_destroy(g);
}

static void test_edges(void) {
    fr_grid *g = fr_grid_create(1, 1);
    fr_solver *s = fr_solver_create(FR_ASTAR8);
    fr_path p;
    fr_path_init(&p);
    CHECK(fr_find(s, g, 0, 0, 0, 0, &p) == FR_OK, "single cell");
    CHECK(p.count == 1, "single cell count");
    CHECK(p.cost == 0.0, "single cell cost");
    fr_path_release(&p);
    CHECK(fr_find(s, g, 0, 0, 1, 0, &p) == FR_EINVAL, "out of bounds query");
    fr_grid_destroy(g);

    g = fr_grid_create(2, 1);
    CHECK(fr_find(s, g, 0, 0, 1, 0, &p) == FR_OK, "2x1");
    CHECK(p.count == 2, "2x1 count");
    CHECK(p.cost == 1.0, "2x1 cost");
    fr_path_release(&p);
    fr_grid_set_blocked(g, 1, 0, true);
    CHECK(fr_find(s, g, 0, 0, 1, 0, &p) == FR_ENOPATH, "blocked goal");
    fr_path_release(&p);
    fr_grid_destroy(g);

    g = fr_grid_create(3, 3);
    for (int32_t y = 0; y < 3; y++) fr_grid_set_blocked(g, 2, y, true);
    CHECK(fr_find(s, g, 0, 0, 2, 2, &p) == FR_ENOPATH, "sealed column");
    fr_path_release(&p);
    CHECK(fr_grid_blocked(g, 2, 2) == 1, "blocked read");
    CHECK(fr_grid_blocked(g, 9, 9) == FR_EINVAL, "blocked out of bounds");
    fr_grid_destroy(g);
    fr_solver_destroy(s);
}

static void test_optimal_random(void) {
    const fr_algo optimal[] = {FR_DIJKSTRA, FR_ASTAR8, FR_BIDIR, FR_JPS, FR_BSTAR};
    for (int trial = 0; trial < 60; trial++) {
        int32_t w = 20 + (int32_t)(rnd() % 50u);
        int32_t h = 20 + (int32_t)(rnd() % 50u);
        fr_grid *g = fr_grid_create(w, h);
        if (!g) {
            CHECK(0, "grid create");
            return;
        }
        fill_random_obstacles(g, 10 + (int)(rnd() % 30u));
        int32_t sx, sy, gx, gy;
        pick_free(g, &sx, &sy);
        pick_free(g, &gx, &gy);
        double ref = ref_dijkstra(g, sx, sy, gx, gy);
        for (size_t ai = 0; ai < sizeof(optimal) / sizeof(optimal[0]); ai++) {
            fr_solver *s = fr_solver_create(optimal[ai]);
            fr_path p;
            fr_path_init(&p);
            int rc = fr_find(s, g, sx, sy, gx, gy, &p);
            if (ref == INFINITY) {
                if (rc != FR_ENOPATH) printf("  algo=%s expected no path got %d\n", fr_algo_name(optimal[ai]), rc);
                CHECK(rc == FR_ENOPATH, "unreachable matches");
            } else {
                if (rc != FR_OK) printf("  algo=%s rc=%d trial=%d s=(%d,%d) g=(%d,%d)\n", fr_algo_name(optimal[ai]), rc, trial, (int)sx, (int)sy, (int)gx, (int)gy);
                CHECK(rc == FR_OK, fr_algo_name(optimal[ai]));
                if (rc == FR_OK) {
                    CHECK(fr_path_valid(g, &p, optimal[ai]), "path valid");
                    if (!(fabs(p.cost - ref) < 1e-6)) {
                        printf("  algo=%s got=%.9f ref=%.9f trial=%d\n", fr_algo_name(optimal[ai]), p.cost, ref, trial);
                    }
                    CHECK(fabs(p.cost - ref) < 1e-6, "cost optimal");
                }
            }
            fr_path_release(&p);
            fr_solver_destroy(s);
        }
        fr_grid_destroy(g);
    }
}

static void test_heuristic_random(void) {
    const fr_algo heuristic[] = {FR_THETA, FR_ASTAR16, FR_BFS, FR_DFS, FR_GREEDY};
    for (int trial = 0; trial < 40; trial++) {
        int32_t w = 20 + (int32_t)(rnd() % 40u);
        int32_t h = 20 + (int32_t)(rnd() % 40u);
        fr_grid *g = fr_grid_create(w, h);
        fill_random_obstacles(g, 10 + (int)(rnd() % 25u));
        int32_t sx, sy, gx, gy;
        pick_free(g, &sx, &sy);
        pick_free(g, &gx, &gy);
        double ref = ref_dijkstra(g, sx, sy, gx, gy);
        for (size_t ai = 0; ai < sizeof(heuristic) / sizeof(heuristic[0]); ai++) {
            fr_algo algo = heuristic[ai];
            fr_solver *s = fr_solver_create(algo);
            fr_path p;
            fr_path_init(&p);
            int rc = fr_find(s, g, sx, sy, gx, gy, &p);
            if (ref == INFINITY) {
                if (algo == FR_ASTAR16) {
                    /* Knight moves can cross barriers the 8-connected oracle cannot. */
                    if (rc == FR_OK) CHECK(fr_path_valid(g, &p, FR_ASTAR16), "astar16 path valid");
                } else {
                    if (rc != FR_ENOPATH) printf("  nopath algo=%s rc=%d trial=%d\\n", fr_algo_name(algo), rc, trial);
                    CHECK(rc == FR_ENOPATH, "heuristic no path agrees");
                }
            } else {
                CHECK(rc == FR_OK, fr_algo_name(algo));
                if (rc == FR_OK) {
                    int vok = (algo == FR_THETA) ? fr_path_valid(g, &p, FR_THETA)
                             : (algo == FR_ASTAR16 ? fr_path_valid(g, &p, FR_ASTAR16) : fr_path_valid(g, &p, FR_ASTAR8));
                    if (!vok) printf("  invalid algo=%s count=%zu trial=%d\\n", fr_algo_name(algo), p.count, trial);
                    CHECK(vok, "heuristic path valid");
                    if (algo == FR_THETA) {
                        CHECK(p.cost <= ref + 1e-6, "theta bounded by grid optimum");
                    }
                }
            }
            fr_path_release(&p);
            fr_solver_destroy(s);
        }
        fr_grid_destroy(g);
    }
}

static void test_dynamic(void) {
    fr_grid *g = fr_grid_create(64, 64);
    fr_solver *s = fr_solver_create(FR_DSTAR);
    fr_path p;
    fr_path_init(&p);
    int32_t sx = 2, sy = 2, gx = 61, gy = 61;
    CHECK(fr_find(s, g, sx, sy, gx, gy, &p) == FR_OK, "dstar initial");
    CHECK(fr_path_valid(g, &p, FR_ASTAR8), "dstar initial valid");
    fr_path_release(&p);
    for (int32_t y = 0; y < 40; y++) fr_grid_set_blocked(g, 40, y, true);
    int rc = fr_find(s, g, sx, sy, gx, gy, &p);
    CHECK(rc == FR_OK, "dstar after wall");
    CHECK(fr_path_valid(g, &p, FR_ASTAR8), "dstar after wall valid");
    CHECK(fabs(p.cost - ref_dijkstra(g, sx, sy, gx, gy)) < 1e-6, "dstar after wall optimal");
    fr_path_release(&p);
    fr_grid_set_blocked(g, 40, 50, true);
    rc = fr_find(s, g, sx, sy, gx, gy, &p);
    CHECK(rc == FR_OK, "dstar after gap close");
    CHECK(fr_path_valid(g, &p, FR_ASTAR8), "dstar after gap close valid");
    fr_path_release(&p);
    fr_grid_clear(g, true);
    CHECK(fr_find(s, g, sx, sy, gx, gy, &p) == FR_ENOPATH, "dstar sealed");
    fr_path_release(&p);
    fr_solver_destroy(s);
    fr_grid_destroy(g);
}

static void test_multi(void) {
    fr_grid *g = fr_grid_create(32, 32);
    fr_solver *s = fr_solver_create(FR_ASTAR8);
    fr_path p;
    fr_path_init(&p);
    const int32_t goals[] = {30, 30, 5, 5, 20, 2};
    size_t idx = 99;
    CHECK(fr_find_multi(s, g, 2, 2, goals, 3, &p, &idx) == FR_OK, "multi finds");
    CHECK(idx == 1, "multi picks nearest");
    fr_path_release(&p);
    fr_solver_destroy(s);
    fr_grid_destroy(g);
}

static void test_batch(void) {
    fr_grid *g = fr_grid_create(96, 96);
    fill_random_obstacles(g, 18);
    enum { N = 256 };
    fr_query qs[N];
    fr_path outs[N];
    int st[N];
    for (int i = 0; i < N; i++) {
        pick_free(g, &qs[i].sx, &qs[i].sy);
        pick_free(g, &qs[i].gx, &qs[i].gy);
        fr_path_init(&outs[i]);
        st[i] = 12345;
    }
    CHECK(fr_find_batch(g, FR_ASTAR8, qs, N, outs, st, 8) == FR_OK, "batch run");
    unsigned oks = 0;
    for (int i = 0; i < N; i++) {
        if (st[i] == FR_OK) {
            oks++;
            CHECK(fr_path_valid(g, &outs[i], FR_ASTAR8), "batch path valid");
            double ref = ref_dijkstra(g, qs[i].sx, qs[i].sy, qs[i].gx, qs[i].gy);
            if (isfinite(ref)) CHECK(fabs(outs[i].cost - ref) < 1e-6, "batch cost optimal");
        }
    }
    CHECK(oks > 0, "batch produced paths");
    for (int i = 0; i < N; i++) fr_path_release(&outs[i]);
    fr_grid_destroy(g);
}

static void test_los(void) {
    fr_grid *g = fr_grid_create(8, 8);
    fr_solver *s = fr_solver_create(FR_THETA);
    fr_path p;
    fr_path_init(&p);
    fr_grid_set_blocked(g, 4, 0, true);
    fr_grid_set_blocked(g, 4, 1, true);
    fr_grid_set_blocked(g, 4, 2, true);
    fr_grid_set_blocked(g, 4, 3, true);
    int rc = fr_find(s, g, 0, 0, 7, 7, &p);
    CHECK(rc == FR_OK, "theta blocked line");
    CHECK(fr_path_valid(g, &p, FR_THETA), "theta valid");
    fr_path_release(&p);
    fr_solver_destroy(s);
    fr_grid_destroy(g);
}

static void test_stability(void) {
    fr_grid *g = fr_grid_create(128, 128);
    fill_random_obstacles(g, 20);
    const fr_algo all[] = {FR_DIJKSTRA, FR_ASTAR8, FR_ASTAR16, FR_THETA, FR_JPS, FR_BFS,
                           FR_DFS, FR_GREEDY, FR_BIDIR, FR_CSTAR, FR_DSTAR};
    for (int32_t i = 0; i < 64; i++) {
        int32_t sx, sy, gx, gy;
        pick_free(g, &sx, &sy);
        pick_free(g, &gx, &gy);
        for (size_t ai = 0; ai < sizeof(all) / sizeof(all[0]); ai++) {
            fr_solver *s = fr_solver_create(all[ai]);
            fr_path p;
            fr_path_init(&p);
            int rc = fr_find(s, g, sx, sy, gx, gy, &p);
            CHECK(rc == FR_OK || rc == FR_ENOPATH || rc == FR_EINVAL, "repeat query terminates");
            fr_path_release(&p);
            fr_solver_destroy(s);
        }
    }
    fr_grid_destroy(g);
}

/*
 * B* agreement with the Dijkstra oracle on small random grids.
 *
 * The endpoint picker allows any free cell, including border cells, because
 * that is where the failure mode lives: a start on an edge has fewer legal
 * first moves, so several root arcs are empty from the start, and a goal can
 * pop while another arc still holds a cheaper live frontier. The earlier
 * implementation discarded such a goal and reported FR_ENOPATH.
 *
 * The loop is deterministic (fixed seed, fixed sizes) so a regression
 * reproduces exactly.
 */
static void test_bstar_oracle(void) {
    for (int trial = 0; trial < 300; trial++) {
        int32_t w = 24 + (int32_t)(rnd() % 24u);
        int32_t h = 24 + (int32_t)(rnd() % 24u);
        fr_grid *g = fr_grid_create(w, h);
        if (!g) {
            CHECK(0, "bstar oracle grid");
            return;
        }
        fill_random_obstacles(g, 10 + (int)(rnd() % 25u));
        int32_t sx, sy, gx, gy;
        pick_free(g, &sx, &sy);
        pick_free(g, &gx, &gy);
        double ref = ref_dijkstra(g, sx, sy, gx, gy);
        fr_solver *s = fr_solver_create(FR_BSTAR);
        fr_path p;
        fr_path_init(&p);
        int rc = fr_find(s, g, sx, sy, gx, gy, &p);
        if (ref == INFINITY) {
            CHECK(rc == FR_ENOPATH, "bstar unreachable matches");
        } else {
            if (rc != FR_OK) {
                printf("  bstar rc=%d trial=%d s=(%d,%d) g=(%d,%d) ref=%.4f\n", rc, trial, (int)sx,
                       (int)sy, (int)gx, (int)gy, ref);
            }
            CHECK(rc == FR_OK, "bstar reachable returns path");
            if (rc == FR_OK) {
                CHECK(fr_path_valid(g, &p, FR_BSTAR), "bstar path valid");
                CHECK(fabs(p.cost - ref) < 1e-6, "bstar cost optimal");
            }
        }
        fr_path_release(&p);
        fr_solver_destroy(s);
        fr_grid_destroy(g);
    }
}

int main(void) {
    test_basic();
    test_edges();
    test_optimal_random();
    test_heuristic_random();
    test_dynamic();
    test_multi();
    test_batch();
    test_los();
    test_stability();
    test_bstar_oracle();
    printf("%s: %d checks, %d failures\n", g_fail ? "FAIL" : "PASS", g_checks, g_fail);
    return g_fail ? 1 : 0;
}

