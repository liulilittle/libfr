#include "../include/fr.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * Benchmark driver. Every section prints Markdown tables so the output can be
 * pasted into documentation without editing.
 *
 * Each section seeds the generator explicitly. The generator is a plain
 * xorshift whose state is global, so a section that depended on the state left
 * by an earlier one would produce different numbers depending on which
 * sections were enabled. Seeding per section keeps every table reproducible in
 * isolation and comparable across builds.
 *
 * Endpoints are also validated for reachability before a measurement starts:
 * random obstacles occasionally wall the start in, which would report a
 * meaningless zero-cost failure for every algorithm in the table.
 */

/* One xorshift state, seeded per section. */
typedef struct fr_rng {
    uint64_t s;
} fr_rng;

static void rng_seed(fr_rng *r, uint64_t seed) { r->s = seed ? seed : 0x9E3779B97F4A7C15ull; }

static uint32_t rng_next(fr_rng *r) {
    r->s ^= r->s << 13;
    r->s ^= r->s >> 7;
    r->s ^= r->s << 17;
    return (uint32_t)(r->s >> 32);
}

/* Fills the interior with the given percentage of blocked cells. The border
 * row and column stay free so endpoints on the boundary remain usable. */
static void fill_maze(fr_grid *g, int pct, fr_rng *r) {
    int32_t w = fr_grid_width(g);
    int32_t h = fr_grid_height(g);
    for (int32_t y = 1; y < h - 1; y++) {
        for (int32_t x = 1; x < w - 1; x++) {
            if (rng_next(r) % 100u < (uint32_t)pct) fr_grid_set_blocked(g, x, y, true);
        }
    }
}

static void pick_free(const fr_grid *g, int32_t *x, int32_t *y, fr_rng *r) {
    int32_t w = fr_grid_width(g);
    int32_t h = fr_grid_height(g);
    for (;;) {
        int32_t cx = (int32_t)(rng_next(r) % (uint32_t)w);
        int32_t cy = (int32_t)(rng_next(r) % (uint32_t)h);
        if (fr_grid_blocked(g, cx, cy) == 0) {
            *x = cx;
            *y = cy;
            return;
        }
    }
}

/*
 * Draws an endpoint pair that Dijkstra can actually connect, by asking the
 * library itself. A pair that is unreachable would make the timed section
 * measure the failure path instead of the search, and would differ between
 * algorithms. The check runs before timing and is not part of any measurement.
 */
static int pick_connected(fr_solver *probe, fr_path *scratch, const fr_grid *g, int32_t *sx,
                          int32_t *sy, int32_t *gx, int32_t *gy, fr_rng *r) {
    int ok = 0;
    for (int attempt = 0; attempt < 32; attempt++) {
        pick_free(g, sx, sy, r);
        pick_free(g, gx, gy, r);
        if (fr_find(probe, g, *sx, *sy, *gx, *gy, scratch) == FR_OK) {
            ok = 1;
            break;
        }
    }
    fr_path_release(scratch);
    return ok;
}

/* Creates the shared reachability probe used by every section. */
static fr_solver *probe_create(void) { return fr_solver_create(FR_DIJKSTRA); }

static void bench_suite(const char *label, int32_t w, int32_t h, int obstacle_pct, int samples,
                        uint64_t seed) {
    fr_grid *grid = fr_grid_create(w, h);
    fr_rng r;
    rng_seed(&r, seed);
    fill_maze(grid, obstacle_pct, &r);

    /* Endpoints are drawn once per sample and reused by every algorithm, so
     * the cost column is comparable across rows. */
    int32_t *eps = (int32_t *)malloc((size_t)samples * 4u * sizeof(int32_t));
    if (!eps) {
        fr_grid_destroy(grid);
        return;
    }
    fr_solver *probe = probe_create();
    fr_path scratch;
    fr_path_init(&scratch);
    int usable = 0;
    for (int i = 0; i < samples; i++) {
        int32_t sx, sy, gx, gy;
        if (!pick_connected(probe, &scratch, grid, &sx, &sy, &gx, &gy, &r)) continue;
        eps[usable * 4 + 0] = sx;
        eps[usable * 4 + 1] = sy;
        eps[usable * 4 + 2] = gx;
        eps[usable * 4 + 3] = gy;
        usable++;
    }

    const fr_algo algos[] = {FR_DIJKSTRA, FR_ASTAR8, FR_ASTAR16, FR_THETA, FR_JPS,
                             FR_BIDIR, FR_BSTAR, FR_CSTAR, FR_GREEDY};
    printf("\n### %s  (%dx%d, %d%% obstacles, %d samples)\n", label, w, h, obstacle_pct, usable);
    printf("| algorithm | ok | avg ms | avg cost | avg expanded |\n");
    printf("|---|---|---|---|---|\n");
    for (size_t ai = 0; ai < sizeof(algos) / sizeof(algos[0]); ai++) {
        fr_solver *s = fr_solver_create(algos[ai]);
        if (!s) continue;
        double total_ms = 0.0;
        double total_cost = 0.0;
        uint64_t total_exp = 0;
        int ok = 0;
        fr_path p;
        fr_path_init(&p);
        for (int i = 0; i < usable; i++) {
            double t0 = fr_now_ms();
            int rc = fr_find(s, grid, eps[i * 4], eps[i * 4 + 1], eps[i * 4 + 2], eps[i * 4 + 3],
                             &p);
            double dt = fr_now_ms() - t0;
            if (rc == FR_OK) {
                ok++;
                total_ms += dt;
                total_cost += p.cost;
                total_exp += fr_solver_stats(s).expanded;
            }
            fr_path_release(&p);
        }
        printf("| %s | %d/%d | %.3f | %.3f | %llu |\n", fr_algo_name(algos[ai]), ok, usable,
               ok ? total_ms / ok : 0.0, ok ? total_cost / ok : 0.0,
               (unsigned long long)(ok ? total_exp / (uint64_t)ok : 0));
        fr_solver_destroy(s);
    }
    free(eps);
    fr_solver_destroy(probe);
    fr_grid_destroy(grid);
}

/*
 * D* Lite replanning. The first query builds the state; each later query
 * blocks one free cell on the current path and replans. Blocking a cell on the
 * path guarantees the change matters, unlike blocking a random cell.
 */
static void bench_dstar(int32_t size, int obstacle_pct, uint64_t seed, int steps) {
    fr_grid *g = fr_grid_create(size, size);
    fr_rng r;
    rng_seed(&r, seed);
    fill_maze(g, obstacle_pct, &r);
    fr_solver *s = fr_solver_create(FR_DSTAR);
    if (!s) {
        fr_grid_destroy(g);
        return;
    }
    fr_path p;
    fr_path_init(&p);
    int32_t sx, sy, gx, gy;
    fr_solver *probe = probe_create();
    fr_path scratch;
    fr_path_init(&scratch);
    int connected = pick_connected(probe, &scratch, g, &sx, &sy, &gx, &gy, &r);
    fr_solver_destroy(probe);
    if (!connected) {
        printf("\n### D* %dx%d %d%%: no connected endpoint pair found\n", size, size, obstacle_pct);
        fr_solver_destroy(s);
        fr_grid_destroy(g);
        return;
    }

    double t0 = fr_now_ms();
    int rc = fr_find(s, g, sx, sy, gx, gy, &p);
    double first = fr_now_ms() - t0;
    printf("\n### D* %dx%d %d%% (start %d,%d goal %d,%d)\n", size, size, obstacle_pct, (int)sx,
           (int)sy, (int)gx, (int)gy);
    printf("| phase | rc | ms | cost |\n|---|---|---|---|\n");
    printf("| first query | %d | %.3f | %.3f |\n", rc, first, rc == FR_OK ? p.cost : 0.0);
    if (rc != FR_OK) {
        fr_solver_destroy(s);
        fr_grid_destroy(g);
        fr_path_release(&p);
        return;
    }
    double total = 0.0;
    int ok = 1;
    int blocked = 0;
    for (int i = 0; i < steps; i++) {
        /* Block a cell that lies strictly inside the current path, preferring
         * one near the middle so the change invalidates part of the route. */
        if (p.count < 5) break;
        size_t idx = p.count / 2u + (size_t)(rng_next(&r) % (uint32_t)(p.count / 2u));
        if (idx >= p.count - 1u) idx = p.count - 2u;
        int32_t bx = p.pts[idx * 2];
        int32_t by = p.pts[idx * 2 + 1];
        fr_grid_set_blocked(g, bx, by, true);
        blocked++;
        t0 = fr_now_ms();
        rc = fr_find(s, g, sx, sy, gx, gy, &p);
        total += fr_now_ms() - t0;
        if (rc != FR_OK) ok = 0;
    }
    printf("| %d replans (%d cells blocked) | %s | %.3f | %.3f |\n", blocked, blocked,
           ok ? "ok" : "failed", blocked ? total / blocked : 0.0, ok ? p.cost : 0.0);
    printf("\nreplan avg %.3f ms, all queries ok: %d\n", blocked ? total / blocked : 0.0, ok);
    fr_path_release(&p);
    fr_solver_destroy(s);
    fr_grid_destroy(g);
}

/* Batch throughput: one grid, many queries, varying thread count. */
static void bench_batch(void) {
    fr_grid *g = fr_grid_create(1024, 1024);
    fr_rng r;
    rng_seed(&r, 0xB7E151628AED2A6Bull);
    fill_maze(g, 20, &r);
    enum { N = 20000 };
    fr_query *qs = (fr_query *)malloc(N * sizeof(fr_query));
    fr_path *paths = (fr_path *)malloc(N * sizeof(fr_path));
    int *st = (int *)malloc(N * sizeof(int));
    if (!qs || !paths || !st) {
        free(qs);
        free(paths);
        free(st);
        fr_grid_destroy(g);
        return;
    }
    /* No reachability probe here: a Dijkstra check per query would dominate the
     * measurement (thousands of full-grid searches). Batch rows measure
     * throughput, so connectivity of individual queries is irrelevant. */
    int n = 0;
    for (int i = 0; i < N; i++) {
        pick_free(g, &qs[n].sx, &qs[n].sy, &r);
        pick_free(g, &qs[n].gx, &qs[n].gy, &r);
        fr_path_init(&paths[n]);
        n++;
    }
    printf("\n### batch 1024x1024 20%%, %d queries, A*8 (throughput only)\n", n);
    printf("| threads | total ms | q/s |\n|---|---|---|\n");
    for (unsigned th = 1; th <= 16; th *= 2) {
        double t0 = fr_now_ms();
        fr_find_batch(g, FR_ASTAR8, qs, (size_t)n, paths, st, th);
        double dt = fr_now_ms() - t0;
        printf("| %u | %.1f | %.0f |\n", th, dt, dt > 0 ? (double)n * 1000.0 / dt : 0.0);
        for (int i = 0; i < n; i++) {
            fr_path_release(&paths[i]);
            fr_path_init(&paths[i]);
        }
    }
    for (int i = 0; i < n; i++) fr_path_release(&paths[i]);
    free(qs);
    free(paths);
    free(st);
    fr_grid_destroy(g);
}

int main(void) {
    printf("# libfr benchmark\n");
    printf("\nhardware threads: %u\n", fr_cpu_count());
    bench_suite("512", 512, 512, 22, 200, 0x243F6A8885A308D3ull);
    bench_suite("1024", 1024, 1024, 20, 60, 0x13198A2E03707344ull);
    bench_suite("2048", 2048, 2048, 18, 12, 0xA4093822299F31D0ull);
    bench_dstar(1024, 20, 0x082EFA98EC4E6C89ull, 40);
    bench_dstar(2048, 18, 0x452821E638D01377ull, 20);
    bench_batch();
    return 0;
}



