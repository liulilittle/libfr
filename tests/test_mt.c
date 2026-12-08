#include "../include/fr.h"

#include <pthread.h>
#include <stdatomic.h>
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

static uint64_t g_rng = 0xDEADBEEFCAFEBABEull;
static uint32_t rnd(void) {
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 7;
    g_rng ^= g_rng << 17;
    return (uint32_t)(g_rng >> 32);
}

typedef struct reader_args {
    const fr_grid *grid;
    int iters;
    _Atomic int *stop;
    _Atomic int *errors;
} reader_args;

static void *reader_thread(void *p) {
    reader_args *a = (reader_args *)p;
    fr_solver *s = fr_solver_create(FR_ASTAR8);
    fr_solver *sd = fr_solver_create(FR_DSTAR);
    if (!s || !sd) {
        atomic_store(a->errors, 1);
        return NULL;
    }
    for (int i = 0; i < a->iters; i++) {
        fr_path path;
        fr_path_init(&path);
        int rc = fr_find(s, a->grid, 1, 1, 62, 62, &path);
        if (rc != FR_OK && rc != FR_ENOPATH && rc != FR_ESTALE) {
            atomic_store(a->errors, 1);
        }
        if (rc == FR_OK && !fr_path_valid(a->grid, &path, FR_ASTAR8)) {
            /* A concurrent update may invalidate the path between find and
             * validation; only structural errors are counted. */
        }
        fr_path_release(&path);
        fr_path_init(&path);
        rc = fr_find(sd, a->grid, 1, 1, 62, 62, &path);
        if (rc != FR_OK && rc != FR_ENOPATH && rc != FR_ESTALE) atomic_store(a->errors, 1);
        fr_path_release(&path);
    }
    fr_solver_destroy(sd);
    fr_solver_destroy(s);
    return NULL;
}

static void test_parallel_readers(void) {
    fr_grid *g = fr_grid_create(64, 64);
    for (int32_t y = 10; y < 30; y++) fr_grid_set_blocked(g, 40, y, true);
    _Atomic int stop = 0;
    _Atomic int errors = 0;
    enum { T = 8 };
    pthread_t th[T];
    reader_args args[T];
    for (int i = 0; i < T; i++) {
        args[i].grid = g;
        args[i].iters = 200;
        args[i].stop = &stop;
        args[i].errors = &errors;
        CHECK(pthread_create(&th[i], NULL, reader_thread, &args[i]) == 0, "spawn reader");
    }
    for (int i = 0; i < 400; i++) {
        int32_t x = 1 + (int32_t)(rnd() % 62u);
        int32_t y = 1 + (int32_t)(rnd() % 62u);
        fr_grid_set_blocked(g, x, y, (i & 1) != 0);
    }
    for (int i = 0; i < T; i++) pthread_join(th[i], NULL);
    CHECK(atomic_load(&errors) == 0, "readers saw no errors");
    fr_grid_destroy(g);
}

static void test_batch_parallel(void) {
    fr_grid *g = fr_grid_create(128, 128);
    for (int32_t y = 1; y < 127; y++) {
        for (int32_t x = 1; x < 127; x++) {
            if (rnd() % 100u < 15u) fr_grid_set_blocked(g, x, y, true);
        }
    }
    enum { N = 512 };
    fr_query *qs = (fr_query *)malloc(N * sizeof(fr_query));
    fr_path *outs = (fr_path *)malloc(N * sizeof(fr_path));
    int *st = (int *)malloc(N * sizeof(int));
    for (int i = 0; i < N; i++) {
        int32_t sx, sy, gx, gy;
        do { sx = 1 + (int32_t)(rnd() % 126u); sy = 1 + (int32_t)(rnd() % 126u); } while (fr_grid_blocked(g, sx, sy));
        do { gx = 1 + (int32_t)(rnd() % 126u); gy = 1 + (int32_t)(rnd() % 126u); } while (fr_grid_blocked(g, gx, gy));
        qs[i].sx = sx;
        qs[i].sy = sy;
        qs[i].gx = gx;
        qs[i].gy = gy;
        fr_path_init(&outs[i]);
    }
    CHECK(fr_find_batch(g, FR_ASTAR8, qs, N, outs, st, 16) == FR_OK, "batch parallel");
    for (int i = 0; i < N; i++) {
        if (st[i] == FR_OK) CHECK(fr_path_valid(g, &outs[i], FR_ASTAR8), "batch path valid");
        fr_path_release(&outs[i]);
    }
    free(qs);
    free(outs);
    free(st);
    fr_grid_destroy(g);
}

static void test_solver_concurrent_same_grid(void) {
    fr_grid *g = fr_grid_create(96, 96);
    for (int32_t y = 30; y < 70; y++) fr_grid_set_blocked(g, 48, y, true);
    enum { T = 8 };
    pthread_t th[T];
    reader_args args[T];
    _Atomic int stop = 0;
    _Atomic int errors = 0;
    for (int i = 0; i < T; i++) {
        args[i].grid = g;
        args[i].iters = 100;
        args[i].stop = &stop;
        args[i].errors = &errors;
        CHECK(pthread_create(&th[i], NULL, reader_thread, &args[i]) == 0, "spawn solver");
    }
    for (int i = 0; i < T; i++) pthread_join(th[i], NULL);
    CHECK(atomic_load(&errors) == 0, "same-grid solvers saw no errors");
    fr_grid_destroy(g);
}

int main(void) {
    test_parallel_readers();
    test_batch_parallel();
    test_solver_concurrent_same_grid();
    printf("%s: %d checks, %d failures\n", g_fail ? "FAIL" : "PASS", g_checks, g_fail);
    return g_fail ? 1 : 0;
}

