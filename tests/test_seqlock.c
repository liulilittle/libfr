/*
 * Seqlock consistency probe.
 *
 * Two writer threads repeatedly flip one whole grid row in a single
 * fr_grid_set_blocked_many call, which is one seqlock transaction. A reader
 * concurrently takes occupancy snapshots and checks that each snapshot is a
 * single consistent state: every 64-bit word of a snapshot must be either all
 * zero or all ones, because a writer only ever flips a whole row, and a row is
 * written word by word inside one transaction. A word with a mixed pattern
 * proves the snapshot mixed two writer states, which is exactly the failure the
 * seqlock exists to prevent.
 *
 * The grid is deliberately large (512 KiB of bitmap) so a snapshot copy takes
 * long enough to overlap write transactions; with a tiny grid the copy would
 * finish between two transactions and the probe would pass even without the
 * sequence check.
 *
 * The probe includes fr_fast.c to reach the file-local snapshot routine; the
 * library sources are linked without fr_fast.c to avoid duplicate symbols.
 */
#include "../include/fr.h"

#include "../src/fr_internal.h"

/* Include the implementation unit to reach static fr_fg_snapshot. */
#include "../src/fr_fast.c"

#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>

static fr_grid *g_grid;
static _Atomic int g_stop;
static _Atomic int g_writes;

static void *writer(void *p) {
    (void)p;
    int32_t w = fr_grid_width(g_grid);
    int32_t h = fr_grid_height(g_grid);
    int32_t *row = (int32_t *)malloc((size_t)w * 2u * sizeof(int32_t));
    if (!row) return NULL;
    for (int32_t x = 0; x < w; x++) row[x * 2] = x;
    unsigned v = 1;
    while (!atomic_load_explicit(&g_stop, memory_order_relaxed)) {
        int32_t y = (int32_t)(v % (unsigned)h);
        bool on = (v & 1u) != 0u;
        for (int32_t x = 0; x < w; x++) row[x * 2 + 1] = y;
        fr_grid_set_blocked_many(g_grid, row, (size_t)w, on);
        atomic_fetch_add_explicit(&g_writes, 1, memory_order_relaxed);
        v++;
    }
    free(row);
    return NULL;
}

int main(void) {
    enum { W = 4096, H = 512, SAMPLES = 24 };
    g_grid = fr_grid_create(W, H);
    if (!g_grid) return 1;
    atomic_store(&g_stop, 0);
    pthread_t th[2];
    for (int i = 0; i < 2; i++) pthread_create(&th[i], NULL, writer, NULL);

    /* Wait until both writers have completed at least one transaction. Without
     * this the reader can finish a small sample set before the writers have
     * even allocated their row buffers, and the probe would pass vacuously. */
    while (atomic_load_explicit(&g_writes, memory_order_relaxed) < 4) {
        /* yield */
    }

    int torn = 0;
    int samples = 0;
    for (int i = 0; i < SAMPLES; i++) {
        fr_fg fg;
        if (fr_fg_snapshot(g_grid, &fg) != FR_OK) return 1;
        /* The last word of a row holds no padding bits because W is a
         * multiple of 64, so every word must be uniform. */
        for (size_t wi = 0; wi < (size_t)fg.words * (size_t)fg.h; wi++) {
            uint64_t word = fg.bits[wi];
            if (word != 0u && word != UINT64_MAX) {
                torn++;
                break;
            }
        }
        free(fg.bits);
        samples++;
    }
    atomic_store(&g_stop, 1);
    for (int i = 0; i < 2; i++) pthread_join(th[i], NULL);
    fr_grid_destroy(g_grid);
    printf("%s: %d samples, %d torn snapshots\n", torn == 0 ? "PASS" : "FAIL", samples, torn);
    return torn == 0 ? 0 : 1;
}
