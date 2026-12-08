#include "fr_internal.h"

#include <stdio.h>

#if defined(_WIN32)
#include <windows.h>
#else
#include <sched.h>
#endif

/* Eight-way directions with Euclidean step costs. */
const fr_dir fr_dirs8[8] = {
    {1, 0, FR_KIND_ORTHO, 1.0},
    {-1, 0, FR_KIND_ORTHO, 1.0},
    {0, 1, FR_KIND_ORTHO, 1.0},
    {0, -1, FR_KIND_ORTHO, 1.0},
    {1, 1, FR_KIND_DIAG, FR_SQRT2},
    {1, -1, FR_KIND_DIAG, FR_SQRT2},
    {-1, 1, FR_KIND_DIAG, FR_SQRT2},
    {-1, -1, FR_KIND_DIAG, FR_SQRT2}};

/* Sixteen-way directions: orthogonal, diagonal and knight steps. */
const fr_dir fr_dirs16[16] = {
    {1, 0, FR_KIND_ORTHO, 1.0},
    {-1, 0, FR_KIND_ORTHO, 1.0},
    {0, 1, FR_KIND_ORTHO, 1.0},
    {0, -1, FR_KIND_ORTHO, 1.0},
    {1, 1, FR_KIND_DIAG, FR_SQRT2},
    {1, -1, FR_KIND_DIAG, FR_SQRT2},
    {-1, 1, FR_KIND_DIAG, FR_SQRT2},
    {-1, -1, FR_KIND_DIAG, FR_SQRT2},
    {1, 2, FR_KIND_KNIGHT, FR_SQRT5},
    {1, -2, FR_KIND_KNIGHT, FR_SQRT5},
    {-1, 2, FR_KIND_KNIGHT, FR_SQRT5},
    {-1, -2, FR_KIND_KNIGHT, FR_SQRT5},
    {2, 1, FR_KIND_KNIGHT, FR_SQRT5},
    {2, -1, FR_KIND_KNIGHT, FR_SQRT5},
    {-2, 1, FR_KIND_KNIGHT, FR_SQRT5},
    {-2, -1, FR_KIND_KNIGHT, FR_SQRT5}};

/* Version string. */
const char *fr_version(void) { return "libfr 1.0.0"; }

/* Stable algorithm name for diagnostics and benchmarks. */
const char *fr_algo_name(fr_algo algo) {
    switch (algo) {
    case FR_DIJKSTRA: return "dijkstra";
    case FR_ASTAR8: return "astar8";
    case FR_ASTAR16: return "astar16";
    case FR_THETA: return "theta";
    case FR_JPS: return "jps";
    case FR_BFS: return "bfs";
    case FR_DFS: return "dfs";
    case FR_GREEDY: return "greedy";
    case FR_BIDIR: return "bidir";
    case FR_BSTAR: return "bstar";
    case FR_CSTAR: return "cstar";
    case FR_DSTAR: return "dstar";
    default: return "unknown";
    }
}

/* Human-readable text for a status code. */
const char *fr_status_text(int status) {
    switch (status) {
    case FR_OK: return "ok";
    case FR_ENOPATH: return "no path";
    case FR_ESTALE: return "stale";
    case FR_EBUSY: return "busy";
    case FR_EINVAL: return "invalid argument";
    case FR_ENOMEM: return "out of memory";
    default: return "unknown status";
    }
}

/* Overflow-checked multiply, returns 1 on overflow. */
static int fr_mul_overflow_u64(uint64_t a, uint64_t b, uint64_t *out) {
    if (a != 0u && b > UINT64_MAX / a) return 1;
    *out = a * b;
    return 0;
}

/*
 * Allocates the bitmap and the header. The bitmap is one bit per cell packed
 * into 64-bit words with a whole-word row stride, so the size is
 * ceil(width / 64) * height words. Sizes that would overflow the element
 * count or exceed INT32_MAX cells are rejected before any allocation.
 */
fr_grid *fr_grid_create(int32_t width, int32_t height) {
    if (width <= 0 || height <= 0) return NULL;
    uint64_t cells = 0;
    if (fr_mul_overflow_u64((uint64_t)width, (uint64_t)height, &cells)) return NULL;
    if (cells > (uint64_t)INT32_MAX) return NULL;
    int64_t words64 = ((int64_t)width + 63) / 64;
    uint64_t words_total = 0;
    if (fr_mul_overflow_u64((uint64_t)words64, (uint64_t)height, &words_total)) return NULL;
    if (words_total > (uint64_t)(SIZE_MAX / sizeof(uint64_t))) return NULL;
    fr_grid *g = (fr_grid *)calloc(1, sizeof(fr_grid));
    if (!g) return NULL;
    g->bits = (_Atomic uint64_t *)calloc((size_t)words_total, sizeof(uint64_t));
    if (!g->bits) {
        free(g);
        return NULL;
    }
    g->w = width;
    g->h = height;
    g->words = (int32_t)words64;
    g->cells = cells;
    g->lock = 0;
    g->head = 0;
    g->version = 0;
    return g;
}

/* Releases the bitmap and the header. */
void fr_grid_destroy(fr_grid *grid) {
    if (!grid) return;
    free((void *)grid->bits);
    free(grid);
}

int32_t fr_grid_width(const fr_grid *grid) { return grid ? grid->w : 0; }
int32_t fr_grid_height(const fr_grid *grid) { return grid ? grid->h : 0; }
size_t fr_grid_cells(const fr_grid *grid) { return grid ? (size_t)grid->cells : 0; }
uint64_t fr_grid_version(const fr_grid *grid) {
    return grid ? atomic_load_explicit(&grid->version, memory_order_acquire) : 0;
}

bool fr_grid_in_bounds(const fr_grid *grid, int32_t x, int32_t y) {
    return grid && fr_in_bounds(grid, x, y);
}

int fr_grid_blocked(const fr_grid *grid, int32_t x, int32_t y) {
    if (!grid || !fr_in_bounds(grid, x, y)) return FR_EINVAL;
    return fr_blocked_raw(grid, x, y) ? 1 : 0;
}

/*
 * Writer lock. Writes are rare compared with reads, so a single atomic flag
 * with compare-and-swap and a yield is enough; readers never touch it.
 */
static void fr_grid_lock(fr_grid *g) {
    for (;;) {
        int expected = 0;
        if (atomic_compare_exchange_weak_explicit(&g->lock, &expected, 1, memory_order_acquire,
                                                  memory_order_relaxed)) {
            return;
        }
#if defined(_WIN32)
        SwitchToThread();
#else
        sched_yield();
#endif
    }
}

/* Releases the writer lock. */
static void fr_grid_unlock(fr_grid *g) {
    atomic_store_explicit(&g->lock, 0, memory_order_release);
}
/*
 * Seqlock protocol for the bitmap.
 *
 * Writers are already serialised by the writer lock, so at most one of them
 * can hold the sequence at a time. A writer makes seq odd before touching the
 * bitmap and even again after, which gives a reader a way to detect a write in
 * progress, or one that completed while the reader was copying.
 *
 * The bitmap words are atomic because a reader may load a word while a writer
 * stores it; a plain load racing with a plain store would be a data race. The
 * sequence is what makes the copy consistent: a reader that observes the same
 * even sequence before and after the copy knows it read one coherent state.
 *
 * version stays a separate monotonic change counter for the search retry path;
 * it is not part of the seqlock.
 */
static void fr_seq_begin(fr_grid *g) {
    atomic_fetch_add_explicit(&g->seq, 1u, memory_order_acq_rel);
}

static void fr_seq_end(fr_grid *g) {
    atomic_fetch_add_explicit(&g->seq, 1u, memory_order_release);
}

/*
 * Appends one entry to the change ring. The ring is fixed size; D* Lite
 * detects overflow by comparing the head counter with its last consumed
 * position and rebuilds when the window is too large.
 */
static void fr_log_set(fr_grid *g, uint32_t cell) {
    uint64_t head = atomic_load_explicit(&g->head, memory_order_relaxed);
    atomic_store_explicit(&g->log[(uint32_t)head & (FR_CHANGE_CAP - 1u)], cell,
                          memory_order_relaxed);
    atomic_store_explicit(&g->head, head + 1u, memory_order_release);
}

/* Sets or clears one bit with a relaxed read-modify-write. */
static int fr_grid_store(fr_grid *g, int32_t x, int32_t y, bool blocked) {
    if (!fr_in_bounds(g, x, y)) return FR_EINVAL;
    size_t wi = (size_t)y * (size_t)g->words + ((size_t)x >> 6);
    uint64_t bit = (uint64_t)1 << ((uint32_t)x & 63u);
    if (blocked) {
        atomic_fetch_or_explicit(&g->bits[wi], bit, memory_order_relaxed);
    } else {
        atomic_fetch_and_explicit(&g->bits[wi], ~bit, memory_order_relaxed);
    }
    return FR_OK;
}

/*
 * Sets one cell. The lock serialises writers so the log order matches the
 * bitmap order; the version bump happens under the lock so a reader that
 * observes the new version also observes the new bitmap.
 */
int fr_grid_set_blocked(fr_grid *g, int32_t x, int32_t y, bool blocked) {
    if (!g) return FR_EINVAL;
    if (!fr_in_bounds(g, x, y)) return FR_EINVAL;
    fr_grid_lock(g);
    fr_seq_begin(g);
    bool was = fr_blocked_raw(g, x, y);
    if (was != blocked) {
        fr_grid_store(g, x, y, blocked);
        uint32_t cell = (uint32_t)(y * g->w + x);
        fr_log_set(g, cell | ((uint32_t)blocked << 31));
        atomic_fetch_add_explicit(&g->version, 1u, memory_order_release);
    }
    fr_seq_end(g);
    fr_grid_unlock(g);
    return FR_OK;
}

/*
 * Validates every coordinate first, then applies all changes under one lock.
 * No cell changes if any coordinate is out of bounds.
 */
int fr_grid_set_blocked_many(fr_grid *g, const int32_t *xy, size_t count, bool blocked) {
    if (!g || (!xy && count)) return FR_EINVAL;
    for (size_t i = 0; i < count; i++) {
        if (!fr_in_bounds(g, xy[i * 2], xy[i * 2 + 1])) return FR_EINVAL;
    }
    fr_grid_lock(g);
    fr_seq_begin(g);
    uint64_t changed = 0;
    for (size_t i = 0; i < count; i++) {
        int32_t x = xy[i * 2];
        int32_t y = xy[i * 2 + 1];
        bool was = fr_blocked_raw(g, x, y);
        if (was == blocked) continue;
        fr_grid_store(g, x, y, blocked);
        uint32_t cell = (uint32_t)(y * g->w + x);
        fr_log_set(g, cell | ((uint32_t)blocked << 31));
        changed++;
    }
    if (changed) {
        atomic_fetch_add_explicit(&g->version, changed, memory_order_release);
    }
    fr_seq_end(g);
    fr_grid_unlock(g);
    return FR_OK;
}

/*
 * Sets every cell to the same state. A full clear outdates every cell an
 * incremental algorithm may have cached, so it writes a single sentinel entry
 * into the change ring; consumers treat the sentinel as "rebuild".
 */
int fr_grid_clear(fr_grid *g, bool blocked) {
    if (!g) return FR_EINVAL;
    uint64_t unit = blocked ? UINT64_MAX : 0u;
    size_t total = (size_t)g->words * (size_t)g->h;
    fr_grid_lock(g);
    fr_seq_begin(g);
    uint64_t changed = 0;
    for (size_t i = 0; i < total; i++) {
        uint64_t before = atomic_load_explicit(&g->bits[i], memory_order_relaxed);
        if (before != unit) changed++;
        atomic_store_explicit(&g->bits[i], unit, memory_order_relaxed);
    }
    if (changed) {
        fr_log_set(g, UINT32_MAX);
        atomic_fetch_add_explicit(&g->version, 1u, memory_order_release);
    }
    fr_seq_end(g);
    fr_grid_unlock(g);
    return FR_OK;
}

/* Hardware thread count, at least 1. */
unsigned fr_cpu_count(void) {
#if defined(_WIN32)
    DWORD n = GetActiveProcessorCount(ALL_PROCESSOR_GROUPS);
    return n ? (unsigned)n : 1u;
#else
    long n = sysconf(_SC_NPROCESSORS_ONLN);
    return n > 0 ? (unsigned)n : 1u;
#endif
}

/* Monotonic milliseconds; never decreases within a process. */
double fr_now_ms(void) {
#if defined(_WIN32)
    LARGE_INTEGER f, c;
    QueryPerformanceFrequency(&f);
    QueryPerformanceCounter(&c);
    return (double)c.QuadPart * 1000.0 / (double)f.QuadPart;
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1000.0 + (double)ts.tv_nsec / 1e6;
#endif
}

typedef struct fr_thread_wrap {
    fr_task_fn fn;
    void *arg;
#if defined(_WIN32)
    HANDLE handle;
#else
    pthread_t handle;
#endif
} fr_thread_wrap;

#if defined(_WIN32)
/* Win32 thread entry trampoline. */
static DWORD WINAPI fr_thread_entry(LPVOID p) {
    fr_thread_wrap *w = (fr_thread_wrap *)p;
    w->fn(w->arg);
    return 0;
}
#else
/* POSIX thread entry trampoline. */
static void *fr_thread_entry(void *p) {
    fr_thread_wrap *w = (fr_thread_wrap *)p;
    w->fn(w->arg);
    return NULL;
}
#endif

/*
 * Starts one detached worker. The wrapper is heap allocated because the
 * caller only receives an opaque handle and the thread must outlive the
 * start call.
 */
int fr_thread_start(fr_task_fn fn, void *arg, void **handle_out) {
    if (!fn || !handle_out) return FR_EINVAL;
    fr_thread_wrap *w = (fr_thread_wrap *)malloc(sizeof(fr_thread_wrap));
    if (!w) return FR_ENOMEM;
    w->fn = fn;
    w->arg = arg;
#if defined(_WIN32)
    w->handle = CreateThread(NULL, 0, fr_thread_entry, w, 0, NULL);
    if (!w->handle) {
        free(w);
        return FR_ENOMEM;
    }
#else
    if (pthread_create(&w->handle, NULL, fr_thread_entry, w) != 0) {
        free(w);
        return FR_ENOMEM;
    }
#endif
    *handle_out = w;
    return FR_OK;
}

/* Waits for a worker and releases its wrapper. */
void fr_thread_join(void *handle) {
    fr_thread_wrap *w = (fr_thread_wrap *)handle;
    if (!w) return;
#if defined(_WIN32)
    WaitForSingleObject(w->handle, INFINITE);
    CloseHandle(w->handle);
#else
    pthread_join(w->handle, NULL);
#endif
    free(w);
}

