#include "fr_internal.h"

#include <stdio.h>
int fr_dstar_dbg = 0;

typedef struct fr_solver_impl {
    fr_solver base;
} fr_solver_impl;

static bool fr_algo_valid(fr_algo algo) {
    return (int)algo >= 0 && (int)algo < (int)FR_ALGO_COUNT;
}

/*
 * Allocates a solver. Work space starts empty and is sized on the first
 * query, so creating a solver is cheap and a solver can serve grids of
 * different sizes by growing once.
 */
fr_solver *fr_solver_create(fr_algo algo) {
    if (!fr_algo_valid(algo)) return NULL;
    fr_solver *s = (fr_solver *)calloc(1, sizeof(fr_solver));
    if (!s) return NULL;
    s->algo = algo;
    s->max_retries = 3;
    s->turn_cost = 0.5;
    fr_path_init(NULL);
    return s;
}

/* Releases the arena, the two heaps and the D* Lite state. */
void fr_solver_destroy(fr_solver *s) {
    if (!s) return;
    fr_arena_release(&s->a);
    fr_arena_release(&s->b);
    fr_heap_release(&s->heap);
    fr_heap_release(&s->heapb);
    free(s->rhs);
    free(s->dpos);
    free(s->dq.ids);
    free(s->dq.k1);
    free(s->dq.k2);
    free(s);
}

/*
 * Switches algorithm. D* Lite keeps cross-query state, which is only valid
 * for one algorithm, so the state is invalidated here and rebuilt on the next
 * query.
 */
int fr_solver_set_algo(fr_solver *s, fr_algo algo) {
    if (!s || !fr_algo_valid(algo)) return FR_EINVAL;
    s->algo = algo;
    s->dstate = 0;
    return FR_OK;
}

/* Current algorithm, or FR_ALGO_COUNT for a null solver. */
fr_algo fr_solver_algo(const fr_solver *s) { return s ? s->algo : FR_ALGO_COUNT; }

/* Copies the counters of the most recent query. */
fr_stats fr_solver_stats(const fr_solver *s) {
    fr_stats st;
    memset(&st, 0, sizeof(st));
    if (!s) return st;
    st.expanded = s->expanded;
    st.generated = s->generated;
    st.retries = s->retries;
    st.queries = s->queries;
    st.last_ms = s->last_ms;
    st.total_ms = s->total_ms;
    return st;
}

/* Sets the retry budget for FR_ESTALE. */
void fr_solver_set_max_retries(fr_solver *s, unsigned retries) {
    if (s) s->max_retries = retries;
}

/* Sets the turn penalty used by FR_CSTAR. */
void fr_solver_set_turn_cost(fr_solver *s, double turn_cost) {
    if (s) s->turn_cost = turn_cost;
}

/*
 * Routes a query to the algorithm. Dijkstra, A*8 and A*16 use the packed-id
 * fast path; A*16 falls back to the general routine for grids beyond 65535
 * cells because packed ids need sixteen bits per axis.
 */
static int fr_dispatch(fr_solver *s, const fr_grid *g, int32_t sx, int32_t sy, int32_t gx, int32_t gy,
                       fr_path *out) {
    switch (s->algo) {
    case FR_DIJKSTRA:
        return fr_run_astar_fast(s, g, sx, sy, gx, gy, FR_DIJKSTRA, out);
    case FR_ASTAR8:
        return fr_run_astar_fast(s, g, sx, sy, gx, gy, FR_ASTAR8, out);
    case FR_ASTAR16:
        return fr_run_astar_fast(s, g, sx, sy, gx, gy, FR_ASTAR16, out);
    case FR_THETA:
        return fr_run_astar(s, g, sx, sy, gx, gy, FR_THETA, out);
    case FR_JPS:
        return fr_run_jps(s, g, sx, sy, gx, gy, out);
    case FR_BFS:
        return fr_run_bfs(s, g, sx, sy, gx, gy, out);
    case FR_DFS:
        return fr_run_dfs(s, g, sx, sy, gx, gy, out);
    case FR_GREEDY:
        return fr_run_greedy(s, g, sx, sy, gx, gy, out);
    case FR_BIDIR:
        return fr_run_bidir(s, g, sx, sy, gx, gy, out);
    case FR_BSTAR: {
        const int32_t goals[2] = {gx, gy};
        return fr_run_bstar(s, g, sx, sy, goals, 1, out, NULL);
    }
    case FR_CSTAR:
        return fr_run_cstar(s, g, sx, sy, gx, gy, out);
    case FR_DSTAR:
        return fr_run_dstar(s, g, sx, sy, gx, gy, out);
    default:
        return FR_EINVAL;
    }
}

static int fr_check_query(const fr_grid *g, int32_t sx, int32_t sy, int32_t gx, int32_t gy) {
    if (!g || !fr_in_bounds(g, sx, sy) || !fr_in_bounds(g, gx, gy)) return FR_EINVAL;
    if (fr_blocked_raw(g, sx, sy) || fr_blocked_raw(g, gx, gy)) return FR_ENOPATH;
    return FR_OK;
}

/*
 * Runs one query. The grid version is sampled before the search and checked
 * inside the algorithm; a mismatch returns FR_ESTALE and the query is repeated
 * until the retry budget is exhausted.
 */
int fr_find(fr_solver *s, const fr_grid *g, int32_t sx, int32_t sy, int32_t gx, int32_t gy,
            fr_path *path) {
    if (!s || !path) return FR_EINVAL;
    int rc0 = fr_check_query(g, sx, sy, gx, gy);
    if (rc0 != FR_OK) return rc0;
    double t0 = fr_now_ms();
    unsigned tries = 0;
    int rc;
    for (;;) {
        uint64_t ver = fr_grid_version(g);
        s->dver = ver;
        path->count = 0;
        s->expanded = 0;
        s->generated = 0;
        rc = fr_dispatch(s, g, sx, sy, gx, gy, path);
        if (rc == FR_OK) break;
        if (rc != FR_ESTALE) break;
        tries++;
        s->retries++;
        if (tries > s->max_retries) break;
    }
    s->last_ms = fr_now_ms() - t0;
    s->total_ms += s->last_ms;
    s->queries++;
    return rc;
}

/*
 * One query per goal, keeping the cheapest result. Goals are independent, so
 * the loop costs at most goal_count single queries; the alternative, a
 * multi-goal search, would need a different algorithm for each entry point.
 */
int fr_find_multi(fr_solver *s, const fr_grid *g, int32_t sx, int32_t sy, const int32_t *gxy,
                  size_t goal_count, fr_path *path, size_t *goal_index) {
    if (!s || !path || (!gxy && goal_count)) return FR_EINVAL;
    if (goal_count == 0) return FR_EINVAL;
    double t0 = fr_now_ms();
    size_t best_index = 0;
    int best_rc = FR_ENOPATH;
    fr_path tmp;
    fr_path_init(&tmp);
    for (size_t i = 0; i < goal_count; i++) {
        int rc = fr_find(s, g, sx, sy, gxy[i * 2], gxy[i * 2 + 1], &tmp);
        if (rc == FR_OK) {
            if (best_rc != FR_OK || tmp.cost < path->cost) {
                fr_path_release(path);
                *path = tmp;
                memset(&tmp, 0, sizeof(tmp));
                best_index = i;
                best_rc = FR_OK;
            }
        } else if (best_rc != FR_OK && rc != FR_ENOPATH) {
            best_rc = rc;
        }
    }
    fr_path_release(&tmp);
    s->last_ms = fr_now_ms() - t0;
    s->total_ms += s->last_ms;
    if (goal_index) *goal_index = best_index;
    return best_rc;
}

typedef struct fr_batch_job {
    const fr_grid *grid;
    fr_algo algo;
    const fr_query *queries;
    fr_path *paths;
    int *status;
    size_t begin;
    size_t end;
    _Atomic size_t next;
    size_t total;
} fr_batch_job;

/*
 * Batch worker. Each worker owns one solver for the whole batch, which is what
 * removes per-query allocation from the parallel path.
 */
static void fr_batch_worker(void *arg) {
    fr_batch_job *job = (fr_batch_job *)arg;
    fr_solver *s = fr_solver_create(job->algo);
    if (!s) {
        for (;;) {
            size_t i = atomic_fetch_add_explicit(&job->next, 1u, memory_order_relaxed);
            if (i >= job->total) break;
            job->status[i] = FR_ENOMEM;
        }
        return;
    }
    for (;;) {
        size_t i = atomic_fetch_add_explicit(&job->next, 1u, memory_order_relaxed);
        if (i >= job->total) break;
        fr_path_init(&job->paths[i]);
        job->status[i] = fr_find(s, job->grid, job->queries[i].sx, job->queries[i].sy,
                                 job->queries[i].gx, job->queries[i].gy, &job->paths[i]);
    }
    fr_solver_destroy(s);
}

/*
 * Parallel batch. threads is clamped to the hardware thread count and to the
 * query count; a single thread runs inline without creating a worker. Queries
 * are handed out through one atomic counter, so the split is dynamic and a
 * slow query cannot idle the other workers.
 */
int fr_find_batch(const fr_grid *grid, fr_algo algo, const fr_query *queries, size_t count,
                  fr_path *paths, int *status, unsigned threads) {
    if (!grid || (!queries && count) || (!paths && count) || (!status && count)) return FR_EINVAL;
    if (!fr_algo_valid(algo)) return FR_EINVAL;
    if (count == 0) return FR_OK;
    if (threads == 0) threads = 1;
    unsigned cpus = fr_cpu_count();
    if (threads > cpus) threads = cpus;
    if ((size_t)threads > count) threads = (unsigned)count;
    fr_batch_job job;
    memset(&job, 0, sizeof(job));
    job.grid = grid;
    job.algo = algo;
    job.queries = queries;
    job.paths = paths;
    job.status = status;
    job.total = count;
    job.next = 0;
    if (threads <= 1) {
        fr_batch_worker(&job);
        return FR_OK;
    }
    void **handles = (void **)calloc(threads, sizeof(void *));
    if (!handles) return FR_ENOMEM;
    unsigned started = 0;
    for (unsigned t = 1; t < threads; t++) {
        int rc = fr_thread_start(fr_batch_worker, &job, &handles[t]);
        if (rc != FR_OK) break;
        started++;
    }
    fr_batch_worker(&job);
    for (unsigned t = 1; t <= started; t++) {
        fr_thread_join(handles[t]);
    }
    free(handles);
    return FR_OK;
}

/*
 * Validates a returned path against the movement model. Theta* and JPS links
 * may span several cells; those are accepted when either the line of sight or
 * the movement rule holds, which is exactly what those algorithms emit.
 */
bool fr_path_valid(const fr_grid *grid, const fr_path *path, fr_algo algo) {
    if (!grid || !path) return false;
    if (path->count == 0) return false;
    int32_t x0 = path->pts[0];
    int32_t y0 = path->pts[1];
    if (!fr_free(grid, x0, y0)) return false;
    for (size_t i = 1; i < path->count; i++) {
        int32_t x1 = path->pts[i * 2u];
        int32_t y1 = path->pts[i * 2u + 1u];
        if (algo == FR_THETA || algo == FR_BFS || algo == FR_DFS) {
            if (algo == FR_BFS) {
                if (!fr_step_legal(grid, x0, y0, x1, y1, FR_BFS)) return false;
            } else if (!fr_los(grid, x0, y0, x1, y1)) {
                if (!fr_step_legal(grid, x0, y0, x1, y1, algo)) return false;
            }
        } else if (!fr_step_legal(grid, x0, y0, x1, y1, algo)) {
            return false;
        }
        x0 = x1;
        y0 = y1;
    }
    return true;
}









