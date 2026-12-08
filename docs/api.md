# libfr API reference

Chinese version: [api.cn.md](api.cn.md)

- Documentation index: [README.md](README.md) · [README.cn.md](README.cn.md)
- Acceptance report: [acceptance.md](acceptance.md) · [acceptance.cn.md](acceptance.cn.md)

`include/fr.h` is the contract. This file walks through the call order, failure
returns and concurrency rules group by group.

---

## 0. Status codes

| Name | Value | Meaning |
|---|---|---|
| `FR_OK` | 0 | Success |
| `FR_ENOPATH` | 1 | Start or goal blocked, or no path between them |
| `FR_ESTALE` | 2 | Grid version changed during the search; result discarded |
| `FR_EINVAL` | -1 | Bad argument: null pointer, out-of-range coordinate, oversized grid |
| `FR_ENOMEM` | -2 | Allocation failed |

`fr_status_text(int)` returns an English description for each code.

## 1. Grid

```c
fr_grid *fr_grid_create(int32_t width, int32_t height);
void     fr_grid_destroy(fr_grid *grid);
int32_t  fr_grid_width(const fr_grid *grid);
int32_t  fr_grid_height(const fr_grid *grid);
size_t   fr_grid_cells(const fr_grid *grid);
uint64_t fr_grid_version(const fr_grid *grid);
bool     fr_grid_in_bounds(const fr_grid *grid, int32_t x, int32_t y);
int      fr_grid_blocked(const fr_grid *grid, int32_t x, int32_t y);
int      fr_grid_set_blocked(fr_grid *grid, int32_t x, int32_t y, bool blocked);
int      fr_grid_set_blocked_many(fr_grid *grid, const int32_t *xy, size_t count, bool blocked);
int      fr_grid_clear(fr_grid *grid, bool blocked);
```

**Create and destroy**

- `fr_grid_create` returns a grid with every cell free. It returns `NULL` when a
  dimension is non-positive, when the cell count exceeds `INT32_MAX`, or when the
  bitmap size multiplication overflows.
- `fr_grid_destroy(NULL)` is a no-op.

**Version counter**

- `fr_grid_version` increments after every effective blocked-cell write. A search
  samples it at entry and re-checks it during expansion; a mismatch returns
  `FR_ESTALE`.
- `fr_grid_clear` increments the version and writes a sentinel into the change log
  so incremental algorithms rebuild from scratch.

**Per-cell writes**

- A write takes the internal lock, updates the bitmap, advances the version and
  appends to the log. That order guarantees a reader that observes the new
  version also observes the new bitmap.
- `fr_grid_set_blocked` writes one cell. Writing the state a cell already has still
  advances the version; do not use it as a change detector.
- `fr_grid_set_blocked_many` validates every coordinate first and applies all
  writes only if all are valid. An out-of-range coordinate returns `FR_EINVAL` and
  changes nothing. `xy` is a flat `x0,y0,x1,y1,...` array.

**Reads**

- `fr_grid_blocked` returns 1 for blocked, 0 for free, and `FR_EINVAL` when out of
  bounds.
- Reads take no lock; they load atomically, so concurrent reads are safe.

## 2. Solver

```c
fr_solver *fr_solver_create(fr_algo algo);
void       fr_solver_destroy(fr_solver *solver);
int        fr_solver_set_algo(fr_solver *solver, fr_algo algo);
fr_algo    fr_solver_algo(const fr_solver *solver);
fr_stats   fr_solver_stats(const fr_solver *solver);
void       fr_solver_set_max_retries(fr_solver *solver, unsigned retries);
void       fr_solver_set_turn_cost(fr_solver *solver, double turn_cost);
```

**Lifetime**

- A solver owns its work space: g-values, parents, marks, the heap, and D* Lite's
  rhs array and queue. The first queries grow it to the grid size; later queries on
  the same size allocate nothing.
- A solver is not thread-safe. Two threads sharing one solver overwrite each
  other's parent pointers and marks.
- `fr_solver_destroy(NULL)` is a no-op.

**Switching algorithms**

- `fr_solver_set_algo` drops D* Lite's cross-query state, because that state is
  only valid for one goal and one movement rule. The next query starts fresh.
- An unknown enum returns `FR_EINVAL` and leaves the algorithm unchanged.

**Tuning**

- `fr_solver_set_max_retries` sets the internal retry count for `FR_ESTALE`,
  default 3.
- `fr_solver_set_turn_cost` affects `FR_CSTAR` only, default 0.5. It charges per
  direction change over the eight directions; the first move is free.

**Statistics**

```c
typedef struct fr_stats {
    uint64_t expanded;
    uint64_t generated;
    uint64_t queries;
    uint64_t retries;
    double   last_ms;
    double   total_ms;
} fr_stats;
```

`expanded` counts nodes actually popped and processed in the most recent query;
`generated` counts nodes visited for the first time. The benchmark compares search
effort across algorithms with `expanded`.

## 3. Queries

```c
int fr_find(fr_solver *solver, const fr_grid *grid,
            int32_t sx, int32_t sy, int32_t gx, int32_t gy, fr_path *path);

int fr_find_multi(fr_solver *solver, const fr_grid *grid,
                  int32_t sx, int32_t sy,
                  const int32_t *gxy, size_t goal_count,
                  fr_path *path, size_t *goal_index);

int fr_find_batch(const fr_grid *grid, fr_algo algo,
                  const fr_query *queries, size_t count,
                  fr_path *paths, int *status, unsigned threads);
```

**`fr_find`**

- `path` must be initialised with `fr_path_init` first. The call overwrites its
  contents but keeps the allocated buffer.
- An out-of-range start or goal returns `FR_EINVAL`; a blocked start or goal
  returns `FR_ENOPATH`.
- Start equal to goal returns a one-cell path of cost 0.
- On `FR_OK`, `path->count >= 1`, `path->pts` holds contiguous coordinates, every
  consecutive pair satisfies the movement rule, and `path->cost` is the sum of the
  step costs.
- Internal retry: sample version, search, and if the version changed mid-search
  return `FR_ESTALE`, then sample again and repeat, up to `max_retries`. Past that
  the error is returned to the caller.

**`fr_find_multi`**

- Runs one `fr_find` per goal, keeps the cheapest success, and writes that goal's
  index in `gxy` into `goal_index`.
- `goal_count == 0` or `gxy == NULL` returns `FR_EINVAL`.
- An unreachable goal does not stop the rest; `FR_ENOPATH` is returned only when
  every goal fails.

**`fr_find_batch`**

- `threads == 0` uses every hardware thread; a value above the query count is
  clamped to the query count.
- `status[i]` receives the return code of query i, `paths[i]` its result. The
  caller must `fr_path_release` each path afterwards.
- Each worker creates and destroys its own solver, so the grid only needs to be
  readable.
- Workers claim queries through one atomic counter, so a slow query does not idle
  the others.

## 4. Paths

```c
void fr_path_init(fr_path *path);
void fr_path_release(fr_path *path);
bool fr_path_valid(const fr_grid *grid, const fr_path *path, fr_algo algo);
```

```c
typedef struct fr_path {
    int32_t *pts;   /* x0,y0,x1,y1,... */
    size_t   count; /* number of cells */
    size_t   cap;
    double   cost;
} fr_path;
```

- `fr_path_init` must be called before use; otherwise the internal pointer is
  indeterminate.
- `fr_path_release` frees the buffer and zeroes the struct. Calling it twice is a
  no-op.
- `fr_path_valid` checks every segment: in bounds, target free, direction in the
  algorithm's move set, both orthogonal cells free for a diagonal, the passed-over
  cell free for a knight move. `FR_THETA` segments that span several cells are
  checked by line of sight. `false` means the path is not legal.

## 5. Helpers

```c
double      fr_now_ms(void);
unsigned    fr_cpu_count(void);
const char *fr_algo_name(fr_algo algo);
const char *fr_status_text(int status);
const char *fr_version(void);
```

- `fr_now_ms` is a monotonic clock; it never goes backwards when system time
  changes, so it is safe for timing.
- `fr_cpu_count` returns at least 1.
- `fr_algo_name` returns a stable short name used by benchmarks and logs;
  `"unknown"` for an unknown enum.

## 6. Concurrency contract

| Object | Concurrent reads | Concurrent writes | Read plus write |
|---|---|---|---|
| `fr_grid` | safe | serialised internally | safe; a read sees before or after |
| `fr_solver` | unsafe | unsafe | unsafe |
| `fr_path` | read-only safe | unsafe | unsafe |

`fr_find_batch` is the only entry point that creates threads inside the library.

**Bitmap and seqlock**

The grid bitmap is protected by a seqlock so that a reader's snapshot and a
writer's update cannot interleave:

- A writer increments the sequence on entering the critical section (odd) and
  increments it again on leaving (even).
- A reader loads the sequence before copying. An odd value means a write is in
  progress, so the reader retries. After the copy the reader loads it again; a
  changed value, or an odd one, means a write completed during the copy, so the
  copy is discarded and retried.
- The bitmap words are loaded atomically; the sequence is what proves those loads
  all belong to one state.

The version counter `fr_grid_version` is a separate monotonic change counter used
only for search retries; it is not part of the seqlock.
Otherwise, when the caller arranges its own threads, each thread must own its
solver and path.

## 7. Usage patterns

**Dynamic blocking**

```c
fr_grid_set_blocked(grid, x, y, true);
int rc = fr_find(solver, grid, sx, sy, gx, gy, &path);
```

`FR_DSTAR` reuses the previous g/rhs and repairs only the affected region; every
other algorithm searches from scratch.

**Querying a moving target every frame**

Reuse one solver and one path and call `fr_find` per frame. Do not create and
destroy them per frame; the path buffer grows once and is reused.

**Failure handling**

- `FR_ENOPATH`: the goal is unreachable. Do not retry; change the goal or the grid.
- `FR_ESTALE`: the grid changed during the search. Retry immediately or lower the
  write rate.
- `FR_EINVAL`: argument problem; retrying will not help.
