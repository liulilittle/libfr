# libfr

A C11 grid pathfinding library. Twelve algorithms behind one API, portable across
Windows and Linux, with no third-party dependencies.

- English documentation: this file · 中文: [README.md](README.md)
- Documentation index: [docs/README.en.md](docs/README.en.md) · [docs/README.md](docs/README.md)
- API reference: [docs/api.en.md](docs/api.en.md) · [docs/api.md](docs/api.md)
- Acceptance report: [docs/acceptance.en.md](docs/acceptance.en.md) · [docs/acceptance.md](docs/acceptance.md)
- Measurements: [bench_out.md](bench_out.md)

## 1. Design constraints

| Constraint | Choice | Why |
|---|---|---|
| Language | C11 | No compiler extensions; `_Atomic`, `stdbool`, `stdint` are enough |
| Platform | Windows / Linux | Threading and timing branch per platform; everything else is one copy |
| Dependencies | C standard library + platform thread API | The static library drops into any project |
| Grid storage | One bit per cell | A 2048×2048 grid occupies 512 KiB |
| Concurrency | Many readers, one writer | Blocked-cell updates run alongside searches |
| Lifetime | One solver owns all work space | After the first query, allocation is out of the hot path |

## 2. Movement model

Eight-way movement, orthogonal cost 1, diagonal cost √2.

- A diagonal step requires both adjacent orthogonal cells to be free. This is the
  no-corner-cutting rule: a path cannot squeeze diagonally through the seam
  between two walls. It is the usual rule for tile-based games.
- `FR_ASTAR16` adds knight moves (±2,±1) and (±1,±2) with cost √5. A knight move
  requires the orthogonal cell it passes over to be free, so it cannot cut a
  corner either.
- `FR_JPS` uses the same no-corner-cutting rule: a diagonal jump requires both
  adjacent orthogonal cells to be free. This differs from the looser model in the
  original paper, but it keeps JPS directly comparable with Dijkstra on the same
  grid, which is what the test suite relies on.

## 3. Algorithms

| Enum | Directions | Optimal | Notes |
|---|---|---|---|
| `FR_DIJKSTRA` | 8 | yes | No heuristic, expands by g |
| `FR_ASTAR8` | 8 | yes | Octile heuristic |
| `FR_ASTAR16` | 16 | yes | Knight moves; heuristic is the larger of two linear forms |
| `FR_THETA` | any angle | no | Line-of-sight relaxation; path may take any slope |
| `FR_JPS` | 8 | yes | Skips straight runs without branches, queues only jump points |
| `FR_BFS` | 4 | by step count | Unit cost, four directions |
| `FR_DFS` | 8 | no | Explicit stack, no recursion |
| `FR_GREEDY` | 8 | no | Ordered by heuristic alone |
| `FR_BIDIR` | 8 | yes | Two frontiers, meets on edges |
| `FR_BSTAR` | 8 | yes | Berliner's interval search, single-agent form |
| `FR_CSTAR` | 8 | yes (with turn cost) | State carries heading; turning costs extra |
| `FR_DSTAR` | 8 | yes | Incremental replanning, reuses the previous run |

suite compares against an independent Dijkstra reference over 60 random grids and
300 smaller ones dedicated to B*.

## 4. Build

CMake:

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

Direct compile, Windows with MinGW:

```
gcc -std=c11 -O2 -Wall -Wextra -Wpedantic -Werror -I include src/*.c your.c -o your.exe -lm
```

Direct compile, Linux:

```
gcc -std=c11 -O2 -Wall -Wextra -Wpedantic -Werror -I include src/*.c your.c -o your -lm -lpthread
```

## 5. Minimal example

```c
#include "fr.h"

int main(void) {
    fr_grid *grid = fr_grid_create(64, 64);
    fr_grid_set_blocked(grid, 30, 10, true);

    fr_solver *solver = fr_solver_create(FR_ASTAR8);
    fr_path path;
    fr_path_init(&path);

    int rc = fr_find(solver, grid, 2, 2, 60, 60, &path);
    if (rc == FR_OK) {
        for (size_t i = 0; i < path.count; i++) {
            int x = path.pts[i * 2];
            int y = path.pts[i * 2 + 1];
            /* use (x, y) */
        }
    }

    fr_path_release(&path);
    fr_solver_destroy(solver);
    fr_grid_destroy(grid);
    return 0;
}
```

`fr_path.pts` holds flat coordinates `x0,y0,x1,y1,...`; `count` is the number of
cells and `cost` is the total path cost.

## 6. Concurrency contract

- `fr_grid`: any number of threads may read concurrently. Writers serialise among
  themselves with an internal lock; readers do not take it. The bitmap also carries
  a seqlock: a writer makes the sequence odd on entry and even on exit, and a reader
  takes an occupancy snapshot only when the sequence is even both before and after
  the copy, so a snapshot never mixes two grid states.
- `fr_solver`: one thread per solver. A solver keeps the previous query's work
  space and parent pointers, so sharing one across threads corrupts state.
- `fr_find_batch`: the only entry point that creates threads. Each worker owns its
  own solver.
- If the grid version changes during a search, the call returns `FR_ESTALE`.
  `fr_find` retries three times by default, then hands the error to the caller.

## 7. Correctness guarantees

| Guarantee | Method | Evidence |
|---|---|---|
| Optimal algorithms match Dijkstra | Independent reference oracle | `tests/test_fr.c`, 3471 checks |
| Paths are legal | `fr_path_valid` re-checks every step | Every random case is validated |
| No memory errors | ASan + UBSan, leak checking on | WSL Ubuntu 24.04, clean |
| No data races | TSan | 8 reader threads + 16-thread batch, clean |
| Incremental replanning is correct | Compared against recomputation | Wall, gap, sealed grid |

`FR_THETA` makes no optimality claim: line-of-sight relaxation never produces a
path longer than the grid optimum, but it can be shorter because it is not
limited to the eight-direction lattice.

## 8. Performance

Measured on a Ryzen 9 7945HX, 32 threads, `-O3 -march=native`, random obstacles.
Full tables in [bench_out.md](bench_out.md).

512×512, 22% obstacles, 200 endpoint pairs:

| Algorithm | Avg time | Avg cost | Avg expansions |
|---|---|---|---|
| Dijkstra | 9.73 ms | 325.13 | 112655 |
| A*8 | 1.26 ms | 325.13 | 15217 |
| A*16 | 0.59 ms | 292.79 | 3771 |
| JPS | 2.33 ms | 325.13 | 8396 |
| Theta* | 4.56 ms | 311.37 | 17082 |
| Bidirectional A* | 5.27 ms | 325.13 | 30380 |
| B* | 2.38 ms | 325.13 | 15220 |

A*16 beats A*8 because its extra knight moves shorten the path and its heuristic
gives a tighter bound; it also returns a lower cost (292.79 versus 325.13) because
more moves are available.

D* Lite on 1024×1024 with 20% obstacles: about 0.1 s for the first query, then
tens of milliseconds per replan. The first replan is slower (about 0.5 s) because
the raise wave sweeps the whole old path. Costs match a full re-search.

## 9. Known limitations

- `FR_CSTAR` has a state space nine times the cell count (heading × position) and
  refuses grids above 4M cells.
- `FR_THETA` is not optimal; see the note above.
- `FR_BSTAR` with several goals orders by the min octile heuristic; the separation
  test still holds, but the proof for the chosen goal depends on the other arcs'
  live frontiers being empty or not better.
- In `FR_DSTAR`, the first replan after blocking a cell in the middle of the old
  path can cost more than later replans because the raise wave sweeps the whole
  old route. That is inherent to raise-based repair, not a defect.
- Grids wider or taller than 65535 make Dijkstra/A*8/A*16 fall back to the general
  path, where coordinate conversion uses division; roughly 20% slower.

## 10. Layout

```
include/fr.h          Public header, the single source of the interface contract
src/fr_internal.h     Internal structs and inline helpers
src/fr_grid.c         Bitmap grid, change log, thread wrappers, timing
src/fr_core.c         Work space, heap, path reconstruction, line of sight
src/fr_fast.c         Dijkstra/A*8/A*16 hot path (radix heap, packed coordinates)
src/fr_search.c       Theta*, BFS, DFS, greedy, and the fallback path
src/fr_jps.c          Jump point search
src/fr_bidir.c        Bidirectional A*
src/fr_bstar.c        Berliner B*
src/fr_cstar.c        C* with heading state
src/fr_dstar.c        D* Lite
src/fr_api.c          Public entry points, retries, batch parallelism, validation
tests/test_fr.c       Correctness and regression tests
tests/test_mt.c       Concurrency and batch tests (used under TSan)
bench/bench_fr.c      Benchmark driver
docs/                 Paper excerpts and API reference
```

## 11. License

No license file is included. Contact the author before use.
