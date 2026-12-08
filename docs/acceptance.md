# libfr acceptance report

[中文](acceptance.cn.md)

Date: 2026-12-07. Evidence format: `[READ:path:line]`, `[BASH:command:output]`.

## 1. Requirements, one by one

### 1.1 Twelve algorithms in C11

| Requirement | Status | Evidence |
|---|---|---|
| Any-angle A* (Theta* line-of-sight relaxation) | [done] | `src/fr_search.c`, `fr_los` relaxation branch; `fr_path_valid` checks multi-cell segments by line of sight |
| Eight-way A* | [done] | `src/fr_fast.c` fast path; benchmark cost matches Dijkstra (325.13) |
| 16-way A* (knight moves at √5) | [done] | `src/fr_fast.c`, `fr_h16` + `fr_dirs16`; benchmark cost 292.79 |
| BFS | [done] | `src/fr_search.c`, `fr_run_bfs`, four directions, unit cost |
| DFS | [done] | `src/fr_search.c`, `fr_run_dfs`, explicit stack |
| Greedy best-first | [done] | `src/fr_search.c`, `fr_run_greedy` |
| Bidirectional A* (Pohl, Kaindl-Kainz termination) | [done] | `src/fr_bidir.c`, edge meeting plus "best <= forward minimum g" termination |
| Berliner 1979 B* (interval bounds, separation termination, single-agent adaptation) | [done] | `src/fr_bstar.c`: `fr_bstar_refresh` live frontier, `pessimistic`/`optimistic`, separation test, candidate fallback |
| C* (heading state, turn cost) | [done] | `src/fr_cstar.c`, ninefold state space, `FR_TURN_NONE` + `turn_cost` |
| D* Lite (incremental replanning) | [done] | `src/fr_dstar.c`: lazy queue, `dpos` slots, `km`, change replay, per-case termination |
| Dynamic blocking (seqlock + atomic bitmap) | [done] | `fr_grid.seq` with `fr_seq_begin/end` odd/even protocol; `fr_fg_snapshot` before/after check with per-word atomic loads; version counter and change log are separate |
| Thread-safe concurrency (per-thread work space, batch parallelism) | [done] | `fr_solver` is never shared; `fr_find_batch` is the only thread-creating entry point; TSan 531 checks pass |
| Windows/Linux portability | [done] | `fr_internal.h` platform branches; zero-warning builds under Windows gcc and WSL gcc |

### 1.2 Correctness evidence

| Requirement | Status | Evidence |
|---|---|---|
| Oracle comparison (Dijkstra reference) | [done] | `tests/test_fr.c:35` `ref_dijkstra`; random grids compared per case against every optimal algorithm |
| Boundary cases | [done] | `test_basic` / `test_edges`: 1×1, 2×1, fully sealed grid, start == goal, out of range, sealed single column |
| Test count and result | [done] | `PASS: 3471 checks, 0 failures` |
| WSL ASAN/UBSAN | [done] | `PASS: 3471 checks, 0 failures` with `detect_leaks=1` |
| WSL TSAN | [done] | `PASS: 531 checks, 0 failures` |
| seqlock consistency | [done] | `tests/test_seqlock.c`: `PASS: 24 samples, 0 torn snapshots`; removing the before/after check gives 10/24 torn |
| CMake build and ctest | [done] | `100% tests passed` (correctness, concurrency, seqlock); `src/fr_fast.c` added to the source list |

### 1.3 Real benchmark data

| Requirement | Status | Evidence |
|---|---|---|
| 512 / 1024 / 2048 scales | [done] | `bench_out.md`, three tables |
| Optimal algorithms agree on cost | [done] | 512 section: dijkstra/astar8/jps/bidir/bstar all report 325.134 |
| D* replanning data | [done] | `bench_out.md`, 1024 and 2048 sections, first query and replan averages separated |
| Batch throughput | [done] | 1/2/4/8/16 threads: 254/488/895/1700/2942 queries per second |
| Reproducibility | [done] | Per-section fixed seeds; endpoints pre-checked reachable by Dijkstra; blocking targets the middle of the current path |

### 1.4 Comments and documentation

| Requirement | Status | Evidence |
|---|---|---|
| Complete code comments | [done] | All 11 translation units plus the internal header have file-level and function-level comments |
| Comments in English only | [done] | Character scan: CJK/U+FFFD count in source is 0 |
| Bilingual documentation | [done] | `README.md` / `README.cn.md`, `docs/README.md` / `docs/README.cn.md`, `docs/api.md` / `docs/api.cn.md`, `docs/acceptance.md` / `docs/acceptance.cn.md`, `docs/sources.md` (bilingual in one file). The technical posts are standalone Chinese articles outside the project documentation, so they have no English counterpart |
| API reference | [done] | Status codes, grid, solver, queries, paths, concurrency contract, usage patterns |

### 1.5 Two technical posts

| Requirement | Status | Evidence |
|---|---|---|
| Two independent posts | [done] | `docs/blog/1-algorithms.md` and `docs/blog/2-dynamic-and-performance.md`; both are self-contained Chinese articles that do not depend on project documents |
| SVG as the primary figure format | [done] | Eight SVGs: `movement`, `radix-heap`, `bstar-separation`, `dstar-termination`, `seqlock`, `estale`, `batch-dispatch`, `bench-512`; all parse as XML |
| A little Mermaid | [done] | One Mermaid flowchart in post two (thread/grid/solver relationships) |
| Factual rigour | [done] | Every performance number checked against `bench_out.md`; two unmeasured causal claims removed; unverified items explicitly labelled |
| Paper quotations verified | [done] | `docs/sources.md` holds the verbatim English text plus a Chinese translation for JPS, Theta*, B* and D* Lite |
| No AI-slop or buzzwords | [done] | All Markdown scanned against a banned-word list; the only hit is "整字对齐" (word-aligned), a technical term |

### 1.6 Memory and acceptance

| Requirement | Status | Evidence |
|---|---|---|
| Four memory files maintained | [done] | `.opencode/{memory,plan,process,discover}.md` all rewritten to current facts |
| Mutation testing | [done] | B*: delete the candidate fallback → 8 checks red, restore → green. D*: delete the queue-top test → 3 red, restore → green. seqlock: replace the before/after check with false → 10/24 torn, restore → 0 |
| Temporary files cleaned | [done] | `tests/` holds only `test_fr.c`, `test_mt.c`, `test_seqlock.c`; `build/` holds only the four build products |

## 2. Real defects found and fixed during acceptance

1. **B* reporting no path when one exists** (2 of 300 random grids)
   - The frontier bound was cleared when a cell of the arc was popped and never
     restored, so a clean arc was skipped by the separation test.
   - A goal popped without separation was discarded; when the queue drained the
     function returned `FR_ENOPATH`.
   - Fix: rescan the open list to recompute each frontier minimum; keep the
     cheapest goal as a candidate and fall back to it when the queue drains.

2. **D* Lite termination condition** (3 tests red after a wall)
   - The equality in the paper's condition truncated the raise wave during a
     change replay and returned a stale path.
   - Fix: a `replayed` flag separates the first query from a replay; during a
     replay the loop continues until the queue top itself has `g == rhs`.

3. **Dead code in fr_fast.c**
   - The Theta* branch was unreachable and did not fill in multi-cell segments, so
     it would have produced paths with holes; removed together with the 4-ary heap
     that only it used.

4. **Missing source in CMakeLists.txt**
   - `src/fr_fast.c` was not listed, so the CMake build failed to link; added.

5. **Benchmark methodology**
   - The old version shared one RNG across sections and never checked
     reachability, so the whole D* section reported `rc=1`; rewritten with
     per-section seeds, a reachability pre-check and blocking in the middle of the
     current path.

6. **Missing seqlock**
   - The target requires "seqlock + atomic bitmap"; the implementation had only a
     version counter and an atomic bitmap, and the snapshot read an `_Atomic`
     array with `memcpy`, which is undefined behaviour under concurrent writes.
   - Fix: added `seq` with an odd/even writer protocol and a before/after checked
     snapshot loop; added `tests/test_seqlock.c` and a mutation that proves the
     test discriminates (10/24 torn without the check, 0 with it).

## 3. Known limitations (not defects)

- `FR_THETA` is not optimal; it only guarantees a cost no worse than the grid
  optimum.
- `FR_CSTAR` has a ninefold state space and refuses grids above 4M cells.
- `FR_DSTAR`'s first replan after blocking the middle of the old path can be
  slower than the first query; that is inherent to raise-based repair.
- Grids wider or taller than 65535 make Dijkstra/A*8/A*16 fall back to the general
  path, about 20% slower.
- `FR_JPS` uses the library-wide no-corner-cutting rule, so it prunes less than
  the paper's looser model.
- The seqlock reader has no retry cap; reader starvation under a writer running at
  full rate is **unverified**.

## 4. Unverified items

Only one: seqlock reader starvation under a writer running continuously. Every
other accepted item has a reproducible command or a file location.
