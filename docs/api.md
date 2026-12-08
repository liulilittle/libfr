# libfr API 参考

English version: [api.en.md](api.en.md)

- 文档索引：[README.md](README.md) · [README.en.md](README.en.md)
- 验收报告：[acceptance.md](acceptance.md) · [acceptance.en.md](acceptance.en.md)

接口契约以 `include/fr.h` 为准。本文件逐组说明调用顺序、失败返回值与并发约束。

---

## 0. 状态码

| 名称 | 值 | 含义 |
|---|---|---|
| `FR_OK` | 0 | 成功 |
| `FR_ENOPATH` | 1 | 起点或终点被堵，或两者之间不连通 |
| `FR_ESTALE` | 2 | 搜索期间网格版本变化，结果作废 |
| `FR_EINVAL` | -1 | 参数非法：空指针、越界坐标、尺寸超限 |
| `FR_ENOMEM` | -2 | 分配失败 |

`fr_status_text(int)` 返回每个状态码的英文描述。

## 1. 网格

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

**创建与销毁**

- `fr_grid_create` 返回的网格全部可通行。宽或高非正、格数超过 `INT32_MAX`、
  或位图乘法溢出时返回 `NULL`。
- `fr_grid_destroy(NULL)` 是空操作。

**版本号**

- 每次有效阻挡写入后 `fr_grid_version` 加一。搜索开始前取一个版本号，扩张过程
  中定期比较；不一致就返回 `FR_ESTALE`。
- `fr_grid_clear` 会把版本号加一，并在变更日志里写一个哨兵，让增量算法整图重建。

**逐格写入**

- 写入会先取内部锁，再改位图，再推进版本号，最后追加日志。顺序保证读者看到
  新版本号时也看得到新位图。
- `fr_grid_set_blocked` 写入一个格子的状态；把已经处于目标状态的格子再写一次也
  会推进版本号，调用方不要用它做去重判断。
- `fr_grid_set_blocked_many` 先校验全部坐标，全部合法才一次写入；任一坐标越界
  返回 `FR_EINVAL` 且不改动任何格子。`xy` 是 `x0,y0,x1,y1,...` 平铺数组。

**读取**

- `fr_grid_blocked` 返回 1 表示被堵、0 表示可通行；越界返回 `FR_EINVAL`。
- 读取不加锁，值来自原子加载，因此多线程读是安全的。

## 2. 求解器

```c
fr_solver *fr_solver_create(fr_algo algo);
void       fr_solver_destroy(fr_solver *solver);
int        fr_solver_set_algo(fr_solver *solver, fr_algo algo);
fr_algo    fr_solver_algo(const fr_solver *solver);
fr_stats   fr_solver_stats(const fr_solver *solver);
void       fr_solver_set_max_retries(fr_solver *solver, unsigned retries);
void       fr_solver_set_turn_cost(fr_solver *solver, double turn_cost);
```

**生命期**

- 一个 solver 持有工作区（g 值、父指针、标记、堆、D* 的 rhs 与队列）。前几次
  查询会按网格大小扩容，之后同一尺寸不再分配。
- solver 不是线程安全的。两个线程共用一个 solver 会互相覆盖父指针与标记。
- `fr_solver_destroy(NULL)` 是空操作。

**切换算法**

- `fr_solver_set_algo` 会丢弃 D* Lite 的跨查询状态，因为那个状态只对同一个目标
  与同一套移动规则有效。切换后下一次查询从头开始。
- 传入未知枚举返回 `FR_EINVAL`，算法保持不变。

**调参**

- `fr_solver_set_max_retries` 控制 `FR_ESTALE` 的内部重试次数，默认 3。
- `fr_solver_set_turn_cost` 只影响 `FR_CSTAR`，默认 0.5。它按“方向改变”计费，
  从 8 个方向中判断，第一次移动不收费。

**统计**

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

`expanded` 是最近一次查询中真正从堆里取出并处理的节点数，`generated` 是第一次
访问的节点数。基准程序用 `expanded` 比较不同算法的搜索量。

## 3. 查询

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

- 调用前 `path` 必须已用 `fr_path_init` 初始化。函数会覆盖其内容，但保留已分配
  的缓冲区。
- 起点或终点越界返回 `FR_EINVAL`；起点或终点被堵返回 `FR_ENOPATH`。
- 起点等于终点时返回只有一格、代价 0 的路径。
- 返回 `FR_OK` 时 `path->count >= 1`，`path->pts` 是连续坐标，相邻两点满足移动
  规则，`path->cost` 是所有步代价之和。
- 内部重试逻辑：取版本号 → 搜索 → 搜索中发现版本变化返回 `FR_ESTALE` → 重新取
  版本号再搜，最多 `max_retries` 次。超过后原样返回 `FR_ESTALE`。

**`fr_find_multi`**

- 对每个目标各跑一次 `fr_find`，保留代价最小的成功结果，`goal_index` 回填该目标
  在 `gxy` 中的下标。
- `goal_count == 0` 或 `gxy == NULL` 返回 `FR_EINVAL`。
- 某个目标不可达不会中断其余目标；全部不可达才返回 `FR_ENOPATH`。

**`fr_find_batch`**

- `threads == 0` 用满硬件线程数；大于查询数时收缩到查询数。
- `status[i]` 接收第 i 个查询的返回值，`paths[i]` 接收结果。调用方负责在结束后
  逐个 `fr_path_release`。
- 每个工作线程创建并销毁自己的 solver，因此网格只需只读。
- 所有线程通过一个原子计数器领取查询，耗时长的查询不会让其他线程空转。

## 4. 路径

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

- `fr_path_init` 必须在使用前调用，否则内部指针是随机的。
- `fr_path_release` 释放缓冲区并把结构体清零；对已释放的 path 再调用是空操作。
- `fr_path_valid` 逐段核对：每段在界内、目标格可通行、方向属于该算法的移动集合、
  对角段两个相邻正交格可通行、骑士段中间格可通行。`FR_THETA` 的跨格段按视线
  检查。返回 `false` 表示路径不合法。

## 5. 辅助

```c
double      fr_now_ms(void);
unsigned    fr_cpu_count(void);
const char *fr_algo_name(fr_algo algo);
const char *fr_status_text(int status);
const char *fr_version(void);
```

- `fr_now_ms` 是单调时钟，不会因为系统时间调整而倒退，用于测耗时。
- `fr_cpu_count` 至少返回 1。
- `fr_algo_name` 返回稳定的短名，基准与日志用它；未知枚举返回 `"unknown"`。

## 6. 并发约定

| 对象 | 多线程读 | 多线程写 | 读写并发 |
|---|---|---|---|
| `fr_grid` | 安全 | 内部串行 | 安全，读到写前或写后 |
| `fr_solver` | 不安全 | 不安全 | 不安全 |
| `fr_path` | 只读安全 | 不安全 | 不安全 |

`fr_find_batch` 是唯一在库内创建线程的入口。除此以外调用方自己安排线程时，每个

**位图与 seqlock**

网格的位图用一把 seqlock 保护写入与快照之间的一致性：

- 写者在持锁进入临界区时把序号加一（变奇数），写完再加一（变偶数）。
- 读者取快照前读一次序号，若为奇数说明有写入正在进行，重试；复制位图后再读一次，
  两次不同或第二次为奇数说明复制期间有写入完成，丢弃并重试。
- 位图本身是原子数组，复制用逐字原子加载；seqlock 保证这些加载属于同一个状态。

版本号 `fr_grid_version` 是另一套单调计数，只用于搜索的重试判定，与 seqlock 无关。
线程必须持有自己的 solver 与 path。

## 7. 使用模式

**动态阻挡**

```c
fr_grid_set_blocked(grid, x, y, true);
int rc = fr_find(solver, grid, sx, sy, gx, gy, &path);
```

`FR_DSTAR` 会复用上一轮的 g/rhs，只修复受影响的部分；其余算法每次都从头搜索。

**每帧查询移动目标**

复用同一个 solver 与 path，每帧调用 `fr_find`，不要每帧创建销毁。`fr_path`
的缓冲区由库在内部扩容并保留。

**失败处理**

- `FR_ENOPATH`：目标不可达，不要重试，换目标或先改网格。
- `FR_ESTALE`：网格在搜索期间被改，可以立即重试，或降低写频率。
- `FR_EINVAL`：参数问题，重试无用。
