# libfr

C11 网格寻路库。十二种算法，同一套 API，Windows 与 Linux 通用，无第三方依赖。

A C11 grid pathfinding library. Twelve algorithms behind one API, portable across
Windows and Linux, with no third-party dependencies.
- 中文文档：本文件 · English: [README.en.md](README.en.md)
- 文档总索引：[docs/README.md](docs/README.md) · [docs/README.en.md](docs/README.en.md)
- API 参考：[docs/api.md](docs/api.md) · [docs/api.en.md](docs/api.en.md)
- 验收报告：[docs/acceptance.md](docs/acceptance.md) · [docs/acceptance.en.md](docs/acceptance.en.md)
- 实测数据：[bench_out.md](bench_out.md)

---

## 1. 设计约束 / Design constraints

| 约束 | 取值 | 理由 |
|---|---|---|
| 语言 | C11 | 不依赖编译器扩展；`_Atomic`、`stdbool`、`stdint` 足够 |
| 平台 | Windows / Linux | 线程与计时按平台分支，其余代码只有一份 |
| 依赖 | 仅 C 标准库 + 平台线程 API | 静态库可以直接拖进任何工程 |
| 网格表示 | 每格一位的位图 | 2048×2048 只占 512 KiB |
| 并发 | 多读 + 单写 | 阻挡更新与搜索可同时进行 |
| 单体生命期 | solver 持有全部工作区 | 复用后每次查询只剩搜索开销 |

## 2. 移动模型 / Movement model

八方向移动，正交代价 1，对角代价 √2：

- 对角步要求两个相邻正交格都空闲（禁止切角）。这条规则让路径不会从两堵墙的
  接缝里斜穿过去，也是棋盘类游戏最常用的规则。
- `FR_ASTAR16` 增加骑士步（±2,±1）与（±1,±2），代价 √5。骑士步要求路径中间
  那个正交格空闲，同样不能穿角。
- `FR_JPS` 使用与上述一致的禁止切角规则：对角跳跃到下一格时，两个相邻正交格
  都必须空闲。这一条和原论文的宽松模型不同，但与库内其余算法保持一致，因此
  JPS 与 Dijkstra 的代价可以逐点对拍。

English summary: eight-way movement, orthogonal cost 1, diagonal cost √2, and a
diagonal step requires both adjacent orthogonal cells to be free. A*16 adds
knight moves of cost √5. JPS uses the same no-corner-cutting rule so that its
results are directly comparable with Dijkstra on the same grid.

## 3. 算法 / Algorithms

| 枚举 | 方向数 | 最优性 | 说明 |
|---|---|---|---|
| `FR_DIJKSTRA` | 8 | 是 | 无启发式，按 g 全向扩张 |
| `FR_ASTAR8` | 8 | 是 | 八方向距离启发式 |
| `FR_ASTAR16` | 16 | 是 | 含骑士步，启发式取两种线性组合的较大者 |
| `FR_THETA` | 任意角度 | 不保证 | 视线松弛，路径可以是任意斜率 |
| `FR_JPS` | 8 | 是 | 沿直线跳过无分支的格子，只在跳点建堆 |
| `FR_BFS` | 4 | 是（步数） | 单位代价，四方向 |
| `FR_DFS` | 8 | 否 | 显式栈，不递归 |
| `FR_GREEDY` | 8 | 否 | 只按启发式排序 |
| `FR_BIDIR` | 8 | 是 | 两端同时扩张，按边会合 |
| `FR_BSTAR` | 8 | 是 | Berliner 区间搜索的单智能体版本 |
| `FR_CSTAR` | 8 | 是（含转弯代价） | 状态里带朝向，转弯加价 |
| `FR_DSTAR` | 8 | 是 | 增量重规划，复用上一轮结果 |

“最优”指与 Dijkstra 在同一移动模型下代价相同。测试用独立 Dijkstra 参考
实现对拍，覆盖 60 张随机图和 300 张专测 B* 的小图。

## 4. 构建 / Build

CMake：

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

直接编译（Windows，MinGW）：

```
gcc -std=c11 -O2 -Wall -Wextra -Wpedantic -Werror -I include src/*.c your.c -o your.exe -lm
```

直接编译（Linux）：

```
gcc -std=c11 -O2 -Wall -Wextra -Wpedantic -Werror -I include src/*.c your.c -o your -lm -lpthread
```

## 5. 最小示例 / Minimal example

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

`fr_path.pts` 是平铺坐标：`x0,y0,x1,y1,...`，`count` 是格点数，`cost` 是总代价。

## 6. 并发约定 / Concurrency contract

- `fr_grid`：任意多个线程可以同时读。写者之间由内部锁串行，读者不加锁。
  位图配一把 seqlock：写者进临界区时把序号变奇数，写完变偶数；读者取快照时
  前后各读一次序号，只有两次相同且为偶数才算一次一致的读。快照因此不会混两个
  状态。
- `fr_solver`：一个线程一个。solver 内部保存上一轮的工作区与父指针，两个线程
  共用一个 solver 会互相破坏状态。
- `fr_find_batch`：库内唯一会创建线程的入口。每个工作线程持有自己的 solver。
- 搜索过程中如果网格版本变化，函数返回 `FR_ESTALE`，`fr_find` 内部默认重试
  三次，超过后把错误交给调用方。

## 7. 一致性保证 / Correctness guarantees

| 保证 | 手段 | 证据 |
|---|---|---|
| 最优算法与 Dijkstra 同代价 | 独立参考实现对拍 | `tests/test_fr.c`，3471 项检查 |
| 路径合法 | `fr_path_valid` 逐段核对移动规则 | 每个随机用例都校验 |
| 无内存错误 | ASan + UBSan，含泄漏检测 | WSL Ubuntu 24.04 全绿 |
| 无数据竞争 | TSan | 8 线程读 + 16 线程批量，全绿 |
| 增量重规划正确 | 与重算结果对拍 | 封墙、开洞、整图封死 |

`FR_THETA` 不作最优保证：视线松弛得到的路径代价一定不超过栅格最优，但可能
更短，因为它不受八方向格线的限制。

## 8. 性能 / Performance

实测环境：Ryzen 9 7945HX，32 线程，`-O3 -march=native`，随机障碍。完整表格
见 [bench_out.md](bench_out.md)。

512×512、22% 障碍、200 组端点：

| 算法 | 平均耗时 | 平均代价 | 平均扩展 |
|---|---|---|---|
| Dijkstra | 9.73 ms | 325.13 | 112655 |
| A*8 | 1.26 ms | 325.13 | 15217 |
| A*16 | 0.59 ms | 292.79 | 3771 |
| JPS | 2.33 ms | 325.13 | 8396 |
| Theta* | 4.56 ms | 311.37 | 17082 |
| 双向 A* | 5.27 ms | 325.13 | 30380 |
| B* | 2.38 ms | 325.13 | 15220 |

A*16 比 A*8 快是因为它多出的骑士步缩短了路径长度，启发式也给出更紧的下界；
它找到的路径代价更低（292.79 对 325.13），因为可用的移动更多。

D* Lite 在 1024×1024、20% 障碍上首次查询约 0.1 秒，随后沿当前路径中段封格
重规划，单次几十毫秒（第一次重规划因抬升波扫过整条旧路径，约 0.5 秒），代价与重新搜索一致。

## 9. 已知限制 / Known limitations

- `FR_CSTAR` 的状态空间是网格的九倍（朝向 × 位置），超过 4M 格拒绝执行。
- `FR_THETA` 不保证最优，理由见上一节。
- `FR_BSTAR` 在多目标时按最小 ∞-范数启发式排序，分离判据仍然成立，但已选目标
  的证明依赖其他弧的活跃前沿为空或不更优。
- `FR_DSTAR` 的第一次重规划如果封在旧路径中段，抬升波会波及整条旧路径，耗时
  高于后续重规划；这是抬升类修复的固有行为，不是缺陷。
- 网格宽或高超过 65535 时，Dijkstra/A*8/A*16 回退到通用路径，坐标换算改为
  除法，速度下降约 20%。

## 10. 目录 / Layout

```
include/fr.h          公共头文件，接口契约的唯一来源
src/fr_internal.h     内部结构体与内联函数
src/fr_grid.c         位图网格、变更日志、线程封装、计时
src/fr_core.c         工作区、堆、路径重建、视线检测
src/fr_fast.c         Dijkstra/A*8/A*16 热路径（基数堆、打包坐标）
src/fr_search.c       Theta*、BFS、DFS、贪心，以及回退路径
src/fr_jps.c          跳点搜索
src/fr_bidir.c        双向 A*
src/fr_bstar.c        Berliner B*
src/fr_cstar.c        带朝向状态的 C*
src/fr_dstar.c        D* Lite
src/fr_api.c          公共入口、重试、批量并行、路径校验
tests/test_fr.c       正确性与回归测试
tests/test_mt.c       并发与批量测试（TSan 用）
bench/bench_fr.c      基准程序
docs/                 论文摘录与 API 文档
```

## 11. 许可 / License

本仓库未附带许可证文件。使用前请联系作者。
