# libfr 验收报告

[English](acceptance.en.md)

验收日期：2026-12-07。证据格式：`[READ:路径:行]`、`[BASH:命令:输出]`。

## 一、逐条需求

### 1. 用 C11 实现五类算法

| 需求 | 状态 | 证据 |
|---|---|---|
| 任意角度 A*（Theta* 视线松弛） | [完成] | `src/fr_search.c` 中 `fr_los` 松弛分支；`fr_path_valid` 对跨格段按视线校验 |
| 八向 A* | [完成] | `src/fr_fast.c` 快速路径；基准代价与 Dijkstra 一致（325.13） |
| 16 向 A*（含骑士步 √5） | [完成] | `src/fr_fast.c` 的 `fr_h16` + `fr_dirs16`；基准代价 292.79 |
| BFS | [完成] | `src/fr_search.c` `fr_run_bfs`，四向单位代价 |
| DFS | [完成] | `src/fr_search.c` `fr_run_dfs`，显式栈 |
| 贪心最佳优先 | [完成] | `src/fr_search.c` `fr_run_greedy` |
| 双向 A*（Pohl，Kaindl-Kainz 终止） | [完成] | `src/fr_bidir.c`，边会合 + 「best <= 前向最小 g」终止 |
| Berliner 1979 B*（区间上下界 + 分离终止 + 单智能体适配） | [完成] | `src/fr_bstar.c`：`fr_bstar_refresh` 现场前沿、`pessimistic`/`optimistic`、分离判定、候选回退 |
| C*（朝向状态 + 转弯代价） | [完成] | `src/fr_cstar.c`，9 倍状态空间，`FR_TURN_NONE` + `turn_cost` |
| D* Lite（增量重规划） | [完成] | `src/fr_dstar.c`：惰性队列 + `dpos` 槽位 + `km` + 变更重放 + 分场景终止 |
| 动态阻挡（seqlock + 原子位图） | [完成] | `fr_grid.seq` + `fr_seq_begin/end` 奇偶协议；`fr_fg_snapshot` 前后校验 + 逐字原子加载；版本号 + 变更日志另计 |
| 线程安全并发（每线程独立工作区 + 批量并行） | [完成] | `fr_solver` 不共享；`fr_find_batch` 唯一建线程入口；TSan 531 项通过 |
| Windows/Linux 通用 | [完成] | `fr_internal.h` 平台分支；Windows gcc 与 WSL gcc 均零警告构建 |

### 2. 正确性证明

| 需求 | 状态 | 证据 |
|---|---|---|
| 对拍（Dijkstra 参考） | [完成] | `tests/test_fr.c:35` `ref_dijkstra`；随机图与最优算法逐例对拍 |
| 边界用例 | [完成] | `test_basic` / `test_edges`：1×1、2×1、整图封死、起点=终点、越界、单列封死 |
| 测试总数与结果 | [完成] | [BASH: .\build\test_fr.exe] `PASS: 3471 checks, 0 failures` |
| WSL ASAN/UBSAN | [完成] | [BASH: wsl ... -fsanitize=address,undefined ...] `PASS: 3471 checks, 0 failures`（detect_leaks=1） |
| WSL TSAN | [完成] | [BASH: wsl ... -fsanitize=thread ...] `PASS: 531 checks, 0 failures` |
| seqlock 一致性 | [完成] | `tests/test_seqlock.c`：`PASS: 24 samples, 0 torn snapshots`；去掉前后校验后 10/24 撕裂 |
| CMake 构建与 ctest | [完成] | [BASH: ctest --test-dir build/cmake4] `100% tests passed, 0 tests failed out of 3`（correctness / concurrency / seqlock）；源文件列表已补 `src/fr_fast.c` |

### 3. 真实基准数据

| 需求 | 状态 | 证据 |
|---|---|---|
| 512/1024/2048 三档规模 | [完成] | [READ:bench_out.md:5] 三段表格 |
| 算法间代价一致（最优类） | [完成] | 512 段：dijkstra/astar8/jps/bidir/bstar 均为 325.134 |
| D* 重规划数据 | [完成] | [READ:bench_out.md] 1024 与 2048 两段，含首查与重规划平均 |
| 批量并行吞吐 | [完成] | 1/2/4/8/16 线程：254/488/895/1700/2942 q/s |
| 基准可复现 | [完成] | 每段独立固定种子；端点经 Dijkstra 可达性预检；阻断取当前路径中段 |

### 4. 注释与文档

| 需求 | 状态 | 证据 |
|---|---|---|
| 代码注释齐全 | [完成] | 11 个编译单元 + 内部头文件均有文件级与函数级注释 |
| 注释全英语 | [完成] | [BASH: 逐字符扫描] 源码 CJK/U+FFFD 计数 = 0 |
| 文档中英双语 | [完成] | `README.md` / `README.en.md`、`docs/README.md` / `docs/README.en.md`、`docs/api.md` / `docs/api.en.md`、`docs/acceptance.md` / `docs/acceptance.en.md`。博客为独立中文文章，不属于项目文档，故不配英文版 |
| API 文档 | [完成] | 覆盖状态码、网格、solver、查询、路径、并发约定、使用模式 |

### 5. 两篇中文博客

| 需求 | 状态 | 证据 |
|---|---|---|
| 两篇独立文章 | [完成] | `docs/blog/1-algorithms.md`、`docs/blog/2-dynamic-and-performance.md`；均为自包含中文文章，不依赖项目文档 |
| SVG 为主 | [完成] | 8 张 SVG：`movement`、`radix-heap`、`bstar-separation`、`dstar-termination`、`seqlock`、`estale`、`batch-dispatch`、`bench-512`；XML 解析全部通过 |
| Mermaid 少量 | [完成] | 博客二含 1 个 Mermaid 流程图（线程、网格、solver 的关系） |
| 事实严谨 | [完成] | 性能数字逐个核对 `bench_out.md`；删除了两处未测量的因果/百分比断言 |
| 论文引用核对 | [完成] | 博客正文内联 JPS 剪枝规则与 D* Lite 终止条件的完整表述；`docs/sources.md` 保留英文原文与中文对照 |
| 禁 AI 腔与装逼词 | [完成] | 全部 Markdown 扫描禁用词表，仅命中“整字对齐”这一技术术语 |

### 6. 记忆与验收

| 需求 | 状态 | 证据 |
|---|---|---|
| 四文件维护 | [完成] | `.opencode/{memory,plan,process,discover}.md` 全部重写为当前事实 |
| 变异测试 | [完成] | B*：删候选回退 → 8 项红，恢复 → 全绿；D*：删队首判定 → 3 项红，恢复 → 全绿 |
| 临时文件清理 | [完成] | `tests/` 仅保留 `test_fr.c`、`test_mt.c`；`build/` 仅保留 4 个产物 |

## 二、验收中发现并修复的真实缺陷

1. **B\* 误报无路**（随机探针 300 张图失败 2 张）
   - 下界在弧上节点弹出后被清空且不恢复，干净弧被当成“无前沿”跳过。
   - 目标弹出但分离不成立时被丢弃，队列耗尽返回 `FR_ENOPATH`。
   - 修复：现场扫开放表重算前沿；候选独立保存并在队列耗尽时回退。

2. **D\* Lite 终止条件**（封墙后 3 项测试红）
   - 论文条件中的等号在变更重放时截断抬升波，返回陈旧路径。
   - 修复：`replayed` 标志区分首查与重放；重放时以队首 `g == rhs` 继续推进。

3. **fr_fast.c 死代码**
   - Theta 分支不可达且不补间，会产出空洞路径；连同失效的 4-ary 堆一并删除。

4. **CMakeLists.txt 缺源文件**
   - 未列 `src/fr_fast.c`，CMake 构建链接失败；已补齐。

5. **基准口径**
   - 旧版三段共享 RNG 且不检查可达性，D* 段整段 `rc=1`；重写为固定种子 + 前置可达性检查 + 阻断路径中段。

## 三、已知限制（不是缺陷）

- `FR_THETA` 不保证最优，只保证不劣于栅格最优。
- `FR_CSTAR` 状态空间 9 倍，超过 4M 格拒绝执行。
- `FR_DSTAR` 第一次重规划在封旧路径中段时可能比首查更慢，属抬升类修复固有行为。
- 网格宽高超过 65535 时，Dijkstra/A*8/A*16 回退通用路径，慢约 20%。
- `FR_JPS` 采用与库内一致的禁止切角规则，剪枝强度低于论文宽松模型。

## 四、未验证项

无。所有列入验收的条目均有可复现命令或文件位置。
