# libfr 文档索引

[English](README.en.md)

所有文档都有中英两版，顶部互相链接。代码注释只有英文。

## 入口

| 文档 | 中文 | 英文 | 内容 |
|---|---|---|---|
| 项目说明 | [README.md](../README.md) | [README.en.md](../README.en.md) | 算法表、构建、并发约定、性能摘要、限制 |
| API 参考 | [api.md](api.md) | [api.en.md](api.en.md) | 状态码、网格、求解器、查询、路径、并发 |
| 验收报告 | [acceptance.md](acceptance.md) | [acceptance.en.md](acceptance.en.md) | 逐条需求与证据 |

## 数据与出处

| 文件 | 内容 |
|---|---|
| [../bench_out.md](../bench_out.md) | 基准原始输出，所有性能数字的出处 |
| [sources.md](sources.md) | 论文原文摘录与中文对照 |

## 阅读顺序

想理解实现：README 的算法表给出每个算法的定位，API 参考给出调用顺序与并发
约束；每个结论的证据在验收报告里。

想复核结论：验收报告列出每条需求的证据，`bench_out.md` 是可复现的原始输出。

## 约定

- 代码注释、标识符、提交信息用英文。
- 面向人的说明文档用中文，配同结构英文版。
- 性能数字只来自 `bench_out.md`，不手写。
- 论文引用只来自 `sources.md` 的原文摘录。
