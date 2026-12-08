# libfr documentation index

[中文](README.cn.md)

Every document has a Chinese and an English version, cross-linked at the top.
Code comments are English only.

## Entry points

| Document | English | Chinese | Contents |
|---|---|---|---|
| Project overview | [README.md](../README.md) | [README.cn.md](../README.cn.md) | Algorithm table, build, concurrency contract, performance summary, limits |
| API reference | [api.md](api.md) | [api.cn.md](api.cn.md) | Status codes, grid, solver, queries, paths, concurrency |
| Acceptance report | [acceptance.md](acceptance.md) | [acceptance.cn.md](acceptance.cn.md) | Per-requirement checklist with evidence |

## Data and sources

| File | Contents |
|---|---|
| [../bench_out.md](../bench_out.md) | Raw benchmark output; every performance number comes from here |
| [sources.md](sources.md) | Paper excerpts with Chinese translations |

## Reading order

Just using it: the build section and the minimal example in the README, then the
API reference.

Understanding it: the algorithm table in the README gives the role of each
algorithm, and the API reference gives the call order and the concurrency
contract. The acceptance report carries the evidence for each claim.

Checking it: the acceptance report lists the evidence for each requirement, and
`bench_out.md` is the reproducible raw output.

## Conventions

- Code comments, identifiers and commit messages are English.
- Human-facing prose is Chinese with a structurally matching English version.
- Performance numbers come only from `bench_out.md`, never typed by hand.
- Paper quotations come only from the excerpts in `sources.md`.

