# 论文原文摘录 / Paper excerpts

[English below / 英文见下半部分](#english)

> 本文件单文件双语对照，不设独立英文版。其他文档的中英对应见
> [文档索引](README.md)。
> This file is bilingual in one document and has no separate English version.
> For the Chinese/English pairing of other documents see the
> [documentation index](README.en.md).

本文件是博客与代码注释中所有论文引用的唯一来源。英文部分是原文逐字摘录，中文
部分是同一段的译文。引用时只引用这里的文本，不凭记忆转述。

The excerpts below are the only source for every paper quotation used in the
posts and in the code comments. The English part is verbatim; the Chinese part is
a translation of the same passage. Cite from here, never from memory.

---

## 中文译文

### JPS（Harabor & Grastien, SoCS 2011 / AI 2012）剪枝规则

> 剪枝规则：给定节点 x，经由父节点 p 到达。若下列任一规则成立，则把 n 从 x 的
> 邻居中剪除：
> 1. 存在一条路径 π0 = ⟨p, y, n⟩ 或 π0 = ⟨p, n⟩，严格短于路径 π = ⟨p, x, n⟩；
> 2. 存在一条路径 π0 = ⟨p, y, n⟩，与 π = ⟨p, x, n⟩ 等长，但 π0 更早使用对角步。

> 当替代路径 π0 不合法、而 π = ⟨p, x, n⟩ 合法时，称 n 为 x 的被迫后继
> （forced successor）。

> 直线跳点：沿正交方向到达的跳点，至少有一个被迫邻居。对角跳点：沿对角方向到达
> 的跳点，(i) 有一个或多个被迫邻居，或 (ii) 是从中可以到达直线跳点或目标的中途
> 转向点。

### Theta*（Daniel et al., JAIR 2010）路径 2 的代价

> 路径 2 由于三角不等式保证不长于路径 1，前提是 s' 与 parent(s) 之间视线可达。

### B*（Berliner, AI 1979）区间与分离

> 每个被扩张的节点带两个值：上界（乐观界）与下界（悲观界）……只要子树内所有
> 节点的界都有效，B* 就会在该子树的根上选出最优弧。

补充（回溯规则与分离条件，来自同一文的表述）：父节点的两个界分别取子节点对应界
的最大值；当某个子节点的下界不劣于其他任一子节点的上界时，该子节点被证明最优。

### D* Lite（Koenig & Likhachev, AAAI 2002）Figure 6 关键行

> CalculateKey 返回 [min(g, rhs) + h(s_start, s) + km, min(g, rhs)]；
> ComputeShortestPath 在 (U.TopKey() <= CalculateKey(s_start) 或
> rhs(s_start) != g(s_start)) 时循环；若 k_old < k_new 则重新插入；否则若
> g > rhs，则 g = rhs 并对前驱调用 UpdateVertex；否则 g_old = g，g = ∞，对
> pred(u) ∪ {u} 中满足 rhs(s) == c(s, u) + g_old 或 s == u 的 s 重算 rhs 并调用
> UpdateVertex(s)。

---

## English

### JPS (Harabor & Grastien, SoCS 2011 / AI 2012) pruning rules

Verbatim from `harabor-grastien-socs12.pdf`:

> Pruning Rules: Given a node x, reached via a parent node p, we prune from the
> neighbours of x any node n for which one of the following rules applies:
> 1. there exists a path pi0 = <p, y, n> or simply pi0 = <p, n> that is strictly
>    shorter than the path pi = <p, x, n>;
> 2. there exists a path pi0 = <p, y, n> with the same length as pi = <p, x, n>
>    but pi0 has a diagonal move earlier than pi.

> when the alternative path pi0 is not valid, but pi = <p, x, n> is, we will
> refer to n as a forced successor of x.

> Straight jump points. Reached by travelling in a cardinal direction these nodes
> have at least one forced neighbour. Diagonal jump points. Reached by travelling
> in a diagonal direction, these nodes have (i) one or more forced neighbours, or
> (ii) are intermediate turning points from which a straight jump point or the
> target can be reached.

### Theta* (Daniel et al., JAIR 2010) cost of Path 2

> ComputeCost considers Path 2 (s -> parent(s) -> s'), "Path 2 is guaranteed to be
> no longer than Path 1 due to the triangle inequality if s' has line of sight to
> parent(s)."

### B* (Berliner, AI 1979) bounds and separation

> Any node that is expanded is assigned two values: an upper (or optimistic) bound
> and a lower (or pessimistic) bound... As long as all nodal bounds in a sub-tree
> are valid, B* will select the best arc at the root of that sub-tree.

Back-up rule and separation condition, as stated in the same paper: a parent's
two bounds are the maximum of the corresponding child bounds; a child is proven
when its lower bound is no worse than the upper bound of every other child.

### D* Lite (Koenig & Likhachev, AAAI 2002) Figure 6 key lines

> CalculateKey returns [min(g,rhs)+h(sstart,s)+km, min(g,rhs)];
> ComputeShortestPath loops while (U.TopKey() <= CalculateKey(sstart) OR
> rhs(sstart) != g(sstart)); if kold < knew re-insert; else if g>rhs then g=rhs
> and UpdateVertex(pred); else gold=g; g=inf; for s in pred(u)+{u} if
> rhs(s)==c(s,u)+gold or s==u: recompute rhs; UpdateVertex(s).

---

## 使用约定 / Conventions

- 引用时必须说明是哪一条规则，不笼统写"论文指出"。
- 译文只作理解辅助；出现分歧以英文原文为准。
- 摘录不得修改措辞，需要补充说明时放在引用块之外。

- Always name the specific rule being cited; never write "the paper says" in
  general.
- The translation is for comprehension only; where they disagree, the English
  text is authoritative.
- Never edit the wording inside a quotation block; put any clarification outside
  it.
