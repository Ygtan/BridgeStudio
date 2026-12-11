#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""3D 模型**分区加密**（把既有单元一分为 k），结构形状与拓扑不变。

为什么需要它
------------
"把单元数放大 3 倍"有两种完全不同的做法：

1. **改建模参数重建**（例如斜拉桥的 ``panel/3``、桁架的 ``n_panel*3``）：
   吊杆/斜拉索的**锚固位置随参数移动**，结构已经不是原来那座桥。位移变化里
   混着"离散误差"和"结构改变"两件事，无法用来验证前处理是否通用。实测
   斜拉 60m 族给 ``n_elem=36`` 时锚点从 12 个变 36 个，早就不是同一结构。
2. **把每一段既有单元沿自身轴线一分为 k**（本模块）：原节点一个不动、
   缆索/吊杆的连接关系一个不动，只在原单元内部插入共线节点。**几何多段线
   逐点相同**，所以结构形状不变，改变的只有离散密度。

第 2 种才是"增加单元数量"的正确含义，也是判断前处理是否通用的正确实验：
同一个物理模型、同一组荷载，只改单元数，结果必须收敛到同一个值。

口径（写死在代码里，不靠调用者自觉）
------------------------------------
- **可细分**：``BEAM`` / ``BEAM7``。2 节点梁单元多一个中间节点仍是稳定的
  （6 自由度、有弯曲刚度），刚度矩阵一致、荷载一致时节点位移在 EB 梁下
  是**精确**的（Hermite 形函数能再现三次解）。
- **不细分** ``CABLE`` / ``TRUSS``：
  * 索：非线性通道（``cable_solver``）按只受拉 + 垂度/Ernst 处理，单元长度
    本身就是垂度参数，人为截断反而改变索的力学行为；要模拟悬链线应当给
    找形体系而不是切直杆。
  * 桁架杆：轴力杆只有轴向刚度，中间节点在横向**没有刚度**，一插就是机构
    （整体刚度矩阵奇异），不是"更细"而是"坏了"。
- **不细分** ``SPRING`` / ``MASS`` / ``DAMP`` / ``INERTER``：离散单元无长度
  概念，切开没有意义。

引用重映射（做不到就报错，绝不静默少算）
----------------------------------------
加密会改变单元号集合，所有按单元号引用的字段都必须跟着改：
``stages[].activate/deactivate``、``elem_loads``、``self_weights``、
``cable_bridge.deck_e0/e1``。节点号一个不动，所以节点类引用（``loads`` /
``boundaries`` / ``ces`` / ``influences`` / ``lanes`` / ``ctrl_node`` /
``tower1/2``）天然有效。

无法精确表达的情形**直接 ValueError**（不是警告）：单元温度（按单元号选择，
切开后选择集合含义变了）、阶段预应力（``elems`` 是一条共线束链，切开会让
同一个 P 作用 k 次）、``tensions``/``unstrained`` 指向被切开的单元。
"""
from __future__ import annotations

import math
from typing import Callable, Iterable

from model_spec_3d import (
    Element3D, ElemLoad3D, ModelSpec3D, Node3D, SelfWeight3D,
)

#: 可以安全细分的单元类型（见模块 docstring 的力学理由）。
SUBDIVISIBLE_KINDS: tuple[str, ...] = ("BEAM", "BEAM7")


# ---------------------------------------------------------------- 几何
def _dist(a: Node3D, b: Node3D) -> float:
    return math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))


def _seg_point(a: Node3D, b: Node3D, t: float) -> tuple[float, float, float]:
    return (a.x + (b.x - a.x) * t,
            a.y + (b.y - a.y) * t,
            a.z + (b.z - a.z) * t)


def _point_seg_dist(p: tuple[float, float, float], a: Node3D, b: Node3D) -> float:
    """点到线段的最短距离（非无限直线——否则共线检查会把延长线上的点放过）。"""
    ax, ay, az = a.x, a.y, a.z
    dx, dy, dz = b.x - ax, b.y - ay, b.z - az
    L2 = dx * dx + dy * dy + dz * dz
    if L2 <= 0.0:
        return math.dist(p, (ax, ay, az))
    t = ((p[0] - ax) * dx + (p[1] - ay) * dy + (p[2] - az) * dz) / L2
    t = max(0.0, min(1.0, t))
    return math.dist(p, (ax + dx * t, ay + dy * t, az + dz * t))


def element_kind(model: ModelSpec3D, e: Element3D) -> str:
    return model._etype(e.etype).kind


def kind_counts(model: ModelSpec3D) -> dict[str, int]:
    out: dict[str, int] = {}
    for e in model.elements:
        k = element_kind(model, e)
        out[k] = out.get(k, 0) + 1
    return out


def total_length(model: ModelSpec3D, kinds: Iterable[str]) -> float:
    """指定类型单元的长度之和（m）。加密前后必须逐位相等。"""
    want = set(kinds)
    by_id = {n.id: n for n in model.nodes}
    return sum(_dist(by_id[e.n1], by_id[e.n2])
               for e in model.elements if element_kind(model, e) in want)


def cable_topology(model: ModelSpec3D) -> list[tuple]:
    """缆索/桁架体系的拓扑指纹：``(类型, 端点坐标, 端点坐标)`` 升序列表。

    只按**坐标**记录，不按编号——三角关系才是"桥还是不是原来那座桥"的判据。
    """
    by_id = {n.id: n for n in model.nodes}
    out = []
    for e in model.elements:
        k = element_kind(model, e)
        if k in SUBDIVISIBLE_KINDS:
            continue
        a, b = by_id[e.n1], by_id[e.n2]
        p = (round(a.x, 12), round(a.y, 12), round(a.z, 12))
        q = (round(b.x, 12), round(b.y, 12), round(b.z, 12))
        out.append((k, min(p, q), max(p, q)))
    return sorted(out)


# ---------------------------------------------------------------- 加密
def subdivide_model(model: ModelSpec3D, k: int = 3, *,
                    kinds: Iterable[str] = SUBDIVISIBLE_KINDS,
                    where: Callable[[ModelSpec3D, Element3D], bool] | None = None,
                    ) -> tuple[ModelSpec3D, dict]:
    """把每个可细分单元沿轴向等分为 ``k`` 段，返回 ``(新模型, 报告)``。

    参数
    ----
    k : int
        每段切成几份（2 = 一分为二 …）。
    kinds : 可细分类型，默认 ``BEAM`` / ``BEAM7``。
    where : 可选谓词，只切满足条件的单元（例如只切桥面线：``lambda m, e: ...``）。

    返回的模型：
    - **原有节点一个不动**（id 与坐标逐位相同）；
    - 原单元 id 保留给第 1 段，其余 k−1 段用新 id（``max+1`` 起）；
    - 新节点 id 同样接在最大节点号之后，坐标是原单元轴线上的等分点；
    - 单元素属性（``etype`` / ``k0y/k0z`` / ``k0_age`` / ``alpha`` / ``h`` /
      离散参数）原样复制到每段。
    """
    if k < 2:
        raise ValueError(f"k 必须 ≥2（当前 {k}）")
    kinds = set(kinds)
    m = model.model_copy(deep=True)
    node_by_id = {n.id: n for n in m.nodes}
    kind_of = {t.id: t.kind for t in m.etypes}

    targets = [e for e in m.elements
               if kind_of[e.etype] in kinds
               and (where is None or where(m, e))]
    if not targets:
        raise ValueError("没有可细分的单元（检查 kinds / where 条件）")

    # ---- 先做所有"引用不了"的检查，避免改到一半抛异常
    tgt_ids = {e.id for e in targets}
    if m.element_temperatures:
        raise ValueError(
            "模型含 *ELEMENT_TEMPERATURE（按单元号选择）：切开后选择集合的含义"
            "会变，本模块不猜。请先加密、再施加单元温度。")
    for st in m.stages:
        hit = tgt_ids.intersection(st.tensions) | tgt_ids.intersection(st.unstrained)
        if hit:
            raise ValueError(
                f"阶段 {st.id} 的 tensions/unstrained 指向被细分单元 {sorted(hit)}："
                "这两个键是**索**（逐根）语义，切开会把目标索力/下料长度当成 "
                "k 根索各给一遍。请只细分梁，或先把该阶段荷载改成节点力。")
        for ps in st.prestress:
            hit = tgt_ids.intersection(ps.elems)
            if hit:
                raise ValueError(
                    f"阶段 {st.id} 的预应力束 elems 含被细分单元 {sorted(hit)}："
                    "等效荷载按单元链施加，切开会让同一个 P 作用 k 次。")

    next_node = max(n.id for n in m.nodes) + 1 if m.nodes else 1
    next_elem = max(e.id for e in m.elements) + 1 if m.elements else 1
    new_nodes: list[Node3D] = []
    new_elems: list[Element3D] = []
    map_elem: dict[int, list[int]] = {}

    for e in m.elements:
        if e.id not in tgt_ids:
            new_elems.append(e)
            map_elem[e.id] = [e.id]
            continue
        a, b = node_by_id[e.n1], node_by_id[e.n2]
        if _dist(a, b) <= 0.0:
            raise ValueError(f"单元 {e.id} 长度为零，无法细分")
        chain = [e.n1]
        for j in range(1, k):
            t = j / k
            x, y, z = _seg_point(a, b, t)
            new_nodes.append(Node3D(id=next_node, x=x, y=y, z=z))
            chain.append(next_node)
            next_node += 1
        chain.append(e.n2)
        ids: list[int] = []
        for j in range(k):
            sub = e.model_copy(deep=True)
            sub.n1, sub.n2 = chain[j], chain[j + 1]
            if j > 0:
                sub.id = next_elem
                next_elem += 1
            new_elems.append(sub)
            ids.append(sub.id)
        map_elem[e.id] = ids

    m.nodes = list(m.nodes) + new_nodes
    m.elements = new_elems

    # ---- 单元号引用重映射
    def expand(ids: Iterable[int]) -> list[int]:
        out: list[int] = []
        for i in ids:
            out.extend(map_elem.get(i, [i]))
        return out

    for st in m.stages:
        if st.activate:
            st.activate = expand(st.activate)
        if st.deactivate:
            st.deactivate = expand(st.deactivate)

    if m.elem_loads:
        out: list[ElemLoad3D] = []
        for ld in m.elem_loads:
            lo = ld.e_from
            hi = ld.e_to if ld.e_to is not None else ld.e_from
            for eid in range(lo, hi + 1):
                ids = map_elem.get(eid, [eid])
                if len(ids) == 1:
                    out.append(ElemLoad3D(e_from=eid, e_to=None, dir=ld.dir,
                                          q1=ld.q1, q2=ld.q2))
                    continue
                # 段内强度按参数线性插值：q(t)=q1+(q2−q1)·t，切开后每段
                # 的 q1'/q2' 取原函数的端点值 —— 分段线性函数与原函数
                # **逐点相同**，等效节点荷载因此也完全相同。
                n = len(ids)
                for j, sub_id in enumerate(ids):
                    qa = ld.q1 + (ld.q2 - ld.q1) * (j / n)
                    qb = ld.q1 + (ld.q2 - ld.q1) * ((j + 1) / n)
                    out.append(ElemLoad3D(e_from=sub_id, e_to=None, dir=ld.dir,
                                          q1=qa, q2=qb))
        m.elem_loads = out

    if m.self_weights:
        out_w: list[SelfWeight3D] = []
        for sw in m.self_weights:
            if sw.who.strip().upper() == "ALL":
                out_w.append(sw)
                continue
            eid = int(sw.who)
            for sub_id in map_elem.get(eid, [eid]):
                out_w.append(SelfWeight3D(who=str(sub_id), rule=sw.rule,
                                          value=sw.value))
        m.self_weights = out_w

    cb = m.cable_bridge
    if cb is not None:
        # 桥面单元号区间：新 id 都大于旧最大号，区间上界必须放宽，否则
        # 加密段会掉出"桥面"判定（报告里的梁轴力会少掉 2/3 的单元）。
        hit = [i for i in map_elem if len(map_elem[i]) > 1
               and cb.deck_e0 <= i <= cb.deck_e1]
        if hit:
            cb.deck_e0 = min([cb.deck_e0] + [min(map_elem[i]) for i in hit])
            cb.deck_e1 = max([cb.deck_e1] + [max(map_elem[i]) for i in hit])

    report = dict(
        k=k,
        n_nodes_before=len(model.nodes), n_nodes_after=len(m.nodes),
        n_elem_before=len(model.elements), n_elem_after=len(m.elements),
        n_subdivided=len(targets),
        added_nodes=len(new_nodes), added_elems=len(m.elements) - len(model.elements),
        kinds_before=kind_counts(model), kinds_after=kind_counts(m),
        map_elem=map_elem,
    )
    return m, report


# ---------------------------------------------------------------- 不变量
def check_invariants(base: ModelSpec3D, fine: ModelSpec3D, report: dict) -> list[dict]:
    """加密前后必须成立的结构不变量（几何 + 拓扑），逐条返回判定。

    这里只查"结构有没有变"，数值收敛在验证脚本里另判——两件事不能混。
    """
    chk: list[dict] = []

    def add(name: str, ok: bool, detail: str) -> None:
        chk.append(dict(name=name, ok=bool(ok), detail=detail))

    bnode = {n.id: n for n in base.nodes}
    fnode = {n.id: n for n in fine.nodes}

    # 1) 原有节点逐位保留
    bad = []
    for nid, nb in bnode.items():
        nf = fnode.get(nid)
        if nf is None or (nf.x, nf.y, nf.z) != (nb.x, nb.y, nb.z):
            bad.append(nid)
    add("原有节点 id 与坐标逐位不变", not bad,
        f"{len(bnode)} 个节点，异常 {len(bad)} 个" + (f"（{bad[:5]}）" if bad else ""))

    # 2) 缆索/桁架拓扑不变（按坐标三角关系，不看编号）
    tb, tf = cable_topology(base), cable_topology(fine)
    add("缆索/吊杆/桁架拓扑不变", tb == tf,
        f"非梁单元 {len(tb)} 根；指纹{'一致' if tb == tf else '不一致'}"
        + ("" if tb == tf else f"（新增 {len(set(tf) - set(tb))}、丢失 {len(set(tb) - set(tf))}）"))

    # 3) 新增节点全部落在原单元轴线上（共线 → 几何多段线不变）
    worst, worst_id = 0.0, 0
    n_new = 0
    for nid, nf in fnode.items():
        if nid in bnode:
            continue
        n_new += 1
        p = (nf.x, nf.y, nf.z)
        d = min(_point_seg_dist(p, bnode[e.n1], bnode[e.n2])
                for e in base.elements)
        if d > worst:
            worst, worst_id = d, nid
    add("新增节点落在原单元轴线上", worst <= 1e-9,
        f"新增 {n_new} 点，最大偏离 {worst:.2e} m" + (f" @ N{worst_id}" if worst else ""))

    # 4) 长度守恒（同一批单元切前后总长不变）
    kinds = set(report.get("kinds_before", {})) & set(SUBDIVISIBLE_KINDS)
    if kinds:
        lb, lf = total_length(base, kinds), total_length(fine, kinds)
        add("梁单元总长度不变", abs(lf - lb) <= 1e-9 * max(1.0, lb),
            f"{lb:.6f} → {lf:.6f} m（Δ={lf - lb:+.2e}）")

    # 5) 单元数：n 段切成 k 段 → 总数 = n_old + (k−1)·n_subdivided
    k = report["k"]
    nb = sum(1 for e in base.elements if element_kind(base, e) in kinds)
    nf = sum(1 for e in fine.elements if element_kind(fine, e) in kinds)
    nsub = report["n_subdivided"]
    expect = nb + (k - 1) * nsub
    add(f"被切单元数严格 ×{k}", nf == expect,
        f"{nb} → {nf}（切了 {nsub} 段，应得 {nb}+{k - 1}×{nsub}={expect}）")

    # 6) 非梁单元一根没动
    other_b = [e.id for e in base.elements
               if element_kind(base, e) not in kinds]
    other_f = [e.id for e in fine.elements
               if element_kind(fine, e) not in kinds]
    add("非梁单元一根不多不少", other_b == other_f,
        f"{len(other_b)} → {len(other_f)}"
        + ("" if other_b == other_f else "（编号集合已变）"))

    return chk


# ---------------------------------------------------------------- 锚点间距
def anchor_deck_nodes(model: ModelSpec3D) -> list[int]:
    """索/吊杆在桥面上的**锚固节点**（吊杆下端 + 斜拉索梁端），按 x 排序。

    悬索/协作体系取 ``cb.hangers`` 与附加索面；斜拉取 ``cb.cables`` 的梁端
    （``anchor=0`` 时与内核同口径：取 z 较低的那端）。没有 ``cable_bridge``
    的线性模型（例如 ``ansys_bridge_cable`` 的简化斜拉桥）返回空表。
    """
    cb = model.cable_bridge
    if cb is None:
        return []
    by_id = {n.id: n for n in model.nodes}
    elem_by_id = {e.id: e for e in model.elements}

    def low_end(e):
        a, b = by_id[e.n1], by_id[e.n2]
        return e.n1 if a.z <= b.z else e.n2

    nodes: set[int] = set()
    for eid in list(cb.hangers) + [h for p in cb.planes for h in p.hangers]:
        e = elem_by_id.get(eid)
        if e is not None:
            nodes.add(low_end(e))
    for c in cb.cables:
        e = elem_by_id.get(c.elem)
        if e is None:
            continue
        pick = c.anchor
        nodes.add(pick if pick in (e.n1, e.n2) else low_end(e))
    return sorted(nodes, key=lambda i: (by_id[i].x, by_id[i].y))


#: 旧名保留（早期版本只处理吊杆；语义已扩展到斜拉索锚点）。
hanger_deck_nodes = anchor_deck_nodes


def nodes_between_anchors(model: ModelSpec3D) -> list[int]:
    """相邻锚点之间、桥面线上的节点数（不含锚点本身），按 x 升序。

    这是"吊杆之间至少有一个节点"这条建模规则的直接度量：返回全 0 说明桥面
    只在吊杆/索锚处离散，主梁单元长度 = 锚点间距，弯曲变形被严重低估。
    ``suspension`` / ``combo`` 建造器的基准模型实测就是全 0。
    """
    hs = anchor_deck_nodes(model)
    if len(hs) < 2:
        return []
    by_id = {n.id: n for n in model.nodes}
    deck = [n for n in model.nodes if abs(n.z) <= 1e-6]
    out: list[int] = []
    for a, b in zip(hs, hs[1:]):
        xa, xb = by_id[a].x, by_id[b].x
        lo, hi = (xa, xb) if xa <= xb else (xb, xa)
        out.append(sum(1 for n in deck if lo < n.x < hi))
    return out


nodes_between_hangers = nodes_between_anchors


# ---------------------------------------------------------------- 建模规则
def deck_element_ids(model: ModelSpec3D) -> list[int]:
    """两端都在桥面线（``z≈0``）的单元 —— 主梁/加劲梁/梁格纵梁。"""
    from result_3d import deck_node_ids
    deck = deck_node_ids(model)
    return [e.id for e in model.elements if e.n1 in deck and e.n2 in deck]


def deck_k_for_rule(model: ModelSpec3D, min_between: int = 1) -> int:
    """为使"相邻锚点之间至少 ``min_between`` 个节点"，桥面单元需要切成几段。

    每个区间当前有 ``c`` 个中间节点（即 ``c+1`` 段），整体切成 ``k`` 段后
    中间节点变成 ``k·(c+1) − 1``，故 ``k ≥ (min_between+1)/(c+1)``，取各区间
    最大值。没有锚点时按 ``min_between+1`` 兜底。
    """
    counts = nodes_between_anchors(model)
    if not counts:
        return min_between + 1
    need = min_between + 1
    return max(1, math.ceil(need / min(c + 1 for c in counts)))


def refine_deck(model: ModelSpec3D, k: int | None = None, *,
                min_between: int = 1) -> tuple[ModelSpec3D, dict]:
    """只切桥面（主梁）单元，使吊杆/斜拉索之间至少 ``min_between`` 个节点。

    ``k=None`` 时按 :func:`deck_k_for_rule` 自动定 k；给了 ``k`` 就按给定值。
    索承体系里塔柱、缆索、吊杆一律不动——这正是"加密主梁但不改拓扑"。
    """
    want = deck_element_ids(model)
    if not want:
        raise ValueError("模型里没有桥面单元（两端 z≈0），无法按吊杆规则加密")
    if k is None:
        k = deck_k_for_rule(model, min_between)
    want_set = set(want)
    return subdivide_model(model, k, where=lambda m, e: e.id in want_set)
