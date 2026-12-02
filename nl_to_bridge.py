"""ModelSpec -> BridgeSpec 映射层（单一真源：ModelSpec）。

背景
----
本项目有两条「自然语言 -> 模型」路径：

* ``nl_parser.parse_full()`` 产出 :class:`~model_spec.ModelSpec`（总长语义，
  支座按沿轴线坐标定位）——解析正确，是界面与校核链实际使用的路径；
* ``bridge_spec.parse_bridge_nl()`` 直接产出 :class:`~bridge_spec.BridgeSpec`，
  但其正则把「两跨」「40m」误判（实测同一句话得到 60 m / 3 跨），
  **不能**作为映射真源。

本模块只做一件事：把已经解析好的 ``ModelSpec`` 忠实映射成 ``BridgeSpec``，
使 ``ModelSpec`` 成为建模的唯一真源。映射层不改内核、不联网、不猜语义；
遇到无法精确表达工况（局部均布、非等跨支座、弹簧支座）时**显式登记**，
不假装听懂——与项目一贯的「抓不到就列默认值」口径一致。

设计约束
--------
* ``n_elem`` 默认 ``10 * n_spans``（每跨 10 单元），保证中间支座落在节点上，
  并逐位复现 CB01 归档（2 跨 -> 20 单元）；存在显式位置语义时按分数精确
  对齐网格（如 15 m 支座在 40 m 梁上取 24 单元而非就近 16 m 节点）；
* 自重默认不计（``gravity=0.0``）：自然语言没提自重时与闭式解锚点一致；
  需要时由调用方 ``self_weight=True`` 显式开启；
* ``point`` 荷载按位置落到最近节点的竖向自由度（dof=2），不使用
  ``build_beam_bridge(point_kN=...)`` 的「全桥中点」固定语义。
* 阶段 N 起，非等跨支座与局部 UDL 真正落地到 BridgeSpec（在 build 之后
  覆盖容器）；全跨/等跨句法仍走原路径，既有归档逐位不变。
"""
from __future__ import annotations

from fractions import Fraction
from math import ceil, gcd
from typing import Optional

from model_spec import ModelSpec
from bridge_spec import (BoundaryDef, BridgeSpec, ElemLoadDef, ElementTempDef,
                         NodalLoadDef, build_beam_bridge, _nearest_node)

_EPS = 1e-9


def _lcm(a: int, b: int) -> int:
    return a // gcd(a, b) * b


def _positions_need_landing(ms: ModelSpec) -> bool:
    """支座位置是否非等跨（需要落到显式节点）。"""
    if not ms.supports:
        return False
    xs = sorted(s.position for s in ms.supports)
    if len(xs) != ms.n_spans + 1:
        return True
    return any(abs(x - ms.length * i / ms.n_spans)
               > max(_EPS, ms.length * 1e-6)
               for i, x in enumerate(xs))


def _partial_udl(ms: ModelSpec) -> list[tuple[float, float, float]]:
    """局部 UDL 列表 [(start, end, value_kN_per_m)]；全跨段返回空。"""
    out: list[tuple[float, float, float]] = []
    for ld in ms.loads:
        if ld.type != "udl":
            continue
        s = 0.0 if ld.start is None else float(ld.start)
        e = float(ms.length) if ld.end is None else float(ld.end)
        if s > _EPS or e < ms.length - _EPS:
            out.append((s, e, float(ld.value)))
    return out


def _aligned_n_elem(ms: ModelSpec, minimum: int) -> int:
    """求最小 n_elem（>= minimum，且为 n_spans 倍数）使支座与 UDL 端点落在网格上。

    用 Fraction 精确算分母，避免 15 m 在 40 m 梁上被就近到 16 m 节点；
    对既有等跨/全跨句法求出的值与 ``10 * n_spans`` 相同，故归档哈希不变。
    """
    length = Fraction(str(ms.length))
    targets = {Fraction(0), length}
    for sup in ms.supports:
        p = Fraction(str(sup.position))
        if 0 <= p <= length:
            targets.add(p)
    for s, e, _ in _partial_udl(ms):
        for v in (s, e):
            p = Fraction(str(v))
            if 0 <= p <= length:
                targets.add(p)
    den = 1
    for p in targets:
        den = _lcm(den, (p / length).denominator)
    step = _lcm(den, max(1, int(ms.n_spans)))
    return int(ceil(minimum / step) * step)


def _full_span_udl(ms: ModelSpec, notes: list[str], *, landed: bool = False) -> float:
    """汇总全跨 UDL（kN/m）；局部 UDL 由映射层落地，不再合并按全跨算。"""
    total = 0.0
    for ld in ms.loads:
        if ld.type != "udl":
            continue
        partial = ((ld.start is not None and ld.start > _EPS) or
                   (ld.end is not None and ld.end < ms.length - _EPS))
        if partial:
            if not landed:
                notes.append(
                    f"均布荷载区间 {ld.start}~{ld.end} m 无法落地：仍按全跨 "
                    f"{ld.value:g} kN/m 处理（局部 UDL 需另建验证算例）")
            continue
        total += abs(ld.value)
    return total


def _check_supports(ms: ModelSpec, n_spans: int, notes: list[str],
                    *, landed: bool = False) -> None:
    """校验支座；无法落地时登记降级 note，落地成功只记等价性说明。"""
    if not ms.supports:
        return
    xs = sorted(s.position for s in ms.supports)
    if len(xs) != n_spans + 1:
        notes.append(
            f"支座数 {len(xs)} 与 {n_spans} 跨连续梁预期 {n_spans + 1} 个不一致，"
            "按等跨布置展开（非等跨支座需另建验证算例）")
        return
    if _positions_need_landing(ms) and not landed:
        notes.append(
            f"支座位置 {[round(x, 3) for x in xs]} 无法对齐节点网格："
            "按等跨布置展开（非等跨支座需另建验证算例）")
        return
    fixed = [s.position for s in ms.supports if s.type == "fixed"]
    if fixed:
        notes.append(
            "固支/滚动支座的横向约束语义在 2D 竖向弯曲下与铰支等价，"
            "统一由 build_beam_bridge 处理")


def model_spec_to_kwargs(ms: ModelSpec, *, n_elem: Optional[int] = None,
                         self_weight: bool = False,
                         notes: Optional[list[str]] = None
                         ) -> tuple[dict, list[str]]:
    """把 ``ModelSpec`` 映射成 ``build_beam_bridge`` 的关键字参数。

    返回 ``(kwargs, notes)``；``notes`` 记录所有默认值与降级处理。
    """
    nt = notes if notes is not None else []
    ns = int(ms.n_spans)
    if ns < 1:
        raise ValueError("n_spans 必须 >= 1")
    # 有显式位置语义时按分数精确对齐网格；等跨/全跨句法得到的 ne 与
    # 原 10*ns 完全相同，既有归档逐位不变。
    if n_elem:
        ne = int(n_elem)
    elif _positions_need_landing(ms) or _partial_udl(ms):
        ne = _aligned_n_elem(ms, 10 * ns)
    else:
        ne = 10 * ns
    if ne < 4:
        raise ValueError("n_elem 必须 >= 4")
    landed = _positions_need_landing(ms) or bool(_partial_udl(ms))
    _check_supports(ms, ns, nt, landed=landed)
    udl = _full_span_udl(ms, nt, landed=landed)

    sec = ms.section
    kw = dict(
        span=float(ms.length),
        n_spans=ns,
        n_elem=ne,
        shape=sec.shape,
        h=float(sec.h),
        b=float(sec.b),
        material=ms.material_name,
        udl_kN=udl,
        gravity=-9.81 if self_weight else 0.0,
        # 车道荷载：ModelSpec.lane 由 nl_parser 从文本识别（含否定式）。
        # 开启后 build_beam_bridge 生成 Lane2D，内核写 *LANE_LOAD CODE=JTG_D60，
        # qk=10.5 kN/m、Pk 内插、冲击系数均由内核按规范填，Python 不重复实现。
        lane=bool(getattr(ms, "lane", False)),
    )
    if kw["lane"]:
        if getattr(ms, "lane_pk_main", False):
            nt.append("已启用 JTG D60 车道荷载，Pk 按主跨跨径内插"
                      "（显式 Q/P，冲击系数仍由内核按频率自动算）")
        else:
            nt.append("已启用 JTG D60 车道荷载（qk/Pk/冲击由内核按规范填）")
    if sec.tw is not None:
        kw["tw"] = float(sec.tw)
    if sec.tf is not None:
        kw["tf"] = float(sec.tf)
    if not self_weight:
        nt.append("未声明自重，gravity=0（与均布荷载闭式解锚点一致）")
    return kw, nt


def model_spec_to_bridge(ms: ModelSpec, *, n_elem: Optional[int] = None,
                         self_weight: bool = False,
                         notes: Optional[list[str]] = None
                         ) -> tuple[BridgeSpec, list[str]]:
    """一句话解析后的 ``ModelSpec`` -> ``BridgeSpec``（完整映射）。

    集中力按坐标落到最近节点（dof=2，向下为负），返回时一并写入 spec。
    """
    nt = notes if notes is not None else []
    kw, nt = model_spec_to_kwargs(ms, n_elem=n_elem,
                                  self_weight=self_weight, notes=nt)
    spec = build_beam_bridge(**kw)
    ne = int(kw["n_elem"])

    # ---- 温度荷载（opt-in）：ModelSpec 为真源，忠实映射到 BridgeSpec ----
    if getattr(ms, "uniform_temperature", None) is not None:
        spec.uniform_temperature = float(ms.uniform_temperature)
    for t in getattr(ms, "element_temperatures", []):
        spec.element_temperatures.append(ElementTempDef(
            elements=t.elements, kind=t.kind, dT=float(t.dT)))
    if spec.uniform_temperature is not None or spec.element_temperatures:
        nt.append("温度荷载已映射到 BridgeSpec（FEM-Eigen 2D opt-in，默认零污染）")

    # ---- 阶段 S：Pk 按主跨跨径内插（opt-in，默认关，零污染） ----
    # 内核 applyJtgD60LaneLoads2D 用车道首尾节点距作 Pk 的 L；多跨连续梁
    # 按主跨取值是工程惯例。开启后由 BridgeStudio 按与内核同式的 JTG D60
    # 公式算出 Pk，写显式 Q/P 且 code=""（autoCode=false，内核不覆盖）。
    # μ 仍由内核 resolveLaneImpact2D 按竖向一阶频率自动算，Python 不重算。
    if getattr(ms, "lane_pk_main", False) and spec.lanes:
        from bridge_spec import JTG_D60_QK_KN_M, jtg_d60_pk_kn
        main_span = float(ms.main_span_m)
        pk_kn = jtg_d60_pk_kn(main_span)
        for ln in spec.lanes:
            ln.code = ""
            ln.q = -JTG_D60_QK_KN_M * 1000.0
            ln.p = -pk_kn * 1000.0
        nt.append(
            f"Pk 主跨口径生效：主跨 {main_span:g} m -> Pk {pk_kn:g} kN"
            "（显式 Q=-10500 N/m 与 P，code=\"\"；μ 仍由内核自动算）")

    # ---- 阶段 N：非等跨支座落地（覆盖 build 的等跨 boundaries） ----
    if _positions_need_landing(ms) and len(ms.supports) == ms.n_spans + 1:
        new_bounds: list[BoundaryDef] = []
        for sup in sorted(ms.supports, key=lambda s: s.position):
            nid = int(round(float(sup.position) / float(ms.length) * ne)) + 1
            nid = max(1, min(ne + 1, nid))
            # 沿用 build_beam_bridge 的既有口径：仅左端约束 UX+UY，
            # 其余（含右端）只约束 UY；2D 竖向弯曲下 fixed 与 pinned 等价。
            dofs = "1-2" if nid == 1 else "2"
            new_bounds.append(BoundaryDef(node=nid, dofs=dofs, value=0.0,
                                          k=float(sup.k)))
        spec.boundaries = new_bounds
        nt.append(
            "非等跨支座已落地到节点 "
            + "/".join(f"{b.node}({round((b.node-1)*ms.length/ne, 3):g}m)"
                       for b in new_bounds))

    # ---- 阶段 B4：弹簧刚度 k 落地（等跨路径；非等跨已在上方落地） ----
    if not _positions_need_landing(ms):
        springs = [s for s in ms.supports if float(s.k) > 0.0]
        if springs:
            for sup in springs:
                nid = int(round(float(sup.position) / float(ms.length) * ne)) + 1
                hit = next((b for b in spec.boundaries if b.node == nid), None)
                if hit is None:
                    nt.append(f"弹簧支座 {sup.position:g}m 无对应边界节点，未落地")
                    continue
                hit.k = float(sup.k)
            nt.append("弹性支座刚度已落地："
                      + "/".join(f"{s.position:g}m K={s.k:g}N/m" for s in springs))

    # ---- 阶段 N：局部 UDL 落地为多条 ElemLoadDef（N/m，向下为负） ----
    partial = _partial_udl(ms)
    if partial:
        segs: list[ElemLoadDef] = []
        for s, e, q in partial:
            ef = max(1, int(round(s / ms.length * ne)) + 1)
            et = min(ne, int(round(e / ms.length * ne)))
            if ef > et:
                nt.append(f"均布荷载区间 {s:g}~{e:g} m 不足一个单元，已跳过")
                continue
            segs.append(ElemLoadDef(e_from=ef, e_to=et, q=-abs(q) * 1000.0))
        # 保留 build 可能生成的全跨段，追加局部段（两条段互不重叠）。
        spec.elem_loads.extend(segs)
        nt.append(
            "局部 UDL 已落地为单元区间 "
            + "/".join(f"{g.e_from}-{g.e_to}({-g.q/1000:g}kN/m)" for g in segs))

    for ld in ms.loads:
        if ld.type != "point":
            continue
        # 无位置标记时不静默丢荷载：按全桥跨中落点（与 build_beam_bridge
        # 的 point_kN 语义一致），并把默认值写进 notes 交界面显示。
        if ld.position is None:
            pos = float(ms.length) / 2.0
            nt.append(
                f"集中力 {ld.value:g} kN 未写位置：按跨中 {pos:g} m 处理（默认值）")
        else:
            pos = float(ld.position)
        nid = _nearest_node(spec.nodes, pos, 0.0)
        spec.nodal_loads.append(
            NodalLoadDef(node=nid, dof=2, value=-abs(float(ld.value)) * 1000.0))
        nt.append(
            f"集中力 {ld.value:g} kN @ {pos:g} m -> 最近节点 {nid}")
    return spec, nt


# ---------------------------------------------------------------- 自检
if __name__ == "__main__":
    import sys
    from nl_parser import parse_full

    text = ("40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 均布荷载 20kN/m"
            if len(sys.argv) < 2 else " ".join(sys.argv[1:]))
    ns: list[str] = []
    spec, ns = model_spec_to_bridge(parse_full(text, ns), notes=ns)
    print("INPUT :", text)
    print("NOTES :", "；".join(ns) or "无")
    print("SPEC  :", spec.summary())
    if "--dat" in sys.argv:
        print(spec.to_dat())
