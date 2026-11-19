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
  并逐位复现 CB01 归档（2 跨 -> 20 单元）；
* 自重默认不计（``gravity=0.0``）：自然语言没提自重时与闭式解锚点一致；
  需要时由调用方 ``self_weight=True`` 显式开启；
* ``point`` 荷载按位置落到最近节点的竖向自由度（dof=2），不使用
  ``build_beam_bridge(point_kN=...)`` 的「全桥中点」固定语义。
"""
from __future__ import annotations

from typing import Optional

from model_spec import ModelSpec
from bridge_spec import BridgeSpec, NodalLoadDef, build_beam_bridge, _nearest_node

_EPS = 1e-9


def _full_span_udl(ms: ModelSpec, notes: list[str]) -> float:
    """汇总全跨均布荷载（kN/m）；局部 UDL 显式登记并按全跨处理。"""
    total = 0.0
    for ld in ms.loads:
        if ld.type != "udl":
            continue
        partial = ((ld.start is not None and ld.start > _EPS) or
                   (ld.end is not None and ld.end < ms.length - _EPS))
        if partial:
            notes.append(
                f"均布荷载区间 {ld.start}~{ld.end} m 非全跨：映射层暂按全跨 "
                f"{ld.value:g} kN/m 处理（局部 UDL 需另建验证算例）")
        total += abs(ld.value)
    return total


def _check_supports(ms: ModelSpec, n_spans: int, notes: list[str]) -> None:
    """校验自然语言支座位置与等跨连续梁假定是否一致；不一致仅登记。"""
    if not ms.supports:
        return
    xs = sorted(s.position for s in ms.supports)
    if len(xs) != n_spans + 1:
        notes.append(
            f"支座数 {len(xs)} 与 {n_spans} 跨连续梁预期 {n_spans + 1} 个不一致，"
            "按等跨布置展开（非等跨支座需另建验证算例）")
        return
    for i, x in enumerate(xs):
        expect = ms.length * i / n_spans
        if abs(x - expect) > max(_EPS, ms.length * 1e-6):
            notes.append(
                f"支座 {i} 在 {x:g} m，与等跨 {expect:g} m 不符，"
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
    _check_supports(ms, ns, nt)
    ne = int(n_elem) if n_elem else 10 * ns
    if ne < 4:
        raise ValueError("n_elem 必须 >= 4")
    udl = _full_span_udl(ms, nt)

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
