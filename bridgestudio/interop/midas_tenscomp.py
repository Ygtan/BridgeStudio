#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Midas ELNK TENS/COMP（只受拉/只受压）→ FEM 3D 的 opt-in 对标层。

FEM-Eigen 的 SPRING 是线性双向单元，没有 TENS/COMP 本构；本模块不改内核，
改用**活动集（active-set）迭代**在 Python 侧复现单向连接的开/关：

1. 先假定全部单向弹簧激活，导出 FEM ``.dat`` 并真跑；
2. 由节点位移算每根弹簧沿作用轴的伸长 ``g``；
3. ``TENS`` 仅当 ``g > tol`` 激活，``COMP`` 仅当 ``g < -tol`` 激活；
4. 刷新活动集重跑，直到集合稳定；集合重复出现即判振荡并显式拒绝。

铁律
----
* **opt-in**：默认不 import、不改 ``ModelSpec3D.to_dat()``；只在显式调用时
  生成带 ``SK=`` 的单元，既有算例与默认导出逐字节不变。
* **方向与口径**：平动自由度按该全局轴上两端节点坐标定正方向；转动自由度
  与坐标重合时按节点号定正方向。``g > 0`` 定义为拉伸，``g < 0`` 为压缩。
* **不静默兜底**：GEN 连接须走既有 ``elastic_link_to_fem``；多自由度、
  非零连接角、刚性与刚度同开、零/负刚度、迭代振荡一律显式拒绝。
* **不宣称 FEM≡Midas**：本层只做 FEM 侧能力补齐 + 解析锚点验证；Midas
  本体真跑未取得时不构造伪对拍数据。
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_BS_ROOT = _Path(__file__).resolve().parents[2]
if str(_BS_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_BS_ROOT))
del _sys, _Path, _BS_ROOT
from dataclasses import dataclass
from math import isfinite
from typing import Any, Callable, Iterable, Mapping, Sequence

DOF_NAMES = ("DX", "DY", "DZ", "RX", "RY", "RZ")
_NDOF = 6
_AXIS_INDEX = (0, 1, 2)          # dof 1/2/3 对应 x/y/z


@dataclass(frozen=True)
class TensCompSpec:
    """一根 Midas 单向弹性连接的 FEM 落点。"""

    id: int
    node_i: int
    node_j: int
    dof: int                     # 1..6，单自由度
    kind: str                    # TENS / COMP
    k: float                     # N/m 或 N·m/rad

    def __post_init__(self) -> None:
        if not 1 <= self.dof <= _NDOF:
            raise ValueError(f"单向连接自由度 {self.dof} 越界，应为 1..6")
        if str(self.kind).upper() not in ("TENS", "COMP"):
            raise ValueError(f"单向连接类型 {self.kind!r} 只支持 TENS/COMP")
        if not isfinite(self.k) or self.k <= 0.0:
            raise ValueError(f"单向连接刚度 {self.k} 必须是正的有限数")
        if self.node_i == self.node_j:
            raise ValueError("单向连接两端节点不能相同")


def normalize_tenscomp_meta(
    meta: Mapping[str, Any], *, node_ids: set[int] | None = None,
) -> dict[str, Any]:
    """校验并规范化仅内存保存的 Midas TENS/COMP 来源元数据。

    元数据只保留 MCT 往返所需字段，不写 ``.dat``；经 ``mct_semantics``
    顶层字段随 ``ImportedProject`` 工程 JSON 持久化；刚度始终为
    SI 单位（N/m 或 N·m/rad）。任何会改变物理含义的字段非法时显式拒绝。
    """
    if not isinstance(meta, Mapping):
        raise ValueError("TENS/COMP 元数据必须是对象")
    try:
        ni, nj = int(meta["node_i"]), int(meta["node_j"])
        kind = str(meta["link"]).strip().upper()
        stiffness = [float(v) for v in meta["stiffness"]]
        rigid = [bool(v) for v in meta.get("rigid") or []]
        angle = float(meta.get("angle") or 0.0)
        dry = float(meta.get("dry") or 0.0)
        drz = float(meta.get("drz") or 0.0)
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"TENS/COMP 元数据格式非法：{exc}") from exc
    if ni <= 0 or nj <= 0 or ni == nj:
        raise ValueError("TENS/COMP 两端节点必须是不同的正整数")
    if node_ids is not None and (ni not in node_ids or nj not in node_ids):
        raise ValueError(f"TENS/COMP 引用了不存在的节点 {ni}/{nj}")
    if kind not in ("TENS", "COMP"):
        raise ValueError(f"TENS/COMP 类型非法：{kind!r}")
    if len(rigid) != 6 or any(rigid):
        raise ValueError("TENS/COMP 不允许 R_SD 刚性自由度")
    if len(stiffness) != 6 or any(
            not isfinite(v) or v < 0.0 for v in stiffness):
        raise ValueError("TENS/COMP 必须给 6 个非负有限刚度")
    active = [i for i, v in enumerate(stiffness) if v > 1e-12]
    if len(active) != 1:
        raise ValueError(
            f"TENS/COMP 必须恰好一个非零刚度自由度，实际 {len(active)}")
    if not all(isfinite(v) for v in (angle, dry, drz)):
        raise ValueError("TENS/COMP ANGLE/DR 必须为有限数")
    if abs(angle) > 1e-12 or bool(meta.get("bSHEAR")):
        raise ValueError("TENS/COMP 只支持 ANGLE=0、bSHEAR=NO")
    if abs(dry) > 1e-12 or abs(drz) > 1e-12:
        raise ValueError("TENS/COMP 只支持零剪切位置 DRy=DRz=0")
    dof = active[0] + 1
    if meta.get("dof") is not None and int(meta.get("dof")) != dof:
        raise ValueError("TENS/COMP dof 与刚度非零自由度不一致")
    group = str(meta.get("group") or "").strip()
    if any(ch in group for ch in ",\r\n"):
        raise ValueError("TENS/COMP GROUP 不能含逗号或换行")
    raw_id = meta.get("link_id")
    link_id = None if raw_id is None else int(raw_id)
    if link_id is not None and link_id <= 0:
        raise ValueError("TENS/COMP iLINK 必须为正整数")
    raw_row = meta.get("row")
    row = 0 if raw_row is None else int(raw_row)
    if row < 0:
        raise ValueError("TENS/COMP row 不能为负")
    return {
        "row": row, "link_id": link_id, "node_i": ni, "node_j": nj,
        "link": kind, "angle": 0.0, "rigid": [False] * 6,
        "stiffness": stiffness, "bSHEAR": False, "dry": 0.0, "drz": 0.0,
        "group": group, "dof": dof,
    }


def tenscomp_link_to_fem(links: Iterable, *, next_elem_id: int = 1,
                         unit_scale: float = 1.0) -> tuple[TensCompSpec, ...]:
    """把 ``/db/ELNK`` 中 ``link=TENS/COMP`` 的定义转成单向弹簧规格。

    每个连接必须**恰好一个**非零刚度自由度；GEN 定义显式拒绝（应走
    :func:`midas_link_transfer.elastic_link_to_fem`），避免两套通道重叠。
    ``unit_scale`` 把 Midas 数值乘成 FEM 单位（N/m、N·m/rad），不隐式猜测。
    """
    if not isfinite(unit_scale) or unit_scale <= 0.0:
        raise ValueError("unit_scale 必须是正的有限数")
    out: list[TensCompSpec] = []
    eid = int(next_elem_id)
    for idx, ln in enumerate(links, start=1):
        kind = str(getattr(ln, "link", "GEN")).upper()
        if kind not in ("TENS", "COMP"):
            raise ValueError(
                f"ELNK #{idx} link={kind} 不是单向连接；GEN 请用 elastic_link_to_fem")
        if abs(float(getattr(ln, "angle", 0.0))) > 1e-12:
            raise ValueError(f"ELNK #{idx} angle 非零，单向连接只支持全局自由度")
        stiffness = list(getattr(ln, "stiffness", []))
        rigid = list(getattr(ln, "rigid", []))
        if len(stiffness) != _NDOF or len(rigid) != _NDOF:
            raise ValueError(f"ELNK #{idx} stiffness/rigid 必须各 6 个值")
        if any(bool(v) for v in rigid):
            raise ValueError(f"ELNK #{idx} 单向连接不允许同时设刚性自由度")
        active = [i for i, v in enumerate(stiffness) if abs(float(v)) > 1e-12]
        if len(active) != 1:
            raise ValueError(
                f"ELNK #{idx} 单向连接必须恰好一个非零刚度自由度，实际 {len(active)}")
        dof0 = active[0]
        k = float(stiffness[dof0]) * unit_scale
        if not isfinite(k) or k <= 0.0:
            raise ValueError(f"ELNK #{idx} {DOF_NAMES[dof0]} 刚度 {k} 非法")
        out.append(TensCompSpec(id=eid, node_i=int(ln.node_i),
                                node_j=int(ln.node_j), dof=dof0 + 1,
                                kind=kind, k=k))
        eid += 1
    ids = [s.id for s in out]
    if len(ids) != len(set(ids)):
        raise ValueError("单向连接单元号重复")
    return tuple(out)


def _axis(model, node: int, dof: int) -> float:
    """取节点在作用轴上的坐标；转动自由度用节点号作约定方向。"""
    if dof <= 3:
        n = next((n for n in model.nodes if n.id == node), None)
        if n is None:
            raise ValueError(f"模型中没有节点 {node}")
        return float((n.x, n.y, n.z)[_AXIS_INDEX[dof - 1]])
    return float(node)


def elongation(model, disp: dict[int, Sequence[float]],
               spec: TensCompSpec) -> float:
    """沿作用轴的伸长 ``g``；``g > 0`` 拉、``g < 0`` 压。

    平动自由度由该轴坐标差定正方向；坐标重合（含全部转动自由度）时
    按节点号定正方向。两种约定均写入报告口径，不是几何非线性精确解。
    """
    ai, aj = _axis(model, spec.node_i, spec.dof), _axis(model, spec.node_j, spec.dof)
    sign = 1.0 if ai >= aj else -1.0
    try:
        ui = float(disp[spec.node_i][spec.dof - 1])
        uj = float(disp[spec.node_j][spec.dof - 1])
    except (KeyError, IndexError, TypeError, ValueError) as exc:
        raise ValueError(
            f"求解结果缺少节点 {spec.node_i}/{spec.node_j} 的 {DOF_NAMES[spec.dof - 1]} 自由度"
        ) from exc
    return sign * (ui - uj)


def expected_active(kind: str, g: float, tol: float = 1e-8) -> bool:
    """单向弹簧应否激活的纯函数判据（``g > tol`` 拉 / ``g < -tol`` 压）。"""
    if not isfinite(tol) or tol < 0.0:
        raise ValueError("tol 必须是非负有限数")
    k = str(kind).upper()
    if k == "TENS":
        return g > tol
    if k == "COMP":
        return g < -tol
    raise ValueError(f"未知单向连接类型 {kind!r}")


def active_model(model, specs: Sequence[TensCompSpec],
                 active: set[int] | frozenset[int], *,
                 spring_etype: int = 91):
    """把活动集写成 FEM 模型副本；非活动单向弹簧不进 ``.dat``。"""
    from model_spec_3d import ElemTypeDef3D, Element3D

    etype_list = list(model.etypes)
    spring_type = next(
        (t for t in etype_list if int(t.id) == int(spring_etype)), None)
    if spring_type is None:
        if not model.materials or not model.reals:
            raise ValueError("活动集需要至少一个材料与实常数来建立 SPRING 类型")
        spring_type = ElemTypeDef3D(
            id=int(spring_etype), kind="SPRING",
            mat=int(model.materials[0].id), real=int(model.reals[0].id))
        etype_list.append(spring_type)
    elif str(spring_type.kind).upper() != "SPRING":
        raise ValueError(f"单元类型 {spring_etype} 不是 SPRING")
    used = {e.id for e in model.elements}
    for sp in specs:
        if sp.id in active and sp.id in used:
            raise ValueError(f"单向弹簧单元号 {sp.id} 与既有单元冲突")
    active_ids = {int(sp.id) for sp in specs if sp.id in active}
    elements = list(model.elements) + [
        Element3D(id=sp.id, etype=spring_etype, n1=sp.node_i, n2=sp.node_j,
                  edof=sp.dof, spring_k=sp.k)
        for sp in specs if sp.id in active
    ]
    # MCT 无 *STAGE 模型在导入时补一个全激活单阶段；活动集新增的 SPRING
    # 必须同步进入该阶段的 ACTIVE 列表，否则 FEM 阶段求解器不会装配它们。
    base_ids = {int(e.id) for e in model.elements}
    stages = []
    for st in list(getattr(model, "stages", []) or []):
        st_active = {int(x) for x in st.activate}
        if base_ids and base_ids.issubset(st_active):
            new_active = sorted(st_active | active_ids)
            stages.append(st.model_copy(update={"activate": new_active}))
        else:
            stages.append(st)
    return model.model_copy(update={
        "etypes": etype_list, "elements": elements, "stages": stages,
        "mct_tenscomp_links": [],
    })


def solve_tenscomp(model, specs: Sequence[TensCompSpec],
                   solve_fn: Callable[[object, str], dict],
                   *, tol: float = 1e-8, max_iter: int = 20,
                   spring_etype: int = 91) -> dict:
    """活动集迭代求解。``solve_fn(m, name)`` 须返回含 ``node_dof`` 的结果。"""
    if not specs:
        raise ValueError("solve_tenscomp 至少需要一个单向连接")
    if int(max_iter) < 2:
        raise ValueError("max_iter 至少为 2，才能检测活动集振荡")
    current = frozenset(sp.id for sp in specs)
    seen: list[frozenset[int]] = []
    history: list[dict] = []
    for step in range(1, int(max_iter) + 1):
        if current in seen:
            raise ValueError("单向连接活动集振荡，不收敛；拒绝给出伪解")
        seen.append(current)
        trial = active_model(model, specs, current, spring_etype=spring_etype)
        result = solve_fn(trial, f"tenscomp_iter{step}")
        disp = result.get("node_dof", {})
        g = {sp.id: elongation(model, disp, sp) for sp in specs}
        nxt = frozenset(sp.id for sp in specs
                        if expected_active(sp.kind, g[sp.id], tol))
        history.append({"step": step, "active": sorted(current),
                        "elongation": {str(k): v for k, v in g.items()},
                        "next": sorted(nxt)})
        if nxt == current:
            return {"specs": specs, "active": current,
                    "elongation": g, "result": result, "model": trial,
                    "iterations": step, "converged": True,
                    "history": history}
        current = nxt
    raise ValueError(f"单向连接活动集在 {max_iter} 步内未收敛；拒绝给出伪解")


def apply_transfer(model, specs: Sequence[TensCompSpec], *,
                   spring_etype: int = 91):
    """:func:`active_model` 的模块级别名（默认全激活，仅供显式调用）。"""
    return active_model(model, specs,
                        frozenset(sp.id for sp in specs),
                        spring_etype=spring_etype)
