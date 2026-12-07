"""cable_self_weight.py —— 索自重等效节点荷载通道（Python 侧 opt-in，零内核改动）。

为什么需要这一层：

* FEM-Eigen 3D 阶段求解器在 `readModel3D` 阶段直接拒绝 `*GRAVITY` /
  `*SELF_WEIGHT` / `*ELEMENT_LOAD` / 温度字段，所以线性阶段调索里索的
  ``W`` 只进 L0/垂度/Ernst 关系，**不产生荷载**；
* 内核唯一接受的阶段荷载通道是 `*STAGE_LOAD`（`Stage3D.loads` 的
  `NodalLoad3D`），它已被 §44 施工阶段荷载组对拍验证；
* 本模块把每根 CABLE 的线重 ``W`` 沿参考长度折算成两端等效竖向节点力，
  挂进 ``Stage3D.loads``。这是**等效集中荷载**，线性阶段下不产生垂度曲线；
  垂度仍须由 `stage_nl` 的 L0 迭代表达。本模块不宣称与 Midas 分布自重等价。

口径（必须显式登记，不能静默互相代替）：

* ``projection="horizontal"``（默认）：总重 ``W·√(Δx²+Δy²)``（真水平投影，
  竖向 Δz 不计入），与 Midas 施工阶段常见的"按水平投影均布"一致；
* ``projection="chord"``：总重 ``W·弦长``；
* `stage_nl` 内核内部按 ``W·L0/2`` 施加端部自重（L0 为无应力索长），
  与以上两种口径都不同。三者不能混用，调用方必须自己选。

硬边界：不改内核、不写新 `.dat` 语法（只用已有 `*STAGE_LOAD`）、默认不改
任何既有模型，重复调用幂等；不升 Y/P/N。
"""
from __future__ import annotations

import math
from collections import Counter
from typing import Any

from pydantic import BaseModel, Field

SOURCE = "cable_self_weight.py"

SCOPE_NOTE = (
    "索自重等效节点荷载通道：把 CABLE 的 W 沿真水平投影 √(Δx²+Δy²)/弦长折算"
    "成两端等效竖向节点力，挂进已有 *STAGE_LOAD（阶段节点荷载）。只解决'线性阶段没有"
    "索自重荷载'这一缺口；等效集中荷载不产生垂度曲线，垂度仍须 stage_nl 的"
    "L0 迭代。与 Midas 分布自重、stage_nl 的 W·L0/2 端载是三种不同口径，"
    "不得互相代替。阶段荷载是本阶段增量、跨阶段累加：apply 默认只挂本阶段"
    "activate 中的索（active_only=True），避免未激活阶段重复计入；旧全挂"
    "行为需显式 active_only=False。不改内核、不写新 .dat、不升 Y/P/N。"
)

PROJECTIONS = ("horizontal", "chord")


class CableWeightLoad(BaseModel):
    """一根索折算出的等效节点竖向荷载（dof=3，向下为负）。"""

    elem: int
    node_i: int
    node_j: int
    W_N_per_m: float
    projection: str
    reference_length_m: float
    chord_length_m: float
    total_weight_N: float
    load_i_N: float
    load_j_N: float


class CableWeightLoadResult(BaseModel):
    """一次施加的产物与口径登记。"""

    stage_id: int
    projection: str
    loads: list[CableWeightLoad] = Field(default_factory=list)
    applied_count: int = 0
    skipped_count: int = 0
    warnings: list[str] = Field(default_factory=list)
    scope_note: str = SCOPE_NOTE

    def tables(self) -> dict[str, dict[str, Any]]:
        rows = [
            [c.elem, c.W_N_per_m, c.projection, c.reference_length_m,
             c.total_weight_N, c.load_i_N, c.load_j_N]
            for c in self.loads
        ]
        note = self.scope_note
        if self.warnings:
            note += " 登记：" + "；".join(self.warnings)
        return {
            "cable_self_weight_table": {
                "title": "索自重等效节点荷载（*STAGE_LOAD）",
                "headers": ["单元", "W (N/m)", "投影口径", "参考长度 (m)",
                            "总重 (N)", "i 端 (N)", "j 端 (N)"],
                "rows": rows,
                "note": note,
            }
        }

    def as_dict(self) -> dict[str, Any]:
        return self.model_dump()


def _cable_rows(model: Any) -> list[tuple[Any, float, Any, Any]]:
    """枚举模型的 CABLE 单元，返回 (element, W, node_i, node_j)。"""
    etypes = {int(t.id): t for t in (getattr(model, "etypes", []) or [])}
    reals = {int(r.id): r for r in (getattr(model, "reals", []) or [])}
    nodes = {int(n.id): n for n in (getattr(model, "nodes", []) or [])}
    rows: list[tuple[Any, float, Any, Any]] = []
    for e in getattr(model, "elements", []) or []:
        t = etypes.get(int(getattr(e, "etype", 0)))
        if t is None or str(getattr(t, "kind", "")).upper() != "CABLE":
            continue
        rc = reals.get(int(getattr(t, "real", 0)))
        W = float(getattr(rc, "W", 0.0) or 0.0) if rc is not None else 0.0
        ni = nodes.get(int(getattr(e, "n1", 0)))
        nj = nodes.get(int(getattr(e, "n2", 0)))
        rows.append((e, W, ni, nj))
    return rows


def cable_weight_nodal_loads(
    model: Any,
    *,
    projection: str = "horizontal",
    elems: list[int] | set[int] | None = None,
) -> tuple[list[CableWeightLoad], list[str]]:
    """只计算不修改模型：返回等效节点荷载清单与口径登记，不写进阶段。

    ``elems`` 为空表示对所有 CABLE 单元折算；给定则只折算列出的单元号。
    """
    if projection not in PROJECTIONS:
        raise ValueError(f"projection={projection!r} 不支持；只接受 {PROJECTIONS}")
    wanted: set[int] | None = (
        None if elems is None else {int(x) for x in elems}
    )
    loads: list[CableWeightLoad] = []
    warnings: list[str] = []
    for e, W, ni, nj in _cable_rows(model):
        eid = int(getattr(e, "id", 0))
        if wanted is not None and eid not in wanted:
            continue
        if W <= 0.0:
            warnings.append(f"索 {eid}：W={W:g} ≤ 0，跳过（无自重可折算）")
            continue
        if ni is None or nj is None:
            warnings.append(f"索 {eid}：端点节点缺失，跳过")
            continue
        dx = float(getattr(nj, "x", 0.0)) - float(getattr(ni, "x", 0.0))
        dy = float(getattr(nj, "y", 0.0)) - float(getattr(ni, "y", 0.0))
        dz = float(getattr(nj, "z", 0.0)) - float(getattr(ni, "z", 0.0))
        chord = math.sqrt(dx * dx + dy * dy + dz * dz)
        # 真水平投影必须含 y 分量：早期版本只用 |dx|，对横向偏移的 3D 斜索
        # 会低估总重（如 dx=dy=10 时取 10 而非 14.142）。
        horizontal = math.sqrt(dx * dx + dy * dy)
        ref = horizontal if projection == "horizontal" else chord
        if not (math.isfinite(ref) and ref > 0.0):
            warnings.append(f"索 {eid}：参考长度 {ref:g} 非正/非有限，跳过")
            continue
        total = -W * ref
        half = total / 2.0
        loads.append(CableWeightLoad(
            elem=eid, node_i=int(getattr(ni, "id", 0)),
            node_j=int(getattr(nj, "id", 0)), W_N_per_m=W,
            projection=projection, reference_length_m=ref,
            chord_length_m=chord, total_weight_N=total,
            load_i_N=half, load_j_N=half,
        ))
        if (projection == "horizontal" and chord > 0.0
                and abs(chord - ref) / chord > 0.01):
            warnings.append(
                f"索 {eid}：水平投影 {ref:.4g} m 与弦长 {chord:.4g} m 相差超过 1%；"
                "本通道按水平投影加载，stage_nl 按 W·L0/2 端载，口径不同")
    return loads, warnings


def apply_cable_self_weight(
    model: Any,
    *,
    stage_index: int = 0,
    projection: str = "horizontal",
    elems: list[int] | set[int] | None = None,
    active_only: bool = True,
) -> CableWeightLoadResult:
    """把等效节点荷载幂等挂进指定阶段的 ``Stage3D.loads``。

    ``stage_index`` 是 ``model.stages`` 的 0 基下标。已经在阶段里存在的
    相同 (node, dof, value) 荷载会被跳过（幂等），因此重复调用不会把自重
    叠加两次。

    ``active_only``（默认 True）只把**本阶段 activate 中的索**折算进本阶段
    荷载。原因：``Stage3D.loads`` 是**本阶段增量**，多阶段会累加；若每阶段
    都挂全部索的自重，在索尚未激活的阶段就会加载，累积后重复计入。早期
    版本只登记 "荷载可能悬空" warning 但仍挂上，属于静默错误。需要旧行为
    时显式传 ``active_only=False``，此时只 warning 不跳过。

    ``elems`` 与 ``active_only`` 同时给定时取交集：只有既被点名、又在本阶段
    激活的索才挂荷载。
    """
    from model_spec_3d import NodalLoad3D

    stages = list(getattr(model, "stages", []) or [])
    if not stages:
        raise ValueError("模型没有施工阶段，无法挂索自重荷载")
    if not 0 <= stage_index < len(stages):
        raise ValueError(
            f"stage_index={stage_index} 越界，模型共 {len(stages)} 阶段")
    stage = stages[stage_index]
    loads, warnings = cable_weight_nodal_loads(
        model, projection=projection, elems=elems)

    active = {int(x) for x in (getattr(stage, "activate", None) or [])}
    if active_only and active:
        kept = [c for c in loads if c.elem in active]
        for c in loads:
            if c.elem not in active:
                warnings.append(
                    f"索 {c.elem} 不在阶段 {getattr(stage, 'id', '?')} 的 activate 中，"
                    "active_only=True 已跳过（阶段荷载为增量，跨阶段累加）")
        loads = kept
    else:
        for c in loads:
            if active and c.elem not in active:
                warnings.append(
                    f"索 {c.elem} 不在阶段 {getattr(stage, 'id', '?')} 的 activate 中，"
                    "active_only=False 仍挂载，荷载可能悬空")

    # 用「重数」而非「集合」做幂等：两根索共享节点且荷载值相同时，本次调用
    # 必须各挂一次（该节点应承受两份半重）。早期实现用 set 去重，把同一次
    # 调用内的第二份等值荷载误判为重复，导致共享节点荷载少一半、总荷载不
    # 守恒。重复调用仍靠重数比对实现幂等，不叠加。
    demands: list[tuple[tuple[int, int, float], float]] = []
    for c in loads:
        for node, value in ((c.node_i, c.load_i_N), (c.node_j, c.load_j_N)):
            demands.append(((int(node), 3, round(float(value), 12)),
                            float(value)))
    needed = Counter(k for k, _ in demands)
    raw_value = {k: v for k, v in demands}
    existing = Counter(
        (int(ld.node), int(ld.dof), round(float(ld.value), 12))
        for ld in (getattr(stage, "loads", None) or [])
    )
    applied = 0
    skipped = 0
    for key, count in needed.items():
        missing = max(0, count - existing[key])
        node, dof, _ = key
        for _ in range(missing):
            stage.loads.append(
                NodalLoad3D(node=node, dof=dof, value=raw_value[key]))
            applied += 1
        skipped += count - missing

    return CableWeightLoadResult(
        stage_id=int(getattr(stage, "id", 1)),
        projection=projection, loads=loads, applied_count=applied,
        skipped_count=skipped, warnings=warnings,
    )


def cable_weight_equilibrium(loads: list[CableWeightLoad]) -> dict[str, Any]:
    """纯静态平衡自检：折算出的节点力之和应等于各索自重之和。"""
    total = sum(float(c.total_weight_N) for c in loads)
    applied = sum(float(c.load_i_N) + float(c.load_j_N) for c in loads)
    residual = abs(total - applied)
    return {
        "total_weight_N": total,
        "applied_load_sum_N": applied,
        "residual_N": residual,
        "equilibrium_ok": residual <= 1e-9 * max(abs(total), 1.0),
        "n_cables": len(loads),
    }
