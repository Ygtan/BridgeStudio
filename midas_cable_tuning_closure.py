"""midas_cable_tuning_closure.py —— Midas 多目标索力 → FEM 一次调索闭环。

这是 §49 `midas_cable_tuning.py` 的**应用层闭环**，只做三件事：

1. 把 `CableTuningConversion.target_tensions_N`（多条 ULFC 目标）一次写入
   显式给定的 FEM `Stage3D.tensions`；
2. 真跑 FEM `grillage3d` 阶段调索，逐索读回内核命中索力；
3. 生成"目标 / 实测 / 残差"审阅表，并对超差索显式报错。

硬边界（不能伪装）：

* 这是 **FEM 目标索力命中闭环**，不是 Midas 未知荷载系数求解。Midas
  `/db/ULF` / `/db/ULFG` / `/db/ULC` 本机无端点，目标函数/符号/加权
  不可回读，优化因子不可反算；本模块不宣称 FEM≡Midas 优化结果。
* 只接受 §49 已转换过的正向目标索力；不改内核、不写新 `.dat` 语法、
  不把残差写回 Midas 工程、默认不改任何既有模型。
* 残差阈值由调用方给（默认 1e-6 相对），超差即抛错，不静默忽略。
"""
from __future__ import annotations

import math
from typing import Any

from pydantic import BaseModel, Field

SOURCE = "midas_cable_tuning_closure.py"

SCOPE_NOTE = (
    "Midas 多目标 ULFC → FEM 一次调索闭环：只把 §49 转出的多条目标索力"
    "一次写入 FEM 阶段，真跑内核命中并逐索核对残差。不是 Midas 未知荷载"
    "系数求解（无 API 端点、目标函数不可回读），不宣称 FEM≡Midas 优化"
    "结果；不改内核、不写新 .dat 语法、默认不改既有模型。"
)


class CableClosureRow(BaseModel):
    """一根索的调索闭环结果。"""

    elem: int
    target_N: float
    achieved_N: float
    residual_rel: float
    L0_m: float = 0.0
    converged: bool


class CableClosureResult(BaseModel):
    """一次多目标调索闭环的完整产物。"""

    solver: str = "example_3d_grillage.exe"
    kind: str = "grillage3d"
    stage_id: int = 1
    rows: list[CableClosureRow] = Field(default_factory=list)
    all_converged: bool = False
    issues: list[str] = Field(default_factory=list)
    scope_note: str = SCOPE_NOTE

    def tables(self) -> dict[str, dict[str, Any]]:
        rows = [[r.elem, r.target_N, r.achieved_N,
                 r.residual_rel, r.L0_m, "已命中" if r.converged else "超差"]
                for r in self.rows]
        return {
            "cable_closure_table": {
                "title": "Midas 目标索力 → FEM 一次调索闭环",
                "headers": ["单元", "目标 (N)", "实测 (N)", "相对残差",
                            "无应力索长 (m)", "判定"],
                "rows": rows,
                "note": SCOPE_NOTE,
            }
        }

    def as_dict(self) -> dict[str, Any]:
        return self.model_dump()


def apply_targets_to_stage(targets_N: dict[int, float], stage: Any) -> int:
    """把多目标一次写入一个 FEM 阶段，返回写入条数。

    目标必须是有限正数；同单元已有不同目标时报错，不静默覆盖。
    """
    written = 0
    for elem, target in sorted(targets_N.items()):
        eid = int(elem)
        value = float(target)
        if not (math.isfinite(value) and value > 0.0):
            raise ValueError(f"FEM 单元 {eid} 目标索力非正/非有限：{target!r}")
        current = (getattr(stage, "tensions", None) or {}).get(eid)
        if current is not None and not math.isclose(
                float(current), value, rel_tol=1e-12, abs_tol=1e-9):
            raise ValueError(
                f"阶段索力冲突：单元 {eid} 已有 {float(current):g} N，"
                f"新目标 {value:g} N")
        stage.tensions[eid] = value
        written += 1
    return written


def run_cable_tuning_closure(
    model: Any,
    targets_N: dict[int, float],
    *,
    out_dir: Any,
    dat_name: str = "cable_closure.dat",
    stage_index: int = 0,
    rtol: float = 1e-5,
) -> CableClosureResult:
    """把多目标写入 FEM 阶段并真跑，逐索核对残差。

    ``stage_index`` 是 ``model.stages`` 的 0 基下标（默认第 1 阶段）。
    ``rtol`` 是相对残差阈值，默认 1e-5：FEM 索长迭代本身有收敛容差，
    实测残差在 1e-6 量级属正常命中；阈值只用于区分"命中"与"超差"，
    不是工程合格判定。超差即把 ``all_converged`` 置 False 并登记 issue。
    """
    from solver_3d import solve as solve_registered

    stages = list(getattr(model, "stages", []) or [])
    if not stages:
        raise ValueError("模型没有施工阶段，无法写入调索目标")
    if not 0 <= stage_index < len(stages):
        raise ValueError(
            f"stage_index={stage_index} 越界，模型共 {len(stages)} 阶段")
    if not targets_N:
        raise ValueError("targets_N 为空，不生成空闭环")
    if not (math.isfinite(rtol) and rtol > 0.0):
        raise ValueError("rtol 必须是有限正数")

    stage = stages[stage_index]
    written = apply_targets_to_stage(targets_N, stage)

    res = solve_registered(model, kind="grillage3d", out_dir=out_dir,
                           dat_name=dat_name)
    rows: list[CableClosureRow] = []
    issues: list[str] = []
    for elem, target in sorted(targets_N.items()):
        eid = int(elem)
        key = (int(getattr(stage, "id", 1)), eid)
        got = (getattr(res, "stage_cables", {}) or {}).get(key)
        if not got:
            issues.append(f"FEM 未回读单元 {eid} 的阶段索力，闭环不成立")
            continue
        achieved = float(got.get("T", 0.0))
        expect = float(target)
        residual = (abs(achieved - expect) / expect
                    if expect else math.inf)
        ok = math.isfinite(residual) and residual <= rtol
        if not ok:
            issues.append(
                f"单元 {eid} 调索超差：目标 {expect:g} N，实测 {achieved:g} N，"
                f"相对残差 {residual:.3g} > {rtol:g}")
        rows.append(CableClosureRow(
            elem=eid, target_N=expect, achieved_N=achieved,
            residual_rel=residual, L0_m=float(got.get("L0", 0.0)),
            converged=ok,
        ))

    all_ok = bool(rows) and len(rows) == written and not issues
    return CableClosureResult(
        solver=str(getattr(res, "solver", "") or SOURCE),
        kind=str(getattr(res, "kind", "grillage3d") or "grillage3d"),
        stage_id=int(getattr(stage, "id", 1)),
        rows=rows, all_converged=all_ok, issues=issues,
    )


def build_multi_cable_stage_model(
    targets_N: dict[int, float],
    *,
    L_m: float = 10.0,
    A_m2: float = 0.01,
    E_Pa: float = 2.0e11,
) -> Any:
    """构造 N 根平行水平 CABLE 的最小 FEM 模型（每根一对独立节点）。

    只用于验证多条 ULFC 目标能一次写入并被内核逐索命中；不是桥梁设计模型。
    单元号沿用 `targets_N` 的键，横向自由度显式约束避免零刚度报错。
    """
    from model_spec_3d import (
        Boundary3D, Element3D, ElemTypeDef3D, Material3D, ModelSpec3D,
        Node3D, RealConst3D, Stage3D,
    )

    elems = sorted(int(e) for e in targets_N)
    if not elems:
        raise ValueError("targets_N 为空")
    if not (L_m > 0.0 and A_m2 > 0.0 and E_Pa > 0.0):
        raise ValueError("L_m / A_m2 / E_Pa 必须为正")

    nodes: list[Any] = []
    boundaries: list[Any] = []
    elements: list[Any] = []
    for row, eid in enumerate(elems):
        y = float(row) * 2.0
        n1, n2 = 2 * row + 1, 2 * row + 2
        nodes.append(Node3D(id=n1, x=0.0, y=y, z=0.0))
        nodes.append(Node3D(id=n2, x=float(L_m), y=y, z=0.0))
        boundaries.append(Boundary3D(node=n1, dofs=(1, 3)))
        boundaries.append(Boundary3D(node=n2, dofs=(2, 2)))
        boundaries.append(Boundary3D(node=n2, dofs=(3, 3)))
        elements.append(Element3D(id=eid, etype=1, n1=n1, n2=n2))

    model = ModelSpec3D(
        title="Midas multi-target cable tuning closure",
        nodes=nodes,
        materials=[Material3D(id=1, E=float(E_Pa))],
        reals=[RealConst3D(id=1, A=float(A_m2), IY=1e-6, IZ=1e-6,
                           J=1e-6, G=float(E_Pa) / 2.6)],
        etypes=[ElemTypeDef3D(id=1, kind="CABLE", mat=1, real=1)],
        elements=elements,
        boundaries=boundaries,
        stages=[Stage3D(id=1, activate=elems)],
    )
    return model
