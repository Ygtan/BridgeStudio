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
* 残差阈值由调用方给（默认 1e-5 相对），超差即登记 issue，不静默忽略。
* `run_cable_tuning_closure()` 默认仍走 `grillage3d` 线性阶段；对 Midas
  几何非线性施工/无应力索长口径，调用方必须显式传 `solver_kind="stage_nl"`。
  自重口径由 `cable_weight_audit()` 登记，不把 `W=` 偷换成"已算自重"。
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_BS_ROOT = _Path(__file__).resolve().parents[2]
if str(_BS_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_BS_ROOT))
del _sys, _Path, _BS_ROOT
import math
from typing import Any

from pydantic import BaseModel, Field

SOURCE = "midas_cable_tuning_closure.py"

SCOPE_NOTE = (
    "Midas 多目标 ULFC → FEM 一次调索闭环：只把 §49 转出的多条目标索力"
    "一次写入 FEM 阶段，真跑内核命中并逐索核对残差。不是 Midas 未知荷载"
    "系数求解（无 API 端点、目标函数不可回读），不宣称 FEM≡Midas 优化"
    "结果。默认走 grillage3d 线性阶段（初应变等效荷载）；Midas 几何非线性"
    "施工口径必须显式改走 stage_nl（无应力索长迭代）。索 W/DENS/GRAVITY 的"
    "自重差异只登记，不静默等价；不改内核、不写新 .dat 语法、默认不改既有模型。"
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
    solver_kind: str = "grillage3d"
    stage_id: int = 1
    rows: list[CableClosureRow] = Field(default_factory=list)
    all_converged: bool = False
    issues: list[str] = Field(default_factory=list)
    weight_audit: dict[str, Any] = Field(default_factory=dict)
    scope_note: str = SCOPE_NOTE

    def tables(self) -> dict[str, dict[str, Any]]:
        rows = [[r.elem, r.target_N, r.achieved_N,
                 r.residual_rel, r.L0_m, "已命中" if r.converged else "超差"]
                for r in self.rows]
        audit_rows = [
            [c.get("elem", ""), c.get("W_N_per_m", ""),
             c.get("linear_selfweight_N_per_m", ""),
             "; ".join(c.get("warnings", [])) or "-"]
            for c in self.weight_audit.get("cables", [])
        ]
        for warning in self.weight_audit.get("warnings", []):
            audit_rows.append(["-", "-", "-", warning])
        return {
            "cable_closure_table": {
                "title": "Midas 目标索力 → FEM 一次调索闭环",
                "headers": ["单元", "目标 (N)", "实测 (N)", "相对残差",
                            "无应力索长 (m)", "判定"],
                "rows": rows,
                "note": SCOPE_NOTE,
            },
            "cable_weight_audit_table": {
                "title": "索自重/垂度口径登记",
                "headers": ["单元", "W (N/m)", "DENS·A·g (N/m)", "说明"],
                "rows": audit_rows,
                "note": "只登记，不把 W 偷换成已算自重；grillage3d 与 stage_nl "
                        "的自重实现不同，详见 midas_validation_report.md §52。",
            },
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


def cable_weight_audit(model: Any) -> dict[str, Any]:
    """登记索自重口径，不修改模型，也不把 ``W=`` 等同于"已算自重"。

    FEM-Eigen 两条路径并不共用自重实现：

    * ``grillage3d`` 线性阶段读不到 ``*GRAVITY`` / ``*SELF_WEIGHT`` /
      ``*ELEMENT_LOAD``（内核在 `readModel3D` 阶段直接拒绝这些字段），
      所以线性阶段调索里 ``W`` 只进 L0/垂度/Ernst 关系，不产生荷载；
    * ``stage_nl`` 直接把每根 ``CABLE`` 的 ``W·L0/2`` 作为两端竖向节点力，
      这是端部等效自重，不是分布荷载。

    本函数把这些差异显式写进结果，供三级隔离对拍审阅；不抛错、不改默认值。
    """
    warnings: list[str] = []
    cables: list[dict[str, Any]] = []

    etypes = {int(t.id): t for t in getattr(model, "etypes", []) or []}
    mats = {int(m.id): m for m in getattr(model, "materials", []) or []}
    reals = {int(r.id): r for r in getattr(model, "reals", []) or []}
    gravity = tuple(float(v) for v in (getattr(model, "gravity", (0.0, 0.0, 0.0)) or ()))
    gmag = math.sqrt(sum(v * v for v in gravity[:3])) if gravity else 0.0

    forbidden = bool(
        getattr(model, "elem_loads", []) or getattr(model, "self_weights", [])
        or gmag > 0.0 or getattr(model, "uniform_temp", 0.0)
        or getattr(model, "elem_temps", []))
    if forbidden:
        warnings.append(
            "3D 阶段求解器拒绝 *GRAVITY / *SELF_WEIGHT / *ELEMENT_LOAD / "
            "*TEMPERATURE；这些字段不能作为阶段自重使用，请写入 *STAGE_LOAD "
            "或依赖 stage_nl 的 W 端载")

    for e in getattr(model, "elements", []) or []:
        t = etypes.get(int(getattr(e, "etype", 0)))
        if t is None or str(getattr(t, "kind", "")).upper() != "CABLE":
            continue
        rc = reals.get(int(getattr(t, "real", 0)))
        mat = mats.get(int(getattr(t, "mat", 0)))
        W = float(getattr(rc, "W", 0.0) or 0.0)
        A = float(getattr(rc, "A", 0.0) or 0.0)
        dens = float(getattr(mat, "dens", 0.0) or 0.0)
        addmass = float(getattr(rc, "ADDMASS", 0.0) or 0.0)
        linear_w = (dens * A + addmass) * gmag
        cwarn: list[str] = []
        if W <= 0.0:
            cwarn.append("W=0：无垂度/Ernst；stage_nl 不施加索端部自重")
        elif linear_w <= 0.0:
            cwarn.append(
                "W>0 但无 DENS/ADDMASS+GRAVITY：grillage3d 线性阶段不把 W 当荷载，"
                "stage_nl 才按 W·L0/2 施加端部自重")
        elif abs(linear_w - W) / max(abs(W), abs(linear_w)) > 0.01:
            cwarn.append(
                f"W={W:g} 与 DENS·A·g+ADDMASS·g={linear_w:g} N/m 相差超过 1%，"
                "两条路径自重不同源")
        cables.append({
            "elem": int(e.id),
            "W_N_per_m": W,
            "area_m2": A,
            "density_kg_m3": dens,
            "addmass_kg_m": addmass,
            "gravity_m_s2": gmag,
            "linear_selfweight_N_per_m": linear_w,
            "warnings": cwarn,
        })
        warnings.extend(f"索 {e.id}：{msg}" for msg in cwarn)

    return {
        "cables": cables,
        "warnings": warnings,
        "stage_forbidden_load_fields": forbidden,
        "note": (
            "grillage3d 阶段不读重力/分布荷载；stage_nl 用 W·L0/2 两端竖向"
            "节点力。W 与 DENS·A·g 必须分别核对，不能互相代替。"),
    }


def run_cable_tuning_closure(
    model: Any,
    targets_N: dict[int, float],
    *,
    out_dir: Any,
    dat_name: str = "cable_closure.dat",
    stage_index: int = 0,
    rtol: float = 1e-5,
    solver_kind: str = "grillage3d",
) -> CableClosureResult:
    """把多目标写入 FEM 阶段并真跑，逐索核对残差。

    ``stage_index`` 是 ``model.stages`` 的 0 基下标（默认第 1 阶段）。
    ``rtol`` 是相对残差阈值，默认 1e-5：FEM 索长迭代本身有收敛容差，
    实测残差在 1e-6 量级属正常命中；阈值只用于区分"命中"与"超差"，
    不是工程合格判定。超差即把 ``all_converged`` 置 False 并登记 issue。

    ``solver_kind`` 默认 ``grillage3d``（既有口径，零污染）；对拍 Midas
    几何非线性施工/无应力索长口径时必须显式传 ``stage_nl``。自重差异通过
    ``weight_audit`` 返回，不静默把 ``W=`` 当成已施加自重。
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
    if solver_kind not in ("grillage3d", "stage_nl"):
        raise ValueError(
            f"solver_kind={solver_kind!r} 不支持；调索闭环只接受 "
            "grillage3d / stage_nl")

    stage = stages[stage_index]
    written = apply_targets_to_stage(targets_N, stage)
    audit = cable_weight_audit(model)

    res = solve_registered(model, kind=solver_kind, out_dir=out_dir,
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
        solver_kind=str(solver_kind),
        stage_id=int(getattr(stage, "id", 1)),
        rows=rows, all_converged=all_ok, issues=issues,
        weight_audit=audit,
    )


def build_multi_cable_stage_model(
    targets_N: dict[int, float],
    *,
    L_m: float = 10.0,
    A_m2: float = 0.01,
    E_Pa: float = 2.0e11,
    drop_m: float = 0.0,
    real_W: float = 0.0,
    density: float = 0.0,
    gravity: float = 0.0,
    spring_k: float = 0.0,
    stages: list[Any] | None = None,
) -> Any:
    """构造 N 根平行 CABLE 的最小 FEM 模型（每根一对独立节点）。

    只用于验证多条 ULFC 目标能一次写入并被内核逐索命中；不是桥梁设计模型。
    单元号沿用 `targets_N` 的键，横向自由度显式约束避免零刚度报错。

    默认参数保持既有 `.dat` 逐字节不变（水平索、`W=0`、无密度/重力、
    硬约束、单阶段）。三级隔离用 ``drop_m`` 造斜索、``real_W`` 给垂度自重、
    ``spring_k>0`` 给活动端弹性支承；这些选项都是显式 opt-in。
    ``stages`` 若给出则原样使用，允许构造多阶段多目标模型。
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
    if spring_k < 0.0 or gravity < 0.0 or real_W < 0.0 or density < 0.0:
        raise ValueError("spring_k / gravity / real_W / density 不能为负")

    nodes: list[Any] = []
    boundaries: list[Any] = []
    elements: list[Any] = []
    z2 = -float(drop_m)
    for row, eid in enumerate(elems):
        y = float(row) * 2.0
        n1, n2 = 2 * row + 1, 2 * row + 2
        nodes.append(Node3D(id=n1, x=0.0, y=y, z=0.0))
        nodes.append(Node3D(id=n2, x=float(L_m), y=y, z=z2))
        boundaries.append(Boundary3D(node=n1, dofs=(1, 3)))
        if spring_k > 0.0:
            boundaries.append(Boundary3D(node=n2, dofs=(1, 3), k=float(spring_k)))
        else:
            boundaries.append(Boundary3D(node=n2, dofs=(2, 2)))
            boundaries.append(Boundary3D(node=n2, dofs=(3, 3)))
        elements.append(Element3D(id=eid, etype=1, n1=n1, n2=n2))

    stage_list = (list(stages) if stages is not None else
                  [Stage3D(id=1, activate=list(elems))])
    # 重力按阶段语义写入 Stage3D.gravity（内核 *STAGE_GRAVITY）。
    # 此前写在顶层 model.gravity——阶段模型的 to_dat/内核都显式拒绝顶层
    # *GRAVITY 与阶段混用（防静默失效），带重力的调用一直无法求解。
    g = -float(gravity) if gravity > 0.0 else 0.0
    model = ModelSpec3D(
        title="Midas multi-target cable tuning closure",
        nodes=nodes,
        materials=[Material3D(id=1, E=float(E_Pa), dens=float(density))],
        reals=[RealConst3D(id=1, A=float(A_m2), IY=1e-6, IZ=1e-6,
                           J=1e-6, G=float(E_Pa) / 2.6, W=float(real_W))],
        etypes=[ElemTypeDef3D(id=1, kind="CABLE", mat=1, real=1)],
        elements=elements,
        boundaries=boundaries,
        stages=stage_list,
    )
    if stage_list and g != 0.0:
        from model_spec_3d import StageGravity3D
        stage_list[0].gravity = StageGravity3D(gx=0.0, gy=0.0, gz=g)
    return model
