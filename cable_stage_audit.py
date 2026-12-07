"""cable_stage_audit.py —— 施工/调索统一审计表（Python 侧 opt-in）。

把三条已经各自可核对的链汇总到一张逐索表，让差异可定位到项：

1. **内核回读**：`SolveResult.stage_cables[(stage, elem)]` 的 T / L0；
2. **解析锚点**：`cable_l0_anchor` 的闭式 L0（两端固定真值）；
3. **索自重口径**：`cable_self_weight` 的 W / 水平投影 / 等效节点荷载。

一张表回答："这根索这一阶段实测索力多少、无应力索长多少、解析真值多少、
差多少、自重是哪套口径"。不修改模型、不调用内核、不改既有结果表，
由调用方显式把 `tables()` 合进结果；默认零污染、不升 Y/P/N。

边界：不宣称 FEM≡Midas。活动端/结构耦合时解析 L0 与内核分离属边界差异，
按 `boundary` 标签分别登记，不混为一谈。
"""
from __future__ import annotations

import math
from typing import Any

from pydantic import BaseModel, Field

SOURCE = "cable_stage_audit.py"

SCOPE_NOTE = (
    "施工/调索统一审计表：逐索逐阶段汇总内核回读 T/L0、解析闭式 L0 与索"
    "自重等效荷载口径，让差异可定位到项。不宣称 FEM≡Midas；活动端/结构耦合"
    "时解析与内核分离按工况分别登记。边界三态：两端竖向硬约束=两端固定；"
    "含竖向弹簧=活动/弹簧端；竖向无约束=竖向自由端，解析 L0 闭式解不适用、"
    "其偏差不可当内核误差。不改模型、不调内核、不写 .dat、不升 Y/P/N。"
)


class StageAuditRow(BaseModel):
    """一根索在某一阶段的统一审计行。"""

    stage_id: int
    elem: int
    target_T_N: float = 0.0
    achieved_T_N: float = 0.0
    T_residual_rel: float = 0.0
    kernel_L0_m: float = 0.0
    analytic_L0_m: float = 0.0
    L0_rel_diff: float = 0.0
    w_N_per_m: float = 0.0
    chord_Ln_m: float = 0.0
    horizontal_Lh_m: float = 0.0
    equiv_load_N: float = 0.0
    weight_projection: str = "horizontal"
    boundary: str = "两端固定"


class StageAudit(BaseModel):
    """统一审计结果。"""

    rows: list[StageAuditRow] = Field(default_factory=list)
    solver_kind: str = ""
    scope_note: str = SCOPE_NOTE
    issues: list[str] = Field(default_factory=list)

    def tables(self) -> dict[str, dict[str, Any]]:
        rows = [
            [r.stage_id, r.elem,
             f"{r.target_T_N:.4g}" if r.target_T_N > 0 else "—",
             f"{r.achieved_T_N:.4g}" if r.achieved_T_N > 0 else "—",
             f"{r.T_residual_rel:.2e}" if r.target_T_N > 0 else "—",
             f"{r.kernel_L0_m:.6f}" if r.kernel_L0_m > 0 else "—",
             f"{r.analytic_L0_m:.6f}" if r.analytic_L0_m > 0 else "—",
             f"{r.L0_rel_diff:.2e}" if r.analytic_L0_m > 0 else "—",
             f"{r.w_N_per_m:.4g}" if r.w_N_per_m > 0 else "0",
             f"{r.equiv_load_N:.4g}" if r.equiv_load_N else "—",
             r.weight_projection, r.boundary]
            for r in sorted(self.rows, key=lambda x: (x.stage_id, x.elem))
        ]
        note = SCOPE_NOTE
        if self.issues:
            note += " 登记：" + "；".join(self.issues)
        return {
            "cable_stage_audit_table": {
                "title": "施工/调索统一审计（内核 T/L0 × 解析 L0 × 自重口径）",
                "headers": ["阶段", "索单元", "目标 T (N)", "实测 T (N)",
                            "T 残差", "内核 L0 (m)", "解析 L0 (m)", "L0 偏差",
                            "w (N/m)", "等效自重 (N)", "投影口径", "边界"],
                "rows": rows,
                "note": note,
            }
        }

    def as_dict(self) -> dict[str, Any]:
        return self.model_dump()


def _cable_geometry(model: Any, elem: int) -> tuple[float, float, float, float]:
    """返回 (Ln, Lh, w, EA)；缺数据用 0，交给调用方登记。"""
    etypes = {int(t.id): t for t in (getattr(model, "etypes", []) or [])}
    reals = {int(r.id): r for r in (getattr(model, "reals", []) or [])}
    mats = {int(m.id): m for m in (getattr(model, "materials", []) or [])}
    nodes = {int(n.id): n for n in (getattr(model, "nodes", []) or [])}
    for e in getattr(model, "elements", []) or []:
        if int(getattr(e, "id", 0)) != int(elem):
            continue
        t = etypes.get(int(getattr(e, "etype", 0)))
        if t is None:
            return 0.0, 0.0, 0.0, 0.0
        rc = reals.get(int(getattr(t, "real", 0)))
        mat = mats.get(int(getattr(t, "mat", 0)))
        ni, nj = nodes.get(int(getattr(e, "n1", 0))), nodes.get(int(getattr(e, "n2", 0)))
        if rc is None or ni is None or nj is None:
            return 0.0, 0.0, 0.0, 0.0
        dx = float(getattr(nj, "x", 0.0)) - float(getattr(ni, "x", 0.0))
        dy = float(getattr(nj, "y", 0.0)) - float(getattr(ni, "y", 0.0))
        dz = float(getattr(nj, "z", 0.0)) - float(getattr(ni, "z", 0.0))
        Ln = math.sqrt(dx * dx + dy * dy + dz * dz)
        Lh = math.sqrt(dx * dx + dy * dy)
        w = float(getattr(rc, "W", 0.0) or 0.0)
        E = float(getattr(mat, "E", 0.0) or 0.0)
        A = float(getattr(rc, "A", 0.0) or 0.0)
        return Ln, Lh, w, E * A
    return 0.0, 0.0, 0.0, 0.0


def _vertical_support(model: Any, node_id: int) -> str:
    """单节点竖向 dof=3 的约束状态：``fixed`` / ``spring`` / ``free``。

    ``dofs`` 是闭区间 [a, c]；竖向自由（没有任何覆盖 dof3 的边界）在早期
    ``_is_fixed_both_ends`` 中被当成"没有弹簧=固定"，属于口径错误——解析
    L0 闭式解只在两端节点位置固定时精确，竖向自由端根本不适用。
    """
    state: str | None = None
    for b in getattr(model, "boundaries", []) or []:
        if int(getattr(b, "node", 0)) != int(node_id):
            continue
        a, c = (int(x) for x in getattr(b, "dofs", (0, 0)))
        if not (a <= 3 <= c):
            continue
        k = float(getattr(b, "k", 0.0) or 0.0)
        if k > 0.0:
            return "spring"  # 有弹簧即按活动端（最弱约束覆盖）
        state = "fixed"
    return state or "free"


def _boundary_state(model: Any, elem: int) -> tuple[str, bool]:
    """索两端竖向约束组合 → (边界标签, 是否两端固定)。

    三态：竖向任一端自由 → ``竖向自由端``（解析 L0 不适用）；否则任一端
    弹簧 → ``活动/弹簧端``；两端均竖向硬约束 → ``两端固定``。找不到单元
    时沿用旧的"两端固定"默认，不改变既有行为。
    """
    ends: tuple[int, int] | None = None
    for e in getattr(model, "elements", []) or []:
        if int(getattr(e, "id", 0)) == int(elem):
            ends = (int(getattr(e, "n1", 0)), int(getattr(e, "n2", 0)))
            break
    if ends is None:
        return "两端固定", True
    states = [_vertical_support(model, n) for n in ends]
    if "free" in states:
        return "竖向自由端", False
    if "spring" in states:
        return "活动/弹簧端", False
    return "两端固定", True


def _is_fixed_both_ends(model: Any, elem: int) -> bool:
    """两端是否均竖向硬约束（兼容入口，等同 ``_boundary_state`` 的布尔）。"""
    return _boundary_state(model, elem)[1]


def build_stage_audit(
    model: Any,
    result: Any,
    *,
    weight_projection: str = "horizontal",
    solver_kind: str | None = None,
) -> StageAudit:
    """从模型 + SolveResult 构造统一审计表，不修改任何对象。

    ``weight_projection`` 只影响等效自重的登记口径（horizontal/chord），
    不改变模型、不改变内核结果。解析 L0 用目标索力作为 T 输入
    （设计状态），与内核回读 L0 对照；活动端按边界标签单列。

    ``solver_kind`` 默认 ``None`` 时取 ``result.kind``（既有口径，零污染）。
    但 ``stage_nl`` 内核内部复用 grillage3d 标识，单靠 ``result.kind`` 会把
    无应力索长路误记为初应变路；对拍脚本须显式传实际求解路径名。
    """
    from cable_l0_anchor import analytic_unstrained_length
    from cable_self_weight import cable_weight_nodal_loads

    kind = (str(solver_kind) if solver_kind is not None
            else str(getattr(result, "kind", "") or ""))
    audit = StageAudit(solver_kind=kind)
    stage_cables = getattr(result, "stage_cables", {}) or {}
    targets_by_stage: dict[tuple[int, int], float] = {}
    for s in getattr(model, "stages", []) or []:
        for elem, val in (getattr(s, "tensions", {}) or {}).items():
            targets_by_stage[(int(getattr(s, "id", 1)), int(elem))] = float(val)

    weight_loads, _ = cable_weight_nodal_loads(
        model, projection=weight_projection)
    equiv = {int(c.elem): abs(float(c.load_i_N)) + abs(float(c.load_j_N))
             for c in weight_loads}

    for (sid, elem), got in sorted(stage_cables.items()):
        Ln, Lh, w, EA = _cable_geometry(model, elem)
        achieved = float(got.get("T", 0.0) or 0.0)
        kernel_L0 = float(got.get("L0", 0.0) or 0.0)
        target = targets_by_stage.get((int(sid), int(elem)), 0.0)
        t_res = (abs(achieved - target) / target
                 if target > 0.0 and math.isfinite(target) else 0.0)
        analytic_L0 = 0.0
        if Ln > 0.0 and EA > 0.0 and target > 0.0:
            analytic_L0 = analytic_unstrained_length(
                target, Ln=Ln, Lh=Lh, w=w, EA=EA)
        l0_diff = (abs(kernel_L0 - analytic_L0) / analytic_L0
                   if analytic_L0 > 0.0 and kernel_L0 > 0.0 else 0.0)
        boundary_label, fixed = _boundary_state(model, elem)
        audit.rows.append(StageAuditRow(
            stage_id=int(sid), elem=int(elem),
            target_T_N=target, achieved_T_N=achieved,
            T_residual_rel=t_res, kernel_L0_m=kernel_L0,
            analytic_L0_m=analytic_L0, L0_rel_diff=l0_diff,
            w_N_per_m=w, chord_Ln_m=Ln, horizontal_Lh_m=Lh,
            equiv_load_N=equiv.get(int(elem), 0.0),
            weight_projection=weight_projection,
            boundary=boundary_label,
        ))
        if boundary_label == "竖向自由端":
            audit.issues.append(
                f"阶段 {sid} 索 {elem}：竖向存在自由端，解析 L0 闭式解"
                "（两端节点固定假设）不适用，L0 偏差不可当内核误差解读")
        elif not fixed and l0_diff > 1e-4:
            audit.issues.append(
                f"阶段 {sid} 索 {elem}：解析 L0 与内核 L0 差 {l0_diff:.2e}，"
                "活动/弹簧端节点位移所致，非内核错误")
    return audit
