"""cable_l0_attribution.py —— L0 口径差的正交归因（Python 侧 opt-in）。

§56 曾登记两条调索内核的 L0 相对差约 0.11，但那组对比同时改变了三个
变量（几何、自重、边界），不能把差值直接解释为"内核口径差"。本模块用
**2×2×2 全因子**把三个因子逐个打开，在每一行上同时跑 `grillage3d` 与
`stage_nl`，再按主效应分解：

    ΔL0(总) ≈ 效应(几何) + 效应(自重) + 效应(内核)

关键判据：**只有索力真正命中的样本才能参与归因**。实测发现 `stage_nl`
的无应力索长迭代需要活动端自由度——两端硬约束时目标索力无法建立
（回读 T=0 或达到迭代上限），这类样本一律按 `target_hit=False` 登记并
从配对中剔除，绝不用 0 或猜测值填充。因此几何/自重/内核三项效应只在
弹簧端（B=1）的 2×2 命中样本上分解；边界效应只在 `grillage3d` 侧可测，
单列并注明不可跨内核比较。

口径与边界（必须显式登记）：

* 这是 **FEM 自身口径归因**，不是与 Midas 施工结果的对拍；不宣称
  FEM≡Midas，不反算 Midas 优化因子；
* 解析 L0 用 `cable_l0_anchor` 闭式解（两端全固定精确）。本建模器的
  "固定端"实际只约束 y/z、水平自由度未约束，故解析与内核仍有约 1e-3
  偏差，属边界效应，按标签登记；
* 不改 FEM-Eigen 内核、不写新 `.dat` 语法、默认不改既有模型、不升 Y/P/N。
"""
from __future__ import annotations

import itertools
import math
from pathlib import Path
from typing import Any

from pydantic import BaseModel, Field

SOURCE = "cable_l0_attribution.py"

SCOPE_NOTE = (
    "L0 口径差归因：2×2×2 全因子真跑两内核，只用在目标索力命中的样本上"
    "分解 ΔL0。只有『同几何同自重同边界下的两内核差』才是内核口径差；"
    "混杂对比的 0.11 量级差值主要来自几何。stage_nl 需要活动端自由度，"
    "两端硬约束时目标索力无法命中，按 target_hit=False 登记并剔除，"
    "边界效应只在 grillage3d 侧单列。这是 FEM 自身口径归因，不是 Midas "
    "对拍；不宣称 FEM≡Midas。两内核 L0 反算用同一个内核函数，差异来自求解"
    "路径的构型/位移不同（弹簧端越软、索力越大差越明显）。占比口径："
    "geometry_share 是几何效应/各效应绝对值之和（恒<=1，跨索力稳健）；"
    "geometry_over_gap 是几何效应/总 gap，内核项为负抵消时可 >100%，"
    "不是占比。分解残差单列登记。不改内核、不写新 .dat、不升 Y/P/N。"
)

FACTORS = ("几何", "自重", "内核", "边界(仅grillage3d)")
HIT_RTOL = 1e-3


class AttributionRow(BaseModel):
    """一个因子组合、两条内核路径的 T/L0 对照。"""

    geom_on: bool
    weight_on: bool
    boundary_on: bool
    drop_m: float
    w_N_per_m: float
    spring_k: float
    chord_Ln_m: float
    analytic_L0_m: float
    grillage_L0_m: float = 0.0
    stage_nl_L0_m: float = 0.0
    grillage_T_N: float = 0.0
    stage_nl_T_N: float = 0.0
    grillage_hit: bool = False
    stage_nl_hit: bool = False
    kernel_abs_diff_m: float = 0.0
    kernel_rel_diff: float = 0.0
    note: str = ""

    @property
    def label(self) -> str:
        return "%d%d%d" % (int(self.geom_on), int(self.weight_on),
                           int(self.boundary_on))


class AttributionEffect(BaseModel):
    """一个因子的主效应。"""

    factor: str
    delta_L0_m: float
    pct_of_baseline: float
    pairs: int
    note: str = ""


class AttributionResult(BaseModel):
    rows: list[AttributionRow] = Field(default_factory=list)
    effects: list[AttributionEffect] = Field(default_factory=list)
    baseline_L0_m: float = 0.0
    final_nl_L0_m: float = 0.0
    target_gap_m: float = 0.0
    #: 几何主效应 / 总 gap。内核项为负抵消项时该值可 >100%，不是占比。
    geometry_over_gap: float = 0.0
    #: 几何主效应 / 各效应绝对值之和，恒 <=1，跨索力稳健。
    geometry_share: float = 0.0
    decomposition_residual_m: float = 0.0
    decomposition_residual_rel: float = 0.0
    issues: list[str] = Field(default_factory=list)
    scope_note: str = SCOPE_NOTE

    def tables(self) -> dict[str, dict[str, Any]]:
        f_rows = [
            [r.label, f"{r.chord_Ln_m:.4f}", f"{r.w_N_per_m:.0f}",
             "弹簧" if r.boundary_on else "固定",
             f"{r.grillage_L0_m:.5f}" if r.grillage_L0_m > 0 else "—",
             f"{r.stage_nl_L0_m:.5f}" if r.stage_nl_L0_m > 0 else "—",
             f"{r.grillage_T_N:.0f}", f"{r.stage_nl_T_N:.0f}",
             "命中" if r.grillage_hit else "未命中",
             "命中" if r.stage_nl_hit else "未命中",
             f"{r.kernel_abs_diff_m:.5f}" if r.kernel_abs_diff_m > 0 else "—",
             f"{r.kernel_rel_diff:.2e}" if r.kernel_rel_diff > 0 else "—"]
            for r in self.rows
        ]
        e_rows = [
            [e.factor, f"{e.delta_L0_m:+.5f}", f"{e.pct_of_baseline:+.2f}%",
             e.pairs, e.note]
            for e in self.effects
        ]
        e_rows.append([
            "分解残差", f"{self.decomposition_residual_m:+.5f}",
            f"{self.decomposition_residual_rel:.2%}", "—",
            f"几何/总gap={self.geometry_over_gap:.1%}（负项抵消时可>100%）；"
            f"归一化几何占比={self.geometry_share:.1%}",
        ])
        note = SCOPE_NOTE
        if self.issues:
            note += " 登记：" + "；".join(self.issues)
        return {
            "cable_l0_factorial_table": {
                "title": "L0 差异归因：2×2×2 全因子双内核真跑（含命中判定）",
                "headers": ["组合 GWB", "弦长 (m)", "w (N/m)", "边界",
                            "grillage L0", "stage_nl L0", "grillage T (N)",
                            "stage_nl T (N)", "grillage 命中", "stage_nl 命中",
                            "内核差 (m)", "内核相对差"],
                "rows": f_rows,
                "note": note,
            },
            "cable_l0_effect_table": {
                "title": "L0 差异主效应分解（仅在命中样本上）",
                "headers": ["因子", "平均边际 ΔL0 (m)", "占基线比例",
                            "有效配对数", "说明"],
                "rows": e_rows,
                "note": note,
            },
        }

    def as_dict(self) -> dict[str, Any]:
        return self.model_dump()


def _finite(x: float) -> bool:
    return math.isfinite(x) and x > 0.0


def _mean(vals: list[float]) -> tuple[float, int]:
    return (sum(vals) / len(vals), len(vals)) if vals else (0.0, 0)


def run_l0_attribution(
    T_N: float = 200000.0,
    *,
    L_m: float = 10.0,
    A_m2: float = 0.01,
    E_Pa: float = 2.0e11,
    drop_m: float = 5.0,
    W_N_per_m: float = 7700.0,
    spring_k: float = 1.0e7,
    out_dir: str | Path,
) -> AttributionResult:
    """真跑全因子并分解 L0 差异；不修改传入对象，不写新 .dat 语法。

    ``out_dir`` 必填：所有求解产物落在该目录，绝不写回既有算例目录。
    """
    from cable_l0_anchor import analytic_unstrained_length
    from midas_cable_tuning_closure import (
        apply_targets_to_stage, build_multi_cable_stage_model,
    )
    from solver_3d import require, solve as solve_registered

    if not (_finite(T_N) and _finite(L_m) and _finite(A_m2) and _finite(E_Pa)):
        raise ValueError("T_N / L_m / A_m2 / E_Pa 必须是有限正数")
    if drop_m < 0.0 or W_N_per_m < 0.0 or spring_k < 0.0:
        raise ValueError("drop_m / W_N_per_m / spring_k 不能为负")

    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    kinds = ("grillage3d", "stage_nl")
    available = {k: require(k).available() for k in kinds}
    issues: list[str] = []
    for k, ok in available.items():
        if not ok:
            issues.append(f"{k} 内核缺席，对应列不参与归因")

    rows: list[AttributionRow] = []
    for g, w, b in itertools.product((0, 1), repeat=3):
        drop = float(drop_m) if g else 0.0
        weight = float(W_N_per_m) if w else 0.0
        spring = float(spring_k) if b else 0.0
        Ln = math.sqrt(float(L_m) ** 2 + drop ** 2)
        analytic = analytic_unstrained_length(
            float(T_N), Ln=Ln, Lh=float(L_m), w=weight,
            EA=float(E_Pa) * float(A_m2))
        row = AttributionRow(
            geom_on=bool(g), weight_on=bool(w), boundary_on=bool(b),
            drop_m=drop, w_N_per_m=weight, spring_k=spring,
            chord_Ln_m=Ln, analytic_L0_m=analytic,
        )
        model = build_multi_cable_stage_model(
            {1: float(T_N)}, L_m=float(L_m), A_m2=float(A_m2),
            E_Pa=float(E_Pa), drop_m=drop, real_W=weight, spring_k=spring)
        apply_targets_to_stage({1: float(T_N)}, model.stages[0])
        for kind in kinds:
            if not available[kind]:
                continue
            try:
                res = solve_registered(
                    model, kind=kind, out_dir=str(out),
                    dat_name=f"attr_{row.label}_{kind}.dat")
                got = (getattr(res, "stage_cables", {}) or {}).get((1, 1))
                l0 = float(got.get("L0", 0.0)) if got else 0.0
                achieved = float(got.get("T", 0.0)) if got else 0.0
                hit = (_finite(l0) and math.isfinite(achieved)
                       and abs(achieved - float(T_N)) / float(T_N) <= HIT_RTOL)
                if kind == "grillage3d":
                    row.grillage_L0_m = l0
                    row.grillage_T_N = achieved
                    row.grillage_hit = hit
                else:
                    row.stage_nl_L0_m = l0
                    row.stage_nl_T_N = achieved
                    row.stage_nl_hit = hit
                if not hit:
                    row.note = (f"{kind} 目标索力未命中（T={achieved:g}），"
                                f"已从归因配对剔除")
                    issues.append(f"组合 {row.label} {kind} 目标未命中，已剔除")
            except Exception as exc:  # noqa: BLE001
                row.note = f"{kind} 求解失败：{type(exc).__name__}: {str(exc)[:100]}"
                issues.append(f"组合 {row.label} {kind} 求解失败，已剔除")
        # 内核差只在两路都命中时才登记，避免拿未命中状态冒充同口径值。
        if row.grillage_hit and row.stage_nl_hit:
            diff = abs(row.grillage_L0_m - row.stage_nl_L0_m)
            row.kernel_abs_diff_m = diff
            row.kernel_rel_diff = diff / row.grillage_L0_m
        rows.append(row)

    def by_flags(g: int, w: int, b: int) -> AttributionRow | None:
        for r in rows:
            if (int(r.geom_on), int(r.weight_on), int(r.boundary_on)) == (g, w, b):
                return r
        return None

    def diff_of(lo: AttributionRow | None, hi: AttributionRow | None,
                kind: str) -> float | None:
        if lo is None or hi is None:
            return None
        if kind == "stage_nl":
            if not (lo.stage_nl_hit and hi.stage_nl_hit):
                return None
            return hi.stage_nl_L0_m - lo.stage_nl_L0_m
        if not (lo.grillage_hit and hi.grillage_hit):
            return None
        return hi.grillage_L0_m - lo.grillage_L0_m

    # 边界 B=1 是 stage_nl 唯一能命中目标索力的口径，几何/自重/内核
    # 三项效应都固定在这一层上分解，避免混入未命中样本。
    base = by_flags(0, 0, 1)
    final = by_flags(1, 1, 1)
    if base is None or final is None or not final.stage_nl_hit:
        raise RuntimeError("弹簧端基线或终态未命中，无法归因")

    def effect(factor_idx: int) -> AttributionEffect:
        deltas: list[float] = []
        # 固定 B=1，其余两个因子（G/W）逐个翻转；内核项不翻因子。
        if factor_idx == 3:  # 边界效应只在 grillage3d 侧可测
            for g, w in itertools.product((0, 1), repeat=2):
                d = diff_of(by_flags(g, w, 0), by_flags(g, w, 1), "grillage3d")
                if d is not None:
                    deltas.append(d)
            note = "grillage3d 侧；stage_nl 固定端未命中，不可跨内核比较"
        else:
            if factor_idx == 2:  # 内核：同因子组合上两内核直接相减
                for g, w in itertools.product((0, 1), repeat=2):
                    r = by_flags(g, w, 1)
                    if r is not None and r.kernel_rel_diff > 0.0:
                        deltas.append(r.stage_nl_L0_m - r.grillage_L0_m)
                note = "stage_nl − grillage3d；弹簧端同口径命中样本"
            else:
                # 只翻当前因子，另一个几何/自重因子作为控制变量取 0/1。
                control = 1 - factor_idx  # G(0)<->W(1)
                for value in (0, 1):
                    flags_off = [0, 0, 1]
                    flags_on = [0, 0, 1]
                    flags_off[control] = flags_on[control] = value
                    flags_on[factor_idx] = 1
                    d = diff_of(by_flags(*flags_off), by_flags(*flags_on),
                                "stage_nl")
                    if d is not None:
                        deltas.append(d)
                note = "stage_nl；弹簧端命中样本"
        mean, pairs = _mean(deltas)
        denom = 2 if factor_idx in (0, 1) else 4
        return AttributionEffect(
            factor=FACTORS[factor_idx], delta_L0_m=mean,
            pct_of_baseline=(100.0 * mean / base.grillage_L0_m
                             if _finite(base.grillage_L0_m) else 0.0),
            pairs=pairs,
            note=f"{note}；{pairs}/{denom} 有效配对",
        )

    effects = [effect(i) for i in range(4)]
    gap = final.stage_nl_L0_m - base.grillage_L0_m
    geom = effects[0].delta_L0_m
    # 边界效应只在 grillage3d 侧测量，不参与 stage_nl 终态 vs grillage3d
    # 基线的 gap 分解；分解残差要显式登记，不能藏在"占比"里。
    explained = sum(e.delta_L0_m for e in effects[:3])
    residual = gap - explained
    denom = sum(abs(e.delta_L0_m) for e in effects[:3])
    return AttributionResult(
        rows=rows, effects=effects,
        baseline_L0_m=base.grillage_L0_m,
        final_nl_L0_m=final.stage_nl_L0_m,
        target_gap_m=gap,
        geometry_over_gap=(geom / gap if gap > 0.0 else 0.0),
        geometry_share=(abs(geom) / denom if denom > 0.0 else 0.0),
        decomposition_residual_m=residual,
        decomposition_residual_rel=(abs(residual) / abs(gap)
                                    if abs(gap) > 0.0 else 0.0),
        issues=issues,
    )
