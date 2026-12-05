#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""moment_combo.py —— 板弯矩影响面 × JTG D60 荷载组合设计值（opt-in 纯函数层）。

为什么需要这一层
----------------
``combination.py`` 做的是**梁端内力**线性组合（``γ_G·S_G + γ_Q·S_Q``），
``plate_influence_surface.py`` 做的是**活载弯矩影响面**扫描，两者之间没有
通道。§36 已登记边界「无弯矩组合设计值」——本模块把它补上：

    M_k(pos) = γ_G·M_k^dead + γ_Q·Σ_axle P·η_k(pos)      k ∈ {Mx, My, Mxy}
    M1(pos), M2(pos) = principal_moments(Mx, My, Mxy)
    设计值 = M1 最大值 / M2 最小值（取控制车队位置）

**关键口径（本模块存在的核心理由）**：主弯矩是 ``Mx/My/Mxy`` 的**非线性**
组合，``M1(γ_G·G + γ_Q·Q) ≠ γ_G·M1(G) + γ_Q·M1(Q)``。因此必须先在每个
车队位置把三分量按组合系数重组，再算主弯矩取包络；不能先对 Mx/My/Mxy
三张影响面各自取包络再代公式，更不能把 §36 的活载 M1 包络直接乘系数加上
恒载 M1。后一种错误做法由 ``naive_linear_principal()`` 显式保留为**反例
对照**，只用于证明差异，不用于设计。

线性分量（Mx/My/Mxy）则相反：因为组合是线性的，
``M_k max/min = γ_G·M_k^dead + γ_Q·(活载扫描 max/min)``，可以与扫描层对齐。

诚实的边界
----------
1. 单一响应点：影响面是为一个响应点生成的，恒载弯矩是该响应点的三分量
   单值（``DeadMoment``）。逐响应点出设计值图需调用方逐点重算，本层不做。
2. 组合系数直接复用 ``combination.ALL``（JTG D60-2015 基本/频遇/准永久），
   不在本模块另立一套，避免与报告/界面口径漂移。
3. 恒载弯矩单值必须来自线弹性静力工况；叠加原理对几何非线性/接触不成立。
4. 影响面仍是 §34~§36 的 Kirchhoff 协调板 opt-in 结果，不是 Midas 本体
   影响面真跑；不宣称 FEM≡Midas 组合设计值一致。
5. 不改内核、不改默认 ``.dat``、不进能力矩阵 Y/P/N；只有显式调用才生效。
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping

from combination import ALL, ComboSpec
from influence_surface_2d import InfluenceSurface2D, SurfaceVehicleCase, _positions
from plate_influence_surface import principal_moments, stress_from_moment

_SURF_KEYS = ("mx", "my", "mxy")


class MomentComboError(ValueError):
    """组合设计值输入非法：系数、影响面、恒载弯矩或物理边界不满足。"""


@dataclass(frozen=True)
class DeadMoment:
    """响应点处的恒载弯矩三分量（N·m/m，与 §35 弯矩正号一致）。

    由调用方从线弹性静力恒载工况解析/求解得到；本层不计算恒载弯矩，
    只把它当作已知单值参与组合。
    """

    mx: float
    my: float
    mxy: float
    label: str = "DEAD"

    def __post_init__(self) -> None:
        for name in _SURF_KEYS:
            v = float(getattr(self, name))
            if not math.isfinite(v):
                raise MomentComboError(f"恒载弯矩 {name} 必须为有限值：{v!r}")
        if not str(self.label).strip():
            raise MomentComboError("恒载弯矩标签不能为空")

    @property
    def is_zero(self) -> bool:
        return self.mx == 0.0 and self.my == 0.0 and self.mxy == 0.0


def _check_surfaces(surfs: Mapping[str, InfluenceSurface2D]) -> InfluenceSurface2D:
    if not isinstance(surfs, Mapping):
        raise MomentComboError("surfs 必须是 {mx,my,mxy: InfluenceSurface2D}")
    missing = [k for k in _SURF_KEYS if k not in surfs]
    if missing:
        raise MomentComboError(f"缺少弯矩影响面分量：{missing}")
    ref = surfs["mx"]
    if not isinstance(ref, InfluenceSurface2D):
        raise MomentComboError("surfs['mx'] 必须是 InfluenceSurface2D")
    for k in ("my", "mxy"):
        s = surfs[k]
        if not isinstance(s, InfluenceSurface2D):
            raise MomentComboError(f"surfs['{k}'] 必须是 InfluenceSurface2D")
        if s.x != ref.x or s.y != ref.y or len(s.eta) != len(ref.eta):
            raise MomentComboError(f"surfs['{k}'] 与 mx 网格不一致")
    return ref


def _check_spec(spec: ComboSpec) -> None:
    if not isinstance(spec, ComboSpec):
        raise MomentComboError("spec 必须是 combination.ComboSpec")
    for name in ("gamma_g", "gamma_q"):
        v = float(getattr(spec, name))
        if not math.isfinite(v) or v < 0.0:
            raise MomentComboError(f"组合系数 {name} 必须有限且非负：{v!r}")


def _live_components_at(surfs: Mapping[str, InfluenceSurface2D],
                        case: SurfaceVehicleCase,
                        px: float, py: float) -> tuple[float, float, float]:
    """车队头位于 (px,py) 时的活载弯矩三分量（N·m/m，未乘组合系数）。"""
    vals = [0.0, 0.0, 0.0]
    for axle in case.axles:
        ax = px - axle.dx_m if case.direction == "FORWARD" else px + axle.dx_m
        ay = py + axle.dy_m
        vals[0] += axle.load_N * surfs["mx"].eta_at(ax, ay)
        vals[1] += axle.load_N * surfs["my"].eta_at(ax, ay)
        vals[2] += axle.load_N * surfs["mxy"].eta_at(ax, ay)
    return vals[0], vals[1], vals[2]


def combined_components_at(dead: DeadMoment,
                           surfs: Mapping[str, InfluenceSurface2D],
                           case: SurfaceVehicleCase, spec: ComboSpec,
                           px: float, py: float) -> dict[str, float]:
    """给定车队头位置，返回组合后的三分量与活载原始三分量（供逐值手算复核）。

    这是本层的最小可核对单元：设计包络就是在所有 ``(px,py)`` 上调用它，
    再对主弯矩取极值。
    """
    _check_surfaces(surfs)
    _check_spec(spec)
    if not (math.isfinite(px) and math.isfinite(py)):
        raise MomentComboError("车队位置必须有限")
    lx, ly, lxy = _live_components_at(surfs, case, px, py)
    gg, gq = float(spec.gamma_g), float(spec.gamma_q)
    return {
        "mx": gg * dead.mx + gq * lx,
        "my": gg * dead.my + gq * ly,
        "mxy": gg * dead.mxy + gq * lxy,
        "live_mx": lx, "live_my": ly, "live_mxy": lxy,
        "dead_mx": dead.mx, "dead_my": dead.my, "dead_mxy": dead.mxy,
        "gamma_g": gg, "gamma_q": gq,
    }


def combine_moment_envelope(dead: DeadMoment,
                            surfs: Mapping[str, InfluenceSurface2D],
                            case: SurfaceVehicleCase, spec: ComboSpec, *,
                            thickness_m: float | None = None,
                            include_grid: bool = False) -> dict[str, Any]:
    """一种组合下的弯矩设计值包络（线性分量 + 主弯矩 + 表面应力）。

    主弯矩按每个车队位置先重组三分量再算，取 ``M1 max`` / ``M2 min`` 及
    各自控制位置；线性分量给出 min/max。扫描网格含「无活载」基线
    （``γ_G·dead``），保证活载不利方向为负时不漏报。
    """
    ref = _check_surfaces(surfs)
    _check_spec(spec)
    if thickness_m is not None:
        t = float(thickness_m)
        if not math.isfinite(t) or t <= 0.0:
            raise MomentComboError(f"thickness_m 必须有限且为正：{thickness_m!r}")
    xs = _positions(ref.x[0], ref.x[-1], case.step_x_m)
    ys = (_positions(case.y_lo_m, case.y_hi_m, case.step_y_m)
          if case.scan_y else [case.y_fixed_m])

    gg, gq = float(spec.gamma_g), float(spec.gamma_q)
    dmx, dmy, dmxy = float(dead.mx), float(dead.my), float(dead.mxy)

    # 无活载基线（含在包络候选中）
    bx, by, bxy = gg * dmx, gg * dmy, gg * dmxy
    b1, b2 = principal_moments(bx, by, bxy)
    mx_min = mx_max = bx
    my_min = my_max = by
    mxy_min = mxy_max = bxy
    m1_max, x_m1, y_m1 = b1, xs[0], ys[0]
    m2_min, x_m2, y_m2 = b2, xs[0], ys[0]

    tracer: list[list[float]] = []
    grid: list[list[float]] = []
    n_pos = 0
    for px in xs:
        row_best = (-math.inf, ys[0])
        for py in ys:
            lx, ly, lxy = _live_components_at(surfs, case, px, py)
            cx, cy, cxy = gg * dmx + gq * lx, gg * dmy + gq * ly, gg * dmxy + gq * lxy
            c1, c2 = principal_moments(cx, cy, cxy)
            mx_min, mx_max = min(mx_min, cx), max(mx_max, cx)
            my_min, my_max = min(my_min, cy), max(my_max, cy)
            mxy_min, mxy_max = min(mxy_min, cxy), max(mxy_max, cxy)
            if c1 > row_best[0]:
                row_best = (c1, py)
            if c1 > m1_max:
                m1_max, x_m1, y_m1 = c1, px, py
            if c2 < m2_min:
                m2_min, x_m2, y_m2 = c2, px, py
            if include_grid:
                grid.append([px, py, cx, cy, cxy, c1, c2])
            n_pos += 1
        t_s = px / case.speed_mps if case.speed_mps > 0.0 else 0.0
        tracer.append([px, row_best[1], row_best[0], t_s])

    return {
        "name": case.name, "label": ref.label, "combo": spec.key,
        "combo_name": spec.name, "expr": spec.expr, "use": spec.use,
        "gamma_g": gg, "gamma_q": gq,
        "dead_label": dead.label, "has_dead": not dead.is_zero,
        "n_positions": n_pos,
        "mx_min": mx_min, "mx_max": mx_max,
        "my_min": my_min, "my_max": my_max,
        "mxy_min": mxy_min, "mxy_max": mxy_max,
        "m1_max": m1_max, "x_m1": x_m1, "y_m1": y_m1,
        "m2_min": m2_min, "x_m2": x_m2, "y_m2": y_m2,
        "sigma_m1_max": (stress_from_moment(m1_max, thickness_m)
                         if thickness_m is not None else None),
        "thickness_m": (float(thickness_m) if thickness_m is not None else None),
        "tracer": tracer, "grid": grid,
        "note": (f"组合 {spec.key}（{spec.expr}）扫描 {n_pos} 个车队位置；"
                 "主弯矩按位置重组三分量后取包络，非线性不可先组合。"
                 + ("" if not dead.is_zero else " 恒载三分量全零。")),
    }


def moment_combinations(dead: DeadMoment,
                        surfs: Mapping[str, InfluenceSurface2D],
                        case: SurfaceVehicleCase,
                        combos: tuple[ComboSpec, ...] = ALL, *,
                        thickness_m: float | None = None,
                        include_grid: bool = False) -> list[dict[str, Any]]:
    """对一组组合（默认 JTG D60 三条）逐条出设计值包络，顺序与 ``combos`` 一致。"""
    for spec in combos:
        _check_spec(spec)
    return [combine_moment_envelope(dead, surfs, case, spec,
                                    thickness_m=thickness_m,
                                    include_grid=include_grid)
            for spec in combos]


def naive_linear_principal(dead: DeadMoment, live_m1_max: float,
                           spec: ComboSpec) -> float:
    """**错误做法反例对照**：``γ_G·M1(dead) + γ_Q·M1_live_max``。

    仅用于证明非线性不可交换（``combine_moment_envelope`` 的 ``m1_max``
    与本值在 Mxy≠0 时不同）。不得用于设计或报告结论。
    """
    _check_spec(spec)
    if not math.isfinite(live_m1_max):
        raise MomentComboError("live_m1_max 必须为有限值")
    return (float(spec.gamma_g) * principal_moments(dead.mx, dead.my, dead.mxy)[0]
            + float(spec.gamma_q) * float(live_m1_max))


def moment_combo_table(results: list[dict[str, Any]]) -> dict[str, Any]:
    """汇总表物料：一条组合一行，突出主弯矩与应力控制值。"""
    rows: list[list[Any]] = []
    for r in results:
        sig = r.get("sigma_m1_max")
        rows.append([
            r.get("combo_name"), r.get("expr"),
            round(r["mx_min"]), round(r["mx_max"]),
            round(r["my_min"]), round(r["my_max"]),
            round(r["m1_max"]), round(r["m2_min"]),
            "" if sig is None else round(sig),
            f"({r['x_m1']:.3g}, {r['y_m1']:.3g})",
        ])
    return {
        "title": "板弯矩组合设计值（JTG D60，opt-in）",
        "note": ("Mx/My 为线性分量包络；M1/M2 按每个车队位置先重组三分量"
                 "再算主弯矩取包络，主弯矩为非线性组合不可交换，**不是**"
                 " γ_G·M1(G)+γ_Q·M1(Q)；应力为 σ=6M1/h²。不是 Midas "
                 "本体组合结果，不宣称 FEM≡Midas。"),
        "headers": ["组合", "表达式", "Mx min", "Mx max", "My min", "My max",
                    "M1 max", "M2 min", "σ(M1)", "M1 控制位置 (x,y)"],
        "rows": rows,
    }


__all__ = [
    "MomentComboError", "DeadMoment", "combined_components_at",
    "combine_moment_envelope", "moment_combinations",
    "naive_linear_principal", "moment_combo_table",
]
