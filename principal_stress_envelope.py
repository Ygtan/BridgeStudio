#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""principal_stress_envelope.py —— 板主应力 σ1/σ2 与主方向 θp 包络（opt-in 纯函数层）。

补的边界
--------
§36/§37 与状态第 27 条登记「无主应力方向包络」。已有的
``plate_influence_surface.principal_envelope`` 只给主弯矩 M1 最大 / M2 最小，
``moment_combo`` 只在**单一响应点**给 σ=6M1/h²。本层补两点：

1. **σ1/σ2 分别包络**：σ1=6M1/h²、σ2=6M2/h²，逐车队位置重组三分量后取
   σ1 max / σ2 min，两者控制位置可不同；
2. **θp 主方向圆周包络**：θp=0.5·atan2(2Mxy, Mx−My) 是**轴方向**，周期 π，
   直接 min/max 会在 ±π/2 边界跳变（例：89° 与 91° 被误算成 180° 跨度）。
   本层用 doubling angle φ=2θ（周期 2π）求**最小覆盖弧**，并给圆均值与
   集中性判据；控制位置随弧端点一起给出。

不可交换性（本层存在的核心理由）
--------------------------------
- σ1/σ2 是 Mx/My/Mxy 的**非线性**组合（主弯矩×6/h²），必须先逐位置重组
  再取包络；不能先对 Mx/My/Mxy 各自扫描取包络再代公式。
- θp 控制位置与 σ1 控制位置**可以不重合**；``naive_angle_at_sigma1_control``
  显式保留「用 σ1 最大处方向代表全场方向」的错误做法作反例对照，
  只用于证明差异，不用于设计。

诚实的边界
----------
1. 板上下表面纤维应力符号相反；σ1≥σ2 是代数值，σ1 max 对应下表面最大拉、
   σ2 min 对应上表面最大压；不是 von Mises 或主应力差设计值。
2. 恒载三分量须来自线弹性静力工况；叠加原理对几何非线性/接触不成立。
3. 影响面仍是 §34~§36 的 Kirchhoff 协调板 opt-in 结果，不是 Midas 本体
   真跑；不宣称 FEM≡Midas 主应力方向。
4. 方向包络的最小覆盖弧是**轴方向**统计（周期 π）；若覆盖弧宽 ≥ π/2
   说明方向分散，返回 ``concentrated=False``，不得当作单一主方向使用。
5. 不改内核、不改默认 ``.dat``、不进能力矩阵 Y/P/N；只有显式调用才生效。
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping

from combination import ComboSpec
from influence_surface_2d import InfluenceSurface2D, SurfaceVehicleCase, _positions
from moment_combo import DeadMoment, _check_surfaces, _check_spec, _live_components_at
from plate_influence_surface import (
    principal_angle, principal_moments, stress_from_moment,
)

_SURF_KEYS = ("mx", "my", "mxy")


class PrincipalStressError(ValueError):
    """主应力包络输入非法：厚度、网格、角度序列或物理边界不满足。"""


def stresses_from_components(mx: float, my: float, mxy: float,
                             thickness_m: float) -> tuple[float, float, float]:
    """由弯矩三分量求 ``(σ1, σ2, θp)``，σ1≥σ2，θp 为 σ1 轴方向（弧度）。

    ``σ1,2 = 6·M1,2/h²``，``θp = 0.5·atan2(2Mxy, Mx−My)``。
    迹不变量 ``σ1+σ2 = 6(Mx+My)/h²`` 与 Mxy 无关，是逐值守卫锚点。
    """
    t = float(thickness_m)
    if not math.isfinite(t) or t <= 0.0:
        raise PrincipalStressError(f"thickness_m 必须有限且为正：{thickness_m!r}")
    m1, m2 = principal_moments(mx, my, mxy)
    s1 = stress_from_moment(m1, t)
    s2 = stress_from_moment(m2, t)
    return s1, s2, principal_angle(mx, my, mxy)


def direction_residual(mx: float, my: float, mxy: float,
                       theta_rad: float) -> float:
    """主方向特征方程残差 ``(Mx−My)·sin2θ − 2Mxy·cos2θ``，应为零。

    这是 θp 的独立硬锚点：不复用 principal_angle 的算法，只核对方向
    确实把弯矩张量对角化（Mxy≠0 时非零方向会被立即识别）。
    """
    if not math.isfinite(float(theta_rad)):
        raise PrincipalStressError("theta_rad 必须为有限值")
    return ((float(mx) - float(my)) * math.sin(2.0 * float(theta_rad))
            - 2.0 * float(mxy) * math.cos(2.0 * float(theta_rad)))


def stress_invariants(mx: float, my: float, mxy: float,
                      thickness_m: float) -> tuple[float, float]:
    """返回主应力 ``(迹, 差)``：迹=6(Mx+My)/h²，差=12·R/h²。

    两者与 θp 独立，可用作「方向变化但不变量守恒」的硬锚点。
    """
    s1, s2, _ = stresses_from_components(mx, my, mxy, thickness_m)
    return s1 + s2, s1 - s2


def _normalize_axis(angle_rad: float) -> float:
    """把轴方向角折到 ``(-π/2, π/2]``（θ 与 θ+π 等价）。"""
    a = math.fmod(float(angle_rad), math.pi)
    if a <= -math.pi / 2:
        a += math.pi
    elif a > math.pi / 2:
        a -= math.pi
    # 精确边界：-π/2 与 +π/2 是同一轴，统一取 +π/2
    if math.isclose(a, -math.pi / 2, abs_tol=1e-15):
        a = math.pi / 2
    return a


def angle_circular_envelope(angles_rad: list[float], *,
                            positions: list[tuple[float, float]] | None = None
                            ) -> dict[str, Any]:
    """轴方向角（周期 π）的**最小覆盖弧**圆统计。

    做法：φ=2θ 使周期变 2π，排序后取最大间隔为「空白区」，
    覆盖弧 = 2π − max_gap；圆均值由 ``atan2(Σsinφ, Σcosφ)`` 给出。

    返回 ``theta_min_rad`` / ``theta_max_rad``（弧两端，折到 (-π/2,π/2]）、
    ``span_rad``、``theta_mean_rad``、``concentrated``（弧宽 < π/2）、
    ``theta_min_pos`` / ``theta_max_pos``（弧端点对应的车队位置）。
    """
    vals = [_normalize_axis(a) for a in angles_rad]
    if not vals:
        raise PrincipalStressError("角度序列为空，无法求方向包络")
    if not all(math.isfinite(v) for v in vals):
        raise PrincipalStressError("角度序列含非有限值")
    if positions is not None and len(positions) != len(vals):
        raise PrincipalStressError("positions 长度必须与 angles_rad 一致")

    phis = sorted(math.fmod(2.0 * v, 2.0 * math.pi) % (2.0 * math.pi)
                  for v in vals)
    n = len(phis)
    # 最大间隔（含 2π 环绕），其两端即最小覆盖弧的终点与起点
    gaps = [(phis[(i + 1) % n] - phis[i]) % (2.0 * math.pi)
            for i in range(n)]
    gap_max = max(gaps)
    i_max = gaps.index(gap_max)
    phi_start = phis[(i_max + 1) % n]
    phi_end = phis[i_max]
    span_phi = (phi_end - phi_start) % (2.0 * math.pi)
    # 单角度或全部角度相同：gaps 全为 0，最小覆盖弧退化为单点，跨度 0
    if n == 1 or gap_max == 0.0:
        span_phi = 0.0

    sin_sum = math.fsum(math.sin(p) for p in phis)
    cos_sum = math.fsum(math.cos(p) for p in phis)
    phi_mean = (math.atan2(sin_sum, cos_sum)) % (2.0 * math.pi)

    def pos_of(phi: float) -> tuple[float, float] | None:
        if positions is None:
            return None
        # 找与该 φ 对应的原始索引（doubling 后同值的角可任取一端）
        for a, p in zip(vals, positions):
            if math.isclose(math.fmod(2.0 * a, 2.0 * math.pi) % (2.0 * math.pi),
                            phi, abs_tol=1e-12):
                return p
        return None

    return {
        "theta_min_rad": _normalize_axis(phi_start / 2.0),
        "theta_max_rad": _normalize_axis(phi_end / 2.0),
        "span_rad": span_phi / 2.0,
        "theta_mean_rad": _normalize_axis(phi_mean / 2.0),
        "concentrated": (span_phi / 2.0) < math.pi / 2 - 1e-12,
        "theta_min_pos": pos_of(phi_start),
        "theta_max_pos": pos_of(phi_end),
        "n_angles": n,
    }


def stress_envelope_from_states(
    states: list[tuple[float, float, float] | tuple[float, float, float, tuple[float, float]]],
    thickness_m: float, *, min_sigma_fraction: float = 0.05,
) -> dict[str, Any]:
    """从三分量序列直接求主应力/方向包络（合成锚点用，不依赖影响面）。

    每项 ``(mx,my,mxy)`` 或 ``(mx,my,mxy,(x,y))``；顺序即扫描顺序。
    口径与 ``principal_stress_envelope`` 的汇总部分完全一致，便于守卫用
    可手算的合成状态严格核对圆统计与 σ1/σ2 包络。
    """
    samples: list[tuple[float, float, float, float, float]] = []
    for st in states:
        if len(st) == 3:
            mx, my, mxy = st  # type: ignore[misc]
            px = py = 0.0
        elif len(st) == 4:
            mx, my, mxy, pos = st  # type: ignore[misc]
            px, py = float(pos[0]), float(pos[1])
        else:
            raise PrincipalStressError("状态必须为 (mx,my,mxy) 或 (mx,my,mxy,(x,y))")
        s1, s2, th = stresses_from_components(mx, my, mxy, thickness_m)
        samples.append((s1, s2, float(px), float(py), th))
    if not samples:
        raise PrincipalStressError("状态序列为空")
    return _summarize_samples(samples, thickness_m,
                              min_sigma_fraction=min_sigma_fraction)


def _summarize_samples(
    samples: list[tuple[float, float, float, float, float]],
    thickness_m: float, *, min_sigma_fraction: float = 0.05,
) -> dict[str, Any]:
    """由 ``(σ1,σ2,x,y,θ)`` 样本汇总 σ1/σ2 包络与 θp 方向弧。"""
    frac = float(min_sigma_fraction)
    if not math.isfinite(frac) or not (0.0 <= frac <= 1.0):
        raise PrincipalStressError(f"min_sigma_fraction 必须在 [0,1]：{frac!r}")
    if not samples:
        raise PrincipalStressError("样本序列为空")
    max_abs_s1 = max(abs(s[0]) for s in samples)
    if max_abs_s1 == 0.0:
        raise PrincipalStressError("所有位置 σ1 均为零，主方向无物理意义")
    s1_max, x_s1, y_s1 = samples[0][0], samples[0][2], samples[0][3]
    s2_min, x_s2, y_s2 = samples[0][1], samples[0][2], samples[0][3]
    th_s1 = samples[0][4]
    for s1, s2, px, py, th in samples:
        if s1 > s1_max:
            s1_max, x_s1, y_s1, th_s1 = s1, px, py, th
        if s2 < s2_min:
            s2_min, x_s2, y_s2 = s2, px, py
    kept = [s for s in samples if abs(s[0]) >= frac * max_abs_s1]
    angles = [s[4] for s in kept]
    angle_pos = [(s[2], s[3]) for s in kept]
    arc = angle_circular_envelope(angles, positions=angle_pos)
    arc["n_directions_used"] = len(kept)
    arc["n_directions_dropped"] = len(samples) - len(kept)
    arc["min_sigma_fraction"] = frac
    return {
        "thickness_m": float(thickness_m),
        "sigma1_max": s1_max, "x_sigma1": x_s1, "y_sigma1": y_s1,
        "sigma2_min": s2_min, "x_sigma2": x_s2, "y_sigma2": y_s2,
        "theta_at_sigma1": _normalize_axis(th_s1),
        "direction_envelope": arc,
        "n_positions": len(samples),
    }


def principal_stress_envelope(
    surfs: Mapping[str, InfluenceSurface2D],
    case: SurfaceVehicleCase,
    thickness_m: float, *,
    dead: DeadMoment | None = None,
    spec: ComboSpec | None = None,
    include_grid: bool = False,
    min_sigma_fraction: float = 0.05,
) -> dict[str, Any]:
    """逐车队位置扫描三分量，给 σ1 max / σ2 min 与 θp 圆周包络。

    ``dead`` 与 ``spec`` 必须同时给或同时不给：同时给时三分量按
    ``γ_G·dead + γ_Q·活载`` 组合（口径与 ``moment_combo`` 完全一致）；
   都不给时只算活载。扫描网格含「无活载」基线，避免活载不利方向为负时漏报。

    ``min_sigma_fraction`` 是方向统计的显著性阈值：只把 ``|σ1| ≥ frac·max|σ1|``
   的位置纳入 θp 包络。零/近零应力处 atan2 方向是数值噪声、无物理意义，
   若全纳入会把包络污染成整圆。σ1/σ2 包络本身不受该阈值影响。
    """
    ref = _check_surfaces(surfs)
    t = float(thickness_m)
    if not math.isfinite(t) or t <= 0.0:
        raise PrincipalStressError(f"thickness_m 必须有限且为正：{thickness_m!r}")
    if (dead is None) != (spec is None):
        raise PrincipalStressError("dead 与 spec 必须同时给或同时不给")
    if dead is not None:
        _check_spec(spec)  # type: ignore[arg-type]
    frac = float(min_sigma_fraction)
    if not math.isfinite(frac) or not (0.0 <= frac <= 1.0):
        raise PrincipalStressError(f"min_sigma_fraction 必须在 [0,1]：{frac!r}")

    xs = _positions(ref.x[0], ref.x[-1], case.step_x_m)
    ys = (_positions(case.y_lo_m, case.y_hi_m, case.step_y_m)
          if case.scan_y else [case.y_fixed_m])
    gg, gq = (float(spec.gamma_g), float(spec.gamma_q)) if spec else (0.0, 1.0)
    dmx, dmy, dmxy = (float(dead.mx), float(dead.my), float(dead.mxy)) if dead else (0.0, 0.0, 0.0)

    bx, by, bxy = gg * dmx, gg * dmy, gg * dmxy
    s1_b, s2_b, th_b = stresses_from_components(bx, by, bxy, t)
    samples: list[tuple[float, float, float, float, float]] = [
        (s1_b, s2_b, xs[0], ys[0], th_b)]
    tracer: list[list[float]] = []
    grid: list[list[float]] = []
    n_pos = 0
    for px in xs:
        row_best = (-math.inf, ys[0])
        for py in ys:
            lx, ly, lxy = _live_components_at(surfs, case, px, py)
            cx, cy, cxy = gg * dmx + gq * lx, gg * dmy + gq * ly, gg * dmxy + gq * lxy
            s1, s2, th = stresses_from_components(cx, cy, cxy, t)
            if s1 > row_best[0]:
                row_best = (s1, py)
            samples.append((s1, s2, px, py, th))
            if include_grid:
                grid.append([px, py, cx, cy, cxy, s1, s2, th])
            n_pos += 1
        tracer.append([px, row_best[1], row_best[0]])

    summary = _summarize_samples(samples, t, min_sigma_fraction=frac)
    return {
        **summary,
        "name": case.name, "label": ref.label,
        "combo": spec.key if spec else "LIVE_ONLY",
        "gamma_g": gg, "gamma_q": gq,
        "has_dead": dead is not None and not dead.is_zero,
        "tracer": tracer, "grid": grid,
        "note": ("σ1/σ2 按每个车队位置先重组三分量再取包络；θp 是轴方向"
                 "（周期 π），用 doubling angle 最小覆盖弧统计，不是对角度"
                 "直接 min/max。不是 Midas 本体结果，不宣称 FEM≡Midas。"),
    }


def naive_angle_at_sigma1_control(
    surfs: Mapping[str, InfluenceSurface2D],
    case: SurfaceVehicleCase,
    thickness_m: float, *,
    dead: DeadMoment | None = None,
    spec: ComboSpec | None = None,
) -> float:
    """**错误做法反例对照**：取 σ1 最大处的 θp 代表全场主方向。

    仅用于证明「σ1 控制位置的方向 ≠ 方向包络端点」时本值会漏报，
    不得用作设计方向。扫描口径与 ``principal_stress_envelope`` 一致。
    """
    r = principal_stress_envelope(surfs, case, thickness_m,
                                  dead=dead, spec=spec)
    return float(_normalize_axis(r["theta_at_sigma1"]))


__all__ = [
    "PrincipalStressError", "stresses_from_components", "direction_residual",
    "stress_invariants",
    "angle_circular_envelope", "stress_envelope_from_states",
    "principal_stress_envelope", "naive_angle_at_sigma1_control",
]
