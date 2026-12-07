"""cable_l0_anchor.py —— 目标索力 → 无应力索长 L0 的独立解析锚点。

给调索一条**不依赖内核**的可审计真值链：内核 `iterateCableUnstrainedLengths`
的 L0 初值公式（FEM-Eigen/fem_3d_nl.hpp）为

    sag(T) = w²·Lh³ / (24·T²)
    L0     = (Ln + sag(T)) / (1 + T/EA)

本模块用**独立闭式解**复现这个关系，并提供：

* `analytic_unstrained_length()`：给定 T、弦长 Ln、水平投影 Lh、线重 w、EA，
  直接算 L0（含垂度缩短）；这是纯解析，不调用内核；
* `analytic_tension()`：反过来，给定 L0 用二分法求 T（缆索静力闭式反解），
  用于"下料长度 → 预期索力"的独立核对；
* `l0_anchor_table()`：把"解析 L0 / 内核 L0 / 相对偏差 / 工况说明"整理成表。

口径与边界（必须显式登记）：

* 闭式解是**两端节点位置固定**时的精确关系。若活动端接弹簧或结构耦合
  使节点位移，内核回读的 L0 会与闭式解分离——这不是内核错误，是边界条件
  不同；本模块把 `两端固定 / 活动端` 作为工况标签写在表里，不混为一谈；
* 内核 L0 文本只保留 6 位小数，故两端固定时残差量级 ~1e-6 属正常；
* 不宣称与 Midas 优化结果等价；不改内核、不写新 `.dat`、默认不改模型、
  不升 Y/P/N。
"""
from __future__ import annotations

import math
from typing import Any

from pydantic import BaseModel, Field

SOURCE = "cable_l0_anchor.py"

SCOPE_NOTE = (
    "目标索力→无应力索长 L0 的独立解析锚点：用 sag=w²Lh³/(24T²)、"
    "L0=(Ln+sag)/(1+T/EA) 复现内核初值公式，作为不依赖内核的可审计真值。"
    "只对两端节点固定的单索精确；活动端/结构耦合会因节点位移分离，须按工况"
    "标签分别登记，不混为一谈。内核 L0 文本 6 位小数，残差 ~1e-6 正常。"
    "不改内核、不写新 .dat、不升 Y/P/N。"
)


class L0AnchorRow(BaseModel):
    """一根索的解析锚点对照。"""

    elem: int
    target_T_N: float
    chord_Ln_m: float
    horizontal_Lh_m: float
    w_N_per_m: float
    EA_N: float
    sag_m: float
    analytic_L0_m: float
    kernel_L0_m: float = 0.0
    rel_diff: float = 0.0
    boundary: str = "两端固定"
    note: str = ""


class L0AnchorResult(BaseModel):
    """一组锚点结果。"""

    rows: list[L0AnchorRow] = Field(default_factory=list)
    scope_note: str = SCOPE_NOTE

    def tables(self) -> dict[str, dict[str, Any]]:
        rows = [
            [r.elem, r.target_T_N, r.chord_Ln_m, r.horizontal_Lh_m,
             r.w_N_per_m, r.sag_m, r.analytic_L0_m, r.kernel_L0_m,
             r.rel_diff, r.boundary]
            for r in self.rows
        ]
        return {
            "cable_l0_anchor_table": {
                "title": "目标索力 → 无应力索长 L0 独立解析锚点",
                "headers": ["单元", "目标 T (N)", "弦长 (m)", "水平投影 (m)",
                            "w (N/m)", "垂度缩短 (m)", "解析 L0 (m)",
                            "内核 L0 (m)", "相对偏差", "边界"],
                "rows": rows,
                "note": SCOPE_NOTE,
            }
        }

    def as_dict(self) -> dict[str, Any]:
        return self.model_dump()


def sag_shortening(w: float, Lh: float, T: float) -> float:
    """抛物线索垂度引起的弦长缩短量 s = w²·Lh³/(24T²)，m。"""
    if T <= 0.0:
        raise ValueError("目标索力 T 必须为正")
    if w < 0.0 or Lh < 0.0:
        raise ValueError("w / Lh 不能为负")
    return w * w * Lh ** 3 / (24.0 * T * T)


def analytic_unstrained_length(
    T: float, *, Ln: float, Lh: float, w: float = 0.0, EA: float,
) -> float:
    """闭式解：L0 = (Ln + s(T)) / (1 + T/EA)。

    与内核初值公式同源（fem_3d_nl.hpp:1695-1699），但这里是独立实现，
    不调用内核；用于给调索一条可审计真值。
    """
    if not (math.isfinite(T) and T > 0.0):
        raise ValueError("T 必须是有限正数")
    if not (math.isfinite(EA) and EA > 0.0):
        raise ValueError("EA 必须是有限正数")
    if not (math.isfinite(Ln) and Ln > 0.0):
        raise ValueError("Ln 必须是有限正数")
    if not (math.isfinite(Lh) and Lh >= 0.0):
        raise ValueError("Lh 必须是非负有限数")
    s = sag_shortening(float(w), float(Lh), float(T))
    return (float(Ln) + s) / (1.0 + float(T) / float(EA))


def analytic_tension(
    L0: float, *, Ln: float, Lh: float, w: float = 0.0, EA: float,
    T_lo: float = 1.0, T_hi: float = 1.0e9, tol: float = 1e-10,
    max_iter: int = 200,
) -> float:
    """反解：给定 L0 求 T，使 (Ln + s(T))/(1+T/EA) − L0 = 0。

    左端随 T 单调递减（s 与 T² 反比、分母随 T 增），故二分法稳健。
    用于"下料长度 → 预期索力"的独立核对。
    """
    if not (math.isfinite(L0) and L0 > 0.0):
        raise ValueError("L0 必须是有限正数")
    if not (math.isfinite(EA) and EA > 0.0):
        raise ValueError("EA 必须是有限正数")
    if not (math.isfinite(Ln) and Ln > 0.0):
        raise ValueError("Ln 必须是有限正数")
    if not (0.0 < T_lo < T_hi):
        raise ValueError("需满足 0 < T_lo < T_hi")
    if not (math.isfinite(tol) and tol > 0.0):
        raise ValueError("tol 必须是有限正数")

    def residual(T: float) -> float:
        return (float(Ln) + sag_shortening(float(w), float(Lh), T)) / (
            1.0 + T / float(EA)) - float(L0)

    lo, hi = float(T_lo), float(T_hi)
    flo, fhi = residual(lo), residual(hi)
    # 自适应扩展：f(T) 随 T 严格单调递减，f(hi) > L0 说明真实根在 hi 右侧。
    # 早期版本固定上界 1e9，对 T>1e9 的 L0 会误报「区间不同号」；桥梁索
    # EA 大、L0 小时这一边界可达。仅当用户未显式缩窄区间时扩展，保留
    # 显式给窄区间时的负例语义。
    explicit_narrow = (float(T_lo) != 1.0 or float(T_hi) != 1.0e9)
    if not explicit_narrow:
        for _ in range(80):
            if fhi <= 0.0:
                break
            hi *= 10.0
            fhi = residual(hi)
            if not math.isfinite(fhi):
                break
        for _ in range(80):
            if flo >= 0.0:
                break
            lo *= 0.1
            flo = residual(lo)
            if not math.isfinite(flo):
                break
    if flo * fhi > 0.0:
        raise ValueError(
            f"二分区间 [{lo:g}, {hi:g}] 不同号（f(lo)={flo:g}, f(hi)={fhi:g}），"
            "无法反解；请扩大区间")
    for _ in range(int(max_iter)):
        mid = 0.5 * (lo + hi)
        fm = residual(mid)
        if abs(fm) <= tol or (hi - lo) <= tol * max(1.0, mid):
            return mid
        if flo * fm <= 0.0:
            hi, fhi = mid, fm
        else:
            lo, flo = mid, fm
    return 0.5 * (lo + hi)


def l0_anchor_table(
    rows: list[L0AnchorRow],
) -> L0AnchorResult:
    """把解析/内核 L0 对照整理成结果对象（不改模型）。"""
    for r in rows:
        if r.kernel_L0_m > 0.0:
            r.rel_diff = abs(r.kernel_L0_m - r.analytic_L0_m) / max(
                abs(r.analytic_L0_m), 1e-30)
    return L0AnchorResult(rows=rows)
