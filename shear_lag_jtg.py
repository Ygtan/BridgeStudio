#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""箱梁翼缘有效宽度（剪力滞）设计辅助 · JTG 3362-2018 §4.3.4（阶段 Q2）。

规范口径（§4.3.4，箱形截面梁腹板两侧上、下翼缘的有效宽度）::

    b_mi = ρ · b_i
    ρ_f = −6.44 r⁴ + 10.10 r³ − 3.56 r² − 1.44 r + 1.08   （跨中段）
    ρ_s =  21.86 r⁴ − 38.01 r³ + 24.57 r² − 7.67 r + 1.27   （支点段）
    r = b_i / l_i

    理论跨径 l_i（表 4.3.4）：简支 l；悬臂 1.5 l；
    连续梁边跨（边支点/跨中）0.8 l；中间跨跨中 0.6 l；
    中间支点 0.2·(左跨 + 右跨)。

边界（规范原文 + 注）：
* 当 h ≥ b_i/0.3 时，翼缘有效宽度取实际宽度（ρ = 1，govern=height）。
* 注 1：b_i 不应大于 0.25 l_i；超出即公式适用范围外，显式 ValueError 拒绝。
* 注 3/4：过渡段长度 c = 0.1 l，在 ρ_s·b_i 与 ρ_f·b_i 之间直线插入。
* ρ_f(r=0)=1.08、ρ_s(r=0)=1.27 > 1：取 min(ρ·b_i, b_i)，有效宽不超过实际宽。

公式来源交叉核对：JTG 3362-2018 §4.3.4 的 readthedocs 网页版在末次项有
排版重复（把线性项误写成四次项），本模块以三份规范 PDF 摘录逐字一致的
五项多项式为准（−1.44 r 与 −7.67 r 为线性项）。

定位：**纯设计辅助量**——只给 b_mi / ρ，不改 A/IY/IZ/It、不接回求解、
不写 .dat、不进 ModelSpec3D 默认输出。零内核改动。纯标准库。
"""
from __future__ import annotations

from typing import Any

__all__ = [
    "rho_mid", "rho_support", "rho_from_ratio", "theoretical_span",
    "effective_width", "effective_width_along_span",
    "box_flange_bi", "flange_effective_widths", "ZONE_MID", "ZONE_SUPPORT", "SYSTEMS",
]

ZONE_MID = "mid"
ZONE_SUPPORT = "support"
#: 表 4.3.4 的结构体系键
SYSTEMS = (
    "simple",             # 简支梁            l_i = l
    "cantilever",         # 悬臂梁            l_i = 1.5 l
    "continuous_end",     # 连续梁边跨        l_i = 0.8 l
    "continuous_mid",     # 连续梁中间跨跨中  l_i = 0.6 l
    "continuous_support", # 连续梁中间支点    l_i = 0.2 (l_left + l_right)
)


def rho_mid(r: float) -> float:
    """跨中段系数 ρ_f（§4.3.4-2）。"""
    r = float(r)
    return -6.44 * r ** 4 + 10.10 * r ** 3 - 3.56 * r ** 2 - 1.44 * r + 1.08


def rho_support(r: float) -> float:
    """支点段系数 ρ_s（§4.3.4-4）。"""
    r = float(r)
    return 21.86 * r ** 4 - 38.01 * r ** 3 + 24.57 * r ** 2 - 7.67 * r + 1.27


def rho_from_ratio(r: float, zone: str = ZONE_MID) -> float:
    if zone == ZONE_MID:
        return rho_mid(r)
    if zone == ZONE_SUPPORT:
        return rho_support(r)
    raise ValueError("zone 必须为 'mid' 或 'support'")


def theoretical_span(
    l: float, *, system: str,
    l_left: float | None = None, l_right: float | None = None,
) -> float:
    """表 4.3.4 理论跨径 l_i。``l`` 为该跨计算跨径（m）。"""
    l = float(l)
    if l <= 0:
        raise ValueError("计算跨径必须为正")
    if system == "simple":
        return l
    if system == "cantilever":
        return 1.5 * l
    if system == "continuous_end":
        return 0.8 * l
    if system == "continuous_mid":
        return 0.6 * l
    if system == "continuous_support":
        if l_left is None or l_right is None or l_left <= 0 or l_right <= 0:
            raise ValueError("中间支点需给相邻两跨 l_left / l_right（均为正）")
        return 0.2 * (float(l_left) + float(l_right))
    raise ValueError("未知体系 %r，允许：%s" % (system, ", ".join(SYSTEMS)))


def effective_width(
    bi: float, li: float, *, zone: str = ZONE_MID, h: float | None = None,
) -> dict[str, Any]:
    """单个翼缘条带的有效宽度 b_mi（设计辅助）。

    返回 ``bi/li/r/rho/b_mi/govern/zone``；``govern`` 取值：
    ``formula``（按 ρ 折减）、``height``（h≥bi/0.3 取实际宽）、
    ``cap``（ρ>1 时截到实际宽）。
    """
    bi = float(bi)
    li = float(li)
    if bi <= 0 or li <= 0:
        raise ValueError("翼缘实际宽 bi 与理论跨径 li 必须为正")
    r = bi / li
    if r > 0.25 + 1e-12:
        raise ValueError(
            "bi/li=%.4f > 0.25，超出 §4.3.4 注1 适用范围（公式不适用）" % r)
    if h is not None and float(h) >= bi / 0.3:
        rho = 1.0
        govern = "height"
    else:
        rho = rho_from_ratio(r, zone)
        govern = "formula"
    b_mi = rho * bi
    if b_mi > bi:
        b_mi = bi
        govern = "cap"
    return dict(bi=bi, li=li, r=r, rho=rho, b_mi=b_mi,
                govern=govern, zone=zone)


def effective_width_along_span(
    bi: float, *, l: float, system: str,
    x: float, l_left: float | None = None, l_right: float | None = None,
    h: float | None = None, support_system: str | None = None,
) -> dict[str, Any]:
    """过渡段直线插入（§4.3.4 注 3/4）。

    ``x`` 为距支点的距离（m），``c = 0.1 l``：x≤c 时从支点值 ρ_s·b_i
    线性过渡到跨中值 ρ_f·b_i；x>c 取跨中值。``system`` 决定跨中理论跨径；
    ``support_system`` 可单独指定支点体系（如边跨内支点用
    ``continuous_support``），缺省时保持旧口径。返回同
    :func:`effective_width` 并附 ``x/c/zone``。
    """
    l = float(l)
    x = float(x)
    if l <= 0 or x < 0:
        raise ValueError("跨径须为正，距支点距离 x 须非负")
    li_mid = theoretical_span(l, system=system, l_left=l_left, l_right=l_right)
    mid = effective_width(bi, li_mid, zone=ZONE_MID, h=h)
    degraded = False
    if support_system is not None:
        li_sup = theoretical_span(
            l, system=support_system, l_left=l_left, l_right=l_right)
    elif system == "continuous_end" or not system.startswith("continuous"):
        # 边跨：边支点 0.8 l 与跨中相同；简支/悬臂：支点跨中同为 l / 1.5 l
        li_sup = li_mid
    elif l_left is not None and l_right is not None:
        li_sup = theoretical_span(
            l, system="continuous_support", l_left=l_left, l_right=l_right)
    else:
        # 中间跨但缺相邻跨：降级用跨中 li 算支点 ρ_s，并如实标注
        li_sup = li_mid
        degraded = True
    sup = effective_width(bi, li_sup, zone=ZONE_SUPPORT, h=h)
    c = 0.1 * l
    t = min(x / c, 1.0) if c > 0 else 1.0
    b_mi = sup["b_mi"] + t * (mid["b_mi"] - sup["b_mi"])
    rho = b_mi / bi
    return dict(bi=float(bi), li=li_mid, li_support=li_sup, r=float(bi) / li_mid,
                rho=rho, b_mi=b_mi, govern="transition", zone="support->mid",
                x=x, c=c, t=t, b_mi_mid=mid["b_mi"], b_mi_support=sup["b_mi"],
                support_span_degraded=degraded)


def box_flange_bi(
    cell_widths: tuple[float, ...], tw: float, tw_mid: float | None = None,
) -> tuple[float, ...]:
    """从箱梁截面推导**每道腹板**对应的顶板/底板翼缘实际宽 b_i（图 4.3.4）。

    取相邻腹板中心线的中分点划分翼缘带：外腹板带 = 外缘到中心 + 到下一腹板中点；
    中腹板带 = 左右相邻腹板中心距各半。各带 b_i 之和恰为顶板外宽 B（自洽）。
    """
    widths = tuple(float(w) for w in cell_widths)
    if not widths or any(w <= 0 for w in widths):
        raise ValueError("箱室净宽须为正")
    tw = float(tw)
    tmid = tw if tw_mid is None else float(tw_mid)
    if tw <= 0 or tmid <= 0:
        raise ValueError("腹板厚须为正")
    n = len(widths)
    webs = [tw] + [tmid] * (n - 1) + [tw]
    B = sum(widths) + sum(webs)
    centers = [-B / 2.0 + tw / 2.0]
    for i in range(n - 1):
        centers.append(centers[-1] + webs[i] / 2.0 + widths[i] + webs[i + 1] / 2.0)
    centers.append(B / 2.0 - tw / 2.0)
    edges = [-B / 2.0]
    for a, b in zip(centers[:-1], centers[1:]):
        edges.append((a + b) / 2.0)
    edges.append(B / 2.0)
    return tuple(edges[j + 1] - edges[j] for j in range(n + 1))


def flange_effective_widths(
    bi_values: tuple[float, ...], li: float, *, zone: str = ZONE_MID,
    h: float | None = None, B: float | None = None,
) -> dict[str, Any]:
    """逐腹板有效宽度汇总（设计辅助表）。

    返回 ``rows``（每道腹板一条）、``b_eff_total``（各带有效宽之和）、
    ``B``（外宽，若给出）、``ratio``（b_eff_total/B）。不接回求解。
    """
    rows = [effective_width(bi, li, zone=zone, h=h) for bi in bi_values]
    total = sum(r["b_mi"] for r in rows)
    out: dict[str, Any] = dict(rows=rows, b_eff_total=total, zone=zone,
                              n_webs=len(rows))
    if B is not None:
        out["B"] = float(B)
        out["ratio"] = total / float(B)
    return out
