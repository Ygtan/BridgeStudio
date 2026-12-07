#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""参数化箱梁截面 · 梯形（斜）腹板扩展（阶段 Q1）。

在 P1 ``BoxSection3D``（矩形截面 + 竖直腹板）基础上，以**统一仿射模型**
加入梯形腹板：截面每点在高度 z 处的横坐标按

    x'(x, z) = x · s(z),   s(z) = 1 − (2Δ/B)·(h − z)/h

收缩；Δ 为单侧底部内收量（m），Δ>0 表示上宽下窄，Δ<0 表示下宽上窄。
顶宽 B 保持 P1 语义（Δ=0 时 B 即全高外宽）。 Jacobians 为 s(z)，
仿射把直线映为直线，故所有边界仍是多边形，可精确积分。

计算口径
------------------------------------
* **A / IY / IZ**：外四边形 − 各内腔梯形，用多边形格林定理算面积、形心、
  ``∫y²dA`` / ``∫x²dA``，再平行移轴到形心轴。Δ=0 时退化为矩形，与
  ``box_section_3d.box_section_properties`` 逐位一致。
* **扭转 It**：多室 Bredt ``It = 4·AᵀB⁻¹A``。各室中线面积 ``A_m,i`` 用仿射
  梯形中线面积；柔度矩阵的对角/非对角由各壁的 ``∫ds'/t'(z)`` 组成，沿壁
  用 Simpson 数值积分（顶/底板壁长乘 s(z)、厚 tf；腹板长度用仿射弧长、
  厚度按 s(z) 缩放）。Δ=0 时被积函数为常数，退化为 P1 的 ``h_mid/t``，
  逐位一致。
* **诚实边界**：这是等效梁截面的**一阶仿射模型**，腹板水平厚度随高度按 s(z)
  缩变（真实等厚斜腹板与此有 O(Δ/B) 差），不是板壳精细解；畸变扭转、剪力滞
  沿宽分布、顶板横向坡度均不在本层。只出设计辅助量，不写 .dat、不进求解。

本模块只用纯标准库 + pydantic，复用 P1 的 ``solve_linear``，零内核改动。
"""
from __future__ import annotations

from typing import Any

from pydantic import BaseModel, Field, model_validator

from box_section_3d import (  # noqa: E402
    DEFAULT_E, DEFAULT_NU, box_section_properties as _p1_properties, solve_linear,
)

__all__ = [
    "TrapezoidBoxSection3D", "trapezoid_box_section_properties",
    "affine_scale", "polygon_area_moments",
]


def affine_scale(z: float, *, h: float, B: float, inset: float) -> float:
    """仿射横向缩放 s(z)；z∈[0,h]，s(h)=1，s(0)=1−2Δ/B。"""
    return 1.0 - (2.0 * inset / B) * (h - z) / h


def polygon_area_moments(points: list[tuple[float, float]]) -> tuple[float, float, float, float, float]:
    """多边形关于原点的 (A, Cx·A, Cy·A, ∫y²dA, ∫x²dA)，格林定理。

    ``points`` 逆时针为正。调用方用 ``Cx·A / A`` 取形心，用
    ``∫y²dA − A·Cy²`` 取形心轴惯性矩。洞按相反绕向传入即可自动相减。
    y 为竖向坐标（本模块里即 z）。
    """
    a = ax = ay = iyy = ixx = 0.0
    n = len(points)
    for k in range(n):
        x0, y0 = points[k]
        x1, y1 = points[(k + 1) % n]
        c = x0 * y1 - x1 * y0
        a += c
        ax += (x0 + x1) * c
        ay += (y0 + y1) * c
        iyy += (y0 * y0 + y0 * y1 + y1 * y1) * c
        ixx += (x0 * x0 + x0 * x1 + x1 * x1) * c
    return 0.5 * a, ax / 6.0, ay / 6.0, iyy / 12.0, ixx / 12.0


def _simpson(f: Any, a0: float, a1: float, n: int = 512) -> float:
    """复合 Simpson 积分（n 取偶数）。被积函数光滑，512 段足够 1e-12。"""
    if n % 2:
        n += 1
    step = (a1 - a0) / n
    s = f(a0) + f(a1)
    for i in range(1, n):
        s += (4.0 if i % 2 else 2.0) * f(a0 + i * step)
    return s * step / 3.0


def trapezoid_box_section_properties(
    *,
    h: float,
    tf: float,
    tw: float,
    cell_widths: tuple[float, ...],
    inset: float = 0.0,
    tw_mid: float | None = None,
    E: float = DEFAULT_E,
    nu: float = DEFAULT_NU,
    rho: float = 0.0,
) -> dict[str, Any]:
    """仿射梯形箱梁截面特性。``inset`` 为单侧底宽内收量（m），0 即 P1 矩形。"""
    n = len(cell_widths)
    if n < 1:
        raise ValueError("至少需要 1 个箱室")
    if any(w <= 0 for w in cell_widths):
        raise ValueError("箱室净宽必须为正")
    if h <= 0 or tf <= 0 or tw <= 0:
        raise ValueError("外高 / 翼缘厚 / 腹板厚必须为正")
    hw = h - 2.0 * tf
    if hw <= 0:
        raise ValueError("箱梁壁厚过大，内腔净高非正")

    tmid = tw if tw_mid is None else tw_mid
    if tmid <= 0:
        raise ValueError("中腹板厚必须为正")
    webs = [tw] + [tmid] * (n - 1) + [tw]
    B = sum(cell_widths) + sum(webs)
    s_bot = 1.0 - 2.0 * inset / B
    if s_bot <= 0:
        raise ValueError("底宽非正：内收量 2Δ 必须小于顶宽 B（开口/退化截面不适用）")

    # inset=0 完全委托 P1：不仅是数值逐位一致，也继承 P1 对不对称多室
    # 形心/IZ 的既有口径（P1 把 x 形心固定在 B/2、各室中心相对 B/2 移轴）。
    # 这样"默认零污染"是定义级保证，而非数值巧合。
    if inset == 0.0:
        p = _p1_properties(
            h=h, tf=tf, tw=tw, cell_widths=cell_widths,
            tw_mid=tw_mid, E=E, nu=nu, rho=rho)
        p.update(INSET=0.0, B_BOT=float(p["B"]), S_TOP_MID=1.0, S_BOT_MID=1.0)
        return p

    def scale(z: float) -> float:
        return affine_scale(z, h=h, B=B, inset=inset)

    # ---- 顶部（Δ=0 参考）几何：腹板中心、箱室中心 ----
    web_centers: list[float] = [-B / 2.0 + tw / 2.0]
    for i in range(n - 1):
        web_centers.append(web_centers[-1] + webs[i] / 2.0 + cell_widths[i] + webs[i + 1] / 2.0)
    web_centers.append(B / 2.0 - tw / 2.0)
    assert len(web_centers) == n + 1
    cell_centers: list[float] = []
    x_edge = -B / 2.0 + tw
    for i, w in enumerate(cell_widths):
        cell_centers.append(x_edge + w / 2.0)
        x_edge += w + webs[i + 1]

    # ---- A / IY / IZ：外多边形 − 内腔梯形（格林定理） ----
    outer = [
        (-B * s_bot / 2.0, 0.0), (B * s_bot / 2.0, 0.0),
        (B / 2.0, h), (-B / 2.0, h),
    ]
    A = ax = ay = iyy_o = ixx_o = 0.0
    parts: list[list[tuple[float, float]]] = [outer]
    for w, xc in zip(cell_widths, cell_centers):
        top_l, top_r = xc - w / 2.0, xc + w / 2.0
        cavity_ccw = [
            (scale(tf) * top_l, tf), (scale(tf) * top_r, tf),
            (scale(h - tf) * top_r, h - tf), (scale(h - tf) * top_l, h - tf),
        ]
        parts.append(list(reversed(cavity_ccw)))  # 反向绕行 = 洞
    for part in parts:  # 逐多边形积分后相加（不能拼成一个环，否则桥接边污染叉积）
        pa, pax, pay, piyy, pixx = polygon_area_moments(part)
        A += pa
        ax += pax
        ay += pay
        iyy_o += piyy
        ixx_o += pixx
    if A <= 0:
        raise ValueError("截面面积非正，几何不成立")
    cx, cy = ax / A, ay / A
    IY = iyy_o - A * cy * cy      # ∫(z−cz)² dA，强轴
    IZ = ixx_o - A * cx * cx      # ∫(x−cx)² dA，弱轴
    if IY <= 0 or IZ <= 0:
        raise ValueError("惯性矩非正，截面几何退化")

    # ---- 扭转：仿射中线的多室 Bredt ----
    z_top, z_bot = h - tf / 2.0, tf / 2.0
    h_mid = z_top - z_bot
    s_tm, s_bm = scale(z_top), scale(z_bot)

    def wall_integral(x_w: float, t_w: float) -> float:
        """斜腹板壁 ∫ds'/t'，沿 z 用 Simpson；ds' = √(1+(x_w·s')²) dz，t'=t_w·s(z)。"""
        k = 2.0 * inset / B / h  # s'(z)
        def f(z: float) -> float:
            sz = scale(z)
            return (1.0 + (x_w * k) ** 2) ** 0.5 / (t_w * sz)
        return _simpson(f, z_bot, z_top)

    web_wall = [wall_integral(xw, twj) for xw, twj in zip(web_centers, webs)]
    A_m: list[float] = []
    Bmat: list[list[float]] = [[0.0] * n for _ in range(n)]
    for i in range(n):
        w_mid = web_centers[i + 1] - web_centers[i]
        am = w_mid * (s_bm + s_tm) / 2.0 * h_mid
        A_m.append(am)
        Bmat[i][i] += s_tm * w_mid / tf + s_bm * w_mid / tf
        Bmat[i][i] += web_wall[i] + web_wall[i + 1]
        if i + 1 < n:
            Bmat[i][i + 1] -= web_wall[i + 1]
            Bmat[i + 1][i] -= web_wall[i + 1]

    flows = solve_linear(Bmat, A_m)
    It = 4.0 * sum(a * q for a, q in zip(A_m, flows))
    if It <= 0:
        raise ValueError("扭转常数非正，截面几何不成立")

    G = E / (2.0 * (1.0 + nu))
    # 腹板面积：沿腹板区积分 ∫ t_w·s(z) dz
    aw = sum(twj * _simpson(lambda z: scale(z), tf, h - tf) for twj in webs)
    # 截面模量必须按真实形心取距：inset≠0 时上下不对称，形心不在 h/2。
    # 早期版本沿用 h/2，inset>0（上宽下窄）时 cy>h/2，真实的 IY/cy
    # 小于 IY/(h/2)，下缘应力被低估——偏不安全。与 box_section_girder
    # 口径一致取远缘（max(cy, h-cy)）作保守值，inset=0 时退化回 h/2。
    wt_far = max(cy, h - cy)
    return {
        "A": A, "IY": IY, "IZ": IZ, "J": It, "G": G, "E": E, "nu": nu,
        "WT": IY / wt_far, "WB": IY / wt_far, "WY": IZ / (B / 2.0),
        "WTORS": It / max(tw, tmid), "AW": aw,
        "T_PLATE": max(tw, tf, tmid) * 1000.0,
        "B": B, "B_BOT": B * s_bot, "H": h, "TF": tf, "TW": tw, "TW_MID": tmid,
        "HW": hw, "N_CELLS": n,
        "INSET": inset, "S_TOP_MID": s_tm, "S_BOT_MID": s_bm,
        "CELL_WIDTHS": tuple(cell_widths), "CELL_CENTERS": tuple(cell_centers),
        "A_MID": tuple(A_m), "FLOWS": tuple(flows),
        "B_FLEX": tuple(tuple(r) for r in Bmat), "DENS": rho,
        "SHARED_FLOW": {i: flows[i] - flows[i + 1] for i in range(n - 1)},
    }


class TrapezoidBoxSection3D(BaseModel):
    """梯形（斜）腹板箱梁截面：P1 参数 + 可选底宽内收 ``inset``。

    ``inset > 0`` 上宽下窄；``inset < 0`` 下宽上窄；默认 0 完全等同 P1。
    """

    h: float = Field(gt=0, description="截面外高 m（顶部参考）")
    tf: float = Field(gt=0, description="顶板/底板厚 m")
    tw: float = Field(gt=0, description="外腹板厚 m")
    n_cells: int = Field(default=1, ge=1, description="箱室数")
    B: float | None = Field(default=None, gt=0, description="顶部外宽 m（等分箱室）")
    cell_widths: tuple[float, ...] = Field(default_factory=tuple,
                                           description="逐室净宽 m（顶部参考，优先于 B）")
    tw_mid: float | None = Field(default=None, gt=0, description="中腹板厚 m")
    inset: float = Field(default=0.0, description="单侧底宽内收量 m（>0 上宽下窄）")
    E: float = Field(default=DEFAULT_E, gt=0, description="弹性模量 Pa")
    nu: float = Field(default=DEFAULT_NU, gt=0, lt=0.5, description="泊松比")
    rho: float = Field(default=0.0, ge=0, description="密度 kg/m³")
    grade: str = Field(default="C50", description="混凝土强度等级")

    @model_validator(mode="after")
    def _resolve_widths(self) -> "TrapezoidBoxSection3D":
        if self.h - 2.0 * self.tf <= 0:
            raise ValueError("箱梁壁厚过大，内腔净高非正")
        tmid = self.tw if self.tw_mid is None else self.tw_mid
        webs_total = 2.0 * self.tw + (self.n_cells - 1) * tmid
        if self.cell_widths:
            if len(self.cell_widths) != self.n_cells:
                raise ValueError("cell_widths 数量必须等于 n_cells")
            widths = tuple(float(w) for w in self.cell_widths)
            derived_B = sum(widths) + webs_total
            if self.B is not None and abs(self.B - derived_B) > 1e-9:
                raise ValueError("B 与 cell_widths 不自洽")
            object.__setattr__(self, "B", derived_B)
        else:
            if self.B is None:
                raise ValueError("必须给 B 或 cell_widths")
            clear = (self.B - webs_total) / self.n_cells
            if clear <= 0:
                raise ValueError("箱梁壁厚过大，内腔净宽非正")
            widths = (clear,) * self.n_cells
        object.__setattr__(self, "cell_widths", widths)
        if 2.0 * self.inset >= float(self.B):
            raise ValueError("底宽非正：内收量 2Δ 必须小于顶宽 B")
        return self

    def properties(self) -> dict[str, Any]:
        return trapezoid_box_section_properties(
            h=self.h, tf=self.tf, tw=self.tw, cell_widths=self.cell_widths,
            inset=self.inset, tw_mid=self.tw_mid, E=self.E, nu=self.nu, rho=self.rho,
        )
