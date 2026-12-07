#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""真实桥梁箱梁截面参数模型 · 悬挑顶板 + 等厚斜腹板 + 顶底不等厚（阶段 R2）。

为什么需要本模块
------------------------------------
P1 ``BoxSection3D`` 只表达"外矩形 − 内腔矩形 + 竖直腹板"，Q1
``box_section_skew`` 用一阶仿射近似斜腹板。真实桥梁箱梁普遍有：

* **顶板悬挑**（悬臂板）：顶宽 > 底宽，顶板自由外伸；
* **等厚斜腹板**：腹板按倾角外倾/内倾，厚度沿法向恒定；
* **顶底不等厚**：顶板通常比底板厚；
* **腹板顶部加腋**、**内腔四角倒角**。

这些特征在用户提供的 ``section-c.dxf``（顶宽 16m / 底宽 11m / 高 2.5m）
中同时出现；P1/Q1 均无法表达，CAD 对拍判 MISMATCH（见阶段 R1）。本模块
用**多边形精确几何**把它们统一纳入前处理，并输出**真实形心**（梁轴定位）。

口径（明确、可复现）
------------------------------------
* **几何**：以截面横向中轴 x=0、底板底 z=0 为基准。外轮廓与每个内腔都是
  多边形；``A / IY / IZ / 形心`` 用格林定理逐环积分后带符号累加（外正洞负），
  再平行移轴到**真实形心轴**（不是几何中心）。
* **等厚斜腹板**：``web_skew`` 为腹板相对竖直的倾角（度，>0 外倾）。腹板
  中线水平偏移按全高线性 ``Δ(z) = z·tan(skew)``；``tw`` 是**水平投影厚度**
  （同一高度上腹板内外侧的水平距离），与 P1 竖直腹板完全兼容。法向厚度
  ``t_n = tw·cosθ``，中线弧长 ``ds = dz/cosθ``，故 Bredt 腹壁积分
  ``∫ds/t_n = h_mid·(1+tan²θ)/tw = (h_mid² + Δ_mid²)/(h_mid·tw)``。
* **顶底不等厚**：顶板壁 ``∫ds/t = l_top/tf_top``、底板壁 ``l_bot/tf_bot``
  分开算；顶/底板中线长度取对应高度处相邻腹板中线间距。
* **悬挑 / 加腋 / 倒角**：悬挑是顶板宽超出腹板顶部外缘的部分（进入外轮廓
  多边形，精确计入 A/IY/IZ）；加腋与倒角按给定尺寸切多边形角，精确计入。
* **扭转**：仍是薄壁闭口多室 Bredt ``It = 4·AᵀB⁻¹A``，换的是各壁的
  ``A_m`` 与 ``∫ds/t`` 用上述真实几何尺寸，口径与 P1/Q1 一脉相承。
* **默认零污染**：``tf_top=tf_bot``、无悬挑、``web_skew=0``、无加腋倒角时
  **定义级委托 P1**，逐位一致（含 P1 对不对称多室形心的既有口径）。

本模块**不写 .dat、不进 ModelSpec3D 默认输出**；纯标准库 + pydantic，复用 P1
的 ``solve_linear``，零内核改动。输出形心供前处理把梁节点线放到真实形心，
避免轴力/预应力相对几何中心的附加弯矩 ``N·ey``。
"""
from __future__ import annotations

import math
from typing import Any

from pydantic import BaseModel, Field, model_validator

from box_section_3d import (  # noqa: E402
    DEFAULT_E, DEFAULT_NU, box_section_properties as _p1_properties, solve_linear,
)
from box_section_skew import polygon_area_moments  # noqa: E402

__all__ = [
    "GirderBoxSection3D", "girder_box_section_properties",
    "girder_outline", "girder_cavity", "derive_rebar_fields",
]


def girder_outline(
    *, h: float, tf_top: float, tf_bot: float,
    B_top: float, B_bot: float, tan_skew: float,
    haunch_w: float, haunch_h: float,
) -> list[tuple[float, float]]:
    """外轮廓多边形（逆时针，x 中轴 / z 底板底为基准）。"""
    pts: list[tuple[float, float]] = [(-B_bot / 2.0, 0.0), (B_bot / 2.0, 0.0)]
    z_h = h - tf_top - haunch_h
    z_top = h - tf_top
    # 右侧：底板底 -> 腹板外侧（加腋起点）-> 加腋斜边 -> 顶板悬挑 -> 顶板顶
    if haunch_h > 0.0:
        pts.append((B_bot / 2.0 + z_h * tan_skew, z_h))
    if haunch_w > 0.0:
        pts.append((B_bot / 2.0 + z_top * tan_skew + haunch_w, z_top))
    else:
        pts.append((B_bot / 2.0 + z_top * tan_skew, z_top))
    pts.append((B_top / 2.0, z_top))
    pts.append((B_top / 2.0, h))
    # 左侧镜像（逆序）
    pts.append((-B_top / 2.0, h))
    pts.append((-B_top / 2.0, z_top))
    if haunch_w > 0.0:
        pts.append((-B_bot / 2.0 - z_top * tan_skew - haunch_w, z_top))
    else:
        pts.append((-B_bot / 2.0 - z_top * tan_skew, z_top))
    if haunch_h > 0.0:
        pts.append((-B_bot / 2.0 - z_h * tan_skew, z_h))
    return pts


def girder_cavity(
    *, x_l_bot: float, x_r_bot: float, x_l_top: float, x_r_top: float,
    tf_bot: float, z_top: float, chamfer_w: float, chamfer_h: float,
) -> list[tuple[float, float]]:
    """单个内腔多边形（逆时针）；四角倒角按 cw×ch 切去。"""
    z_bot = tf_bot
    if chamfer_w <= 0.0 or chamfer_h <= 0.0:
        return [
            (x_l_bot, z_bot), (x_r_bot, z_bot),
            (x_r_top, z_top), (x_l_top, z_top),
        ]
    return [
        (x_l_bot + chamfer_w, z_bot),
        (x_r_bot - chamfer_w, z_bot),
        (x_r_bot, z_bot + chamfer_h),
        (x_r_top, z_top - chamfer_h),
        (x_r_top - chamfer_w, z_top),
        (x_l_top + chamfer_w, z_top),
        (x_l_top, z_top - chamfer_h),
        (x_l_bot, z_bot + chamfer_h),
    ]


def girder_box_section_properties(
    *,
    h: float,
    tf_top: float,
    tf_bot: float,
    tw: float,
    cell_widths: tuple[float, ...],
    B_top: float | None = None,
    tw_mid: float | None = None,
    web_skew: float = 0.0,
    haunch_w: float = 0.0,
    haunch_h: float = 0.0,
    chamfer_w: float = 0.0,
    chamfer_h: float = 0.0,
    E: float = DEFAULT_E,
    nu: float = DEFAULT_NU,
    rho: float = 0.0,
) -> dict[str, Any]:
    """真实箱梁截面特性。``cell_widths`` 为**底板处各室净宽**（腹板内侧之间）。

    ``B_top`` 省略时取底宽（无悬挑）；``web_skew`` 单位度，>0 外倾。
    """
    n = len(cell_widths)
    if n < 1:
        raise ValueError("至少需要 1 个箱室")
    if any(w <= 0 for w in cell_widths):
        raise ValueError("箱室净宽必须为正")
    if min(h, tf_top, tf_bot, tw) <= 0:
        raise ValueError("外高/顶底板厚/腹板厚必须为正")
    hw = h - tf_top - tf_bot
    if hw <= 0:
        raise ValueError("顶底板过厚，腹板净高非正（本模块只处理闭口箱形）")
    tmid = tw if tw_mid is None else tw_mid
    if tmid <= 0:
        raise ValueError("中腹板厚必须为正")
    for k, v in (("haunch_w", haunch_w), ("haunch_h", haunch_h),
                 ("chamfer_w", chamfer_w), ("chamfer_h", chamfer_h)):
        if v < 0:
            raise ValueError("%s 不能为负" % k)
    if (haunch_w > 0) != (haunch_h > 0):
        raise ValueError("加腋宽/高必须同时给或同时为 0")
    if (chamfer_w > 0) != (chamfer_h > 0):
        raise ValueError("倒角宽/高必须同时给或同时为 0")
    if abs(web_skew) >= 80.0:
        raise ValueError("腹板倾角绝对值应小于 80 度（避免几何退化）")

    webs = [tw] + [tmid] * (n - 1) + [tw]
    B_bot = sum(cell_widths) + sum(webs)
    B_t = B_bot if B_top is None else float(B_top)
    if B_t <= 0:
        raise ValueError("顶板宽必须为正")

    tan_skew = math.tan(math.radians(web_skew))
    z_top = h - tf_top
    x_out_top = B_bot / 2.0 + z_top * tan_skew + haunch_w
    if B_t / 2.0 < x_out_top - 1e-9:
        raise ValueError("顶宽不足以覆盖腹板顶部外缘+加腋（需 B_top/2 >= %.4f m）" % x_out_top)
    overhang = B_t / 2.0 - x_out_top       # 每侧净悬挑（加腋外缘之外）

    # 默认零污染：无悬挑/等厚/竖直/无加腋倒角 -> 定义级委托 P1
    default_like = (
        B_top is None and web_skew == 0.0
        and tf_top == tf_bot and haunch_w == 0.0 and chamfer_w == 0.0
    )
    if default_like:
        p = _p1_properties(
            h=h, tf=tf_top, tw=tw, cell_widths=cell_widths,
            tw_mid=tw_mid, E=E, nu=nu, rho=rho,
        )
        p.update(
            TF_TOP=tf_top, TF_BOT=tf_bot, B_TOP=B_t, B_BOT=B_bot,
            WEB_SKEW=0.0, HAUNCH_W=0.0, HAUNCH_H=0.0,
            CHAMFER_W=0.0, CHAMFER_H=0.0, OVERHANG=0.0,
            CX=float(p["B"]) / 2.0, CY=h / 2.0,
            EX=0.0, EY=0.0, CY_FROM_BOTTOM=h / 2.0, CY_FROM_TOP=h / 2.0,
            OUTER=(), HOLES=(),
        )
        return p

    # ---- 腹板中线位置（底部 / 顶部）----
    xb: list[float] = [-B_bot / 2.0 + tw / 2.0]
    for i in range(n - 1):
        xb.append(xb[-1] + webs[i] / 2.0 + cell_widths[i] + webs[i + 1] / 2.0)
    xb.append(B_bot / 2.0 - tw / 2.0)
    assert len(xb) == n + 1
    d_top = z_top * tan_skew
    xt = [xb[i] + (-d_top if i == 0 else (d_top if i == n else 0.0))
          for i in range(n + 1)]

    # ---- A / IY / IZ / 形心：多边形格林积分 ----
    outline = girder_outline(
        h=h, tf_top=tf_top, tf_bot=tf_bot, B_top=B_t, B_bot=B_bot,
        tan_skew=tan_skew, haunch_w=haunch_w, haunch_h=haunch_h,
    )
    cavities: list[list[tuple[float, float]]] = []
    for i, w in enumerate(cell_widths):
        cavities.append(girder_cavity(
            x_l_bot=xb[i] + webs[i] / 2.0,
            x_r_bot=xb[i + 1] - webs[i + 1] / 2.0,
            x_l_top=xt[i] + webs[i] / 2.0,
            x_r_top=xt[i + 1] - webs[i + 1] / 2.0,
            tf_bot=tf_bot, z_top=z_top,
            chamfer_w=chamfer_w, chamfer_h=chamfer_h,
        ))

    A = ax = ay = iyy_o = ixx_o = 0.0
    for poly, sign in [(outline, 1.0)] + [(c, -1.0) for c in cavities]:
        pa, pax, pay, piyy, pixx = polygon_area_moments(poly)
        A += sign * pa
        ax += sign * pax
        ay += sign * pay
        iyy_o += sign * piyy
        ixx_o += sign * pixx
    if A <= 0:
        raise ValueError("净截面面积非正，几何不成立")
    cx, cy = ax / A, ay / A                  # 相对 (x=0, z=0) 的真实形心
    IY = iyy_o - A * cy * cy                 # 绕水平形心轴 ∫(z-cz)²dA
    IZ = ixx_o - A * cx * cx                 # 绕竖直形心轴 ∫(x-cx)²dA
    if IY <= 0 or IZ <= 0:
        raise ValueError("惯性矩非正，截面几何退化")

    geo_cy = h / 2.0                          # P1/P2 梁轴（几何中心）
    ex, ey = cx, cy - geo_cy                  # 真实形心相对几何中心偏移
    cy_bot, cy_top = cy, h - cy

    # ---- 扭转：真实几何多室 Bredt ----
    z_tm, z_bm = h - tf_top / 2.0, tf_bot / 2.0
    h_mid = z_tm - z_bm
    if h_mid <= 0:
        raise ValueError("顶底板中线高度非正")
    d_tm, d_bm = z_tm * tan_skew, z_bm * tan_skew
    x_tm = [xb[i] + (-d_tm if i == 0 else (d_tm if i == n else 0.0))
            for i in range(n + 1)]
    x_bm = [xb[i] + (-d_bm if i == 0 else (d_bm if i == n else 0.0))
            for i in range(n + 1)]
    # 腹壁 ∫ds/tn = (h_mid² + Δ_mid²)/(h_mid·tw)，边/中腹板用各自厚
    d_mid = h_mid * tan_skew
    web_wall = [h_mid * (1.0 + tan_skew * tan_skew) / t for t in webs]
    A_m: list[float] = []
    Bmat: list[list[float]] = [[0.0] * n for _ in range(n)]
    for i in range(n):
        lt = x_tm[i + 1] - x_tm[i]
        lb = x_bm[i + 1] - x_bm[i]
        A_m.append((lt + lb) / 2.0 * h_mid)
        Bmat[i][i] += lt / tf_top + lb / tf_bot
        Bmat[i][i] += web_wall[i] + web_wall[i + 1]
        if i + 1 < n:
            Bmat[i][i + 1] -= web_wall[i + 1]
            Bmat[i + 1][i] -= web_wall[i + 1]
    flows = solve_linear(Bmat, A_m)
    It = 4.0 * sum(a * q for a, q in zip(A_m, flows))
    if It <= 0:
        raise ValueError("扭转常数非正，截面几何不成立")

    G = E / (2.0 * (1.0 + nu))
    # 腹板截面积 = 水平投影厚度 × 高度，与倾角无关（tw 定义见模块头：
    # "水平投影厚度"）。1/cosθ 是沿腹板中线的弧长因子，只用于 Bredt 壁
    # 积分（web_wall 已含），不能乘进截面积——旧版 30° 时 AW 放大 15.5%，
    # τ=V/AW 被系统性低估。
    aw = sum(t * hw for t in webs)
    wt_far = max(cy_bot, cy_top)               # 抗弯最远纤维（真实形心）
    wy_far = max(B_t / 2.0 + cx, B_t / 2.0 - cx)
    return {
        "A": A, "IY": IY, "IZ": IZ, "J": It, "G": G, "E": E, "nu": nu,
        "WT": IY / wt_far, "WB": IY / wt_far, "WY": IZ / wy_far,
        "WTORS": It / max(tw, tmid), "AW": aw,
        "T_PLATE": max(tw, tf_top, tf_bot, tmid) * 1000.0,
        "B": B_bot, "B_TOP": B_t, "B_BOT": B_bot, "H": h,
        "TF": (tf_top + tf_bot) / 2.0, "TF_TOP": tf_top, "TF_BOT": tf_bot,
        "TW": tw, "TW_MID": tmid, "HW": hw, "N_CELLS": n,
        "WEB_SKEW": web_skew, "HAUNCH_W": haunch_w, "HAUNCH_H": haunch_h,
        "CHAMFER_W": chamfer_w, "CHAMFER_H": chamfer_h, "OVERHANG": overhang,
        "CX": cx, "CY": cy, "EX": ex, "EY": ey,
        "CY_FROM_BOTTOM": cy_bot, "CY_FROM_TOP": cy_top,
        "CELL_WIDTHS": tuple(cell_widths),
        "CELL_CENTERS": tuple((xb[i] + xb[i + 1]) / 2.0 for i in range(n)),
        "A_MID": tuple(A_m), "FLOWS": tuple(flows),
        "B_FLEX": tuple(tuple(r) for r in Bmat),
        "SHARED_FLOW": {i: flows[i] - flows[i + 1] for i in range(n - 1)},
        "DENS": rho,
        "OUTER": tuple(outline), "HOLES": tuple(tuple(c) for c in cavities),
    }


def derive_rebar_fields(sec: dict[str, Any], *,
                        n_lines: int = 1) -> dict[str, Any]:
    """从 R2 截面特性派生 ``RebarSpec3D`` 的**几何字段**（不碰配筋量）。

    这是"几何能推的全派生"那半边：验算侧 ``bf/hf/bf_neg/hf_neg/b/h`` 全部
    来自真实截面，设计者不需要也不应该重复填、更不能与截面漂移。返回字典
    可直接与用户显式给的配筋量合成 ``RebarSpec3D``（见
    :meth:`GirderBoxSection3D.to_rebar_spec`）。

    字段口径（对应 ``section_strength.CapacitySection`` / ``RebarSpec3D``）：

    * ``h`` = 外高 mm；
    * ``b`` = 腹板宽 mm = Σ腹板水平投影厚 / n_lines（抗剪用；斜腹板取水平
      投影，与本模块 ``tw`` 口径一致，法向厚 t_n=tw·cosθ 仅用于 Bredt）；
    * 正弯矩面（顶板受压）：``bf`` = **顶全宽含悬挑** mm / n_lines，
      ``hf`` = 顶板厚 mm（顶板带悬挑且更厚，正是 R2 相对 P1 的修正）；
    * 负弯矩面（底板受压）：``bf_neg`` = 底宽 mm / n_lines，
      ``hf_neg`` = 底板厚 mm —— 底板窄、薄，**绝不沿用顶板的 bf/hf**；
    * ``hollow=True``（闭口箱形，验算层按空心矩形算毛面积/回转半径）。
    * ``outer_bf`` = 顶全宽 mm（**留痕**，非 3D ``RebarSpec3D`` 字段）：3D
      验算链 ``result_3d._capacity_sections`` 不传 outer_bf，镜像到负弯矩面时
      由 ``mirror_section_for_negative`` 用正弯矩面 ``bf``（=顶全宽）自动锁住
      真实外轮廓宽，故同样不失真。2D ``RebarSpec2D`` 有该字段时可直接使用。

    梁格均分 ``n_lines>1`` 时，宽度类字段（bf/bf_neg/b）与配筋量按 1/n_lines
    均分（与 ``grillage_3d._rebar_spec`` 一致），厚度/高度类字段不均分。
    """
    if n_lines < 1 or int(n_lines) != n_lines:
        raise ValueError("n_lines 必须为正整数")
    n = int(n_lines)
    h = float(sec["H"])
    bf_top = float(sec["B_TOP"])
    bf_bot = float(sec["B_BOT"])
    tf_top = float(sec["TF_TOP"])
    tf_bot = float(sec["TF_BOT"])
    tw = float(sec["TW"])
    tmid = float(sec["TW_MID"])
    n_cells = int(sec["N_CELLS"])

    def mm(v: float) -> float:
        return float(v) * 1000.0

    web_sum = 2.0 * tw + (n_cells - 1) * tmid   # 水平投影厚之和
    return {
        "h": mm(h),
        "b": mm(web_sum) / n,
        "bf": mm(bf_top) / n,
        "hf": mm(tf_top),
        "bf_neg": mm(bf_bot) / n,
        "hf_neg": mm(tf_bot),
        "outer_bf": mm(bf_top),                 # 真实外轮廓宽（不随 n_lines 均分）
        "hollow": True,
        "n_lines": n,
        # 留痕：形心相对几何中心偏移，供前处理登记 N·EY 附加弯矩
        "ey_mm": mm(float(sec["EY"])),
        "cy_from_bottom_mm": mm(float(sec["CY_FROM_BOTTOM"])),
    }


class GirderBoxSection3D(BaseModel):
    """真实桥梁箱梁截面：悬挑顶板 + 等厚斜腹板 + 顶底不等厚 + 加腋/倒角。

    默认（无悬挑、等厚、竖直、无加腋倒角）与 P1 ``BoxSection3D`` 完全一致。
    所有长度单位 m，``web_skew`` 单位度。
    """

    h: float = Field(gt=0, description="截面外高 m")
    tf_top: float = Field(gt=0, description="顶板厚 m")
    tf_bot: float = Field(gt=0, description="底板厚 m")
    tw: float = Field(gt=0, description="外腹板水平投影厚度 m")
    n_cells: int = Field(default=1, ge=1, description="箱室数")
    cell_widths: tuple[float, ...] = Field(default_factory=tuple,
                                           description="底板处逐室净宽 m（优先于 B_bot）")
    B_bot: float | None = Field(default=None, gt=0, description="底板宽 m（等分箱室）")
    B_top: float | None = Field(default=None, gt=0, description="顶板全宽 m（省略=底宽，无悬挑）")
    tw_mid: float | None = Field(default=None, gt=0, description="中腹板厚 m")
    web_skew: float = Field(default=0.0, description="腹板倾角 度（>0 外倾）")
    haunch_w: float = Field(default=0.0, ge=0, description="腹板顶部加腋水平宽 m")
    haunch_h: float = Field(default=0.0, ge=0, description="腹板顶部加腋竖向高 m")
    chamfer_w: float = Field(default=0.0, ge=0, description="内腔倒角水平宽 m")
    chamfer_h: float = Field(default=0.0, ge=0, description="内腔倒角竖向高 m")
    E: float = Field(default=DEFAULT_E, gt=0, description="弹性模量 Pa")
    nu: float = Field(default=DEFAULT_NU, gt=0, lt=0.5, description="泊松比")
    rho: float = Field(default=0.0, ge=0, description="密度 kg/m³")
    grade: str = Field(default="C50", description="混凝土强度等级")

    @model_validator(mode="after")
    def _resolve_widths(self) -> "GirderBoxSection3D":
        if self.h - self.tf_top - self.tf_bot <= 0:
            raise ValueError("顶底板过厚，腹板净高非正")
        if (self.haunch_w > 0) != (self.haunch_h > 0):
            raise ValueError("加腋宽/高必须同时给或同时为 0")
        if (self.chamfer_w > 0) != (self.chamfer_h > 0):
            raise ValueError("倒角宽/高必须同时给或同时为 0")
        tmid = self.tw if self.tw_mid is None else self.tw_mid
        webs_total = 2.0 * self.tw + (self.n_cells - 1) * tmid
        if self.cell_widths:
            if len(self.cell_widths) != self.n_cells:
                raise ValueError("cell_widths 数量必须等于 n_cells")
            widths = tuple(float(w) for w in self.cell_widths)
            derived = sum(widths) + webs_total
            if self.B_bot is not None and abs(self.B_bot - derived) > 1e-9:
                raise ValueError("B_bot 与 cell_widths 不自洽")
            object.__setattr__(self, "B_bot", derived)
        else:
            if self.B_bot is None:
                raise ValueError("必须给 B_bot 或 cell_widths")
            clear = (self.B_bot - webs_total) / self.n_cells
            if clear <= 0:
                raise ValueError("底板宽不足以容纳腹板，内腔净宽非正")
            widths = (clear,) * self.n_cells
        object.__setattr__(self, "cell_widths", widths)
        return self

    def properties(self) -> dict[str, Any]:
        return girder_box_section_properties(
            h=self.h, tf_top=self.tf_top, tf_bot=self.tf_bot,
            tw=self.tw, cell_widths=self.cell_widths, B_top=self.B_top,
            tw_mid=self.tw_mid, web_skew=self.web_skew,
            haunch_w=self.haunch_w, haunch_h=self.haunch_h,
            chamfer_w=self.chamfer_w, chamfer_h=self.chamfer_h,
            E=self.E, nu=self.nu, rho=self.rho,
        )

    def to_real_const_kwargs(self) -> dict[str, float]:
        """生成可直接构造 ``RealConst3D(id=..., **kwargs)`` 的参数（不含 id）。

        注意：梁单元参考轴应放在返回字典的 ``CY_FROM_BOTTOM`` 处（真实形心），
        不是几何中心；否则轴力/预应力会产生 ``N·EY`` 附加弯矩。
        """
        p = self.properties()
        return {k: float(p[k]) for k in (
            "A", "IY", "IZ", "J", "G", "WT", "WB", "WY", "WTORS",
            "AW", "T_PLATE",
        )}

    def to_rebar_spec(
        self,
        *,
        As: float,
        Asv: float = 0.0,
        sv: float = 150.0,
        as_: float = 60.0,
        asp: float = 50.0,
        grade_rebar: str = "HRB400",
        grade_stirrup: str = "HRB400",
        l0: float = 0.0,
        Asp: float = 0.0,
        Asp_given: bool = False,
        negative_given: bool = True,
        As_neg: float | None = None,
        Asp_neg: float | None = None,
        as_neg: float | None = None,
        asp_neg: float | None = None,
        n_lines: int = 1,
    ) -> Any:
        """opt-in 派生 JTG 3362 承载力验算用的 ``RebarSpec3D``（阶段 R2）。

        设计纪律（与 ``section_strength`` / ``result_3d._capacity_sections``
        一脉相承）：

        * **几何字段全派生**：h、正弯矩面 bf(顶全宽含悬挑)/hf(顶板厚)、
          负弯矩面 bf_neg(底宽)/hf_neg(底板厚)、b(腹板水平投影厚之和)、
          hollow、outer_bf —— 由 :func:`derive_rebar_fields` 从真实截面算，
          设计者不需要也不能重复填（避免与截面漂移）。
        * **配筋量显式必填**：``As`` 为跨中受拉纵筋面积（mm²，按整截面，
          ``n_lines>1`` 时自动 1/n_lines 均分）。不给即拒绝，绝不编配筋。
          其余配筋/构造量有工程常用默认（Asv=0 表示未配箍，验算会跳过抗剪
          并说明），可按设计覆盖。
        * **负弯矩面默认启用**：真实箱梁顶板宽于底板、顶底不等厚，支点
          负弯矩区若按正弯矩面对称近似会系统性错误——故 ``negative_given``
          默认 True，bf_neg/hf_neg 用真实底板宽/厚。``As_neg`` 等留 None
          表示沿用正弯矩面配筋量（验算不静默，会登记"沿用"说明）。
        * **不写 .dat、不参与求解**：返回的对象挂在 ``RealConst3D.rebar``
          上只喂承载力验算；梁节点线仍应放在 ``CY_FROM_BOTTOM``（真实形心），
          若取几何中心需另行登记轴力附加弯矩 ``N·EY``（EY 见留痕字段）。

        ``n_lines`` 用于梁格：宽度类字段与配筋量按 1/n_lines 均分，与
        ``grillage_3d._rebar_spec`` 口径一致（默认 1 = 整截面不拆分）。
        """
        from model_spec_3d import RebarSpec3D  # 延迟导入，避免与截面模块循环

        if n_lines < 1 or int(n_lines) != n_lines:
            raise ValueError("n_lines 必须为正整数")
        n = int(n_lines)
        if As <= 0:
            raise ValueError("As（受拉纵筋面积 mm²）必须为正，拒绝编配筋")
        for name, v in (("Asv", Asv), ("sv", sv), ("as_", as_), ("asp", asp)):
            if v < 0:
                raise ValueError("%s 不能为负" % name)
        if sv <= 0 and Asv > 0:
            raise ValueError("配箍时 sv（箍筋间距 mm）必须为正")
        for name, v in (("As_neg", As_neg), ("Asp_neg", Asp_neg),
                        ("as_neg", as_neg), ("asp_neg", asp_neg)):
            if v is not None and v < 0:
                raise ValueError("%s 不能为负" % name)
        fields = derive_rebar_fields(self.properties(), n_lines=n)
        return RebarSpec3D(
            h=fields["h"], b=fields["b"], As=float(As) / n,
            bf=fields["bf"], hf=fields["hf"],
            as_=float(as_), asp=float(asp),
            Asp=float(Asp) / n, Asp_given=bool(Asp_given),
            Asv=float(Asv) / n, sv=float(sv),
            grade_rebar=grade_rebar, grade_stirrup=grade_stirrup,
            l0=float(l0), hollow=fields["hollow"],
            negative_given=bool(negative_given),
            bf_neg=fields["bf_neg"], hf_neg=fields["hf_neg"],
            As_neg=(None if As_neg is None else float(As_neg) / n),
            Asp_neg=(None if Asp_neg is None else float(Asp_neg) / n),
            as_neg=as_neg, asp_neg=asp_neg,
        )
