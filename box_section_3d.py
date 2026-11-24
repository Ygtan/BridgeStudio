#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""参数化混凝土箱梁截面（单箱单室 / 单箱多室）核心层。

阶段 P1：给出截面参数，解析出 3D 梁单元需要的截面特性
``A / IY / IZ / J(It) / G / WT / WB / WY / WTORS / AW / T_PLATE``。

口径（与用户 2026-11-24 确认一致）
------------------------------------
* **几何用外轮廓 + 内腔**：``A / IY / IZ`` 用"外矩形 − 各内腔矩形"精确计算，
  各内腔按自身水平位置用平行移轴定理累加到 ``IZ``。
* **扭转用薄壁闭口 Bredt 多室剪流**：``n`` 个箱室 → ``n`` 个未知环流 ``q_i``，
  组装柔度矩阵 ``B·q = A_m``（对角为各室全部壁的 ``∫ds/t``，非对角为共享壁的
  ``−∫ds/t``），解出环流后 ``It = 4·Σ A_m,i·q_i = 4·AᵀB⁻¹A``。
  单室时 ``B`` 退化为标量 ``∮(ds/t)``，自动回到 ``4·A_m²/∮(ds/t)``。
* **中线尺寸**：``A_m`` 与 ``∫ds/t`` 一律取壁厚中线，不是外轮廓。
* **开口即拒绝**：本模块只处理闭口箱形；若净宽/净高非正，直接 ``ValueError``，
  不退化成开口截面公式（两者差几个数量级，含糊处理是灾难源）。
* **边界**：矩形截面 + 竖直腹板；梯形腹板、畸变扭转、剪力滞沿宽度分布不在本层，
  多室效应只折算进 ``J`` 与有效翼缘宽度，梁单元仍是等效梁。

本模块**不写 .dat、不进 ModelSpec3D 默认输出**；只用纯标准库 + pydantic，
与项目"核心层不引 numpy"的惯例一致。
"""
from __future__ import annotations

from typing import Any

from pydantic import BaseModel, Field, model_validator

__all__ = ["BoxSection3D", "box_section_properties", "solve_linear"]

#: 默认 C50 弹性模量（Pa），JTG 3362-2018
DEFAULT_E = 3.45e10
#: 默认泊松比
DEFAULT_NU = 0.2


def solve_linear(a: list[list[float]], b: list[float]) -> list[float]:
    """高斯消元 + 部分主元，解 ``a·x = b``。纯标准库，``a`` 不被就地修改。

    箱室数通常 ≤ 8，O(n³) 完全够用。奇异时抛 ``ValueError``（几何退化）。
    """
    n = len(b)
    if len(a) != n or any(len(row) != n for row in a):
        raise ValueError("线性方程组维度不匹配")
    m = [list(row) for row in a]
    v = list(b)
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(m[r][col]))
        if abs(m[pivot][col]) < 1e-300:
            raise ValueError("柔度矩阵奇异，箱室几何退化")
        if pivot != col:
            m[col], m[pivot] = m[pivot], m[col]
            v[col], v[pivot] = v[pivot], v[col]
        piv = m[col][col]
        for r in range(col + 1, n):
            f = m[r][col] / piv
            if f == 0.0:
                continue
            for c in range(col, n):
                m[r][c] -= f * m[col][c]
            v[r] -= f * v[col]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        s = v[r] - sum(m[r][c] * x[c] for c in range(r + 1, n))
        x[r] = s / m[r][r]
    return x


def box_section_properties(
    *,
    h: float,
    tf: float,
    tw: float,
    cell_widths: tuple[float, ...],
    tw_mid: float | None = None,
    E: float = DEFAULT_E,
    nu: float = DEFAULT_NU,
    rho: float = 0.0,
) -> dict[str, Any]:
    """解析箱梁截面特性。``cell_widths`` 为各室**净宽**（腹板内侧面之间）。

    返回字典的键与 ``RealConst3D`` / ``Material3D`` 对齐，便于直接构造单元。
    """
    n = len(cell_widths)
    if n < 1:
        raise ValueError("至少需要 1 个箱室")
    if any(w <= 0 for w in cell_widths):
        raise ValueError("箱室净宽必须为正")
    if h <= 0 or tf <= 0 or tw <= 0:
        raise ValueError("外高 / 翼缘厚 / 腹板厚必须为正")
    hw = h - 2.0 * tf
    if hw <= 0:
        raise ValueError("箱梁壁厚过大，内腔净高非正（开口截面不适用本模块）")

    tmid = tw if tw_mid is None else tw_mid
    if tmid <= 0:
        raise ValueError("中腹板厚必须为正")
    # 腹板厚度序列：外腹板 tw，中间腹板 tmid，共 n+1 道
    webs = [tw] + [tmid] * (n - 1) + [tw]

    # 外宽 B 由净宽与腹板厚推出（中线法不用 B 直接算扭转）
    B = sum(cell_widths) + sum(webs)

    # ---- 面积与惯性矩：外矩形 − 各内腔（平行移轴）----
    A = B * h - sum(w * hw for w in cell_widths)
    IY = (B * h ** 3 - sum(w * hw ** 3 for w in cell_widths)) / 12.0
    # 内腔中心的水平坐标（截面形心在 B/2，即 y=0）
    x_edge = -B / 2.0 + tw
    centers: list[float] = []
    for i, w in enumerate(cell_widths):
        centers.append(x_edge + w / 2.0)
        x_edge += w + webs[i + 1]
    IZ = h * B ** 3 / 12.0 - sum(
        hw * w ** 3 / 12.0 + w * hw * yc ** 2
        for w, yc in zip(cell_widths, centers)
    )

    # ---- 扭转：多室 Bredt 剪流 ----
    h_mid = h - tf                      # 顶底板中线间距
    if h_mid <= 0:
        raise ValueError("中线高度非正")
    A_m: list[float] = []
    Bmat: list[list[float]] = [[0.0] * n for _ in range(n)]
    for i, w in enumerate(cell_widths):
        # 该室左右腹板中线之间的净宽
        w_mid = w + (webs[i] + webs[i + 1]) / 2.0
        A_m.append(w_mid * h_mid)
        Bmat[i][i] += 2.0 * w_mid / tf
        Bmat[i][i] += h_mid / webs[i] + h_mid / webs[i + 1]
        if i + 1 < n:
            shared = h_mid / webs[i + 1]
            Bmat[i][i + 1] -= shared
            Bmat[i + 1][i] -= shared

    flows = solve_linear(Bmat, A_m)     # 2Gθ'=1 归一化下的环流
    It = 4.0 * sum(a * q for a, q in zip(A_m, flows))
    if It <= 0:
        raise ValueError("扭转常数非正，截面几何不成立")

    G = E / (2.0 * (1.0 + nu))
    AW = sum(webs) * hw                  # 腹板总面积，用于 τ=V/AW
    return {
        "A": A, "IY": IY, "IZ": IZ, "J": It, "G": G, "E": E, "nu": nu,
        "WT": IY / (h / 2.0), "WB": IY / (h / 2.0), "WY": IZ / (B / 2.0),
        "WTORS": It / max(tw, tmid),
        "AW": AW, "T_PLATE": max(tw, tf, tmid) * 1000.0,
        "B": B, "H": h, "TF": tf, "TW": tw, "TW_MID": tmid,
        "HW": hw, "N_CELLS": n,
        "CELL_WIDTHS": tuple(cell_widths), "CELL_CENTERS": tuple(centers),
        "A_MID": tuple(A_m), "FLOWS": tuple(flows),
        "B_FLEX": tuple(tuple(r) for r in Bmat),
        "DENS": rho,
        #: 共享壁净剪流（键为左室号），单室为空
        "SHARED_FLOW": {i: flows[i] - flows[i + 1] for i in range(n - 1)},
    }


class BoxSection3D(BaseModel):
    """参数化箱梁截面：给外高/板厚/箱室划分，解析出全部 3D 截面特性。

    两种等价的箱室划分写法（二选一，同时给需自洽）：

    * ``B``：外宽，等分 ``n_cells`` 个净宽相同的箱室；
    * ``cell_widths``：逐室净宽（允许不等宽，用于不对称多室）。

    ``tw_mid`` 省略时中腹板与外腹板同厚。所有长度单位为 m。
    """

    h: float = Field(gt=0, description="截面外高 m")
    tf: float = Field(gt=0, description="顶板/底板厚 m")
    tw: float = Field(gt=0, description="外腹板厚 m")
    n_cells: int = Field(default=1, ge=1, description="箱室数")
    B: float | None = Field(default=None, gt=0, description="外宽 m（等分箱室）")
    cell_widths: tuple[float, ...] = Field(default_factory=tuple,
                                           description="逐室净宽 m（优先于 B）")
    tw_mid: float | None = Field(default=None, gt=0, description="中腹板厚 m")
    E: float = Field(default=DEFAULT_E, gt=0, description="弹性模量 Pa")
    nu: float = Field(default=DEFAULT_NU, gt=0, lt=0.5, description="泊松比")
    rho: float = Field(default=0.0, ge=0, description="密度 kg/m³")
    grade: str = Field(default="C50", description="混凝土强度等级（验算用）")

    @model_validator(mode="after")
    def _resolve_widths(self) -> "BoxSection3D":
        if self.h - 2.0 * self.tf <= 0:
            raise ValueError("箱梁壁厚过大，内腔净高非正（开口截面不适用本模块）")
        widths: tuple[float, ...]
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
                raise ValueError("箱梁壁厚过大，内腔净宽非正（开口截面不适用本模块）")
            widths = (clear,) * self.n_cells
        object.__setattr__(self, "cell_widths", widths)
        return self

    def properties(self) -> dict[str, Any]:
        """返回截面特性字典，键与 ``RealConst3D`` / ``Material3D`` 对齐。"""
        return box_section_properties(
            h=self.h, tf=self.tf, tw=self.tw,
            cell_widths=self.cell_widths, tw_mid=self.tw_mid,
            E=self.E, nu=self.nu, rho=self.rho,
        )

    def to_real_const_kwargs(self) -> dict[str, float]:
        """生成可直接构造 ``RealConst3D(id=..., **kwargs)`` 的参数（不含 id）。

        故意不含 ``AW/T_PLATE/rebar`` 之外的 .dat 键变更——这些本就是
        Python-only 字段，写不写由调用方决定，本方法不改变内核输出。
        """
        p = self.properties()
        return {k: float(p[k]) for k in (
            "A", "IY", "IZ", "J", "G",
            "WT", "WB", "WY", "WTORS",
            "AW", "T_PLATE",
        )}

    def to_material_kwargs(self) -> dict[str, float | str]:
        """生成可直接构造 ``Material3D(id=..., **kwargs)`` 的参数。"""
        return {"E": self.E, "dens": self.rho, "grade": self.grade}
