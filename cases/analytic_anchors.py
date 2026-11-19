#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""独立解析锚点：不依赖 BridgeSpec / FEM-Eigen / ANSYS 的闭式解。

用途：现有 CB01~CB05 的 PASS 来自「同一 BridgeSpec 同时导出 .dat 与 .inp，
两个求解器互证」。这只证明导出层自洽，不能证明建模本身正确（共同失效）。
本模块用 Euler-Bernoulli 梁理论的闭式解做**第三方 oracle**，输入只有
工程参数（q / L / EI / k / P），不读任何项目模块、不读任何算例文件。

公式来源（结构力学标准结果）：
  两跨等跨连续梁满布 q:  R_end=3qL/8, R_mid=5qL/4, M_mid=−qL²/8
      v(x)=q(L³x−3Lx³+2x⁴)/(48EI)  (0≤x≤L，向下为正)
  三跨等跨连续梁满布 q:  R_end=2qL/5, R_mid=11qL/10, M_mid=−qL²/10
  两跨、每跨跨中集中 P:  M_mid=−3PL/16, R_end=5P/16, R_mid=11P/8
  两跨、中支座弹簧 k:    先去掉中支座得 2L 简支梁，
      δ_load=5qL⁴/(24EI), δ_BB=L³/(6EI)，R_s=k·δ_load/(1+k·δ_BB)

只做标准静力线性梁，不涉及剪切变形 / 非线性 / 规范荷载组合。
"""
from __future__ import annotations


def simple_span_udl(q: float, L: float, EI: float, x: float | None = None) -> dict:
    """单跨简支梁满布均布荷载 q（N/m，向下取正）。

    用于 NL04：2D 竖向弯曲下内核不约束转角，fixed 端退化为 pinned，
    故「一端固支一端铰支」的竖向解与简支梁相同。
    """
    out = dict(R_end=q * L / 2.0,
               M_mid=q * L * L / 8.0,
               total=q * L)
    if x is not None:
        out["v"] = q * x * (L ** 3 - 2.0 * L * x * x + x ** 3) / (24.0 * EI)
    return out


def two_span_udl(q: float, L: float, EI: float, x: float | None = None) -> dict:
    """两跨等跨连续梁，满布均布荷载 q（N/m，向下取正）。"""
    if not (0.0 <= x or x is None):
        raise ValueError("x 必须 >= 0")
    out = dict(R_end=3.0 * q * L / 8.0,
               R_mid=5.0 * q * L / 4.0,
               M_mid=-q * L * L / 8.0,
               total=2.0 * q * L)
    if x is not None:
        xx = x if x <= L else 2.0 * L - x
        out["v"] = q * (L ** 3 * xx - 3.0 * L * xx ** 3 + 2.0 * xx ** 4) / (48.0 * EI)
    return out


def three_span_udl(q: float, L: float, EI: float) -> dict:
    """三跨等跨连续梁，满布均布荷载 q。"""
    return dict(R_end=2.0 * q * L / 5.0,
                R_mid=11.0 * q * L / 10.0,
                M_mid=-q * L * L / 10.0,
                total=3.0 * q * L)


def two_span_midpoint_loads(P: float, L: float) -> dict:
    """两跨，每跨跨中一个向下集中力 P。"""
    return dict(R_end=5.0 * P / 16.0,
                R_mid=11.0 * P / 8.0,
                M_mid=-3.0 * P * L / 16.0,
                total=2.0 * P)


def two_span_with_spring(q: float, L: float, EI: float, k: float) -> dict:
    """两跨，中支座改为竖向弹簧 k（端支座仍刚性）。"""
    d_load = 5.0 * q * L ** 4 / (24.0 * EI)   # 2L 简支梁跨中挠度
    d_bb = L ** 3 / (6.0 * EI)                # 中点单位力柔度
    r_s = k * d_load / (1.0 + k * d_bb)
    return dict(R_s=r_s,
                v_mid=r_s / k,
                R_end=(2.0 * q * L - r_s) / 2.0,
                M_mid=-r_s * L / 4.0,
                total=2.0 * q * L)
