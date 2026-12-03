#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""沉降荷载组 / 组合链：把多个支座沉降工况按系数线性叠加（opt-in 纯函数层）。

对标 Midas ``/db/STLD``（沉降荷载工况组）+ 荷载组合系数；FEM-Eigen 没有
「工况组合」段，也不改内核——本模块只做线弹性静力的叠加原理：

    U_comb = Σ c_i · U_i      （位移 / 反力 / 单元力同式）

每个工况 ``U_i`` 由调用方用 ``solve_2d`` 对单独的 ``BridgeSpec`` 真跑得到
（见 ``midas_compare_sdsp_combo.py``）。本模块：

1. 管理工况组（``SettlementCase``：节点竖向位移字典）与组合系数
   （``CombinationFactor``：case_id → 系数）；
2. 提供叠加算子 ``combine()``，覆盖 ``parse_fem_result`` 的
   disp / force / reaction 三类量；
3. 显式边界：只在线弹性静力成立；有几何非线性 / 支座脱空 / 接触时拒绝，
   不静默给出似是而非的叠加值。

默认零污染：本模块不被任何默认路径 import；只有显式调用才生效，
不写进 ``.dat``、不改任何既有算例逐位结果。
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Iterable

# 叠加时参与的三个结果通道（与 ansys_bridge.parse_fem_result 的键一致）
CHANNELS = ("disp", "force", "reaction")


class CombinationError(ValueError):
    """组合链输入非法：系数、工况引用、结果结构或物理边界不满足。"""


@dataclass(frozen=True)
class SettlementCase:
    """一个沉降工况：指定位移节点 → 竖向位移（FEM +y 向上，单位 m）。

    ``id`` 是工况标识（对应 Midas STLD 工况名），``dofs`` 固定为竖向 dof2；
    本层不做水平沉降/转动（那是 Midas 更广的 SDSP，留另立边界）。
    """
    id: str
    displacements: dict[int, float] = field(default_factory=dict)

    def __post_init__(self):
        if not self.id or not isinstance(self.id, str):
            raise CombinationError("工况 id 必须是非空字符串")
        for node, value in self.displacements.items():
            if int(node) <= 0:
                raise CombinationError(f"工况 {self.id} 节点号必须为正：{node}")
            if not isinstance(value, (int, float)) or value != value:
                raise CombinationError(f"工况 {self.id} 节点 {node} 位移非法：{value}")


@dataclass(frozen=True)
class CombinationFactor:
    """一个荷载组合：case_id → 系数。"""
    id: str
    factors: dict[str, float] = field(default_factory=dict)

    def __post_init__(self):
        if not self.id or not isinstance(self.id, str):
            raise CombinationError("组合 id 必须是非空字符串")
        for cid, c in self.factors.items():
            if not isinstance(c, (int, float)) or c != c:
                raise CombinationError(f"组合 {self.id} 工况 {cid} 系数非法：{c}")


def combine(cases: dict[str, dict], combination: CombinationFactor,
            *, channels: Iterable[str] = CHANNELS) -> dict:
    """按组合系数线性叠加已求解的各工况结果。

    参数 ``cases``: ``{case_id: parsed_result}``，其中 parsed_result 是
    ``ansys_bridge.parse_fem_result`` 的返回结构（至少含被选通道）。

    返回结构与单工况结果同构：disp/force/reaction 分别按 key 逐分量叠加：
    - disp: ``{node: {u, v, rot}}``
    - force: ``{elem: {N1, N2, V1, M1, V2, M2}}``
    - reaction: ``{(node, dof): value}``

    缺工况引用、缺通道、非数值一律抛错，不静默补零。
    """
    wanted = tuple(channels)
    for ch in wanted:
        if ch not in CHANNELS:
            raise CombinationError(f"未知结果通道 {ch}；只支持 {CHANNELS}")

    missing = [cid for cid in combination.factors if cid not in cases]
    if missing:
        raise CombinationError(f"组合 {combination.id} 引用了未求解的工况：{missing}")

    out: dict[str, dict] = {ch: {} for ch in wanted}
    for cid, coef in combination.factors.items():
        res = cases[cid]
        for ch in wanted:
            if ch not in res or not isinstance(res[ch], dict):
                raise CombinationError(f"工况 {cid} 缺结果通道 {ch}")
            for key, val in res[ch].items():
                if not isinstance(val, dict):
                    # reaction 的值本身是标量（key 是 (node,dof) 元组）
                    if not isinstance(val, (int, float)):
                        raise CombinationError(f"工况 {cid} 通道 {ch} 的 {key} 非数值")
                    out[ch][key] = out[ch].get(key, 0.0) + coef * float(val)
                    continue
                slot = out[ch].setdefault(key, {})
                for comp, v in val.items():
                    if not isinstance(v, (int, float)):
                        raise CombinationError(
                            f"工况 {cid} 通道 {ch}/{key}/{comp} 非数值")
                    slot[comp] = slot.get(comp, 0.0) + coef * float(v)
    out["combination_id"] = combination.id
    out["factors"] = dict(combination.factors)
    return out


def assert_linear_regime(cases: dict[str, dict], *, nonlinear_flags: Iterable[str] = ()):
    """组合链的物理边界守卫：显式列出非线性情形才拒绝。

    ``nonlinear_flags`` 是调用方从模型/求解器得到的非线性证据字符串
    （如 ``"GEOM_NL"``、``"CONTACT"``）。叠加原理只对线弹性静力成立；
    有这些标志时拒绝组合，而不是给出错误数值。
    """
    flags = list(nonlinear_flags)
    if flags:
        raise CombinationError(
            "沉降组合链只在线弹性静力成立；检测到非线性："
            + ", ".join(flags))
    for cid, res in cases.items():
        if not isinstance(res, dict):
            raise CombinationError(f"工况 {cid} 结果不是字典")
    return True


__all__ = [
    "CHANNELS", "CombinationError", "SettlementCase", "CombinationFactor",
    "combine", "assert_linear_regime",
]
