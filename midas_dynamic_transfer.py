#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Midas 反应谱 / 时程数据 → FEM 3D 动力工况的 opt-in 对标层。

Midas 官方 API 的动力端点（见 Midas Civil NX API Manual 索引页）：

* 反应谱函数 ``/db/SPFC``、反应谱荷载工况 ``/db/SPLC``；
* 时程荷载工况 ``/db/THIS``、时程函数 ``/db/THFC``。
  旧登记中的 ``/db/SPECTR`` 不是官方端点，本层不再使用。

本模块只做**数据口径转换**：把 Midas 导出的谱点 ``(T, Sa)`` 与加速度
时程转成 :mod:`dynamic_3d` 已有的 ``SpectrumCase`` / ``TimeHistoryCase``，
供既有后处理真跑。它不查规范谱表、不构造 Midas payload、不改内核、
不改默认导出，也不宣称 FEM≡Midas 动力结果一致。

铁律
----
1. **单位显式**：``Sa`` 与加速度的单位由调用方用 ``sa_unit`` /
   ``acc_unit`` 声明（``m/s2`` / ``g`` / ``cm/s2`` / ``mm/s2``），
   不隐式猜测；FEM 权威单位始终是 m/s²。
2. **数据自检**：周期必须正且有限、谱加速度非负有限、周期不重复；
   时程步长正、加速度有限；任一项失败显式拒绝。
3. **不静默覆盖**：模型已有动力工况时须显式 ``replace=True``。
4. **opt-in**：默认不 import、不改 ``ModelSpec3D.to_dat()``。
"""
from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from typing import Iterable, Sequence

# 官方端点名（Midas Civil NX API Manual 索引页，2026-12-04 核对）
SPECTRUM_ENDPOINTS = {"function": "/db/SPFC", "case": "/db/SPLC"}
TIMEHISTORY_ENDPOINTS = {"case": "/db/THIS", "function": "/db/THFC"}

# 到 FEM 权威单位 m/s² 的换算；显式声明，不按数值大小猜测。
_ACCEL_UNITS = {
    "m/s2": 1.0, "m/s^2": 1.0, "m/s²": 1.0,
    "g": 9.80665,
    "cm/s2": 1.0e-2, "cm/s^2": 1.0e-2,
    "mm/s2": 1.0e-3, "mm/s^2": 1.0e-3,
}


def accel_unit_scale(unit: str) -> float:
    """返回该单位到 m/s² 的换算系数；未知单位显式拒绝。"""
    key = str(unit).strip().lower()
    if key not in _ACCEL_UNITS:
        raise ValueError(
            f"未知加速度单位 {unit!r}，只支持 {sorted(_ACCEL_UNITS)}")
    return _ACCEL_UNITS[key]


def _spectrum_case_cls():
    from dynamic_3d import SpectrumCase
    return SpectrumCase


def _spectrum_point_cls():
    from dynamic_3d import SpectrumPoint
    return SpectrumPoint


def _timehistory_case_cls():
    from dynamic_3d import TimeHistoryCase
    return TimeHistoryCase


def spectrum_case_from_midas(name: str, points: Iterable, *,
                             direction: str = "X", damping: float = 0.05,
                             combination: str = "SRSS", scale: float = 1.0,
                             sa_unit: str = "m/s2"):
    """把 Midas 谱函数点转成 FEM ``SpectrumCase``。

    ``points`` 每项是 ``(T, Sa)`` 二元组或含 ``T`` / ``Sa``（也接受
    ``PERIOD`` / ``SA``）键的映射。返回的谱点 ``sa`` 单位恒为 m/s²。
    """
    factor = accel_unit_scale(sa_unit)
    rows: list[tuple[float, float]] = []
    for idx, pt in enumerate(points, start=1):
        if isinstance(pt, dict):
            t = pt.get("T", pt.get("PERIOD", pt.get("period")))
            sa = pt.get("Sa", pt.get("SA", pt.get("sa")))
        else:
            try:
                t, sa = pt
            except (TypeError, ValueError) as exc:
                raise ValueError(f"谱点 #{idx} 必须是 (T, Sa) 二元组或映射") from exc
        try:
            t, sa = float(t), float(sa)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"谱点 #{idx} 的 T/Sa 不是有限数") from exc
        if not (isfinite(t) and t > 0.0):
            raise ValueError(f"谱点 #{idx} 的周期 {t} 必须为正的有限数")
        if not (isfinite(sa) and sa >= 0.0):
            raise ValueError(f"谱点 #{idx} 的谱加速度 {sa} 必须为非负有限数")
        rows.append((t, sa * factor))
    if not rows:
        raise ValueError("反应谱至少要有一个谱点")
    rows.sort(key=lambda r: r[0])
    for a, b in zip(rows[:-1], rows[1:]):
        if abs(b[0] - a[0]) <= 1e-12:
            raise ValueError(f"反应谱周期 {a[0]} 重复，拒绝静默合并")
    Point = _spectrum_point_cls()
    Case = _spectrum_case_cls()
    return Case(name=str(name), direction=direction, damping=damping,
                combination=combination, scale=scale,
                points=[Point(T=t, sa=sa) for t, sa in rows])


def timehistory_case_from_midas(name: str, dt: float,
                                accelerations: Sequence[float], *,
                                direction: str = "X", damping: float = 0.05,
                                combination: str = "SRSS", scale: float = 1.0,
                                acc_unit: str = "m/s2",
                                output_node: int | None = None):
    """把 Midas 时程函数点转成 FEM ``TimeHistoryCase``（单位 m/s²）。"""
    factor = accel_unit_scale(acc_unit)
    try:
        step = float(dt)
    except (TypeError, ValueError) as exc:
        raise ValueError("时程步长 dt 必须是正的有限数") from exc
    if not (isfinite(step) and step > 0.0):
        raise ValueError(f"时程步长 {dt} 必须是正的有限数")
    vals = []
    for idx, a in enumerate(accelerations, start=1):
        try:
            v = float(a)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"加速度 #{idx} 不是有限数") from exc
        if not isfinite(v):
            raise ValueError(f"加速度 #{idx} 不是有限数")
        vals.append(v * factor)
    if len(vals) < 2:
        raise ValueError("时程至少要有两个加速度点")
    Case = _timehistory_case_cls()
    return Case(name=str(name), direction=direction, dt=step,
                accelerations=vals, damping=damping,
                combination=combination, scale=scale,
                output_node=output_node)


def parse_midas_spectrum_table(text: str, *,
                               period_col: int = 0, sa_col: int = 1,
                               header: bool = False,
                               sa_unit: str = "m/s2") -> list[tuple[float, float]]:
    """解析 Midas 导出的谱表文本（逗号或制表符分隔，``#`` 开头为注释）。

    返回的是**原始数值对**，仍需经 :func:`spectrum_case_from_midas` 显式
    声明单位后才会换算，避免把 g 当 m/s² 静默用错。
    """
    factor = accel_unit_scale(sa_unit)
    rows: list[tuple[float, float]] = []
    for lineno, raw in enumerate(text.splitlines(), start=1):
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if header and lineno == 1:
            continue
        parts = [p.strip() for p in line.replace("\t", ",").split(",")]
        max_col = max(period_col, sa_col)
        if len(parts) <= max_col:
            raise ValueError(f"谱表第 {lineno} 行列数不足")
        try:
            t, sa = float(parts[period_col]), float(parts[sa_col])
        except ValueError as exc:
            raise ValueError(f"谱表第 {lineno} 行不是数值") from exc
        if not (isfinite(t) and t > 0.0 and isfinite(sa) and sa >= 0.0):
            raise ValueError(f"谱表第 {lineno} 行 T/Sa 非法")
        rows.append((t, sa * factor))
    if not rows:
        raise ValueError("谱表为空")
    return rows


def apply_transfer(model, *, spectrum_cases: Iterable = (),
                   time_history_cases: Iterable = (),
                   replace: bool = False):
    """把转换后的工况写进 ``model`` 副本；默认不覆盖已有工况。"""
    sc = list(spectrum_cases)
    tc = list(time_history_cases)
    existing_sc = list(getattr(model, "spectrum_cases", []) or [])
    existing_tc = list(getattr(model, "time_history_cases", []) or [])
    if not replace and (existing_sc or existing_tc):
        raise ValueError("模型已有动力工况；显式 replace=True 才允许覆盖")
    if not hasattr(model, "spectrum_cases"):
        raise ValueError("模型不是支持动力工况的 3D 规格")
    return model.model_copy(update={
        "spectrum_cases": sc,
        "time_history_cases": tc,
    })


@dataclass(frozen=True)
class EndpointRegistry:
    """端点名登记，供报告与守卫核对，不构造 payload。"""

    spectrum_function: str = SPECTRUM_ENDPOINTS["function"]
    spectrum_case: str = SPECTRUM_ENDPOINTS["case"]
    timehistory_case: str = TIMEHISTORY_ENDPOINTS["case"]
    timehistory_function: str = TIMEHISTORY_ENDPOINTS["function"]
