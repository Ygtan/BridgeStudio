# -*- coding: utf-8 -*-
"""Midas Civil NX 原生荷载组合表 ``/db/LCOM-GEN`` 契约层（离线，opt-in）。

官方端点（Midas Civil NX API Manual / ``Load Combinations - General``）：

    POST, GET, PUT, DELETE {{Base Url}}/db/LCOM-GEN
    GET {{Base Url}}/db/LCOM-GEN/<组合编号>

    {"Assign": {"1": {"NAME": "ULU", "ACTIVE": "ACTIVE",
                      "iTYPE": 0, "DESC": "...",
                      "vCOMB": [{"ANAL": "ST", "LCNAME": "DL", "FACTOR": 1.2},
                                {"ANAL": "ST", "LCNAME": "LL", "FACTOR": 1.4}]}}}

- ``iTYPE``：0=Add、1=Envelope、2=ABS、3=SRSS。
- ``ACTIVE``：ACTIVE / INACTIVE；设计类别由端点区分（GEN/CONC/STEEL/...），
  本模块只覆盖 General 组合表 ``/db/LCOM-GEN``（旧版 ``/db/LCOM`` 在 NX 2026
  实测返回 404）。
- ``LCNAME`` 与静力工况 ``/db/STLD`` 的 ``NAME`` **逐字相同**（不带 ``(ST)``
  后缀；``(ST)``/``(CB)`` 只用于结果表查询，见 ``cases/midas_feature_gap.md`` 坑清单）。

本模块只构造/解析 payload 并校验与 BridgeStudio 组合系数的代数等价性；
**不调用 Midas API、不宣称 FEM≡Midas 原生组合表已逐值对拍**。在线对拍入口
见 ``cases/verify_midas_native_combination_live.py``（未连接时返回 BLOCKED 2）。
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_BS_ROOT = _Path(__file__).resolve().parents[2]
if str(_BS_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_BS_ROOT))
del _sys, _Path, _BS_ROOT
import math
from collections.abc import Mapping, Sequence
from typing import Any

LCOM_ENDPOINT = "/db/LCOM-GEN"
SUMMATION_METHODS = {"Add": 0, "Envelope": 1, "ABS": 2, "SRSS": 3}
KINDS = frozenset({"GEN"})
ACTIVES = frozenset({"ACTIVE", "INACTIVE"})
ANALYSIS_TYPES = frozenset({"ST", "CS", "MV", "SM", "RS", "TH", "CB"})


class NativeCombinationError(ValueError):
    """原生组合表契约非法。"""


def _finite(value: Any, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise NativeCombinationError(f"{label} 必须是有限数值，收到 {value!r}")
    v = float(value)
    if not math.isfinite(v):
        raise NativeCombinationError(f"{label} 必须是有限数值，收到 {value!r}")
    return v


def build_lcom_payload(
    cases: Mapping[str, Mapping[str, float]],
    *,
    kind: str = "GEN",
    active: str = "ACTIVE",
    summation: int | str = 0,
    analysis: str = "ST",
    desc: Mapping[str, str] | None = None,
    start_id: int = 1,
) -> dict[str, Any]:
    """把 ``组合名 -> {工况名: 系数}`` 转成 ``/db/LCOM`` 的 ``Assign`` payload。

    系数可以为负（永久有利项），不允许 NaN/Inf；组合名与工况名均不得为空，
    工况名不得带 ``(ST)`` 分析类型后缀（与 ``/db/STLD`` 逐字一致）。
    """
    if not cases:
        raise NativeCombinationError("原生组合表不能为空")
    if kind not in KINDS:
        raise NativeCombinationError(f"KIND 非法：{kind!r}")
    if active not in ACTIVES:
        raise NativeCombinationError(f"ACTIVE 非法：{active!r}")
    if isinstance(summation, str):
        if summation not in SUMMATION_METHODS:
            raise NativeCombinationError(f"求和方式非法：{summation!r}")
        itype = SUMMATION_METHODS[summation]
    else:
        itype = int(summation)
        if itype not in set(SUMMATION_METHODS.values()):
            raise NativeCombinationError(f"iTYPE 非法：{summation!r}")
    if analysis not in ANALYSIS_TYPES:
        raise NativeCombinationError(f"ANAL 非法：{analysis!r}")
    if isinstance(start_id, bool) or int(start_id) < 1:
        raise NativeCombinationError(f"起始编号必须 >=1：{start_id!r}")
    desc = desc or {}

    assign: dict[str, Any] = {}
    seen: set[str] = set()
    for idx, (name, terms) in enumerate(cases.items(), start=int(start_id)):
        nm = str(name).strip()
        if not nm or nm in seen:
            raise NativeCombinationError(f"组合名非法或重复：{name!r}")
        seen.add(nm)
        if not terms:
            raise NativeCombinationError(f"组合 {nm} 无分项")
        vcomb = []
        for lcname, factor in terms.items():
            lc = str(lcname).strip()
            if not lc or "(" in lc or ")" in lc:
                raise NativeCombinationError(
                    f"组合 {nm} 的 LCNAME 必须与 /db/STLD 逐字相同且不带 (ST)：{lcname!r}")
            vcomb.append({"ANAL": analysis, "LCNAME": lc,
                          "FACTOR": _finite(factor, f"组合 {nm} 的 {lc} 系数")})
        assign[str(idx)] = {
            "NAME": nm,
            "ACTIVE": active,
            "iTYPE": itype,
            "DESC": str(desc.get(nm, "")),
            "vCOMB": vcomb,
        }
    return {"Assign": assign}


def parse_lcom_payload(payload: Mapping[str, Any]) -> dict[str, dict[str, float]]:
    """回读 ``/db/LCOM-GEN`` payload，返回 ``组合名 -> {工况名: 系数}``。

    兼容 POST 请求/回显的 ``{"Assign": {...}}`` 与 GET 单编号回读的
    ``{"LCOM-GEN": {"1": {...}}}`` 两种形态。
    """
    if not isinstance(payload, Mapping):
        raise NativeCombinationError("/db/LCOM-GEN 回读不是对象")
    assign = payload.get("Assign")
    if assign is None:
        assign = payload.get("LCOM-GEN")
    if not isinstance(assign, Mapping) or not assign:
        raise NativeCombinationError("/db/LCOM 缺少非空 Assign")
    out: dict[str, dict[str, float]] = {}
    for cid, item in assign.items():
        if not isinstance(item, Mapping):
            raise NativeCombinationError(f"组合 {cid} 不是对象")
        nm = str(item.get("NAME") or "").strip()
        if not nm or nm in out:
            raise NativeCombinationError(f"组合名非法或重复：{nm!r}")
        if int(item.get("iTYPE", 0)) != 0:
            raise NativeCombinationError(
                f"组合 {nm} 的 iTYPE={item.get('iTYPE')} 非 Add，不按线性代数等价处理")
        vcomb = item.get("vCOMB")
        if not isinstance(vcomb, Sequence) or not vcomb:
            raise NativeCombinationError(f"组合 {nm} 缺少 vCOMB")
        terms: dict[str, float] = {}
        for term in vcomb:
            if not isinstance(term, Mapping):
                raise NativeCombinationError(f"组合 {nm} 的 vCOMB 项非法")
            lc = str(term.get("LCNAME") or "").strip()
            if not lc or lc in terms:
                raise NativeCombinationError(f"组合 {nm} 的 LCNAME 非法或重复：{lc!r}")
            terms[lc] = _finite(term.get("FACTOR"), f"组合 {nm} 的 {lc} 系数")
        out[nm] = terms
    return out


def from_case_factors(
    case_factors: Mapping[str, tuple[float, float]],
    *,
    dead: str = "DL",
    live: str = "LL",
    exclude_identity: bool = True,
) -> dict[str, dict[str, float]]:
    """从 ``组合名 -> (γ_G, γ_Q)`` 转成 ``/db/LCOM`` 组合表字典。

    ``exclude_identity=True`` 时跳过只含单一系数 1.0 的自身组合（DL/LL 直接
    作为静力荷载工况存在，无需再建自引用组合）。
    """
    if not case_factors:
        raise NativeCombinationError("组合系数表不能为空")
    out: dict[str, dict[str, float]] = {}
    for nm, pair in case_factors.items():
        if len(tuple(pair)) != 2:
            raise NativeCombinationError(f"组合 {nm} 系数不是 (γ_G, γ_Q) 二元组")
        gg, gq = (_finite(pair[0], f"{nm} γ_G"), _finite(pair[1], f"{nm} γ_Q"))
        terms = {k: v for k, v in ((dead, gg), (live, gq)) if v != 0.0}
        if not terms:
            raise NativeCombinationError(f"组合 {nm} 系数全零")
        if exclude_identity and len(terms) == 1 and next(iter(terms.values())) == 1.0:
            continue
        if nm in out:
            raise NativeCombinationError(f"组合名重复：{nm!r}")
        out[nm] = terms
    return out


def combine_nodal_loads(
    mapping: Mapping[str, Mapping[tuple[int, int], float]],
    terms: Mapping[str, float],
) -> dict[tuple[int, int], float]:
    """按原生组合表系数线性叠加各静力工况的等效节点力。"""
    out: dict[tuple[int, int], float] = {}
    for lc, factor in terms.items():
        loads = mapping.get(lc)
        if loads is None:
            raise NativeCombinationError(f"组合引用未定义的静力工况：{lc!r}")
        for key, val in loads.items():
            out[key] = out.get(key, 0.0) + factor * float(val)
    return {k: v for k, v in out.items() if v != 0.0}


def result_case_names(names: Sequence[str]) -> list[str]:
    """结果表查询键候选：General 组合结果可能带 ``(CB)``、``(ST)`` 或不带后缀。"""
    out: list[str] = []
    for nm in names:
        for cand in (f"{nm}(CB)", nm, f"{nm}(ST)"):
            if cand not in out:
                out.append(cand)
    return out


SCOPE_NOTE = (
    "本模块只构造/解析 Midas /db/LCOM-GEN 原生组合表 payload 并校验线性代数等价性；"
    "在线逐值对拍见 cases/verify_midas_native_combination_live.py（未连接时 BLOCKED，"
    "2026-12-26 在线 3/3 PASS、2604 项、bad=0、worst_rel=1.404e-4）；"
    "不含 Midas 移动荷载包络、Envelope/ABS/SRSS 与原生组合设计验算。"
)
