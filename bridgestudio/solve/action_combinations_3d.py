"""3D 命名作用工况与完整状态组合（固定线性梁格，opt-in）。

把“一次成桥的 3D 线性 BEAM 基准 + 永久作用”与命名温度折线、支座沉降、
附加节点荷载和显式线车道活载分别求解，利用线弹性叠加隔离每个可变作用，
再交给 ``load_combination.combine_rules`` 在 ``N / Vy / Vz / T / My / Mz``
六分量梁端内力及由 N/My/Vz 换算的线性应力分量上做完整状态组合。

边界：支持一次成桥单阶段或施工阶段序列的固定线性 BEAM 模型；阶段序列
允许固定线性阶段荷载、固定有效系数或 ``STAGEEVOL=1`` 龄期演化的等效预张拉
（含阶段放张/重新激活 ``PRESTRESS_OFF/ON``），以及多阶段静力徐变/收缩
``creep_phi/creep_chi/shrinkage_ecs``、模型龄期曲线（解析 ``creep_phi0/T0/
BETA_H/POWER`` 或 JTG ``creep_rh/creep_h/creep_fcm/shrinkage_ts`` + 阶段 ``TIME``）
与阶段 ``creep_dphi``；模型龄期曲线要求全部阶段 ``TIME>0``、不倒退，且同阶段
``TIME`` 与 ``DPHI`` 互斥；最终阶段须激活
全部单元，其最终累计成桥内力作为永久 G（已含阶段时变、阶段温度梯度、
阶段支座增减、阶段卸荷、阶段节点/单元分布荷载与 3D 阶段重力/自重），
可变温度作用与追加永久分量在清除阶段温度与时变参数后的
成桥线性结构上瞬时增量求解；阶段支座增减后的成桥增量沿用最终阶段约束且
约束值归零，组合侧不重演时变、阶段温度、阶段支座变换、阶段卸荷、阶段荷载
或阶段重力/自重。K0 耦合、3D 单阶段阶段温度/支座增减/卸荷/单元分布荷载/
阶段重力自重、索张拉、阶段 CE 覆盖、CABLE/STRUT 或非线性路径仍显式拒绝。
3D 阶段求解不消费顶层 *ELEMENT_LOAD / *GRAVITY / *SELF_WEIGHT，附加荷载仅
接受已折算的 ``NodalLoad3D``；阶段重力/自重写入 ``Stage3D.gravity`` /
``Stage3D.self_weights``。
组合系数仍由调用方显式给出并填写 basis。
支持带 ``ModelSpec3D.releases`` 的梁端释放模型：永久基准、各可变作用与
追加永久分量沿用同一释放凝聚，释放端对应六分量内力在状态与组合包络中保持 0；
结果写入 ``release_condensation`` 校验元数据，并回显释放模型车道活载的内核
自动冲击因子（``live_lane_factors``）；无释放模型不增加该字段。

支持 ``bridgestudio.action_cases_3d`` v1 JSON 工程（含完整 ModelSpec3D、
命名作用与显式组合规则或 JTG D60-2015 ``rule_template``）及命令行入口。
"""
from __future__ import annotations

import copy
import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping, Sequence, Union

from artifact_lineage import atomic_write_text
from action_combinations_2d import (
    ActionCombinationError as _Action2DError, JtgRuleBook,
    jtg_d60_2015_basic_rules as _jtg_basic_2d,
    jtg_d60_2015_quasi_rules as _jtg_quasi_2d,
    jtg_d60_2015_frequent_rules as _jtg_frequent_2d,
)
from load_combination import (CombinationRule, CombinedEnvelope, EffectState,
                              combine_rules)

ACTION_COMBINATION_SCHEMA = "bridgestudio.action_combination_3d"
ACTION_COMBINATION_VERSION = 1
ACTION_BASIS = "linear_elastic_3d_action_superposition"
VEHICLE_RESPONSE_COMBINATION_SCHEMA = "bridgestudio.vehicle_response_combination_3d"
VEHICLE_RESPONSE_COMBINATION_VERSION = 1
VEHICLE_RESPONSE_BASIS = "linear_elastic_3d_vehicle_response_superposition"
VEHICLE_RESPONSE_PROJECT_SCHEMA = "bridgestudio.vehicle_response_cases_3d"
VEHICLE_RESPONSE_PROJECT_VERSION = 1
ACTION_PROJECT_SCHEMA = "bridgestudio.action_cases_3d"
ACTION_PROJECT_VERSION = 1
LIVE_IMPACT_MODES = frozenset({"include", "exclude"})
ACTION_CATEGORIES_3D = frozenset({
    "vehicle", "temperature", "crowd", "wind", "other",
    "settlement_concrete", "settlement_steel", "seismic",
})
_RELEASE_COMPONENT_MAP_3D = {
    "N": "N", "VY": "Vy", "VZ": "Vz",
    "T": "T", "MY": "My", "MZ": "Mz",
}
_RELEASE_COMPONENT_ORDER_3D = ("N", "Vy", "Vz", "T", "My", "Mz")


class ActionCombination3DError(ValueError):
    """3D 命名作用定义、模型前提或结果不自洽；不静默补零或近似。"""


@dataclass(frozen=True)
class PermanentLoadComponent3D:
    """在 3D 永久基准模型上追加的永久作用分量（仅 NodalLoad3D 静力差值）。"""

    key: str
    nodal_loads: tuple[Any, ...] = ()
    description: str = ""


def jtg_d60_2015_basic_rules(
    categories: Mapping[str, str], *, safety_class: str = "II",
    safety_factor: float | None = None,
    leading_actions: Sequence[str] | None = None,
    coefficient_overrides: Mapping[str, float] | None = None,
    vehicle_impact_factor: float = 1.0,
    permanent_actions: Sequence[str] | None = None,
    permanent_categories: Mapping[str, str] | None = None,
    permanent_coefficients: Mapping[str, Any] | None = None,
) -> JtgRuleBook:
    """3D 名称下的 JTG D60-2015 §4.1.5 基本组合模板（系数内核与 2D 共用）。"""
    try:
        return _jtg_basic_2d(
            categories, safety_class=safety_class, safety_factor=safety_factor,
            leading_actions=leading_actions,
            coefficient_overrides=coefficient_overrides,
            vehicle_impact_factor=vehicle_impact_factor,
            permanent_actions=permanent_actions,
            permanent_categories=permanent_categories,
            permanent_coefficients=permanent_coefficients)
    except _Action2DError as exc:
        raise ActionCombination3DError(str(exc)) from exc


def jtg_d60_2015_frequent_rules(
    categories: Mapping[str, str], *,
    coefficient_overrides: Mapping[str, float] | None = None,
) -> JtgRuleBook:
    """3D 名称下的 JTG D60-2015 §4.1.6 频遇组合模板。"""
    try:
        return _jtg_frequent_2d(
            categories, coefficient_overrides=coefficient_overrides)
    except _Action2DError as exc:
        raise ActionCombination3DError(str(exc)) from exc


def jtg_d60_2015_quasi_rules(
    categories: Mapping[str, str], *,
    coefficient_overrides: Mapping[str, float] | None = None,
) -> JtgRuleBook:
    """3D 名称下的 JTG D60-2015 §4.1.6 准永久组合模板。"""
    try:
        return _jtg_quasi_2d(
            categories, coefficient_overrides=coefficient_overrides)
    except _Action2DError as exc:
        raise ActionCombination3DError(str(exc)) from exc


@dataclass(frozen=True)
class TemperatureProfileCase3D:
    """同一温度作用下的一个完整状态（如正温差/反温差）。

    ``elements=None`` / ``"AUTO"`` 沿用 3D 温度入口的默认选择器（优先带
    ``temp_section`` 的梁格纵梁）；显式 ``"ALL"`` 才会施加到所有 BEAM，
    包括横梁。
    """

    state_id: str
    values: Mapping[str, Any]
    elements: str | None = None


@dataclass(frozen=True)
class TemperatureAction3D:
    key: str
    cases: tuple[TemperatureProfileCase3D, ...]
    description: str = ""
    category: str = "temperature"


@dataclass(frozen=True)
class SettlementCase3D:
    """一个支座沉降布置；键为 (node, dof)，值为相对基准的位移增量。"""

    state_id: str
    boundary_values: Mapping[tuple[int, int], float]


@dataclass(frozen=True)
class SettlementAction3D:
    key: str
    cases: tuple[SettlementCase3D, ...]
    description: str = ""
    category: str = "settlement_concrete"


@dataclass(frozen=True)
class NodalLoadCase3D:
    """在永久作用基准上追加的节点荷载完整状态。"""

    state_id: str
    nodal_loads: tuple[Any, ...]


@dataclass(frozen=True)
class LoadDeltaAction3D:
    key: str
    cases: tuple[NodalLoadCase3D, ...]
    description: str = ""
    category: str = "other"


@dataclass(frozen=True)
class LiveLoadAction3D:
    """模型线车道活载；空 lanes 使用基准模型车道。

    ``joint_lane_ids=None`` 时按每条车道分别生成候选完整状态（单车道最不利
    包络口径）；给出车道号集合时调用多车道联合加载并乘显式
    ``lane_group_factor``。
    """

    key: str = "Q"
    lanes: tuple[Any, ...] = ()
    description: str = ""
    category: str = "vehicle"
    impact_mode: str = "include"
    joint_lane_ids: tuple[int, ...] | None = None
    lane_group_factor: float = 1.0


@dataclass(frozen=True)
class VehicleScanAction3D:
    """已算出的固定横向车行道面多目标并发状态扫描（``state_scan``）。"""

    key: str = "Q"
    scans: tuple[Mapping[str, Any], ...] = ()
    description: str = ""
    category: str = "vehicle"
    impact_mode: str = "include"


VariableAction3D = Union[
    TemperatureAction3D, SettlementAction3D, LoadDeltaAction3D, LiveLoadAction3D,
    VehicleScanAction3D,
]


@dataclass
class ActionCombination3DResult:
    """3D 组合结果；``data`` 可直接序列化，另外保留各作用状态供审计/复算。"""

    data: dict[str, Any]
    envelopes: dict[tuple[int, str], dict[str, CombinedEnvelope]] = field(default_factory=dict)
    permanent_states: dict[tuple[int, str], list[EffectState]] = field(default_factory=dict)
    action_states: dict[str, dict[tuple[int, str], list[EffectState]]] = field(default_factory=dict)
    permanent_keys: tuple[str, ...] = ("G",)

    def to_dict(self) -> dict[str, Any]:
        return copy.deepcopy(self.data)


@dataclass
class VehicleResponseCombination3DResult:
    """3D 车行道面多目标响应的完整状态组合结果与审计状态。"""

    data: dict[str, Any]
    envelopes: dict[str, CombinedEnvelope] = field(default_factory=dict)
    permanent_state: EffectState | None = None
    action_states: dict[str, list[EffectState]] = field(default_factory=dict)
    components: tuple[str, ...] = ()
    component_map: dict[str, dict[str, Any]] = field(default_factory=dict)
    permanent_states: dict[str, EffectState] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return copy.deepcopy(self.data)


def _kind_value(kind: Any) -> str:
    return str(getattr(kind, "value", kind)).upper()


def _elem_kind_map(spec: Any) -> dict[int, str]:
    return {int(t.id): _kind_value(t.kind) for t in getattr(spec, "etypes", []) or []}


def _release_condensation_info_3d(spec: Any) -> dict[str, Any]:
    """校验并汇总 3D 梁端释放；无释放时 ``enabled=False`` 零污染。"""
    releases = list(getattr(spec, "releases", []) or [])
    if not releases:
        return {"enabled": False, "release_count": 0,
                "released_dofs": 0, "ends": []}
    kinds = _elem_kind_map(spec)
    elem_by_id = {int(e.id): e for e in getattr(spec, "elements", []) or []}
    grouped: dict[tuple[int, str], list[str]] = {}
    for rel in releases:
        try:
            eid = int(getattr(rel, "elem"))
        except (TypeError, ValueError) as exc:
            raise ActionCombination3DError("三维梁端释放 elem 必须为整数") from exc
        elem = elem_by_id.get(eid)
        if elem is None:
            raise ActionCombination3DError(
                f"三维梁端释放引用了不存在的单元 {eid}")
        if kinds.get(int(elem.etype)) != "BEAM":
            raise ActionCombination3DError(
                f"三维梁端释放仅适用于 BEAM 单元；单元 {eid} 不是 BEAM")
        end_raw = str(getattr(rel, "end", "I")).strip().upper()
        if end_raw in ("I", "1"):
            end = "I"
        elif end_raw in ("J", "2"):
            end = "J"
        else:
            raise ActionCombination3DError(
                f"三维梁端释放 {eid} 的端部 {end_raw!r} 非法（应为 I/J）")
        raw_types = list(getattr(rel, "types", []) or [])
        if not raw_types:
            raise ActionCombination3DError(
                f"三维梁端释放 {eid} {end} 没有释放分量")
        bucket = grouped.setdefault((eid, end), [])
        for raw_type in raw_types:
            comp = _RELEASE_COMPONENT_MAP_3D.get(str(raw_type).strip().upper())
            if comp is None:
                raise ActionCombination3DError(
                    f"三维梁端释放 {eid} {end} 含不支持的分量 {raw_type!r}")
            if comp in bucket:
                raise ActionCombination3DError(
                    f"三维梁端释放 {eid} {end} 的分量 {comp} 重复")
            bucket.append(comp)
    ends: list[dict[str, Any]] = []
    for eid, end in sorted(grouped, key=lambda key: (key[0], 0 if key[1] == "I" else 1)):
        comps = sorted(grouped[(eid, end)],
                       key=_RELEASE_COMPONENT_ORDER_3D.index)
        ends.append({"elem": int(eid), "end": end, "components": comps})
    return {
        "enabled": True,
        "release_count": len(releases),
        "released_dofs": sum(len(row["components"]) for row in ends),
        "ends": ends,
    }


def _audit_release_condensation_3d(
        info: Mapping[str, Any],
        permanent_states: Mapping[tuple[int, str], Sequence[EffectState]],
        action_states: Mapping[str, Mapping[tuple[int, str], Sequence[EffectState]]],
        envelopes: Mapping[tuple[int, str], Mapping[str, CombinedEnvelope]],
        live_lane_factors: Sequence[Mapping[str, Any]] = (),
) -> dict[str, Any]:
    """核对释放分量在永久、各作用状态及组合包络中保持 0。

    若任何已覆盖截面出现超过“1e-7 或 1e-9×同分量全局幅值”的残差，
    直接抛错，不允许把释放端非零内力带入组合结果。
    """
    out = copy.deepcopy(dict(info))
    if not out.get("enabled"):
        return out
    comps_all = sorted({c for row in out.get("ends", [])
                        for c in row.get("components", [])},
                       key=_RELEASE_COMPONENT_ORDER_3D.index)
    scales = {comp: 0.0 for comp in comps_all}
    for states in permanent_states.values():
        for st in states:
            for comp in comps_all:
                scales[comp] = max(scales[comp],
                                   abs(float(st.components.get(comp, 0.0))))
    for by_sec in action_states.values():
        for states in by_sec.values():
            for st in states:
                for comp in comps_all:
                    scales[comp] = max(scales[comp],
                                       abs(float(st.components.get(comp, 0.0))))
    checks: list[dict[str, Any]] = []
    unchecked: list[str] = []
    worst_ratio = 0.0
    for row in out.get("ends", []):
        eid = int(row["elem"])
        end_label = str(row["end"]).upper()
        sec = (eid, end_label.lower())
        for comp in row.get("components", []):
            if sec not in permanent_states:
                unchecked.append(f"E{eid}_{end_label.lower()}:{comp}")
                continue
            vals: list[float] = []
            for st in permanent_states[sec]:
                if comp not in st.components:
                    raise ActionCombination3DError(
                        f"释放端 E{eid}_{end_label.lower()} 缺少分量 {comp}")
                vals.append(float(st.components[comp]))
            for by_sec in action_states.values():
                for st in by_sec.get(sec, []):
                    if comp not in st.components:
                        raise ActionCombination3DError(
                            f"释放端 E{eid}_{end_label.lower()} 的作用状态缺少分量 {comp}")
                    vals.append(float(st.components[comp]))
            for env in envelopes.get(sec, {}).values():
                if comp in env.min_values:
                    vals.append(float(env.min_values[comp]))
                if comp in env.max_values:
                    vals.append(float(env.max_values[comp]))
            if not vals:
                raise ActionCombination3DError(
                    f"释放端 E{eid}_{end_label.lower()} 没有可审计的 {comp} 状态")
            residual = max(abs(v) for v in vals)
            if not math.isfinite(residual):
                raise ActionCombination3DError(
                    f"释放端 E{eid}_{end_label.lower()} {comp} 出现非有限值")
            tol = max(1e-7, 1e-9 * scales.get(comp, 0.0))
            ratio = residual / tol
            worst_ratio = max(worst_ratio, ratio)
            checks.append({
                "elem": eid, "end": end_label, "component": comp,
                "max_abs_residual": residual, "tolerance": tol,
                "ratio": ratio, "ok": residual <= tol,
            })
            if residual > tol:
                raise ActionCombination3DError(
                    f"释放端梁端内力未归零：E{eid}_{end_label.lower()} {comp} "
                    f"最大残差 {residual:.6g} > 容差 {tol:.3g}")
    out["zero_check"] = {
        "ok": True,
        "checked_dofs": len(checks),
        "unchecked_dofs": unchecked,
        "all_checked": not unchecked,
        "max_residual_ratio": worst_ratio,
        "checks": checks,
    }
    if live_lane_factors:
        out["live_lane_factors"] = [copy.deepcopy(dict(x)) for x in live_lane_factors]
    return out


def _model_age_curve_info_3d(spec: Any) -> dict[str, Any]:
    """校验并汇总 3D 模型龄期徐变/收缩参数（不调用求解器）。

    支持解析式 ``PHI0/T0/BETAH/POWER`` 与 JTG 3362 ``RH/H/FCM/T0`` 两族；
    两者互斥。JTG 收缩随阶段 TIME 发展，需要模型 ``creep_h`` 或 BEAM 实常数
    ``HTH>0`` 提供理论厚度。
    """
    def _num(name: str, default: float = 0.0) -> float:
        raw = getattr(spec, name, default)
        try:
            val = float(default if raw is None else raw)
        except (TypeError, ValueError) as exc:
            raise ActionCombination3DError(
                f"3D 模型的 {name} 必须为有限数值") from exc
        if not math.isfinite(val):
            raise ActionCombination3DError(f"3D 模型的 {name} 必须为有限数值")
        if val < 0.0:
            raise ActionCombination3DError(f"3D 模型的 {name} 不能为负")
        return val

    phi0 = _num("creep_phi0")
    t0 = _num("creep_t0", 7.0)
    beta_h = _num("creep_beta_h", 700.0)
    power = _num("creep_power", 0.3)
    rh = _num("creep_rh")
    h = _num("creep_h")
    fcm = _num("creep_fcm")
    ts = _num("shrinkage_ts")
    if phi0 > 0.0 and beta_h <= 0.0:
        raise ActionCombination3DError(
            "3D 解析式徐变配置了 creep_phi0>0，要求 creep_beta_h>0")
    if (rh > 0.0) != (fcm > 0.0):
        raise ActionCombination3DError(
            "3D JTG 徐变/收缩曲线的 creep_rh 与 creep_fcm 必须同时大于 0")
    jtg = rh > 0.0 and fcm > 0.0
    if phi0 > 0.0 and jtg:
        raise ActionCombination3DError(
            "3D 解析式徐变 creep_phi0 与 JTG creep_rh/creep_fcm 只能取一")
    if jtg:
        et_by_id = {int(t.id): t for t in getattr(spec, "etypes", []) or []}
        real_by_id = {int(r.id): r for r in getattr(spec, "reals", []) or []}
        has_beam_hth = False
        for elem in getattr(spec, "elements", []) or []:
            et = et_by_id.get(int(elem.etype))
            if et is None or str(et.kind).upper() != "BEAM":
                continue
            real = real_by_id.get(int(getattr(et, "real", 0) or 0))
            try:
                hth = float(getattr(real, "HTH", 0.0) or 0.0)
            except (TypeError, ValueError):
                hth = 0.0
            if math.isfinite(hth) and hth > 0.0:
                has_beam_hth = True
                break
        if h <= 0.0 and not has_beam_hth:
            raise ActionCombination3DError(
                "3D JTG 徐变/收缩曲线需要理论厚度 creep_h>0 或 BEAM 实常数 HTH>0")
    elif ts != 0.0:
        raise ActionCombination3DError(
            "3D 模型 shrinkage_ts 仅与 JTG creep_rh/creep_fcm 曲线同用")
    return {
        "creep_phi0": phi0, "creep_t0": t0,
        "creep_beta_h": beta_h, "creep_power": power,
        "creep_rh": rh, "creep_h": h, "creep_fcm": fcm,
        "shrinkage_ts": ts, "jtg_curve": jtg,
        "age_curve": bool(phi0 > 0.0 or jtg),
    }


def _time_effect_info_3d(spec: Any, stages: Sequence[Any]) -> dict[str, Any]:
    """汇总多阶段永久基准实际配置的 3D 徐变/收缩/阶段 DPHI 审计信息。"""
    def _num(obj: Any, name: str) -> float:
        try:
            return float(getattr(obj, name, 0.0) or 0.0)
        except (TypeError, ValueError):
            return 0.0

    creep_phi = _num(spec, "creep_phi")
    creep_chi = _num(spec, "creep_chi")
    creep_phi0 = _num(spec, "creep_phi0")
    creep_t0 = _num(spec, "creep_t0")
    creep_beta_h = _num(spec, "creep_beta_h")
    creep_power = _num(spec, "creep_power")
    creep_rh = _num(spec, "creep_rh")
    creep_h = _num(spec, "creep_h")
    creep_fcm = _num(spec, "creep_fcm")
    shrinkage_ecs = _num(spec, "shrinkage_ecs")
    shrinkage_ts = _num(spec, "shrinkage_ts")
    dphis = [_num(st, "creep_dphi") for st in stages]
    times = [_num(st, "time") for st in stages]
    jtg = bool(creep_rh > 0.0 and creep_fcm > 0.0)
    age_curve = bool(creep_phi0 > 0.0 or jtg)
    creep = bool(abs(creep_phi) > 0.0 or age_curve
                 or any(abs(d) > 0.0 for d in dphis))
    shrinkage = bool(abs(shrinkage_ecs) > 0.0 or jtg)
    return {
        "enabled": bool(creep or shrinkage),
        "creep": creep, "shrinkage": shrinkage,
        "creep_phi": creep_phi, "creep_chi": creep_chi,
        "creep_phi0": creep_phi0, "creep_t0": creep_t0,
        "creep_beta_h": creep_beta_h, "creep_power": creep_power,
        "creep_rh": creep_rh, "creep_h": creep_h, "creep_fcm": creep_fcm,
        "shrinkage_ecs": shrinkage_ecs,
        "shrinkage_ts": shrinkage_ts,
        "age_curve": age_curve, "jtg_curve": jtg,
        "stage_dphis": dphis,
        "stage_times": [t for t in times if math.isfinite(t) and t > 0.0],
    }


def _parse_stage_temp_selector_3d(selector: str) -> list[int]:
    out: list[int] = []
    nonempty = 0
    for part in selector.replace("，", ",").split(","):
        part = part.strip()
        if not part:
            continue
        nonempty += 1
        if "-" in part:
            a_s, z_s = part.split("-", 1)
            try:
                a_i, z_i = int(a_s), int(z_s)
            except ValueError as exc:
                raise ValueError(f"单元区间非法：{part}") from exc
            if a_i <= 0 or z_i < a_i:
                raise ValueError(f"单元区间非法：{part}")
            out.extend(range(a_i, z_i + 1))
        else:
            try:
                v = int(part)
            except ValueError as exc:
                raise ValueError(f"单元号非法：{part}") from exc
            if v <= 0:
                raise ValueError(f"单元号必须为正：{part}")
            out.append(v)
    if nonempty == 0 or not out:
        raise ValueError("单元选择符为空")
    return sorted(set(out))


def _stage_temp_profile_row_3d(
    stage_id: int,
    index: int,
    tp: Any,
    active_beam_ids: set[int],
) -> dict[str, Any]:
    """校验单条 3D 阶段温度梯度并返回不调用求解器的审计行。"""
    def _num(name: str) -> float:
        if not hasattr(tp, name):
            raise ActionCombination3DError(
                f"施工阶段 {stage_id} 第 {index} 条温度梯度缺少 {name}")
        raw = getattr(tp, name)
        try:
            val = float(raw)
        except (TypeError, ValueError) as exc:
            raise ActionCombination3DError(
                f"施工阶段 {stage_id} 第 {index} 条温度梯度的 {name} 必须为有限数值"
            ) from exc
        if not math.isfinite(val):
            raise ActionCombination3DError(
                f"施工阶段 {stage_id} 第 {index} 条温度梯度的 {name} 必须为有限数值")
        return val

    t1 = _num("T1")
    t2 = _num("T2")
    a_t2 = _num("A")
    b_zero = _num("B")
    height = _num("H")
    if a_t2 <= 0.0:
        raise ActionCombination3DError(
            f"施工阶段 {stage_id} 第 {index} 条温度梯度的 A 必须大于 0")
    if b_zero < 0.0 or height < 0.0:
        raise ActionCombination3DError(
            f"施工阶段 {stage_id} 第 {index} 条温度梯度的 B/H 不能为负")
    if b_zero > 0.0 and b_zero < a_t2:
        raise ActionCombination3DError(
            f"施工阶段 {stage_id} 第 {index} 条温度梯度的 B={b_zero:g} "
            f"不能小于 A={a_t2:g}")
    raw_sel = getattr(tp, "elements", None)
    if not isinstance(raw_sel, str) or not raw_sel.strip():
        raise ActionCombination3DError(
            f"施工阶段 {stage_id} 第 {index} 条温度梯度缺少单元选择符")
    sel = raw_sel.strip()
    if sel.upper() == "ALL":
        selected = set(active_beam_ids)
    else:
        try:
            ids = _parse_stage_temp_selector_3d(sel)
        except ValueError as exc:
            raise ActionCombination3DError(
                f"施工阶段 {stage_id} 第 {index} 条温度梯度单元选择符非法：{exc}"
            ) from exc
        selected = set(ids) & active_beam_ids
    if not selected:
        raise ActionCombination3DError(
            f"施工阶段 {stage_id} 第 {index} 条温度梯度未选中本阶段已激活的 "
            "BEAM 单元；请核对阶段激活顺序与 elements 选择符")
    return {
        "stage": int(stage_id),
        "elements": sel,
        "resolved_element_count": len(selected),
        "T1": t1, "T2": t2, "A": a_t2, "B": b_zero, "H": height,
    }


def _temperature_effect_info_3d(
    rows: Sequence[Mapping[str, Any]],
) -> dict[str, Any]:
    stage_ids = list(dict.fromkeys(int(r["stage"]) for r in rows))
    return {
        "enabled": bool(rows),
        "profile_count": len(rows),
        "stage_count": len(stage_ids),
        "stage_ids": stage_ids,
        "profiles": [copy.deepcopy(dict(r)) for r in rows],
    }


def _boundary_dofs_3d(raw: Any, label: str) -> list[int]:
    """解析 3D 约束 DOF 区间（tuple/list ``(a,b)``、整数或 ``a-b``）。"""
    try:
        if isinstance(raw, bool):
            raise ValueError("不能是布尔值")
        if isinstance(raw, int):
            a = z = raw
        elif isinstance(raw, (tuple, list)) and len(raw) == 2:
            a, z = int(raw[0]), int(raw[1])
        else:
            text = str(raw or "").strip().replace("，", ",")
            if not text:
                raise ValueError("不能为空")
            if "-" in text:
                a_s, z_s = text.split("-", 1)
                a, z = int(a_s), int(z_s)
            else:
                a = z = int(text)
    except (TypeError, ValueError) as exc:
        raise ActionCombination3DError(
            f"{label} 的自由度区间非法：{raw!r}") from exc
    if not (1 <= a <= z <= 7):
        raise ActionCombination3DError(
            f"{label} 的自由度区间必须满足 1<=a<=b<=7：{raw!r}")
    return list(range(a, z + 1))


def _base_boundary_dofs_3d(spec: Any) -> set[tuple[int, int]]:
    out: set[tuple[int, int]] = set()
    for i, b in enumerate(getattr(spec, "boundaries", []) or [], start=1):
        node = int(getattr(b, "node", 0) or 0)
        for dof in _boundary_dofs_3d(
                getattr(b, "dofs", (0, 0)), f"基础边界第 {i} 条"):
            out.add((node, dof))
    return out


def _final_boundaries_3d(spec: Any) -> list[Any]:
    """按 3D 内核阶段局部语义构造最终阶段约束，并把约束值归零。"""
    from model_spec_3d import Boundary3D

    stages = list(getattr(spec, "stages", []) or [])
    final_removed: set[tuple[int, int]] = set()
    final_added: list[tuple[int, int]] = []
    if stages:
        last = stages[-1]
        for b in getattr(last, "removed_boundaries", []) or []:
            node = int(getattr(b, "node", 0) or 0)
            for dof in _boundary_dofs_3d(
                    getattr(b, "dofs", (0, 0)), "最终阶段解除约束"):
                final_removed.add((node, dof))
        seen_added: set[tuple[int, int]] = set()
        for b in getattr(last, "added_boundaries", []) or []:
            node = int(getattr(b, "node", 0) or 0)
            for dof in _boundary_dofs_3d(
                    getattr(b, "dofs", (0, 0)), "最终阶段新增约束"):
                pair = (node, dof)
                if pair not in seen_added:
                    seen_added.add(pair)
                    final_added.append(pair)

    out: list[Any] = []
    for b in getattr(spec, "boundaries", []) or []:
        node = int(getattr(b, "node", 0) or 0)
        dofs = _boundary_dofs_3d(getattr(b, "dofs", (0, 0)), "基础边界")
        kept = [d for d in dofs if (node, d) not in final_removed]
        if not kept:
            continue
        start = prev = kept[0]
        for d in kept[1:]:
            if d == prev + 1:
                prev = d
                continue
            out.append(Boundary3D(node=node, dofs=(start, prev), value=0.0,
                                  k=float(getattr(b, "k", 0.0) or 0.0)))
            start = prev = d
        out.append(Boundary3D(node=node, dofs=(start, prev), value=0.0,
                              k=float(getattr(b, "k", 0.0) or 0.0)))
    for node, dof in final_added:
        out.append(Boundary3D(node=node, dofs=(dof, dof), value=0.0, k=0.0))
    return out


def _section_for_elem(spec: Any, elem_id: int) -> Any:
    et_by_id = {int(t.id): t for t in getattr(spec, "etypes", []) or []}
    real_by_id = {int(r.id): r for r in getattr(spec, "reals", []) or []}
    for e in getattr(spec, "elements", []) or []:
        if int(e.id) == elem_id:
            et = et_by_id.get(int(e.etype))
            if et is not None and int(et.real) in real_by_id:
                return real_by_id[int(et.real)]
            break
    raise ActionCombination3DError(f"找不到单元 {elem_id} 的实常数截面")


def _section_values(section: Any) -> tuple[float, float, float, float]:
    A = float(getattr(section, "A", 0.0) or 0.0)
    WT = float(getattr(section, "WT", 0.0) or 0.0)
    WB = float(getattr(section, "WB", 0.0) or 0.0)
    AW = float(getattr(section, "AW", 0.0) or 0.0)
    if not (A > 0.0 and math.isfinite(A)):
        raise ActionCombination3DError("实常数面积 A 必须为正的有限数")
    if WT < 0.0 or WB < 0.0 or AW < 0.0 or not all(
            math.isfinite(v) for v in (WT, WB, AW)):
        raise ActionCombination3DError("WT/WB/AW 必须是非负有限数")
    return A, WT, WB, AW


def _section_functionals(section: Any) -> dict[str, tuple[float, ...]]:
    """影响线法生成候选状态所需的线性泛函（N,Vy,Vz,T,My,Mz 顺序）。"""
    A, WT, WB, AW = _section_values(section)
    out: dict[str, tuple[float, ...]] = {
        "N": (1.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        "Vy": (0.0, 1.0, 0.0, 0.0, 0.0, 0.0),
        "Vz": (0.0, 0.0, 1.0, 0.0, 0.0, 0.0),
        "T": (0.0, 0.0, 0.0, 1.0, 0.0, 0.0),
        "My": (0.0, 0.0, 0.0, 0.0, 1.0, 0.0),
        "Mz": (0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
    }
    if WT > 0.0 or WB > 0.0:
        wt = WT if WT > 0.0 else WB
        wb = WB if WB > 0.0 else WT
        out["sigma_top"] = (1.0 / A, 0.0, 0.0, 0.0, -1.0 / wt, 0.0)
        out["sigma_bot"] = (1.0 / A, 0.0, 0.0, 0.0, 1.0 / wb, 0.0)
    else:
        out["sigma_axial"] = (1.0 / A, 0.0, 0.0, 0.0, 0.0, 0.0)
    if AW > 0.0:
        out["signed_shear"] = (0.0, 0.0, 1.0 / AW, 0.0, 0.0, 0.0)
    return out


def _effect_state(section: Any, raw: Mapping[str, float], state_id: str) -> EffectState:
    A, WT, WB, AW = _section_values(section)
    force_keys = ("N", "Vy", "Vz", "T", "My", "Mz")
    try:
        forces = {k: float(raw[k]) for k in force_keys}
    except (KeyError, TypeError, ValueError) as exc:
        raise ActionCombination3DError(
            f"状态 {state_id} 缺 N/Vy/Vz/T/My/Mz 六分量完整向量") from exc
    if not all(math.isfinite(v) for v in forces.values()):
        raise ActionCombination3DError(
            f"状态 {state_id} 的 N/Vy/Vz/T/My/Mz 含非有限值")
    N, Vz, My = forces["N"], forces["Vz"], forces["My"]
    comps: dict[str, float] = dict(forces)
    if WT > 0.0 or WB > 0.0:
        wt = WT if WT > 0.0 else WB
        wb = WB if WB > 0.0 else WT
        comps["sigma_top_pa"] = N / A - My / wt
        comps["sigma_bot_pa"] = N / A + My / wb
    else:
        comps["sigma_axial_pa"] = N / A
    if AW > 0.0:
        comps["signed_shear_pa"] = Vz / AW
    return EffectState(state_id, comps)


def _validate_case_ids(cases: Sequence[Any], label: str) -> None:
    if not cases:
        raise ActionCombination3DError(f"{label} 至少需要一个完整状态")
    ids = [str(getattr(c, "state_id", "")).strip() for c in cases]
    if any(not sid for sid in ids):
        raise ActionCombination3DError(f"{label} 的 state_id 不能为空")
    if len(ids) != len(set(ids)):
        raise ActionCombination3DError(f"{label} 的 state_id 重复")


def _validate_base_spec(spec: Any) -> dict[str, Any]:
    if not hasattr(spec, "stages") or not hasattr(spec, "elements"):
        raise ActionCombination3DError("permanent_spec 必须是 ModelSpec3D")
    stages = list(getattr(spec, "stages", []) or [])
    all_ids = {int(e.id) for e in getattr(spec, "elements", []) or []}
    node_ids = {int(n.id) for n in getattr(spec, "nodes", []) or []}
    staged = len(stages) > 1
    kinds = _elem_kind_map(spec)
    beam_ids = {
        int(e.id) for e in getattr(spec, "elements", []) or []
        if kinds.get(int(getattr(e, "etype", 0) or 0)) == "BEAM"
    }
    beam7_nodes = {
        node for e in getattr(spec, "elements", []) or []
        if kinds.get(int(getattr(e, "etype", 0) or 0)) == "BEAM7"
        for node in (int(e.n1), int(e.n2))
    }
    elem_kind_by_id = {
        int(e.id): kinds.get(int(getattr(e, "etype", 0) or 0), "?")
        for e in getattr(spec, "elements", []) or []
    }
    elem_by_id_3d = {int(e.id): e for e in getattr(spec, "elements", []) or []}
    etype_by_id_3d = {int(t.id): t for t in getattr(spec, "etypes", []) or []}
    mat_by_id_3d = {int(m.id): m for m in getattr(spec, "materials", []) or []}
    real_by_id_3d = {int(r.id): r for r in getattr(spec, "reals", []) or []}
    if not stages:
        raise ActionCombination3DError(
            "3D 命名作用编排需要至少 1 个施工阶段（一次成桥单阶段或施工阶段序列）")
    if len(stages) == 1:
        st = stages[0]
        if st.deactivate or set(st.activate) != all_ids or not all_ids:
            raise ActionCombination3DError(
                "3D 命名作用编排要求单阶段激活全部单元且无钝化；"
                "部分激活/拆索/施工阶段模型不按单次成桥线性系统处理")
        if st.tensions or st.unstrained or st.prestress or st.ce_constants:
            raise ActionCombination3DError(
                "3D 命名作用编排不支持索张拉、预应力束或阶段 CE 覆盖；"
                "这些作用尚未纳入固定线性叠加边界")
        if getattr(st, "prestress_release", None) or getattr(st, "prestress_reactivate", None):
            raise ActionCombination3DError(
                "3D 单阶段基准不支持阶段预应力放张/重新激活；"
                "生命周期需要引用更早阶段的束，至少提供两个施工阶段")
        if st.creep_dphi or st.time:
            raise ActionCombination3DError(
                "3D 命名作用编排不支持阶段徐变/龄期时变；请使用非时变固定线性模型")
        if getattr(st, "temp_profiles", None):
            raise ActionCombination3DError(
                "3D 单阶段一次成桥基准不支持阶段温度梯度；"
                "请将温度放入 TemperatureAction3D，或使用多阶段施工序列")
        if (getattr(st, "uniform_temperature", None) is not None
                or getattr(st, "element_temperatures", None)):
            raise ActionCombination3DError(
                "3D 单阶段一次成桥基准不支持阶段均匀/线性温度；"
                "请将温度放入 TemperatureAction3D，或使用多阶段施工序列")
        if (getattr(st, "added_boundaries", None)
                or getattr(st, "removed_boundaries", None)):
            raise ActionCombination3DError(
                "3D 单阶段一次成桥基准不支持阶段支座增减；"
                "请直接修改最终 boundaries，或使用多阶段施工序列")
        if getattr(st, "unloads", None):
            raise ActionCombination3DError(
                "3D 单阶段一次成桥基准不支持阶段卸荷；"
                "请直接删除对应 *STAGE_LOAD，或使用多阶段施工序列")
        if getattr(st, "elem_loads", None):
            raise ActionCombination3DError(
                "3D 单阶段一次成桥基准不支持阶段单元分布荷载；"
                "请使用多阶段施工序列，或折算为节点荷载")
        if (getattr(st, "gravity", None) is not None
                or getattr(st, "self_weights", None)):
            raise ActionCombination3DError(
                "3D 单阶段一次成桥基准不支持阶段重力/自重；"
                "请使用多阶段施工序列，或折算为节点荷载")
        base_info = {
            "staged": False, "stage_count": 1,
            "stage_ids": [int(st.id)],
            "stage_prestress_lifecycle": [],
        }
    else:
        # 多阶段基准：允许固定线性阶段荷载、等效预张拉及其龄期演化；
        # 最终阶段必须激活全部 BEAM（成桥态与一次成桥结构同一构型）。
        age_info = _model_age_curve_info_3d(spec)
        age_curve = bool(age_info["age_curve"])
        active: set[int] = set()
        seen_ids: set[int] = set()
        stage_by_id: dict[int, Any] = {}
        tendon_active: dict[tuple[int, int], bool] = {}
        lifecycle_rows: list[dict[str, Any]] = []
        stage_temp_rows: list[dict[str, Any]] = []
        boundary_rows: list[dict[str, Any]] = []
        boundary_by_stage: dict[
            int, tuple[set[tuple[int, int]], list[dict[str, Any]]]] = {}
        stage_unload_rows: list[dict[str, Any]] = []
        stage_load_rows: list[dict[str, Any]] = []
        stage_cum_loads: dict[tuple[int, int], float] = {}
        stage_elem_load_rows: list[dict[str, Any]] = []
        stage_cum_elem_loads: dict[int, list[tuple[str, float, float]]] = {}
        gravity_rows: list[dict[str, Any]] = []
        self_weight_rows: list[dict[str, Any]] = []
        cur_stage_g: tuple[float, float, float] = (0.0, 0.0, 0.0)
        auto_weighted_elems: set[int] = set()
        auto_weight_elements: list[int] = []
        explicit_sw_targets: set[int] = set()
        explicit_sw_rule_count = 0
        explicit_sw_all_count = 0
        explicit_sw_elem_entries = 0
        stage_uniform_temp_rows: list[dict[str, Any]] = []
        stage_elem_temp_rows: list[dict[str, Any]] = []
        has_boundary_changes = any(
            getattr(st, "added_boundaries", None)
            or getattr(st, "removed_boundaries", None)
            for st in stages)
        base_boundary_dofs = (
            _base_boundary_dofs_3d(spec) if has_boundary_changes else set())
        loss_tables = getattr(spec, "prestress_losses", {}) or {}
        stage_evolve_used = any(
            int(getattr(ps, "loss_ref", 0) or 0) > 0
            and int(getattr(ps, "loss_ref", 0) or 0) in loss_tables
            and bool(getattr(loss_tables[int(getattr(ps, "loss_ref", 0))],
                             "stage_evolve", False))
            for st in stages for ps in (getattr(st, "prestress", []) or []))
        stage_times: list[float] = []
        prev_time: float | None = None
        for st in stages:
            sid = int(getattr(st, "id", 0) or 0)
            if sid <= 0 or sid in seen_ids:
                raise ActionCombination3DError(
                    f"施工阶段基准的阶段号必须为正且唯一：{sid!r}")
            seen_ids.add(sid)
            stage_by_id[sid] = st
            for raw in getattr(st, "activate", []) or []:
                eid = int(raw)
                if eid not in all_ids:
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 激活了不存在的单元 {eid}")
                active.add(eid)
            for raw in getattr(st, "deactivate", []) or []:
                eid = int(raw)
                if eid not in all_ids:
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 钝化了不存在的单元 {eid}")
                active.discard(eid)
            # 阶段重力/自重（3D 线性阶段）：重力自声明阶段起延续，自动密度
            # 自重按单元首次处于有重力阶段时只计一次；显式自重为本阶段增量。
            raw_g = getattr(st, "gravity", None)
            if raw_g is not None:
                if not (hasattr(raw_g, "gx") and hasattr(raw_g, "gy")
                        and hasattr(raw_g, "gz")):
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 的重力格式非法（需 gx/gy/gz）")
                try:
                    gx = float(getattr(raw_g, "gx", 0.0))
                    gy = float(getattr(raw_g, "gy", 0.0))
                    gz = float(getattr(raw_g, "gz", 0.0))
                except (TypeError, ValueError) as exc:
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 的重力分量必须为有限数值") from exc
                if not (math.isfinite(gx) and math.isfinite(gy) and math.isfinite(gz)):
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 的重力分量必须为有限数值")
                cur_stage_g = (gx, gy, gz)
                gravity_rows.append({
                    "stage": sid,
                    "gravity": [gx, gy, gz],
                    "magnitude": math.sqrt(gx * gx + gy * gy + gz * gz),
                })
            gmag = math.sqrt(sum(x * x for x in cur_stage_g))
            if gmag > 0.0:
                for eid in sorted(active):
                    if eid in auto_weighted_elems:
                        continue
                    auto_weighted_elems.add(eid)
                    kind = elem_kind_by_id.get(eid, "?")
                    if kind not in ("BEAM", "TRUSS", "CABLE"):
                        continue
                    e = elem_by_id_3d.get(eid)
                    if e is None:
                        continue
                    try:
                        et = etype_by_id_3d.get(int(getattr(e, "etype", 0) or 0))
                        mat = (mat_by_id_3d.get(int(getattr(et, "mat", 0) or 0))
                               if et is not None else None)
                        real = (real_by_id_3d.get(int(getattr(et, "real", 0) or 0))
                                if et is not None else None)
                        dens = float(getattr(mat, "dens", 0.0) or 0.0) if mat else 0.0
                        area = float(getattr(real, "A", 0.0) or 0.0) if real else 0.0
                        addmass = (float(getattr(real, "ADDMASS", 0.0) or 0.0)
                                   if real else 0.0)
                    except (TypeError, ValueError):
                        dens = area = addmass = 0.0
                    w_auto = (dens * area + addmass) * gmag
                    if kind == "BEAM7" and w_auto != 0.0:
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 的重力/自重暂不支持 BEAM7 单元 {eid}；"
                            "请改用 BEAM 或显式节点荷载")
                    if w_auto != 0.0:
                        auto_weight_elements.append(eid)
            sw_entries: list[dict[str, Any]] = []
            for wi, sw in enumerate(
                    list(getattr(st, "self_weights", []) or []), start=1):
                if not (hasattr(sw, "value") and hasattr(sw, "rule")
                        and hasattr(sw, "elems")):
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 第 {wi} 条自重格式非法（需 elems/rule/value）")
                try:
                    sw_value = float(getattr(sw, "value", 0.0))
                except (TypeError, ValueError) as exc:
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 第 {wi} 条自重 VALUE 必须为有限数值") from exc
                if not math.isfinite(sw_value):
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 第 {wi} 条自重 VALUE 必须为有限数值")
                sw_rule = str(getattr(sw, "rule", "RHO") or "RHO").strip().upper()
                if sw_rule not in ("RHO", "MASS"):
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 第 {wi} 条自重 RULE 仅支持 RHO/MASS")
                sw_elems_raw = getattr(sw, "elems", None)
                if sw_elems_raw is None:
                    sw_targets = sorted(active)
                    sw_norm_elems: list[int] | None = None
                    explicit_sw_all_count += 1
                else:
                    try:
                        clean_sw: list[int] = []
                        for raw_e in sw_elems_raw:
                            if isinstance(raw_e, bool):
                                raise ValueError
                            eid = int(raw_e)
                            if eid <= 0:
                                raise ValueError
                            clean_sw.append(eid)
                    except (TypeError, ValueError) as exc:
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 第 {wi} 条自重 elems 非法") from exc
                    if not clean_sw:
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 第 {wi} 条自重 elems 不能为空")
                    if len(set(clean_sw)) != len(clean_sw):
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 第 {wi} 条自重 elems 不能重复")
                    for eid in clean_sw:
                        if eid not in all_ids:
                            raise ActionCombination3DError(
                                f"施工阶段 {sid} 第 {wi} 条自重引用了不存在的单元 {eid}")
                        kind = elem_kind_by_id.get(eid, "?")
                        if kind not in ("BEAM", "TRUSS", "CABLE"):
                            raise ActionCombination3DError(
                                f"施工阶段 {sid} 第 {wi} 条自重仅支持 BEAM/TRUSS/CABLE；"
                                f"单元 {eid} 是 {kind}")
                        if eid not in active:
                            raise ActionCombination3DError(
                                f"施工阶段 {sid} 第 {wi} 条自重引用了本阶段未激活的单元 {eid}")
                    sw_norm_elems = sorted(clean_sw)
                    sw_targets = sw_norm_elems
                    explicit_sw_elem_entries += len(clean_sw)
                if gmag <= 0.0:
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 第 {wi} 条自重需要先在本阶段或更早阶段"
                        "给出非零阶段重力")
                for eid in sw_targets:
                    if elem_kind_by_id.get(eid, "?") == "BEAM7" and sw_value != 0.0:
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 第 {wi} 条自重暂不支持 BEAM7 单元 {eid}")
                    explicit_sw_targets.add(eid)
                explicit_sw_rule_count += 1
                sw_entries.append({
                    "elems": sw_norm_elems,
                    "rule": sw_rule,
                    "value": sw_value,
                })
            if sw_entries:
                self_weight_rows.append({
                    "stage": sid,
                    "weights": copy.deepcopy(sw_entries),
                })
            # 阶段均匀/逐单元温度（3D 线性阶段）：与本阶段已激活单元校核并写审计。
            raw_ut = getattr(st, "uniform_temperature", None)
            if raw_ut is not None:
                try:
                    ut_val = float(raw_ut)
                except (TypeError, ValueError) as exc:
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 的均匀温度 DT 必须为有限数值") from exc
                if not math.isfinite(ut_val):
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 的均匀温度 DT 必须为有限数值")
                if ut_val != 0.0:
                    for eid in sorted(active):
                        if elem_kind_by_id.get(eid, "?") == "BEAM7":
                            raise ActionCombination3DError(
                                f"施工阶段 {sid} 的均匀温度 *STAGE_TEMPERATURE "
                                f"暂不支持 BEAM7 单元 {eid}")
                stage_uniform_temp_rows.append({"stage": sid, "dt": ut_val})
            elem_temp_entries: list[dict[str, Any]] = []
            for ti, et in enumerate(
                    list(getattr(st, "element_temperatures", []) or []), start=1):
                if not all(hasattr(et, a) for a in ("elems", "kind", "dt")):
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 第 {ti} 条单元温度格式非法（需 elems/kind/dt）")
                try:
                    et_dt = float(getattr(et, "dt", 0.0))
                except (TypeError, ValueError) as exc:
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 第 {ti} 条单元温度 DT 必须为有限数值") from exc
                if not math.isfinite(et_dt):
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 第 {ti} 条单元温度 DT 必须为有限数值")
                et_kind = str(getattr(et, "kind", "") or "").strip().upper()
                if et_kind not in ("UNIFORM", "GRADIENT"):
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 第 {ti} 条单元温度 KIND 仅支持 UNIFORM/GRADIENT")
                try:
                    clean_et: list[int] = []
                    for raw_e in getattr(et, "elems", []) or []:
                        if isinstance(raw_e, bool):
                            raise ValueError
                        eid = int(raw_e)
                        if eid <= 0:
                            raise ValueError
                        clean_et.append(eid)
                except (TypeError, ValueError) as exc:
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 第 {ti} 条单元温度 elems 非法") from exc
                if not clean_et:
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 第 {ti} 条单元温度 elems 不能为空")
                if len(set(clean_et)) != len(clean_et):
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 第 {ti} 条单元温度 elems 不能重复")
                for eid in clean_et:
                    if eid not in all_ids:
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 第 {ti} 条单元温度引用了不存在的单元 {eid}")
                    kind = elem_kind_by_id.get(eid, "?")
                    if kind not in ("BEAM", "TRUSS", "CABLE"):
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 第 {ti} 条单元温度仅支持 BEAM/TRUSS/CABLE；"
                            f"单元 {eid} 是 {kind}")
                    if et_kind == "GRADIENT" and kind != "BEAM":
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 第 {ti} 条单元温度 GRADIENT 只支持 BEAM；"
                            f"单元 {eid} 是 {kind}")
                    if eid not in active:
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 第 {ti} 条单元温度引用了本阶段未激活的单元 {eid}")
                elem_temp_entries.append({
                    "elems": sorted(clean_et), "kind": et_kind, "dt": et_dt})
            if elem_temp_entries:
                stage_elem_temp_rows.append({
                    "stage": sid,
                    "loads": copy.deepcopy(elem_temp_entries),
                })
            if getattr(st, "tensions", None) or getattr(st, "unstrained", None):
                raise ActionCombination3DError(
                    "施工阶段基准不支持索张拉/下料长度（tensions/unstrained）")
            if getattr(st, "ce_constants", None):
                raise ActionCombination3DError(
                    "施工阶段基准不支持阶段 CE 常量覆盖（ce_constants）")
            rem_raw = list(getattr(st, "removed_boundaries", []) or [])
            add_raw = list(getattr(st, "added_boundaries", []) or [])
            if rem_raw or add_raw:
                removed_pairs: set[tuple[int, int]] = set()
                for bi, b in enumerate(rem_raw, start=1):
                    node = int(getattr(b, "node", 0) or 0)
                    if node not in node_ids:
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 第 {bi} 条解除约束引用了不存在的节点 {node}")
                    for dof in _boundary_dofs_3d(
                            getattr(b, "dofs", (0, 0)),
                            f"施工阶段 {sid} 第 {bi} 条解除约束"):
                        pair = (node, dof)
                        if pair in removed_pairs:
                            raise ActionCombination3DError(
                                f"施工阶段 {sid} 重复解除约束 N{node}/DOF{dof}")
                        if pair not in base_boundary_dofs:
                            raise ActionCombination3DError(
                                f"施工阶段 {sid} 解除约束 N{node}/DOF{dof} 不存在于基础 "
                                "*BOUNDARY；阶段新增支座只在本阶段有效，临时支墩应写入"
                                "基础 boundaries 后再在落架阶段用 removed_boundaries 解除")
                        removed_pairs.add(pair)
                added_pairs: set[tuple[int, int]] = set()
                added_entries: list[dict[str, Any]] = []
                for bi, b in enumerate(add_raw, start=1):
                    node = int(getattr(b, "node", 0) or 0)
                    if node not in node_ids:
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 第 {bi} 条新增约束引用了不存在的节点 {node}")
                    try:
                        val = float(getattr(b, "value", 0.0) or 0.0)
                    except (TypeError, ValueError) as exc:
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 第 {bi} 条新增约束的 VALUE 必须为有限数值"
                        ) from exc
                    if not math.isfinite(val):
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 第 {bi} 条新增约束的 VALUE 必须为有限数值")
                    for dof in _boundary_dofs_3d(
                            getattr(b, "dofs", (0, 0)),
                            f"施工阶段 {sid} 第 {bi} 条新增约束"):
                        pair = (node, dof)
                        if pair in added_pairs:
                            raise ActionCombination3DError(
                                f"施工阶段 {sid} 重复新增约束 N{node}/DOF{dof}")
                        if pair in base_boundary_dofs and pair not in removed_pairs:
                            raise ActionCombination3DError(
                                f"施工阶段 {sid} 新增约束 N{node}/DOF{dof} 已存在于基础 "
                                "*BOUNDARY；如需替换请在同一阶段用 removed_boundaries 解除")
                        added_pairs.add(pair)
                        added_entries.append(
                            {"node": node, "dof": dof, "value": val})
                added_entries.sort(key=lambda x: (x["node"], x["dof"]))
                boundary_by_stage[sid] = (removed_pairs, added_entries)
                boundary_rows.append({
                    "stage": sid,
                    "removed": [[n, d] for n, d in sorted(removed_pairs)],
                    "added": copy.deepcopy(added_entries),
                })
            # 阶段卸荷（*STAGE_UNLOAD）：节点/自由度卸累计节点荷载，ELEM 卸累计
            # 阶段单元分布荷载；随后再计入本阶段 *STAGE_LOAD / *STAGE_ELEMENT_LOAD。
            unload_pairs: set[tuple[int, int]] = set()
            unload_elems_seen: set[int] = set()
            unload_entries: list[dict[str, Any]] = []
            node_unload_entries: list[tuple[int, int]] = []
            cleared: list[dict[str, Any]] = []
            for ui, u in enumerate(getattr(st, "unloads", []) or [], start=1):
                elems_raw = list(getattr(u, "elems", []) or [])
                if elems_raw:
                    if (getattr(u, "node", None) is not None
                            or getattr(u, "dofs", None) is not None):
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 第 {ui} 条卸荷的 elems 与 node/dofs 只能取一")
                    clean_elems: list[int] = []
                    for raw_e in elems_raw:
                        if isinstance(raw_e, bool):
                            raise ActionCombination3DError(
                                f"施工阶段 {sid} 第 {ui} 条卸荷的单元号不能是布尔值")
                        try:
                            eid = int(raw_e)
                        except (TypeError, ValueError) as exc:
                            raise ActionCombination3DError(
                                f"施工阶段 {sid} 第 {ui} 条卸荷的单元号非法：{raw_e!r}") from exc
                        if eid <= 0 or eid not in all_ids:
                            raise ActionCombination3DError(
                                f"施工阶段 {sid} 第 {ui} 条卸荷引用了不存在的单元 {eid}")
                        if eid not in active:
                            raise ActionCombination3DError(
                                f"施工阶段 {sid} 第 {ui} 条卸荷引用了本阶段未激活的单元 {eid}")
                        if eid in unload_elems_seen:
                            raise ActionCombination3DError(
                                f"施工阶段 {sid} 重复卸荷单元 {eid}")
                        unload_elems_seen.add(eid)
                        clean_elems.append(eid)
                    clean_elems.sort()
                    unload_entries.append({"elems": clean_elems})
                    had = [eid for eid in clean_elems
                           if stage_cum_elem_loads.get(eid)]
                    if had:
                        load_count = sum(
                            len(stage_cum_elem_loads[eid]) for eid in had)
                        for eid in had:
                            stage_cum_elem_loads.pop(eid, None)
                        cleared.append({"elems": had,
                                        "load_count": load_count})
                else:
                    node = int(getattr(u, "node", 0) or 0)
                    if node not in node_ids:
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 第 {ui} 条卸荷引用了不存在的节点 {node}")
                    max_dof = 7 if node in beam7_nodes else 6
                    for dof in _boundary_dofs_3d(
                            getattr(u, "dofs", (0, 0)),
                            f"施工阶段 {sid} 第 {ui} 条卸荷"):
                        if dof > max_dof:
                            raise ActionCombination3DError(
                                f"施工阶段 {sid} 第 {ui} 条卸荷自由度超出节点 {node} 上限 {max_dof}")
                        pair = (node, dof)
                        if pair in unload_pairs:
                            raise ActionCombination3DError(
                                f"施工阶段 {sid} 重复卸荷 N{node}/DOF{dof}")
                        unload_pairs.add(pair)
                        node_unload_entries.append(pair)
            for node, dof in sorted(node_unload_entries):
                unload_entries.append({"node": node, "dof": dof})
                val = stage_cum_loads.pop((node, dof), 0.0)
                if val != 0.0:
                    cleared.append({"node": node, "dof": dof, "value": val})
            if unload_entries:
                stage_unload_rows.append({
                    "stage": sid,
                    "unloads": copy.deepcopy(unload_entries),
                    "cleared": copy.deepcopy(cleared),
                })
            node_load_entries: list[dict[str, Any]] = []
            for li, ld in enumerate(getattr(st, "loads", []) or [], start=1):
                try:
                    node = int(getattr(ld, "node", 0) or 0)
                    dof = int(getattr(ld, "dof", 0) or 0)
                    val = float(getattr(ld, "value", 0.0) or 0.0)
                except (TypeError, ValueError) as exc:
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 第 {li} 条节点荷载格式非法") from exc
                if node not in node_ids:
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 第 {li} 条节点荷载引用了不存在的节点 {node}")
                max_dof = 7 if node in beam7_nodes else 6
                if dof < 1 or dof > max_dof:
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 第 {li} 条节点荷载 DOF 应为 1~{max_dof}")
                if not math.isfinite(val):
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 第 {li} 条节点荷载 VALUE 必须为有限数值")
                stage_cum_loads[(node, dof)] = (
                    stage_cum_loads.get((node, dof), 0.0) + val)
                node_load_entries.append(
                    {"node": node, "dof": dof, "value": val})
            if node_load_entries:
                stage_load_rows.append({
                    "stage": sid,
                    "loads": copy.deepcopy(node_load_entries),
                })
            # 阶段单元分布荷载：校验存在/类型/方向/本阶段激活后计入累计。
            load_entries: list[dict[str, Any]] = []
            for li, el in enumerate(getattr(st, "elem_loads", []) or [], start=1):
                try:
                    elems = [int(x) for x in (getattr(el, "elems", []) or [])]
                    q1 = float(getattr(el, "q1", 0.0) or 0.0)
                    q2 = float(getattr(el, "q2", 0.0) or 0.0)
                except (TypeError, ValueError) as exc:
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 第 {li} 条单元分布荷载格式非法") from exc
                if not elems:
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 第 {li} 条单元分布荷载 elems 不能为空")
                if not math.isfinite(q1) or not math.isfinite(q2):
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 第 {li} 条单元分布荷载 Q1/Q2 必须为有限数值")
                dir_ = str(getattr(el, "dir", "GZ") or "GZ").strip().upper()
                if dir_ not in ("GX", "GY", "GZ", "LX", "LY", "LZ"):
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 第 {li} 条单元分布荷载方向非法：{dir_!r}")
                clean_e: list[int] = []
                for eid in elems:
                    if eid not in all_ids:
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 第 {li} 条单元分布荷载引用了不存在的单元 {eid}")
                    if eid not in active:
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 第 {li} 条单元分布荷载引用了本阶段未激活的单元 {eid}")
                    kind = elem_kind_by_id.get(eid, "?")
                    if kind not in ("BEAM", "TRUSS", "CABLE"):
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 第 {li} 条单元分布荷载仅支持 BEAM/TRUSS/CABLE；"
                            f"单元 {eid} 是 {kind}")
                    stage_cum_elem_loads.setdefault(eid, []).append((dir_, q1, q2))
                    clean_e.append(eid)
                load_entries.append({"elems": sorted(clean_e), "dir": dir_,
                                     "q1": q1, "q2": q2})
            if load_entries:
                stage_elem_load_rows.append({
                    "stage": sid,
                    "loads": copy.deepcopy(load_entries),
                })
            try:
                stage_dphi = float(getattr(st, "creep_dphi", 0.0) or 0.0)
            except (TypeError, ValueError) as exc:
                raise ActionCombination3DError(
                    f"施工阶段 {sid} 的 DPHI 必须为有限数值") from exc
            if not math.isfinite(stage_dphi) or stage_dphi < 0.0:
                raise ActionCombination3DError(
                    f"施工阶段 {sid} 的 DPHI 必须为非负有限数值")
            try:
                stage_time = float(getattr(st, "time", 0.0) or 0.0)
            except (TypeError, ValueError) as exc:
                raise ActionCombination3DError(
                    f"施工阶段 {sid} 的 TIME 必须为有限数值") from exc
            if not math.isfinite(stage_time) or stage_time < 0.0:
                raise ActionCombination3DError(
                    f"施工阶段 {sid} 的 TIME 必须为非负有限数值")
            if age_curve:
                if stage_time <= 0.0:
                    raise ActionCombination3DError(
                        "3D 模型配置了徐变/收缩龄期曲线，要求所有施工阶段 "
                        f"TIME>0（阶段 {sid} TIME={stage_time:g}）")
                if prev_time is not None and stage_time < prev_time - 1e-12:
                    raise ActionCombination3DError(
                        "3D 徐变/收缩龄期 TIME 不能倒退："
                        f"阶段 {sid} TIME={stage_time:g} < {prev_time:g}")
                if stage_dphi != 0.0:
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 同时给了 TIME 和 DPHI；"
                        "写了 TIME 走模型龄期曲线，二者只能取一")
                prev_time = stage_time
                stage_times.append(stage_time)
            elif stage_evolve_used:
                if stage_time <= 0.0:
                    raise ActionCombination3DError(
                        f"STAGEEVOL=1 阶段基准要求施工阶段 {sid} 的 TIME>0")
                if prev_time is not None and stage_time < prev_time - 1e-12:
                    raise ActionCombination3DError(
                        f"STAGEEVOL=1 阶段基准的施工阶段 TIME 不能倒退："
                        f"阶段 {sid} TIME={stage_time:g} < {prev_time:g}")
                prev_time = stage_time
                stage_times.append(stage_time)
            elif stage_time > 0.0:
                raise ActionCombination3DError(
                    "3D 非 STAGEEVOL 阶段不消费 TIME；"
                    "请配置模型龄期曲线（creep_phi0 或 JTG creep_rh/creep_fcm "
                    "加理论厚度），或改用阶段 DPHI / 启用 STAGEEVOL")
            raw_temp = getattr(st, "temp_profiles", None)
            if raw_temp:
                if not isinstance(raw_temp, (list, tuple)):
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 的 temp_profiles 必须是列表")
                active_beams = active & beam_ids
                for ti, tp in enumerate(raw_temp, start=1):
                    stage_temp_rows.append(
                        _stage_temp_profile_row_3d(sid, ti, tp, active_beams))

            # 阶段束生命周期：与 ModelSpec3D 校验同口径；允许进入阶段最终
            # 累计 G，但必须引用更早阶段且状态转换合法。
            off_raw = list(getattr(st, "prestress_release", []) or [])
            on_raw = list(getattr(st, "prestress_reactivate", []) or [])
            valid: dict[str, list[tuple[int, int]]] = {
                "PRESTRESS_OFF": [], "PRESTRESS_ON": []}
            for kw, raw_refs in (("PRESTRESS_OFF", off_raw),
                                 ("PRESTRESS_ON", on_raw)):
                seen_refs: set[tuple[int, int]] = set()
                for pair in raw_refs:
                    if len(pair) != 2:
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 的 {kw} 需要 [张拉阶段, 束号]")
                    ts, tid = int(pair[0]), int(pair[1])
                    ref = (ts, tid)
                    if ts <= 0 or tid <= 0:
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 的 {kw} 阶段号与束号必须为正整数")
                    if ref in seen_refs:
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 的 {kw} 重复引用阶段束 {ts}:{tid}")
                    seen_refs.add(ref)
                    if ts >= sid or ts not in stage_by_id:
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 的 {kw} 只能引用更早阶段的束：{ts}:{tid}")
                    prev_ps = list(getattr(stage_by_id[ts], "prestress", []) or [])
                    if not (1 <= tid <= len(prev_ps)):
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 的 {kw} 引用了不存在的阶段束 {ts}:{tid}")
                    missing = sorted(
                        int(eid) for eid in getattr(prev_ps[tid - 1], "elems", []) or []
                        if int(eid) not in active)
                    if missing:
                        raise ActionCombination3DError(
                            f"施工阶段 {sid} 的 {kw} 引用的阶段束 {ts}:{tid} "
                            f"含本阶段未激活单元 {missing[:8]}")
                    valid[kw].append(ref)
            overlap = sorted(set(valid["PRESTRESS_OFF"]) & set(valid["PRESTRESS_ON"]))
            if overlap:
                ts, tid = overlap[0]
                raise ActionCombination3DError(
                    f"施工阶段 {sid} 不能在同一阶段同时放张和重新激活阶段束 {ts}:{tid}")
            for ref in valid["PRESTRESS_OFF"]:
                if ref in tendon_active and not tendon_active[ref]:
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 放张的阶段束 {ref[0]}:{ref[1]} 已处于放张状态")
                tendon_active[ref] = False
            for ref in valid["PRESTRESS_ON"]:
                if ref in tendon_active and tendon_active[ref]:
                    raise ActionCombination3DError(
                        f"施工阶段 {sid} 重新激活的阶段束 {ref[0]}:{ref[1]} 尚未放张")
                tendon_active[ref] = True
            for j in range(1, len(list(getattr(st, "prestress", []) or [])) + 1):
                tendon_active[(sid, j)] = True
            if off_raw or on_raw:
                lifecycle_rows.append({
                    "stage": sid,
                    "release": [[a, b] for a, b in sorted(valid["PRESTRESS_OFF"])],
                    "reactivate": [[a, b] for a, b in sorted(valid["PRESTRESS_ON"])],
                })
        missing = sorted(all_ids - active)
        if missing:
            raise ActionCombination3DError(
                "施工阶段基准的最终阶段必须激活全部单元；"
                f"当前未激活 {missing[:8]}{'…' if len(missing) > 8 else ''}")
        base_info = {
            "staged": True, "stage_count": len(stages),
            "stage_ids": [int(st.id) for st in stages],
            "stage_prestress_lifecycle": lifecycle_rows,
        }
        if stage_evolve_used:
            base_info["stage_prestress_evolve"] = True
            base_info["stage_times"] = stage_times
        time_info = _time_effect_info_3d(spec, stages)
        if time_info.get("enabled"):
            base_info["base_time_effects"] = time_info
        temp_info = _temperature_effect_info_3d(stage_temp_rows)
        if temp_info.get("enabled"):
            base_info["base_temperature_effects"] = temp_info
        if boundary_rows:
            final_stage = stages[-1]
            final_sid = int(getattr(final_stage, "id", 0) or 0)
            final_removed, final_added = boundary_by_stage.get(
                final_sid, (set(), []))
            final_added_pairs = {(int(x["node"]), int(x["dof"]))
                                 for x in final_added}
            final_dofs = (base_boundary_dofs - final_removed) | final_added_pairs
            base_info["base_stage_boundary_changes"] = {
                "enabled": True,
                "stage_count": len(boundary_rows),
                "stage_ids": [int(r["stage"]) for r in boundary_rows],
                "changes": copy.deepcopy(boundary_rows),
                "final_stage": final_sid,
                "final_removed": [[n, d] for n, d in sorted(final_removed)],
                "final_added": copy.deepcopy(final_added),
                "base_boundary_dof_count": len(base_boundary_dofs),
                "final_boundary_dof_count": len(final_dofs),
            }
        if stage_unload_rows:
            base_info["base_stage_unloads"] = {
                "enabled": True,
                "stage_count": len(stage_unload_rows),
                "stage_ids": [int(r["stage"]) for r in stage_unload_rows],
                "changes": copy.deepcopy(stage_unload_rows),
                "total_unloaded_dofs": sum(
                    1 for r in stage_unload_rows for item in r["unloads"]
                    if "dof" in item),
                "total_unloaded_elems": sum(
                    len(item.get("elems") or []) for r in stage_unload_rows
                    for item in r["unloads"] if "elems" in item),
                "total_cleared_loads": sum(
                    1 for r in stage_unload_rows for c in r["cleared"]
                    if "value" in c),
                "total_cleared_elem_loads": sum(
                    int(c.get("load_count", 0)) for r in stage_unload_rows
                    for c in r["cleared"] if "load_count" in c),
                "final_nodal_load_dof_count": sum(
                    1 for v in stage_cum_loads.values() if v != 0.0),
                "final_elem_load_count": sum(
                    len(v) for v in stage_cum_elem_loads.values()),
            }
        if stage_load_rows:
            base_info["base_stage_loads"] = {
                "enabled": True,
                "stage_count": len(stage_load_rows),
                "stage_ids": [int(r["stage"]) for r in stage_load_rows],
                "changes": copy.deepcopy(stage_load_rows),
                "load_entry_count": sum(
                    len(r["loads"]) for r in stage_load_rows),
                "final_nodal_load_dof_count": sum(
                    1 for v in stage_cum_loads.values() if v != 0.0),
            }
        if stage_elem_load_rows:
            base_info["base_stage_elem_loads"] = {
                "enabled": True,
                "stage_count": len(stage_elem_load_rows),
                "stage_ids": [int(r["stage"]) for r in stage_elem_load_rows],
                "changes": copy.deepcopy(stage_elem_load_rows),
                "load_entry_count": sum(
                    len(r["loads"]) for r in stage_elem_load_rows),
                "element_load_count": sum(
                    len(load.get("elems") or []) for r in stage_elem_load_rows
                    for load in r["loads"]),
                "final_element_load_count": sum(
                    len(v) for v in stage_cum_elem_loads.values()),
            }
        if gravity_rows:
            base_info["base_stage_gravity"] = {
                "enabled": True,
                "stage_count": len(gravity_rows),
                "stage_ids": [int(r["stage"]) for r in gravity_rows],
                "changes": copy.deepcopy(gravity_rows),
                "auto_weight_element_count": len(auto_weight_elements),
                "auto_weight_elements": sorted(set(auto_weight_elements)),
            }
        if self_weight_rows:
            base_info["base_stage_self_weights"] = {
                "enabled": True,
                "stage_count": len(self_weight_rows),
                "stage_ids": [int(r["stage"]) for r in self_weight_rows],
                "changes": copy.deepcopy(self_weight_rows),
                "rule_count": int(explicit_sw_rule_count),
                "all_rule_count": int(explicit_sw_all_count),
                "element_rule_count": int(
                    explicit_sw_rule_count - explicit_sw_all_count),
                "explicit_element_count": int(explicit_sw_elem_entries),
                "targeted_element_count": len(explicit_sw_targets),
                "targeted_elements": sorted(explicit_sw_targets),
            }
        if stage_uniform_temp_rows or stage_elem_temp_rows:
            temp_stage_ids = sorted(
                {int(r["stage"]) for r in stage_uniform_temp_rows}
                | {int(r["stage"]) for r in stage_elem_temp_rows})
            base_info["base_stage_temperatures"] = {
                "enabled": True,
                "stage_count": len(temp_stage_ids),
                "stage_ids": temp_stage_ids,
                "uniform_changes": copy.deepcopy(stage_uniform_temp_rows),
                "element_changes": copy.deepcopy(stage_elem_temp_rows),
                "uniform_entry_count": len(stage_uniform_temp_rows),
                "element_entry_count": sum(
                    len(r["loads"]) for r in stage_elem_temp_rows),
                "element_reference_count": sum(
                    len(load.get("elems") or []) for r in stage_elem_temp_rows
                    for load in r["loads"]),
            }
    if getattr(spec, "cable_bridge", None) is not None:
        raise ActionCombination3DError("3D 命名作用编排不支持索承体系 cable_bridge")
    if getattr(spec, "tendons", None) and not staged:
        raise ActionCombination3DError(
            "3D 命名作用编排不消费单阶段 Python-only 钢束对象 tendons；"
            "阶段等效预张拉请写成 Stage3D.prestress")
    if getattr(spec, "plate_cases", None):
        raise ActionCombination3DError("3D 命名作用编排不支持板壳专项 plate_cases")
    if not staged:
        if any(float(getattr(spec, k, 0.0) or 0.0) != 0.0
               for k in ("creep_phi", "creep_phi0", "creep_rh",
                         "creep_h", "creep_fcm", "shrinkage_ts",
                         "shrinkage_ecs")) or getattr(
                             spec, "k0_creep_couple", False):
            raise ActionCombination3DError(
                "3D 单阶段命名作用编排不支持徐变/收缩/K0 耦合；"
                "请使用多阶段施工阶段基准")
    else:
        if getattr(spec, "k0_creep_couple", False):
            raise ActionCombination3DError(
                "3D 命名作用编排不支持 K0 徐变耦合（K0Y/K0Z 无应力曲率已拒绝）")
        for key in ("creep_phi", "creep_chi", "shrinkage_ecs"):
            try:
                val = float(getattr(spec, key, 0.0) or 0.0)
            except (TypeError, ValueError) as exc:
                raise ActionCombination3DError(
                    f"3D 施工阶段基准的 {key} 必须为有限数值") from exc
            if not math.isfinite(val) or (key != "shrinkage_ecs" and val < 0.0):
                raise ActionCombination3DError(
                    f"3D 施工阶段基准的 {key} 必须为非负有限数值"
                    if key != "shrinkage_ecs" else
                    "3D 施工阶段基准的 shrinkage_ecs 必须为有限数值")

    bad = sorted({kind for e in getattr(spec, "elements", []) or []
                  for kind in [kinds.get(int(e.etype), "?")]
                  if kind != "BEAM"})
    if bad:
        raise ActionCombination3DError(
            "3D 命名作用编排当前仅支持固定线性 BEAM 单元；检测到 " + "/".join(bad))
    if not all_ids:
        raise ActionCombination3DError("3D 模型没有 BEAM 单元")
    if any(float(getattr(e, "k0y", 0.0) or 0.0) != 0.0
           or float(getattr(e, "k0z", 0.0) or 0.0) != 0.0
           for e in getattr(spec, "elements", []) or []):
        raise ActionCombination3DError(
            "3D 命名作用编排不支持 K0Y/K0Z 无应力曲率；请使用无初始曲率的固定线性模型")

    if getattr(spec, "elem_loads", None) or getattr(spec, "self_weights", None) \
            or any(float(v or 0.0) != 0.0 for v in getattr(spec, "gravity", ()) or ()):
        raise ActionCombination3DError(
            "3D 阶段求解不消费顶层 *ELEMENT_LOAD / *GRAVITY / *SELF_WEIGHT；"
            "请把分布荷载折算成阶段 NodalLoad3D，阶段重力/自重写入 "
            "Stage3D.gravity / Stage3D.self_weights 后再进入命名作用组合")

    if (getattr(spec, "uniform_temperature", None) not in (None, 0.0)
            or getattr(spec, "element_temperatures", None)
            or getattr(spec, "temp_profiles", None)):
        raise ActionCombination3DError(
            "3D 基准模型顶层含温度荷载；阶段温度梯度请写入 Stage3D.temp_profiles，"
            "运营温度作用请放入 TemperatureAction3D，避免与永久基准重复计入")
    for b in getattr(spec, "boundaries", []) or []:
        if float(getattr(b, "value", 0.0) or 0.0) != 0.0:
            raise ActionCombination3DError(
                "基准模型已有非零支座位移；请把支座沉降放入 SettlementAction3D，"
                "以保证每个可变作用由零基准相对求解")
    base_info["release_condensation"] = _release_condensation_info_3d(spec)
    return base_info


def _completion_base_3d(spec: Any) -> Any:
    """为施工阶段基准构造成桥线性增量模型：单阶段全激活、零永久/时变/阶段温度。

    若最终阶段有支座增减，基础约束按 3D 内核阶段局部语义替换为最终阶段约束
    集合并将约束值归零；前序阶段临时支座不会带入成桥增量模型。
    """
    from model_spec_3d import Stage3D

    all_ids = sorted(int(e.id) for e in getattr(spec, "elements", []) or [])
    base = copy.deepcopy(spec)
    stages = list(getattr(spec, "stages", []) or [])
    if stages:
        last = stages[-1]
        if (getattr(last, "removed_boundaries", None)
                or getattr(last, "added_boundaries", None)):
            base.boundaries = _final_boundaries_3d(spec)
    base.stages = [Stage3D(id=1, activate=all_ids)]
    base.loads = []
    base.elem_loads = []
    base.self_weights = []
    base.gravity = (0.0, 0.0, 0.0)
    base.uniform_temperature = None
    base.element_temperatures = []
    base.temp_profiles = []
    base.creep_phi = 0.0
    base.creep_chi = 0.8
    base.creep_phi0 = 0.0
    base.creep_t0 = 7.0
    base.creep_beta_h = 700.0
    base.creep_power = 0.3
    base.creep_rh = 0.0
    base.creep_h = 0.0
    base.creep_fcm = 0.0
    base.shrinkage_ts = 0.0
    base.shrinkage_ecs = 0.0
    base.k0_creep_couple = False
    base.k0_creep_t = 0.0
    base.prestress_losses = {}
    base.influences = []
    base.lane_surface = None
    base.surface_vehicle_cases = []
    base.tendons = []
    base.plate_cases = []
    return _clean_base(base)


def _zero_beam_result_3d(sections: Sequence[tuple[int, str]]) -> dict[str, Any]:
    return {"final_beam": {
        sec: {"N": 0.0, "Vy": 0.0, "Vz": 0.0, "T": 0.0, "My": 0.0, "Mz": 0.0}
        for sec in sections}}


def _clean_base(spec: Any) -> Any:
    """只保留单阶段永久作用；清空活载、温度等可变输入。"""
    base = copy.deepcopy(spec)
    base.lanes = []
    base.influences = []
    base.lane_surface = None
    base.loads = []
    base.temp_profiles = []
    base.uniform_temperature = None
    base.element_temperatures = []
    for st in base.stages:
        st.temp_profiles = []
    return base


def _solve_variant(spec: Any, out_dir: Path, stem: str, timeout: float) -> Any:
    from fem_eigen_3d import solve_3d
    return solve_3d(spec, out_dir=out_dir, dat_name=f"{stem}.dat", timeout=timeout)


def _delta_from_base(base_res: Any, variant_res: Any,
                     section: tuple[int, str]) -> dict[str, float]:
    base_beam = base_res.get("final_beam", {})
    var_beam = variant_res.get("final_beam", {})
    if section not in base_beam or section not in var_beam:
        raise ActionCombination3DError(f"3D 作用求解结果缺少截面 {section}")
    a = base_beam[section]
    b = var_beam[section]
    try:
        return {c: float(b[c]) - float(a[c])
                for c in ("N", "Vy", "Vz", "T", "My", "Mz")}
    except (KeyError, TypeError, ValueError) as exc:
        raise ActionCombination3DError(
            f"截面 {section} 的成桥态梁端结果缺 N/Vy/Vz/T/My/Mz 六分量") from exc


def _apply_settlement_deltas(spec: Any,
                            boundary_values: Mapping[tuple[int, int], float]) -> None:
    """把支座沉降增量施加到现有 BOUNDARY，并拆开跨多个自由度共值的约束。

    ``*BOUNDARY`` 的区间写法会给同一区间内每个自由度写入同一个 ``value``。
    若原模型是 ``2-3`` 共用约束而只沉降竖向 dof=3，直接把 value 加到原行会
    连带产生横向强制位移。因此只有当整个区间得到同一增量时才保留区间行，
    否则按自由度拆成独立的单自由度 ``Boundary3D``（保留原 ``k``）。
    """
    if not boundary_values:
        raise ActionCombination3DError("沉降状态的 boundary_values 不能为空")
    from model_spec_3d import Boundary3D

    req: dict[tuple[int, int], float] = {}
    for raw_key, raw_delta in boundary_values.items():
        try:
            node, dof = raw_key
            node, dof = int(node), int(dof)
        except (TypeError, ValueError) as exc:
            raise ActionCombination3DError(
                f"沉降键 {raw_key!r} 必须为 (node, dof)") from exc
        if not (1 <= dof <= 6):
            raise ActionCombination3DError(f"沉降自由度 dof={dof} 越界（应为 1~6）")
        try:
            delta = float(raw_delta)
        except (TypeError, ValueError) as exc:
            raise ActionCombination3DError(f"沉降 ({node}, dof={dof}) 增量非数值") from exc
        if not math.isfinite(delta):
            raise ActionCombination3DError(f"沉降 ({node}, dof={dof}) 增量必须为有限数")
        if (node, dof) in req:
            raise ActionCombination3DError(f"沉降 ({node}, dof={dof}) 重复")
        req[(node, dof)] = delta

    node_ids = {int(n.id) for n in getattr(spec, "nodes", []) or []}
    old = list(getattr(spec, "boundaries", []) or [])
    for node, dof in req:
        if node not in node_ids:
            raise ActionCombination3DError(f"沉降引用了不存在的节点 {node}")
        hits = [b for b in old
                if int(b.node) == node and int(b.dofs[0]) <= dof <= int(b.dofs[1])]
        if len(hits) != 1:
            raise ActionCombination3DError(
                f"支座沉降 ({node}, dof={dof}) 必须唯一对应一条现有 *BOUNDARY，"
                f"当前命中 {len(hits)} 条")

    new_bounds: list[Any] = []
    for b in old:
        lo, hi = int(b.dofs[0]), int(b.dofs[1])
        rel = {dof: delta for (node, dof), delta in req.items()
               if node == int(b.node) and lo <= dof <= hi}
        if not rel:
            new_bounds.append(b)
            continue
        if len(rel) == (hi - lo + 1) and len(set(rel.values())) == 1:
            b.value = float(b.value or 0.0) + next(iter(rel.values()))
            new_bounds.append(b)
            continue
        for dof in range(lo, hi + 1):
            new_bounds.append(Boundary3D(
                node=b.node, dofs=(dof, dof),
                value=float(b.value or 0.0) + float(rel.get(dof, 0.0)),
                k=b.k))
    spec.boundaries = new_bounds


def _normalize_nodal_load(raw: Any) -> Any:
    from model_spec_3d import ElemLoad3D, NodalLoad3D

    if isinstance(raw, ElemLoad3D):
        raise ActionCombination3DError(
            "3D 阶段求解不支持 *ELEMENT_LOAD；请先把分布荷载折算成 NodalLoad3D")
    try:
        ld = raw if isinstance(raw, NodalLoad3D) else NodalLoad3D.model_validate(raw)
    except Exception as exc:  # noqa: BLE001 - 统一转成领域错误
        raise ActionCombination3DError(f"附加节点荷载格式非法：{exc}") from exc
    if not (1 <= int(ld.dof) <= 6):
        raise ActionCombination3DError(f"附加节点荷载 dof={ld.dof} 越界（应为 1~6）")
    if not math.isfinite(float(ld.value)):
        raise ActionCombination3DError(f"附加节点荷载 {ld.node}/{ld.dof} 非有限")
    return ld


def _add_nodal_loads(spec: Any, loads: Sequence[Any]) -> None:
    node_ids = {int(n.id) for n in getattr(spec, "nodes", []) or []}
    for raw in loads:
        ld = _normalize_nodal_load(raw)
        if int(ld.node) not in node_ids:
            raise ActionCombination3DError(f"附加节点荷载引用不存在节点 {ld.node}")
        spec.stages[0].loads.append(ld)


def _validate_permanent_components_3d(
    spec: Any,
    components: Sequence[PermanentLoadComponent3D],
    variable_keys: set[str],
) -> list[PermanentLoadComponent3D]:
    """求解前校验 3D 永久分量：键唯一、不与 G/可变作用冲突、节点荷载有效。"""
    if isinstance(components, (str, bytes)) or not isinstance(components, Sequence):
        raise ActionCombination3DError("permanent_components 必须是永久分量数组")
    node_ids = {int(n.id) for n in getattr(spec, "nodes", []) or []}
    out: list[PermanentLoadComponent3D] = []
    seen: set[str] = set()
    for i, comp in enumerate(components):
        if not isinstance(comp, PermanentLoadComponent3D):
            raise ActionCombination3DError(
                f"permanent_components[{i}] 必须是 PermanentLoadComponent3D")
        if not isinstance(comp.key, str) or not comp.key.strip():
            raise ActionCombination3DError(f"permanent_components[{i}] 的 key 不能为空")
        key = comp.key.strip()
        if key == "G":
            raise ActionCombination3DError("永久分量 key 不能使用基准保留名 G")
        if key in variable_keys:
            raise ActionCombination3DError(f"永久分量 {key} 与可变作用重名")
        if key in seen:
            raise ActionCombination3DError(f"永久分量 key 重复：{key}")
        seen.add(key)
        if not isinstance(comp.nodal_loads, Sequence) \
                or isinstance(comp.nodal_loads, (str, bytes)):
            raise ActionCombination3DError(
                f"永久分量 {key}.nodal_loads 必须是荷载数组")
        if not comp.nodal_loads:
            raise ActionCombination3DError(
                f"永久分量 {key} 至少需要一个 NodalLoad3D（阶段求解不消费单元荷载）")
        loads = []
        for j, raw in enumerate(comp.nodal_loads):
            try:
                ld = _normalize_nodal_load(raw)
            except ActionCombination3DError as exc:
                raise ActionCombination3DError(
                    f"永久分量 {key}.nodal_loads[{j}] 非法：{exc}") from exc
            if int(ld.node) not in node_ids:
                raise ActionCombination3DError(
                    f"永久分量 {key} 的节点荷载引用不存在节点 {ld.node}")
            loads.append(ld)
        out.append(PermanentLoadComponent3D(
            key=key, nodal_loads=tuple(loads),
            description=str(comp.description or "")))
    return out


def _action_category(action: VariableAction3D) -> str:
    return str(getattr(action, "category", "") or "").strip().lower()


def categories_from_actions(actions: Sequence[VariableAction3D]) -> dict[str, str]:
    """读取 3D 命名作用的 JTG 类别；拒绝保留名、重复 key 和未知类别。"""
    out: dict[str, str] = {}
    for a in actions:
        key = str(getattr(a, "key", "")).strip()
        if not key:
            raise ActionCombination3DError("作用 key 不能为空")
        if key == "G":
            raise ActionCombination3DError("可变作用 key 不能使用保留名 G")
        if key in out:
            raise ActionCombination3DError(f"作用 key 重复：{key}")
        cat = _action_category(a)
        if cat not in ACTION_CATEGORIES_3D:
            raise ActionCombination3DError(
                f"作用 {key} 的类别 {cat!r} 不受支持；可选："
                + "/".join(sorted(ACTION_CATEGORIES_3D)))
        out[key] = cat
    if not out:
        raise ActionCombination3DError("JTG 规则生成至少需要一个可变作用")
    return out


def _parse_rule_template_header(raw_template: Any) -> tuple[dict[str, Any], str]:
    if not isinstance(raw_template, Mapping):
        raise ActionCombination3DError("rule_template 必须是对象")
    tmpl = dict(raw_template)
    _exact_keys(
        tmpl, {"standard", "limit_state"},
        {"safety_class", "safety_factor", "leading_actions",
         "coefficient_overrides", "vehicle_impact_factor",
         "permanent_categories", "permanent_coefficients"}, "rule_template")
    if str(tmpl["standard"]).strip() != "JTG D60-2015":
        raise ActionCombination3DError(
            f"不支持的自动规则标准：{tmpl['standard']!r}（当前仅 JTG D60-2015）")
    limit_state = str(tmpl["limit_state"]).strip().lower()
    if limit_state not in ("basic", "frequent", "quasi", "all"):
        raise ActionCombination3DError(
            "rule_template.limit_state 只能是 basic/frequent/quasi/all")
    if "leading_actions" in tmpl and tmpl["leading_actions"] is not None \
            and not isinstance(tmpl["leading_actions"], list):
        raise ActionCombination3DError("rule_template.leading_actions 必须是数组或 null")
    if "coefficient_overrides" in tmpl \
            and tmpl["coefficient_overrides"] is not None \
            and not isinstance(tmpl["coefficient_overrides"], dict):
        raise ActionCombination3DError("rule_template.coefficient_overrides 必须是对象")
    for key in ("permanent_categories", "permanent_coefficients"):
        if key in tmpl and tmpl[key] is not None and not isinstance(tmpl[key], dict):
            raise ActionCombination3DError(f"rule_template.{key} 必须是对象")
    if limit_state in ("frequent", "quasi") \
            and tmpl.get("vehicle_impact_factor") is not None:
        raise ActionCombination3DError(
            "频遇/准永久组合必须不计冲击，不能设置 vehicle_impact_factor")
    if limit_state in ("frequent", "quasi") and any(
            tmpl.get(k) is not None
            for k in ("permanent_categories", "permanent_coefficients")):
        raise ActionCombination3DError(
            "频遇/准永久组合永久作用取标准值 1.0，不接受 "
            "permanent_categories/permanent_coefficients；如需覆盖请用显式 rules")
    return tmpl, limit_state


def _rules_from_template_3d(
    spec: Any,
    actions: Sequence[VariableAction3D],
    raw_template: Any,
    *,
    permanent_keys: Sequence[str] | None = None,
) -> list[CombinationRule]:
    """按 JTG D60-2015 模板生成 3D 显式规则，并核对 3D 活载冲击口径。"""
    from model_spec_3d import Lane3D

    tmpl, limit_state = _parse_rule_template_header(raw_template)

    categories = categories_from_actions(actions)
    live_vehicle = [a for a in actions
                    if isinstance(a, LiveLoadAction3D)
                    and _action_category(a) == "vehicle"]
    for a in live_vehicle:
        if str(a.impact_mode).strip().lower() not in LIVE_IMPACT_MODES:
            raise ActionCombination3DError(
                f"活载作用 {a.key} 的 impact_mode 只能是 include/exclude")

    need_sls = limit_state in ("frequent", "quasi", "all")
    if need_sls:
        bad_modes = [a.key for a in live_vehicle
                     if str(a.impact_mode).strip().lower() != "exclude"]
        if bad_modes:
            if limit_state == "all":
                raise ActionCombination3DError(
                    "limit_state='all' 需要同一套活载状态同时满足含冲击基本组合"
                    "与不计冲击频遇/准永久组合；请用 impact_mode='exclude' 并提供 "
                    "vehicle_impact_factor")
            raise ActionCombination3DError(
                "频遇/准永久组合要求活载 impact_mode='exclude'（汽车不计冲击），"
                f"当前作用 {bad_modes} 仍含冲击")

    if limit_state in ("basic", "all") and live_vehicle:
        modes = {str(a.impact_mode).strip().lower() for a in live_vehicle}
        if modes == {"include"}:
            if tmpl.get("vehicle_impact_factor") not in (None, 1, 1.0):
                raise ActionCombination3DError(
                    "活载 impact_mode='include' 已含冲击，不能再设置 "
                    "vehicle_impact_factor")
            basic_impact = 1.0
        elif modes == {"exclude"}:
            if tmpl.get("vehicle_impact_factor") is not None:
                try:
                    basic_impact = float(tmpl["vehicle_impact_factor"])
                except (TypeError, ValueError) as exc:
                    raise ActionCombination3DError(
                        "vehicle_impact_factor 必须为数值") from exc
                if not math.isfinite(basic_impact) or basic_impact <= 0.0:
                    raise ActionCombination3DError(
                        "vehicle_impact_factor 必须为正的有限数")
            else:
                factors: set[float] = set()
                auto_seen = False
                for a in live_vehicle:
                    raw_lanes = list(a.lanes) if a.lanes else list(spec.lanes)
                    if not raw_lanes:
                        raise ActionCombination3DError(
                            f"活载作用 {a.key} 没有可推断冲击系数的车道")
                    for raw in raw_lanes:
                        try:
                            lane = raw if isinstance(raw, Lane3D) else Lane3D.model_validate(raw)
                        except Exception as exc:  # noqa: BLE001
                            raise ActionCombination3DError(
                                f"活载作用 {a.key} 的车道定义非法") from exc
                        imp = float(lane.impact)
                        if not math.isfinite(imp) or imp <= 0.0:
                            raise ActionCombination3DError(
                                f"活载作用 {a.key} 的车道冲击系数非法")
                        if abs(imp - 1.0) <= 1e-12:
                            auto_seen = True
                            factors = set()
                            break
                        factors.add(round(imp, 12))
                    if auto_seen:
                        break
                basic_impact = (next(iter(factors))
                                if not auto_seen and len(factors) == 1 else None)
            if basic_impact is None:
                raise ActionCombination3DError(
                    "基本组合使用 impact_mode='exclude' 活载时必须给 "
                    "rule_template.vehicle_impact_factor"
                    "（自动冲击系数须由内核计算后显式传入）")
        else:
            raise ActionCombination3DError(
                "同一工程中多个活载 vehicle 作用的 impact_mode 不一致，无法生成自动规则")
    else:
        basic_impact = 1.0

    generated: list[CombinationRule] = []
    if limit_state in ("basic", "all"):
        generated.extend(jtg_d60_2015_basic_rules(
            categories,
            safety_class=str(tmpl.get("safety_class", "II")),
            safety_factor=tmpl.get("safety_factor"),
            leading_actions=tmpl.get("leading_actions"),
            coefficient_overrides=tmpl.get("coefficient_overrides"),
            vehicle_impact_factor=basic_impact,
            permanent_actions=permanent_keys,
            permanent_categories=tmpl.get("permanent_categories"),
            permanent_coefficients=tmpl.get("permanent_coefficients")).rules)
    if limit_state in ("frequent", "all"):
        generated.extend(jtg_d60_2015_frequent_rules(
            categories, coefficient_overrides=tmpl.get("coefficient_overrides")).rules)
    if limit_state in ("quasi", "all"):
        generated.extend(jtg_d60_2015_quasi_rules(
            categories, coefficient_overrides=tmpl.get("coefficient_overrides")).rules)
    _validate_rule_action_keys(
        generated, set(categories),
        permanent_keys=None if permanent_keys is None else set(permanent_keys))
    return generated


def _rules_from_template_response_3d(
    actions: Sequence[VariableAction3D],
    raw_template: Any,
    *,
    permanent_keys: Sequence[str] | None = None,
) -> list[CombinationRule]:
    """为 3D 车辆目标响应组合按 JTG D60-2015 模板生成显式规则。"""
    tmpl, limit_state = _parse_rule_template_header(raw_template)
    categories = categories_from_actions(actions)
    scan_actions = [a for a in actions if isinstance(a, VehicleScanAction3D)]
    if not scan_actions:
        raise ActionCombination3DError(
            "车辆目标响应规则模板至少需要一个 VehicleScanAction3D")
    bad_cat = [str(a.key) for a in scan_actions
               if _action_category(a) != "vehicle"]
    if bad_cat:
        raise ActionCombination3DError(
            "VehicleScanAction3D 的 category 必须为 vehicle：" + str(bad_cat))
    for a in scan_actions:
        if str(a.impact_mode).strip().lower() not in LIVE_IMPACT_MODES:
            raise ActionCombination3DError(
                f"车辆作用 {a.key} 的 impact_mode 只能是 include/exclude")

    need_sls = limit_state in ("frequent", "quasi", "all")
    if need_sls:
        bad_modes = [a.key for a in scan_actions
                     if str(a.impact_mode).strip().lower() != "exclude"]
        if bad_modes:
            if limit_state == "all":
                raise ActionCombination3DError(
                    "limit_state='all' 需要同一套车辆状态同时满足含冲击基本组合"
                    "与不计冲击频遇/准永久组合；请用 impact_mode='exclude' 并提供 "
                    "vehicle_impact_factor")
            raise ActionCombination3DError(
                "频遇/准永久组合要求车辆 impact_mode='exclude'（汽车不计冲击），"
                f"当前作用 {bad_modes} 仍含冲击")

    if limit_state in ("basic", "all"):
        modes = {str(a.impact_mode).strip().lower() for a in scan_actions}
        if modes == {"include"}:
            if tmpl.get("vehicle_impact_factor") not in (None, 1, 1.0):
                raise ActionCombination3DError(
                    "车辆 impact_mode='include' 已含冲击，不能再设置 "
                    "vehicle_impact_factor")
            basic_impact = 1.0
        elif modes == {"exclude"}:
            raw = tmpl.get("vehicle_impact_factor")
            if raw is None:
                raise ActionCombination3DError(
                    "基本组合使用 impact_mode='exclude' 车辆状态时必须给 "
                    "rule_template.vehicle_impact_factor（预计算 state_scan "
                    "不含自动车道冲击系数推算）")
            try:
                basic_impact = float(raw)
            except (TypeError, ValueError) as exc:
                raise ActionCombination3DError(
                    "vehicle_impact_factor 必须为数值") from exc
            if not math.isfinite(basic_impact) or basic_impact <= 0.0:
                raise ActionCombination3DError(
                    "vehicle_impact_factor 必须为正的有限数")
        else:
            raise ActionCombination3DError(
                "同一工程中多个车辆作用的 impact_mode 不一致，无法生成自动规则")
    else:
        basic_impact = 1.0

    generated: list[CombinationRule] = []
    if limit_state in ("basic", "all"):
        generated.extend(jtg_d60_2015_basic_rules(
            categories,
            safety_class=str(tmpl.get("safety_class", "II")),
            safety_factor=tmpl.get("safety_factor"),
            leading_actions=tmpl.get("leading_actions"),
            coefficient_overrides=tmpl.get("coefficient_overrides"),
            vehicle_impact_factor=basic_impact,
            permanent_actions=permanent_keys,
            permanent_categories=tmpl.get("permanent_categories"),
            permanent_coefficients=tmpl.get("permanent_coefficients")).rules)
    if limit_state in ("frequent", "all"):
        generated.extend(jtg_d60_2015_frequent_rules(
            categories,
            coefficient_overrides=tmpl.get("coefficient_overrides")).rules)
    if limit_state in ("quasi", "all"):
        generated.extend(jtg_d60_2015_quasi_rules(
            categories,
            coefficient_overrides=tmpl.get("coefficient_overrides")).rules)
    _validate_rule_action_keys(
        generated, set(categories),
        permanent_keys=None if permanent_keys is None else set(permanent_keys))
    return generated


def combine_section_action_states_3d(
    permanent: Mapping[str, Sequence[EffectState]] | Sequence[EffectState],
    variable: Mapping[str, Sequence[EffectState]],
    rules: Sequence[CombinationRule],
    *,
    max_states: int = 200_000,
    permanent_keys: Sequence[str] | None = None,
) -> dict[str, CombinedEnvelope]:
    """纯组合函数：对一个 3D 梁端截面的完整状态集执行组合规则。"""
    if isinstance(permanent, Mapping):
        perm_map = {str(k): list(v) for k, v in permanent.items()}
    else:
        seq = list(permanent)
        if permanent_keys is None or list(permanent_keys) == ["G"]:
            perm_map = {"G": seq}
        else:
            if len(seq) != len(permanent_keys):
                raise ActionCombination3DError(
                    f"永久作用状态数 {len(seq)} 与分量键数 {len(permanent_keys)} 不一致")
            perm_map = {str(k): [st] for k, st in zip(permanent_keys, seq)}
    envs = combine_rules(
        perm_map, {k: list(v) for k, v in variable.items()},
        rules, max_states=max_states)
    return {env.rule.key: env for env in envs}


def _validate_response_scan(scan: Mapping[str, Any]) -> tuple[list[str], dict[str, dict[str, Any]]]:
    if not isinstance(scan, Mapping) or scan.get("status") != "ok":
        raise ActionCombination3DError("车行道面目标响应必须使用 status='ok' 的 state_scan")
    if scan.get("simultaneous_positions") is False:
        raise ActionCombination3DError("state_scan 不是同位置并发状态，不能进入完整状态组合")
    comps = list(scan.get("components") or [])
    tracer = list(scan.get("tracer") or [])
    raw_map = scan.get("component_map") or {}
    if not comps or len(comps) != len(set(comps)):
        raise ActionCombination3DError("state_scan 的 components 为空或重复")
    if not tracer or any(len(row) != 1 + len(comps) for row in tracer):
        raise ActionCombination3DError("state_scan 的 tracer 与 components 数量不一致")
    if not isinstance(raw_map, Mapping):
        raise ActionCombination3DError("state_scan 缺少 component_map")
    cmap: dict[str, dict[str, Any]] = {}
    for comp in comps:
        meta = raw_map.get(comp)
        if not isinstance(meta, Mapping):
            raise ActionCombination3DError(f"state_scan 的 component_map 缺分量 {comp!r}")
        try:
            node = int(meta["node"])
            dof = int(meta["dof"])
        except (KeyError, TypeError, ValueError) as exc:
            raise ActionCombination3DError(
                f"state_scan 分量 {comp!r} 缺少有效目标节点/DOF") from exc
        if not 1 <= dof <= 6:
            raise ActionCombination3DError(
                f"state_scan 分量 {comp!r} 的 DOF={dof} 越界（应为 1~6）")
        item = copy.deepcopy(dict(meta))
        item["component"] = str(comp)
        item["node"] = node
        item["dof"] = dof
        item.setdefault("label", str(meta.get("label") or comp))
        cmap[str(comp)] = item
    return comps, cmap


def _response_scan_signature(scan: Mapping[str, Any]) -> tuple[
        tuple[str, ...], tuple[tuple[str, int, int], ...]]:
    comps, cmap = _validate_response_scan(scan)
    sig = tuple((comp, int(cmap[comp]["node"]), int(cmap[comp]["dof"]))
                for comp in comps)
    return tuple(comps), sig


def vehicle_scan_action_3d(
    vehicle_result: Any,
    *,
    key: str = "Q",
    names: Sequence[str] | None = None,
    description: str = "",
    impact_mode: str = "include",
) -> VehicleScanAction3D:
    """从已算出的 3D 车行道面结果提取固定横向多目标并发状态。

    ``vehicle_result`` 可为 ``SolveResult`` 或含 ``surface_vehicle`` 的字典；
    只接受 ``surface_vehicle.state_scans`` 中 ``status='ok'`` 的扫描。横向扫描、
    独立纵向车道组、目标不齐或 error 项不会伪装成并发状态。
    """
    action_key = str(key).strip()
    if not action_key or action_key == "G":
        raise ActionCombination3DError("车辆作用 key 不能为空或保留名 G")
    mode = str(impact_mode or "include").strip().lower()
    if mode not in LIVE_IMPACT_MODES:
        raise ActionCombination3DError(
            f"车辆作用 {action_key} 的 impact_mode 只能是 include/exclude")
    if isinstance(vehicle_result, Mapping):
        sv = vehicle_result.get("surface_vehicle", vehicle_result)
    else:
        sv = getattr(vehicle_result, "surface_vehicle", None)
    if not isinstance(sv, Mapping):
        raise ActionCombination3DError("车辆结果缺少 surface_vehicle，无法提取并发状态")
    raw = [s for s in (sv.get("state_scans") or []) if isinstance(s, Mapping)]
    by_name: dict[str, Mapping[str, Any]] = {}
    for scan in raw:
        name = str(scan.get("case") or "").strip()
        if not name:
            raise ActionCombination3DError("state_scan 缺少非空 case 名称")
        if name in by_name:
            raise ActionCombination3DError(f"state_scan 的 case 名称重复：{name!r}")
        by_name[name] = scan
    available = sorted(by_name)
    selected: list[Mapping[str, Any]] = []
    if names is None:
        selected = [by_name[n] for n in available
                    if by_name[n].get("status") == "ok"]
        if not selected:
            reason = str(sv.get("reason") or "无可用固定横向多目标并发状态")
            raise ActionCombination3DError(
                "surface_vehicle 没有可用的 state_scan：" + reason +
                "；可用 case：" + (", ".join(available) if available else "无"))
    else:
        if isinstance(names, (str, bytes)):
            raise ActionCombination3DError("names 必须是 case 名称数组，不能是单个字符串")
        requested: list[str] = []
        for raw_name in names:
            name = str(raw_name).strip()
            if not name:
                raise ActionCombination3DError("names 不能含空名称")
            if name in requested:
                raise ActionCombination3DError(f"names 含重复名称：{name!r}")
            requested.append(name)
        if not requested:
            raise ActionCombination3DError("names 不能为空数组")
        for name in requested:
            if name not in by_name:
                raise ActionCombination3DError(
                    f"surface_vehicle 找不到 case {name!r}；可用："
                    + (", ".join(available) if available else "无"))
            scan = by_name[name]
            if scan.get("status") != "ok":
                raise ActionCombination3DError(
                    f"case {name!r} 的 state_scan 未成功：{scan.get('error') or 'status != ok'}")
            selected.append(scan)
    first_sig = None
    for scan in selected:
        sig = _response_scan_signature(scan)
        if first_sig is None:
            first_sig = sig
        elif sig != first_sig:
            raise ActionCombination3DError(
                "同一车辆作用的多个 state_scan 目标分量或节点/DOF 不一致")
    return VehicleScanAction3D(
        key=action_key, scans=tuple(copy.deepcopy(dict(s)) for s in selected),
        description=str(description or ""), impact_mode=mode)


def _prepare_vehicle_scan_action_3d(action: VehicleScanAction3D) -> tuple[
        list[str], dict[str, dict[str, Any]], list[EffectState], list[str]]:
    from surface_load_3d import surface_state_effect_states

    key = str(action.key).strip()
    if not key or key == "G":
        raise ActionCombination3DError("车辆作用 key 不能为空或保留名 G")
    mode = str(action.impact_mode or "include").strip().lower()
    if mode not in LIVE_IMPACT_MODES:
        raise ActionCombination3DError(
            f"车辆作用 {key} 的 impact_mode 只能是 include/exclude")
    scans = list(action.scans or ())
    if not scans:
        raise ActionCombination3DError(f"车辆作用 {key} 至少需要一个 state_scan")
    comps_ref: list[str] | None = None
    cmap_ref: dict[str, dict[str, Any]] | None = None
    states: list[EffectState] = []
    seen: set[str] = set()
    cases: list[str] = []
    for i, scan in enumerate(scans):
        if not isinstance(scan, Mapping):
            raise ActionCombination3DError(f"车辆作用 {key} 的第 {i + 1} 个 state_scan 不是对象")
        comps, cmap = _validate_response_scan(scan)
        if comps_ref is None:
            comps_ref, cmap_ref = comps, cmap
        elif comps != comps_ref or cmap != cmap_ref:
            raise ActionCombination3DError(
                f"车辆作用 {key} 的多个 state_scan 目标分量或节点/DOF 不一致")
        try:
            converted = surface_state_effect_states(scan)
        except ValueError as exc:
            raise ActionCombination3DError(
                f"车辆作用 {key} 的第 {i + 1} 个 state_scan 非法：{exc}") from exc
        for st in converted:
            if set(st.components) != set(comps):
                raise ActionCombination3DError(
                    f"车辆作用 {key} 状态 {st.state_id} 的分量模式与目标不一致")
            if st.state_id in seen:
                raise ActionCombination3DError(
                    f"车辆作用 {key} 的状态 ID 重复：{st.state_id!r}")
            seen.add(st.state_id)
            states.append(st)
        cases.append(str(scan.get("case") or key))
    if not states:
        raise ActionCombination3DError(f"车辆作用 {key} 未生成任何完整状态")
    _validate_case_ids(states, f"车辆作用 {key}")
    assert comps_ref is not None and cmap_ref is not None
    return comps_ref, cmap_ref, states, cases


def _target_value_from_raw_3d(result: Any, node: int, dof: int) -> float:
    if not isinstance(result, Mapping):
        raise ActionCombination3DError("3D 静力变体结果必须是字典")
    key = (int(node), int(dof))
    final = result.get("final_disp") or {}
    if isinstance(final, Mapping) and key in final:
        try:
            val = float(final[key])
        except (TypeError, ValueError) as exc:
            raise ActionCombination3DError(f"目标 {key} 的位移非数值") from exc
    else:
        disp = result.get("disp") or {}
        if not isinstance(disp, Mapping) or key not in disp:
            raise ActionCombination3DError(f"3D 静力结果缺少目标节点/DOF {key}")
        pair = disp[key]
        if not isinstance(pair, (list, tuple)) or len(pair) != 2:
            raise ActionCombination3DError(f"目标 {key} 的位移包络格式非法")
        lo, hi = float(pair[0]), float(pair[1])
        if not math.isclose(lo, hi, rel_tol=1e-9, abs_tol=1e-12 * max(1.0, abs(hi))):
            raise ActionCombination3DError(
                f"目标 {key} 的位移包络存在多个状态且无 final_disp，无法唯一对照")
        val = lo
    if not math.isfinite(val):
        raise ActionCombination3DError(f"目标 {key} 的位移为非有限值")
    return val


def _target_delta_from_3d(base_res: Any, variant_res: Any,
                          comp_map: Mapping[str, Mapping[str, Any]]) -> dict[str, float]:
    return {
        str(comp): (_target_value_from_raw_3d(
            variant_res, int(meta["node"]), int(meta["dof"]))
            - _target_value_from_raw_3d(
                base_res, int(meta["node"]), int(meta["dof"])))
        for comp, meta in comp_map.items()
    }


def combine_vehicle_response_actions_3d(
    permanent_spec: Any,
    actions: Sequence[VariableAction3D],
    rules: Sequence[CombinationRule],
    out_dir: str | Path,
    *,
    timeout: float = 120.0,
    max_states: int = 200_000,
    permanent_components: Sequence[PermanentLoadComponent3D] = (),
) -> VehicleResponseCombination3DResult:
    """组合 3D 固定横向车辆多目标响应与永久/温度/沉降/附加荷载作用。

    该入口处理的是**车行道面响应目标**（任意节点/DOF 分量），不是梁端
    六分量内力；永久作用与静态变体在相同 ``component_map`` 的目标节点/DOF 上
    读取位移（或转动）响应并取变体差值，车辆作用直接消费已算出的
    ``state_scan``。一个控制状态覆盖全部目标分量，绝不把不同车头位置的
    目标极值拼成伪并发状态。
    """
    from temperature_gradient import apply_profile_to_model3d

    base_info = _validate_base_spec(permanent_spec)
    staged = bool(base_info.get("staged"))
    release_info = copy.deepcopy(base_info.get("release_condensation") or {})
    release_enabled = bool(release_info.get("enabled"))
    if not actions:
        raise ActionCombination3DError("至少需要一个车辆/静态可变作用")
    if not rules:
        raise ActionCombination3DError("至少需要一个 CombinationRule")
    keys: list[str] = []
    for a in actions:
        key = str(getattr(a, "key", "")).strip()
        if not key:
            raise ActionCombination3DError("可变作用 key 不能为空")
        if key == "G":
            raise ActionCombination3DError("可变作用 key 不能使用保留名 G")
        if isinstance(a, LiveLoadAction3D):
            raise ActionCombination3DError(
                "combine_vehicle_response_actions_3d 处理目标节点/DOF 响应；"
                "LiveLoadAction3D 只用于梁端六分量内力组合，请把已算 vehicle "
                "state_scan 包装为 VehicleScanAction3D")
        if not isinstance(a, (VehicleScanAction3D, TemperatureAction3D,
                              SettlementAction3D, LoadDeltaAction3D)):
            raise ActionCombination3DError(
                f"不支持的作用类型：{type(a).__name__}")
        cat = _action_category(a)
        if cat not in ACTION_CATEGORIES_3D:
            raise ActionCombination3DError(
                f"作用 {key} 的 category {cat!r} 不受支持")
        keys.append(key)
    if len(keys) != len(set(keys)):
        raise ActionCombination3DError("可变作用 key 重复")
    if not any(isinstance(a, VehicleScanAction3D) for a in actions):
        raise ActionCombination3DError(
            "至少需要一个 VehicleScanAction3D（已算出的固定横向多目标 state_scan）")
    norm_components = _validate_permanent_components_3d(
        permanent_spec, permanent_components, set(keys))
    permanent_keys = ["G", *[c.key for c in norm_components]]
    _validate_rule_action_keys(
        rules, set(keys), permanent_keys=set(permanent_keys))

    prepared_vehicle: dict[str, list[EffectState]] = {}
    vehicle_cases: dict[str, list[str]] = {}
    components: list[str] | None = None
    comp_map: dict[str, dict[str, Any]] | None = None
    for a in actions:
        if not isinstance(a, VehicleScanAction3D):
            continue
        comps, cmap, states, case_names = _prepare_vehicle_scan_action_3d(a)
        if components is None:
            components, comp_map = comps, cmap
        elif comps != components or cmap != comp_map:
            raise ActionCombination3DError(
                "不同车辆作用的 state_scan 目标分量或节点/DOF 必须一致")
        prepared_vehicle[str(a.key)] = states
        vehicle_cases[str(a.key)] = case_names
    if components is None or comp_map is None:
        raise ActionCombination3DError(
            "至少需要一个 VehicleScanAction3D（已算出的固定横向多目标 state_scan）")
    node_ids = {int(n.id) for n in (getattr(permanent_spec, "nodes", []) or [])}
    missing_nodes = sorted({int(meta["node"]) for meta in comp_map.values()
                            if int(meta["node"]) not in node_ids})
    if missing_nodes:
        raise ActionCombination3DError(
            f"state_scan component_map 引用了模型中不存在的节点：{missing_nodes}")

    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    if staged:
        perm_res = _solve_variant(
            permanent_spec, out / "permanent", "permanent", timeout)
        base_spec = _completion_base_3d(permanent_spec)
        permanent_values = {
            comp: _target_value_from_raw_3d(
                perm_res, int(meta["node"]), int(meta["dof"]))
            for comp, meta in comp_map.items()
        }
        base_target_values = {comp: 0.0 for comp in comp_map}
        base_res = {"final_disp": {
            (int(meta["node"]), int(meta["dof"])): 0.0
            for meta in comp_map.values()}}
    else:
        base_spec = _clean_base(permanent_spec)
        base_res = _solve_variant(base_spec, out / "permanent", "permanent", timeout)
        permanent_values = {
            comp: _target_value_from_raw_3d(
                base_res, int(meta["node"]), int(meta["dof"]))
            for comp, meta in comp_map.items()
        }
        base_target_values = dict(permanent_values)
    permanent_state = EffectState("G:base", permanent_values)
    permanent_states: dict[str, EffectState] = {"G": permanent_state}
    permanent_meta: list[dict[str, Any]] = [{
        "key": "G", "kind": "base", "state_id": "G:base",
        "state_count": 1,
        "description": ("施工阶段最终阶段累计永久作用" if staged
                        else "基准模型永久作用"),
    }]
    for comp in norm_components:
        comp_spec = copy.deepcopy(base_spec)
        _add_nodal_loads(comp_spec, comp.nodal_loads)
        variant = _solve_variant(comp_spec, out / "permanent" / comp.key,
                                 f"G_{comp.key}", timeout)
        delta_values = {
            target: _target_value_from_raw_3d(
                variant, int(meta["node"]), int(meta["dof"]))
                    - base_target_values[target]
            for target, meta in comp_map.items()
        }
        st = EffectState(f"{comp.key}:base", delta_values)
        permanent_states[comp.key] = st
        permanent_meta.append({
            "key": comp.key, "kind": "load_delta", "state_id": st.state_id,
            "state_count": 1,
            "description": comp.description or "追加永久作用分量",
        })
    action_states: dict[str, list[EffectState]] = {}
    action_meta: list[dict[str, Any]] = []
    for action in actions:
        key = str(action.key)
        action_dir = out / key
        action_dir.mkdir(parents=True, exist_ok=True)
        if isinstance(action, VehicleScanAction3D):
            states = list(prepared_vehicle[key])
            action_states[key] = states
            action_meta.append({
                "key": key, "kind": "vehicle_scan",
                "source": "precomputed_surface_vehicle_state_scan",
                "description": action.description,
                "category": _action_category(action),
                "impact_mode": str(action.impact_mode or "include").strip().lower(),
                "state_count": len(states), "component_count": len(components),
                "case_names": list(vehicle_cases.get(key) or []),
            })
        elif isinstance(action, TemperatureAction3D):
            _validate_case_ids(action.cases, f"温度作用 {key}")
            states: list[EffectState] = []
            for ci, case in enumerate(action.cases):
                spec = copy.deepcopy(base_spec)
                try:
                    apply_profile_to_model3d(
                        spec, dict(case.values), elements=case.elements,
                        target="final")
                except (TypeError, ValueError, KeyError) as exc:
                    raise ActionCombination3DError(
                        f"温度状态 {case.state_id} 参数非法：{exc}") from exc
                variant = _solve_variant(spec, action_dir / f"case_{ci}",
                                         f"{key}_{ci}", timeout)
                states.append(EffectState(
                    str(case.state_id),
                    _target_delta_from_3d(base_res, variant, comp_map)))
            action_states[key] = states
            action_meta.append({
                "key": key, "kind": "temperature",
                "description": action.description,
                "category": _action_category(action),
                "state_count": len(states),
            })
        elif isinstance(action, SettlementAction3D):
            _validate_case_ids(action.cases, f"沉降作用 {key}")
            states = []
            for ci, case in enumerate(action.cases):
                spec = copy.deepcopy(base_spec)
                _apply_settlement_deltas(spec, case.boundary_values)
                variant = _solve_variant(spec, action_dir / f"case_{ci}",
                                         f"{key}_{ci}", timeout)
                states.append(EffectState(
                    str(case.state_id),
                    _target_delta_from_3d(base_res, variant, comp_map)))
            action_states[key] = states
            action_meta.append({
                "key": key, "kind": "settlement",
                "description": action.description,
                "category": _action_category(action),
                "state_count": len(states),
            })
        elif isinstance(action, LoadDeltaAction3D):
            _validate_case_ids(action.cases, f"附加荷载作用 {key}")
            states = []
            for ci, case in enumerate(action.cases):
                if not case.nodal_loads:
                    raise ActionCombination3DError(
                        f"荷载状态 {case.state_id} 至少需要一个节点荷载")
                spec = copy.deepcopy(base_spec)
                _add_nodal_loads(spec, case.nodal_loads)
                variant = _solve_variant(spec, action_dir / f"case_{ci}",
                                         f"{key}_{ci}", timeout)
                states.append(EffectState(
                    str(case.state_id),
                    _target_delta_from_3d(base_res, variant, comp_map)))
            action_states[key] = states
            action_meta.append({
                "key": key, "kind": "load_delta",
                "description": action.description,
                "category": _action_category(action),
                "state_count": len(states),
            })
        else:                                      # pragma: no cover
            raise ActionCombination3DError(
                f"不支持的作用类型：{type(action).__name__}")
        if not action_states[key]:
            raise ActionCombination3DError(f"可变作用 {key} 未生成完整状态")
        if any(set(st.components) != set(components)
               for st in action_states[key]):
            raise ActionCombination3DError(
                f"可变作用 {key} 的响应分量模式与目标不一致")

    envs = combine_rules(
        {k: [permanent_states[k]] for k in permanent_keys},
        {k: action_states[k] for k in keys},
        rules, max_states=max_states)
    env_by_rule = {env.rule.key: env for env in envs}
    section_key = "TARGETS"
    response_boundaries = [
        "只消费 3D 固定横向多目标并发 state_scan；横向扫描、独立纵向车道组、目标不齐或失败项不进入并发状态，未覆盖目标不补零。",
        ("永久基准 G 取自施工阶段分析的最终阶段累计响应（未使用阶段包络）；"
         "可变温度、沉降、附加荷载与追加永久分量在清除阶段温度与时变参数后的"
         "成桥线性结构上增量求差值。"
         if staged else
         "永久/温度/沉降/附加荷载按同一目标节点/DOF 的静力响应差值生成；"
         "同一控制状态保存 G 与全部可变作用的状态 ID，禁止拼边际角点。"),
    ]
    if staged:
        response_boundaries.append(
            "施工阶段基准支持固定线性阶段荷载、固定有效系数或 STAGEEVOL=1 "
            "龄期演化的等效预张拉（含 PRESTRESS_OFF/ON 生命周期），以及模型 "
            "creep_phi/creep_chi/shrinkage_ecs 与阶段 creep_dphi；时变效应由阶段"
            "求解器一次算入最终累计 G，阶段温度梯度、阶段支座增减与阶段卸荷也按阶段求解器"
            "口径计入 G；可变温度作用与追加永久分量在清除阶段温度与时变参数后的"
            "成桥弹性结构上瞬时增量求解；阶段支座增减后的成桥增量沿用最终阶段"
            "约束且约束值归零，组合侧不重演时变、阶段温度、阶段支座变换或阶段卸荷；"
            "模型龄期曲线要求全阶段 TIME>0、不倒退且同阶段与 DPHI 互斥；"
            "K0 耦合、3D 单阶段阶段温度/支座增减/卸荷、索张拉/下料长度、阶段 CE 覆盖、"
            "非 BEAM 或非线性显式拒绝；最终阶段须激活全部单元。")
    response_boundaries.extend([
        "预计算车辆状态按已给轴载口径，不自动叠加冲击；组合规则系数由调用方"
        "显式给出并写 basis。",
        "本结果不自动判定承载力、裂缝或正常使用限值，也不替代第三方对拍。",
    ])
    if release_enabled:
        response_boundaries.append(
            "永久基准含 *RELEASE 梁端释放；本报告只组合预计算目标响应，"
            "释放端全梁端零值审计由静力完整状态组合输出提供。")
    data = {
        "schema": VEHICLE_RESPONSE_COMBINATION_SCHEMA,
        "schema_version": VEHICLE_RESPONSE_COMBINATION_VERSION,
        "basis": VEHICLE_RESPONSE_BASIS,
        "concurrent_states": True,
        "marginal_component_corners": False,
        "components": list(components),
        "component_map": copy.deepcopy(comp_map),
        "permanent_key": "G",
        "permanent_keys": permanent_keys,
        "permanent_components": permanent_meta,
        "base_stages": base_info["stage_count"],
        "stage_ids": list(base_info["stage_ids"]),
        "stage_prestress_lifecycle": list(base_info.get("stage_prestress_lifecycle", [])),
        "base_permanent_source": ("staged_final_cumulative" if staged
                                  else "single_stage_base"),
        "variable_increment_basis": ("completed_structure_linear_elastic" if staged
                                     else "single_stage_linear_elastic"),
        "sections": {section_key: {rk: env.to_dict()
                                   for rk, env in env_by_rule.items()}},
        "actions": action_meta,
        "rules": [r.key for r in rules],
        "rule_details": [_rule_dict(r) for r in rules],
        "boundaries": response_boundaries,
    }
    if release_enabled:
        release_info["zero_check"] = None
        data["release_condensation"] = release_info
    if base_info.get("base_time_effects"):
        data["base_time_effects"] = copy.deepcopy(base_info["base_time_effects"])
    if base_info.get("base_temperature_effects"):
        data["base_temperature_effects"] = copy.deepcopy(
            base_info["base_temperature_effects"])
    if base_info.get("base_stage_boundary_changes"):
        data["base_stage_boundary_changes"] = copy.deepcopy(
            base_info["base_stage_boundary_changes"])
    if base_info.get("base_stage_unloads"):
        data["base_stage_unloads"] = copy.deepcopy(
            base_info["base_stage_unloads"])
    if base_info.get("base_stage_loads"):
        data["base_stage_loads"] = copy.deepcopy(
            base_info["base_stage_loads"])
    if base_info.get("base_stage_elem_loads"):
        data["base_stage_elem_loads"] = copy.deepcopy(
            base_info["base_stage_elem_loads"])
    if base_info.get("base_stage_gravity"):
        data["base_stage_gravity"] = copy.deepcopy(
            base_info["base_stage_gravity"])
    if base_info.get("base_stage_self_weights"):
        data["base_stage_self_weights"] = copy.deepcopy(
            base_info["base_stage_self_weights"])
    if base_info.get("base_stage_temperatures"):
        data["base_stage_temperatures"] = copy.deepcopy(
            base_info["base_stage_temperatures"])
    if base_info.get("stage_prestress_evolve"):
        data["stage_prestress_evolve"] = True
        data["stage_times"] = list(base_info.get("stage_times") or [])
    return VehicleResponseCombination3DResult(
        data=data, envelopes=env_by_rule, permanent_state=permanent_state,
        action_states=action_states, components=tuple(components),
        component_map=copy.deepcopy(comp_map),
        permanent_states=permanent_states)


def solve_action_combinations_3d(
    permanent_spec: Any,
    actions: Sequence[VariableAction3D],
    rules: Sequence[CombinationRule],
    out_dir: str | Path,
    *,
    timeout: float = 120.0,
    max_states: int = 200_000,
    permanent_components: Sequence[PermanentLoadComponent3D] = (),
) -> ActionCombination3DResult:
    """求解永久基准与各命名可变作用，返回逐梁端的完整状态组合结果。

    ``permanent_components`` 在永久基准上追加独立节点荷载分量，每个分量单独
    求差值并按规则 ``permanent_coefficients`` 的逐分量系数参与组合。施工阶段
    基准只解一次原阶段模型，以最终阶段累计六分量梁端内力为 G；后续作用与
    分量在单阶段全激活零永久模型上增量求解。
    """
    import live_state_concurrent as lsc
    from fem_eigen_3d import solve_live_state_influences
    from temperature_gradient import apply_profile_to_model3d

    base_info = _validate_base_spec(permanent_spec)
    staged = bool(base_info.get("staged"))
    release_info = base_info.get("release_condensation") or {}
    release_enabled = bool(release_info.get("enabled"))
    release_live_lanes: list[dict[str, Any]] = []
    if not actions:
        raise ActionCombination3DError("至少需要一个可变作用（如 LiveLoadAction3D）")
    if not rules:
        raise ActionCombination3DError("至少需要一个 CombinationRule")
    keys: list[str] = []
    for a in actions:
        key = str(getattr(a, "key", "")).strip()
        if not key:
            raise ActionCombination3DError("可变作用 key 不能为空")
        if key == "G":
            raise ActionCombination3DError("可变作用 key 不能使用保留名 G")
        keys.append(key)
    if len(keys) != len(set(keys)):
        raise ActionCombination3DError("可变作用 key 重复")
    norm_components = _validate_permanent_components_3d(
        permanent_spec, permanent_components, set(keys))
    permanent_keys = ["G", *[c.key for c in norm_components]]
    _validate_rule_action_keys(
        rules, set(keys), permanent_keys=set(permanent_keys))

    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    if staged:
        # 施工阶段正装只解一次：最终累计梁端内力作为永久 G；
        # 可变作用与追加永久分量在成桥线性结构（零永久荷载）上增量求解。
        perm_res = _solve_variant(
            permanent_spec, out / "permanent", "permanent", timeout)
        base_spec = _completion_base_3d(permanent_spec)
        perm_beam = perm_res.get("final_beam", {})
    else:
        base_spec = _clean_base(permanent_spec)
        base_res = _solve_variant(base_spec, out / "permanent", "permanent", timeout)
        perm_beam = base_res.get("final_beam", {})

    kinds = _elem_kind_map(permanent_spec)
    beam_ids = {int(e.id) for e in permanent_spec.elements
                if kinds.get(int(e.etype)) == "BEAM"}
    sections = sorted(k for k in perm_beam if int(k[0]) in beam_ids)
    if not sections:
        raise ActionCombination3DError("3D 求解结果没有任何可组合的 BEAM 梁端")
    if staged:
        base_res = _zero_beam_result_3d(sections)
    section_obj = {eid: _section_for_elem(permanent_spec, eid)
                   for eid in sorted({int(s[0]) for s in sections})}

    permanent_states: dict[tuple[int, str], list[EffectState]] = {}
    for sec in sections:
        sec_obj = section_obj[int(sec[0])]
        permanent_states[sec] = [
            _effect_state(sec_obj, perm_beam[sec], "G:base")
        ]
    permanent_meta: list[dict[str, Any]] = [{
        "key": "G", "kind": "base", "state_id": "G:base",
        "state_count": 1,
        "description": ("施工阶段最终阶段累计永久作用" if staged
                        else "基准模型永久作用"),
    }]
    for comp in norm_components:
        comp_spec = copy.deepcopy(base_spec)
        _add_nodal_loads(comp_spec, comp.nodal_loads)
        variant = _solve_variant(comp_spec, out / "permanent" / comp.key,
                                 f"G_{comp.key}", timeout)
        for sec in sections:
            sec_obj = section_obj[int(sec[0])]
            delta = _delta_from_base(base_res, variant, sec)
            permanent_states[sec].append(_effect_state(
                sec_obj, delta, f"{comp.key}:base"))
        permanent_meta.append({
            "key": comp.key, "kind": "load_delta", "state_id": f"{comp.key}:base",
            "state_count": 1,
            "description": comp.description or "追加永久作用分量",
        })

    action_states: dict[str, dict[tuple[int, str], list[EffectState]]] = {}
    action_meta: list[dict[str, Any]] = []
    for action in actions:
        key = str(action.key)
        action_dir = out / key
        action_dir.mkdir(parents=True, exist_ok=True)
        by_section: dict[tuple[int, str], list[EffectState]] = {
            sec: [] for sec in sections
        }
        if isinstance(action, LiveLoadAction3D):
            lanes = list(action.lanes) if action.lanes else list(permanent_spec.lanes)
            if not lanes:
                raise ActionCombination3DError(
                    f"活载作用 {key} 未给 lanes，且基准模型没有 *LANE_3D")
            impact_mode = str(action.impact_mode or "include").strip().lower()
            if impact_mode not in LIVE_IMPACT_MODES:
                raise ActionCombination3DError(
                    f"活载作用 {key} 的 impact_mode 只能是 include/exclude")
            joint_ids = (None if action.joint_lane_ids is None
                         else tuple(int(x) for x in action.joint_lane_ids))
            try:
                group = float(action.lane_group_factor)
            except (TypeError, ValueError) as exc:
                raise ActionCombination3DError("lane_group_factor 必须为数值") from exc
            if not math.isfinite(group) or group <= 0.0:
                raise ActionCombination3DError("lane_group_factor 必须为正有限数")
            if joint_ids is None and abs(group - 1.0) > 1e-15:
                raise ActionCombination3DError(
                    "lane_group_factor 仅用于 joint_lane_ids 明确给出的多车道联合加载")
            spec = copy.deepcopy(base_spec)
            spec.lanes = lanes
            spec.influences = []
            spec.lane_surface = None
            live_res = solve_live_state_influences(
                spec, action_dir, dat_name=f"{key}.dat", timeout=timeout)
            data = live_res["data"]
            if release_enabled:
                for lane_id in sorted(data.lanes):
                    lane = data.lanes[lane_id]
                    release_live_lanes.append({
                        "action": key, "lane": int(lane_id),
                        "impact": float(lane.impact),
                        "factor": float(lane.factor),
                        "impact_mode": impact_mode,
                    })
            missing_full = [
                tkey for tkey, inp in sorted(data.targets.items())
                if not inp.has_full_forces]
            if not data.targets or missing_full:
                raise ActionCombination3DError(
                    "3D 活载完整状态影响线缺少 Vy/T/Mz 六分量；请重新编译/"
                    "更新 FEM-Eigen example_3d_grillage.exe 后再运行六分量组合")
            for sec in sections:
                eid, end = sec
                sec_obj = section_obj[int(eid)]
                funcs = _section_functionals(sec_obj)
                if joint_ids is None:
                    raw_states = lsc.generate_linear_response_states(
                        data, int(eid), str(end), funcs,
                        include_impact=(impact_mode != "exclude"))
                else:
                    raw_states = lsc.generate_multilane_response_states(
                        data, int(eid), str(end), funcs,
                        lane_ids=joint_ids, lane_group_factor=group,
                        include_impact=(impact_mode != "exclude"))
                by_section[sec] = [
                    _effect_state(sec_obj, st.components, st.state_id)
                    for st in raw_states
                ]
            meta: dict[str, Any] = {
                "key": key, "kind": "live", "description": action.description,
                "category": _action_category(action), "impact_mode": impact_mode,
                "lane_count": len(lanes),
                "load_layout": ("multilane_joint" if joint_ids is not None
                                else "per_lane_candidates"),
                "lane_group_factor": group,
                "state_count": len(by_section[sections[0]]),
            }
            if joint_ids is not None:
                meta["joint_lane_ids"] = list(joint_ids)
            action_meta.append(meta)
        elif isinstance(action, TemperatureAction3D):
            _validate_case_ids(action.cases, f"温度作用 {key}")
            for ci, case in enumerate(action.cases):
                spec = copy.deepcopy(base_spec)
                try:
                    apply_profile_to_model3d(
                        spec, dict(case.values), elements=case.elements,
                        target="final")
                except (TypeError, ValueError, KeyError) as exc:
                    raise ActionCombination3DError(
                        f"温度状态 {case.state_id} 参数非法：{exc}") from exc
                variant = _solve_variant(spec, action_dir / f"case_{ci}",
                                         f"{key}_{ci}", timeout)
                for sec in sections:
                    sec_obj = section_obj[int(sec[0])]
                    delta = _delta_from_base(base_res, variant, sec)
                    by_section[sec].append(_effect_state(
                        sec_obj, delta, str(case.state_id)))
            action_meta.append({
                "key": key, "kind": "temperature",
                "description": action.description,
                "category": _action_category(action),
                "state_count": len(action.cases),
            })
        elif isinstance(action, SettlementAction3D):
            _validate_case_ids(action.cases, f"沉降作用 {key}")
            for ci, case in enumerate(action.cases):
                spec = copy.deepcopy(base_spec)
                _apply_settlement_deltas(spec, case.boundary_values)
                variant = _solve_variant(spec, action_dir / f"case_{ci}",
                                         f"{key}_{ci}", timeout)
                for sec in sections:
                    sec_obj = section_obj[int(sec[0])]
                    delta = _delta_from_base(base_res, variant, sec)
                    by_section[sec].append(_effect_state(
                        sec_obj, delta, str(case.state_id)))
            action_meta.append({
                "key": key, "kind": "settlement",
                "description": action.description,
                "category": _action_category(action),
                "state_count": len(action.cases),
            })
        elif isinstance(action, LoadDeltaAction3D):
            _validate_case_ids(action.cases, f"附加荷载作用 {key}")
            for ci, case in enumerate(action.cases):
                if not case.nodal_loads:
                    raise ActionCombination3DError(
                        f"荷载状态 {case.state_id} 至少需要一个节点荷载")
                spec = copy.deepcopy(base_spec)
                _add_nodal_loads(spec, case.nodal_loads)
                variant = _solve_variant(spec, action_dir / f"case_{ci}",
                                         f"{key}_{ci}", timeout)
                for sec in sections:
                    sec_obj = section_obj[int(sec[0])]
                    delta = _delta_from_base(base_res, variant, sec)
                    by_section[sec].append(_effect_state(
                        sec_obj, delta, str(case.state_id)))
            action_meta.append({
                "key": key, "kind": "load_delta",
                "description": action.description,
                "category": _action_category(action),
                "state_count": len(action.cases),
            })
        else:
            raise ActionCombination3DError(
                f"不支持的可变作用类型：{type(action).__name__}")
        if any(not by_section[sec] for sec in sections):
            raise ActionCombination3DError(f"可变作用 {key} 未生成完整状态")
        action_states[key] = by_section

    section_results: dict[str, dict[str, Any]] = {}
    envelopes: dict[tuple[int, str], dict[str, CombinedEnvelope]] = {}
    for sec in sections:
        var_map = {k: action_states[k][sec] for k in keys}
        comp = set(permanent_states[sec][0].components)
        if any(set(st.components) != comp for states in var_map.values() for st in states):
            raise ActionCombination3DError(f"截面 {sec} 各作用的分量模式不一致")
        perm_map = {
            k: [st] for k, st in zip(permanent_keys, permanent_states[sec])
        }
        envs = combine_section_action_states_3d(
            perm_map, var_map, rules, max_states=max_states,
            permanent_keys=permanent_keys)
        envelopes[sec] = envs
        section_results[f"E{sec[0]}_{sec[1]}"] = {
            rk: env.to_dict() for rk, env in envs.items()
        }

    release_audit = (_audit_release_condensation_3d(
        release_info, permanent_states, action_states, envelopes,
        release_live_lanes) if release_enabled else None)

    if staged:
        boundaries = [
            "永久基准 G 取自施工阶段分析的最终阶段累计成桥内力（未使用施工阶段包络，已含阶段徐变/收缩/阶段 DPHI、阶段温度梯度、阶段支座增减与阶段卸荷效应）；可变温度、沉降、附加荷载、活载与追加永久分量在清除阶段温度与时变参数后的成桥弹性结构上瞬时增量求解；阶段支座增减后的成桥增量沿用最终阶段约束且约束值归零，组合侧不重演时变、阶段温度、阶段支座变换或阶段卸荷。",
            "施工阶段基准支持固定线性阶段荷载、固定有效系数或 STAGEEVOL=1 龄期演化的等效预张拉（含 PRESTRESS_OFF/ON 生命周期），以及模型 creep_phi/creep_chi/shrinkage_ecs、解析/JTG 模型龄期曲线 + 阶段 TIME（要求全阶段 TIME>0、不倒退且同阶段与 DPHI 互斥）或阶段 creep_dphi；阶段温度梯度、阶段支座增减与阶段卸荷由阶段求解器按既有口径一次计入最终累计 G（2D 累计平衡、3D 阶段增量累加）；可变温度作用由 TemperatureAction 在清除阶段温度后的成桥弹性结构上独立增量求解，组合侧不重算阶段温度、不重演阶段支座变换或阶段卸荷；K0 耦合、3D 单阶段阶段温度/支座增减/卸荷、索张拉/下料长度、阶段 CE 覆盖、非 BEAM 或非线性显式拒绝；最终阶段须激活全部单元。",
            "3D 完整状态覆盖 N/Vy/Vz/T/My/Mz 六分量梁端内力；N/My 线性正应力与 Vz 剪应力由同一截面换算，T/Vy/Mz 仅作内力分量，未做弯扭组合应力/翘曲应力或规范验算。",
            "组合系数与规范依据以规则 basis 为准；自动模板不构成规范合格判定。",
            "本报告不自动判定承载力、裂缝或正常使用限值，也不替代第三方对拍。",
        ]
    else:
        boundaries = [
            "当前为单阶段一次成桥的 3D 固定线性 BEAM 模型；多阶段/徐变收缩/预应力/索/非线性不适用。",
            "3D 完整状态覆盖 N/Vy/Vz/T/My/Mz 六分量梁端内力；N/My 线性正应力与 Vz 剪应力由同一截面换算，T/Vy/Mz 仅作内力分量，未做弯扭组合应力/翘曲应力或规范验算。",
            "组合系数与规范依据以规则 basis 为准；自动模板不构成规范合格判定。",
            "本报告不自动判定承载力、裂缝或正常使用限值，也不替代第三方对拍。",
        ]
    if release_audit is not None:
        boundaries.append(
            "永久基准与各可变作用/追加永久分量沿用同一 *RELEASE 静力凝聚；"
            "释放端对应梁端内力在各状态与组合包络中保持 0，审计见 "
            "release_condensation。")

    data = {
        "schema": ACTION_COMBINATION_SCHEMA,
        "schema_version": ACTION_COMBINATION_VERSION,
        "basis": ACTION_BASIS,
        "concurrent_states": True,
        "marginal_component_corners": False,
        "sections": section_results,
        "actions": action_meta,
        "permanent_key": "G",
        "permanent_keys": permanent_keys,
        "permanent_components": permanent_meta,
        "base_stages": base_info["stage_count"],
        "stage_ids": list(base_info["stage_ids"]),
        "stage_prestress_lifecycle": list(base_info.get("stage_prestress_lifecycle", [])),
        "base_permanent_source": ("staged_final_cumulative" if staged
                                  else "single_stage_base"),
        "variable_increment_basis": ("completed_structure_linear_elastic" if staged
                                     else "single_stage_linear_elastic"),
        "rules": [r.key for r in rules],
        "rule_details": [_rule_dict(r) for r in rules],
        "component_scope": ["N", "Vy", "Vz", "T", "My", "Mz"],
        "boundaries": boundaries,
    }
    if release_audit is not None:
        data["release_condensation"] = release_audit
    if base_info.get("base_time_effects"):
        data["base_time_effects"] = copy.deepcopy(base_info["base_time_effects"])
    if base_info.get("base_temperature_effects"):
        data["base_temperature_effects"] = copy.deepcopy(
            base_info["base_temperature_effects"])
    if base_info.get("base_stage_boundary_changes"):
        data["base_stage_boundary_changes"] = copy.deepcopy(
            base_info["base_stage_boundary_changes"])
    if base_info.get("base_stage_unloads"):
        data["base_stage_unloads"] = copy.deepcopy(
            base_info["base_stage_unloads"])
    if base_info.get("base_stage_loads"):
        data["base_stage_loads"] = copy.deepcopy(
            base_info["base_stage_loads"])
    if base_info.get("base_stage_elem_loads"):
        data["base_stage_elem_loads"] = copy.deepcopy(
            base_info["base_stage_elem_loads"])
    if base_info.get("base_stage_gravity"):
        data["base_stage_gravity"] = copy.deepcopy(
            base_info["base_stage_gravity"])
    if base_info.get("base_stage_self_weights"):
        data["base_stage_self_weights"] = copy.deepcopy(
            base_info["base_stage_self_weights"])
    if base_info.get("base_stage_temperatures"):
        data["base_stage_temperatures"] = copy.deepcopy(
            base_info["base_stage_temperatures"])
    if base_info.get("stage_prestress_evolve"):
        data["stage_prestress_evolve"] = True
        data["stage_times"] = list(base_info.get("stage_times") or [])
    return ActionCombination3DResult(
        data=data, envelopes=envelopes,
        permanent_states=permanent_states, action_states=action_states,
        permanent_keys=tuple(permanent_keys))


def write_action_combination_3d_json(path: str | Path,
                                     result: ActionCombination3DResult) -> Path:
    p = Path(path)
    atomic_write_text(p, json.dumps(result.to_dict(), ensure_ascii=False,
                                    indent=2, allow_nan=False) + "\n")
    return p


# ------------------------------------------------------------------ JSON 工程
_TEMP_KEYS = ("T1", "T2", "A", "B", "H")


def _exact_keys(obj: Any, required: set[str], optional: set[str], label: str) -> None:
    if not isinstance(obj, dict):
        raise ActionCombination3DError(f"{label} 必须是对象")
    missing = sorted(required - set(obj))
    unknown = sorted(set(obj) - required - optional)
    if missing:
        raise ActionCombination3DError(f"{label} 缺少字段：{missing}")
    if unknown:
        raise ActionCombination3DError(f"{label} 含未知字段：{unknown}")


def _normalize_temperature_values(values: Any, label: str) -> dict[str, float]:
    if not isinstance(values, Mapping):
        raise ActionCombination3DError(f"{label} 必须是对象")
    _exact_keys(dict(values), set(_TEMP_KEYS), set(), label)
    try:
        nums = {k: float(values[k]) for k in _TEMP_KEYS}
    except (TypeError, ValueError) as exc:
        raise ActionCombination3DError(f"{label} 的 T1/T2/A/B/H 必须为数值") from exc
    if not all(math.isfinite(v) for v in nums.values()):
        raise ActionCombination3DError(f"{label} 含非有限值")
    if nums["A"] <= 0.0 or nums["H"] <= 0.0:
        raise ActionCombination3DError(f"{label} 需要 A>0 且 H>0")
    if nums["B"] < 0.0 or (nums["B"] > 0.0 and nums["B"] < nums["A"]):
        raise ActionCombination3DError(f"{label} 的 B 必须为 0 或不小于 A")
    return nums


def _normalize_settlement_values(boundary_values: Any, label: str) -> dict[tuple[int, int], float]:
    if not isinstance(boundary_values, Mapping) or not boundary_values:
        raise ActionCombination3DError(f"{label} 不能为空")
    out: dict[tuple[int, int], float] = {}
    for raw_key, raw_val in boundary_values.items():
        try:
            if not isinstance(raw_key, (tuple, list)) or len(raw_key) != 2:
                raise ValueError
            node, dof = raw_key
            if isinstance(node, bool) or isinstance(dof, bool):
                raise ValueError
            node, dof = int(node), int(dof)
            val = float(raw_val)
        except (TypeError, ValueError) as exc:
            raise ActionCombination3DError(
                f"{label} 的键必须为 (node, dof)，值为数值：{raw_key!r}") from exc
        if not (1 <= dof <= 6):
            raise ActionCombination3DError(f"{label} 的 dof={dof} 越界（应为 1~6）")
        if not math.isfinite(val):
            raise ActionCombination3DError(f"{label} 的 ({node}, dof={dof}) 非有限")
        if (node, dof) in out:
            raise ActionCombination3DError(f"{label} 重复定义 ({node}, dof={dof})")
        out[(node, dof)] = val
    return out


def _normalize_live_fields(impact_mode: Any, joint_lane_ids: Any,
                           lane_group_factor: Any, label: str
                           ) -> tuple[str, tuple[int, ...] | None, float]:
    mode = str(impact_mode or "include").strip().lower()
    if mode not in LIVE_IMPACT_MODES:
        raise ActionCombination3DError(f"{label} 的 impact_mode 只能是 include/exclude")
    try:
        group = float(lane_group_factor)
    except (TypeError, ValueError) as exc:
        raise ActionCombination3DError(f"{label} 的 lane_group_factor 必须为数值") from exc
    if not math.isfinite(group) or group <= 0.0:
        raise ActionCombination3DError(f"{label} 的 lane_group_factor 必须为正有限数")
    ids: tuple[int, ...] | None
    if joint_lane_ids is None:
        ids = None
    else:
        if not isinstance(joint_lane_ids, (list, tuple)) or not joint_lane_ids:
            raise ActionCombination3DError(
                f"{label} 的 joint_lane_ids 必须是非空整数数组或 null")
        parsed: list[int] = []
        for i, raw in enumerate(joint_lane_ids):
            if isinstance(raw, bool) or not isinstance(raw, int):
                raise ActionCombination3DError(
                    f"{label} 的 joint_lane_ids[{i}] 必须为整数")
            if raw < 0:
                raise ActionCombination3DError(
                    f"{label} 的 joint_lane_ids[{i}] 不能为负")
            parsed.append(raw)
        if len(parsed) != len(set(parsed)):
            raise ActionCombination3DError(f"{label} 的 joint_lane_ids 重复")
        ids = tuple(parsed)
    if ids is None and abs(group - 1.0) > 1e-15:
        raise ActionCombination3DError(
            f"{label} 的 lane_group_factor 仅能配合 joint_lane_ids 使用")
    return mode, ids, group


def _parse_action_category_3d(a: Mapping[str, Any], default: str, label: str) -> str:
    cat = str(a.get("category", default) or "").strip().lower()
    if cat not in ACTION_CATEGORIES_3D:
        raise ActionCombination3DError(
            f"{label} 的 category {cat!r} 不受支持；可选："
            + "/".join(sorted(ACTION_CATEGORIES_3D)))
    return cat


def _rule_dict(r: CombinationRule) -> dict[str, Any]:
    out = {
        "key": r.key, "name": r.name,
        "permanent_unfavorable": float(r.permanent_unfavorable),
        "permanent_favorable": float(r.permanent_favorable),
        "variable_coefficients": {str(k): float(v)
                                  for k, v in r.variable_coefficients.items()},
        "basis": r.basis, "use": r.use,
    }
    if r.permanent_coefficients:
        out["permanent_coefficients"] = {
            str(k): {str(kk): float(vv) for kk, vv in vv_map.items()}
            for k, vv_map in r.permanent_coefficients.items()
        }
    return out


def _validate_rule_action_keys(
    rules: Sequence[CombinationRule], keys: set[str], *,
    permanent_keys: set[str] | None = None,
) -> None:
    if not rules:
        raise ActionCombination3DError("至少需要一个 CombinationRule")
    seen: set[str] = set()
    for i, r in enumerate(rules):
        if not isinstance(r, CombinationRule):
            raise ActionCombination3DError(f"rules[{i}] 不是 CombinationRule")
        if r.key in seen:
            raise ActionCombination3DError(f"规则 key 重复：{r.key}")
        seen.add(r.key)
        coeffs = set(r.variable_coefficients)
        if coeffs != keys:
            raise ActionCombination3DError(
                f"规则 {r.key} 的可变作用集合不匹配：缺少 {sorted(keys - coeffs)}，"
                f"多余 {sorted(coeffs - keys)}；不使用的作用必须显式给 0 系数")
        if permanent_keys is not None:
            unknown_perm = sorted(set(r.permanent_coefficients) - permanent_keys)
            if unknown_perm:
                raise ActionCombination3DError(
                    f"规则 {r.key} 的 permanent_coefficients 引用了未知永久作用："
                    f"{unknown_perm}；当前永久作用为 {sorted(permanent_keys)}")


def _serialize_static_action_3d(action: Any, key: str, cat: str) -> dict[str, Any]:
    """序列化 3D 温度/沉降/附加荷载作用（梁端与目标响应工程共用）。"""
    if isinstance(action, TemperatureAction3D):
        _validate_case_ids(action.cases, f"温度作用 {key}")
        cases = []
        for c in action.cases:
            vals = _normalize_temperature_values(
                c.values, f"温度状态 {c.state_id}.values")
            els = c.elements
            if els is not None:
                if not isinstance(els, str):
                    raise ActionCombination3DError(
                        f"温度状态 {c.state_id} 的 elements 必须是字符串或 null")
                els = els.strip() or None
            cases.append({"state_id": str(c.state_id), "elements": els,
                          "values": vals})
        return {"kind": "temperature", "key": key,
                "description": action.description, "category": cat,
                "cases": cases}
    if isinstance(action, SettlementAction3D):
        _validate_case_ids(action.cases, f"沉降作用 {key}")
        cases = []
        for c in action.cases:
            vals = _normalize_settlement_values(
                c.boundary_values, f"沉降状态 {c.state_id}")
            cases.append({
                "state_id": str(c.state_id),
                "boundary_values": [
                    {"node": nd, "dof": dof, "value": val}
                    for (nd, dof), val in sorted(vals.items())],
            })
        return {"kind": "settlement", "key": key,
                "description": action.description, "category": cat,
                "cases": cases}
    if isinstance(action, LoadDeltaAction3D):
        _validate_case_ids(action.cases, f"附加荷载作用 {key}")
        cases = []
        for c in action.cases:
            if not c.nodal_loads:
                raise ActionCombination3DError(
                    f"荷载状态 {c.state_id} 至少需要一个节点荷载")
            loads = [_normalize_nodal_load(x).model_dump(mode="json")
                     for x in c.nodal_loads]
            cases.append({"state_id": str(c.state_id), "nodal_loads": loads})
        return {"kind": "load_delta", "key": key,
                "description": action.description, "category": cat,
                "cases": cases}
    raise ActionCombination3DError(
        f"无法序列化静态作用类型：{type(action).__name__}")


def action_project_to_dict(
    permanent_spec: Any,
    actions: Sequence[VariableAction3D],
    rules: Sequence[CombinationRule] | None = None,
    *,
    rule_template: Mapping[str, Any] | None = None,
    permanent_components: Sequence[PermanentLoadComponent3D] | None = None,
) -> dict[str, Any]:
    """把 3D 基准模型、命名作用与显式规则或 JTG 模板序列化。"""
    from model_spec_3d import Lane3D, ModelSpec3D

    if not isinstance(permanent_spec, ModelSpec3D):
        raise ActionCombination3DError("permanent_spec 必须是 ModelSpec3D")
    _validate_base_spec(permanent_spec)
    if not actions:
        raise ActionCombination3DError("actions 必须是非空数组")
    keys: set[str] = set()
    for a in actions:
        key = str(getattr(a, "key", "")).strip()
        if not key:
            raise ActionCombination3DError("可变作用 key 不能为空")
        if key == "G":
            raise ActionCombination3DError("可变作用 key 不能使用保留名 G")
        if key in keys:
            raise ActionCombination3DError(f"作用 key 重复：{key}")
        keys.add(key)
    if (rules is None) == (rule_template is None):
        raise ActionCombination3DError("必须且只能给 rules 或 rule_template 之一")
    norm_components = _validate_permanent_components_3d(
        permanent_spec, permanent_components or (), keys)
    permanent_keys = ["G", *[c.key for c in norm_components]]
    if rules is not None:
        _validate_rule_action_keys(
            rules, keys, permanent_keys=set(permanent_keys))
    else:
        _rules_from_template_3d(
            permanent_spec, actions, rule_template,
            permanent_keys=permanent_keys)

    acts: list[dict[str, Any]] = []
    for action in actions:
        key = str(action.key).strip()
        cat = _action_category(action)
        if cat not in ACTION_CATEGORIES_3D:
            raise ActionCombination3DError(
                f"作用 {key} 的 category {cat!r} 不受支持")
        if isinstance(action, (TemperatureAction3D, SettlementAction3D,
                               LoadDeltaAction3D)):
            acts.append(_serialize_static_action_3d(action, key, cat))
        elif isinstance(action, LiveLoadAction3D):
            lanes = [Lane3D.model_validate(x).model_dump(mode="json")
                     for x in action.lanes]
            mode, ids, group = _normalize_live_fields(
                action.impact_mode, action.joint_lane_ids,
                action.lane_group_factor, f"活载作用 {key}")
            acts.append({
                "kind": "live", "key": key, "description": action.description,
                "category": cat, "impact_mode": mode, "lanes": lanes,
                "joint_lane_ids": None if ids is None else list(ids),
                "lane_group_factor": group,
            })
        else:
            raise ActionCombination3DError(
                f"无法序列化作用类型：{type(action).__name__}")

    out: dict[str, Any] = {
        "schema": ACTION_PROJECT_SCHEMA,
        "schema_version": ACTION_PROJECT_VERSION,
        "permanent_spec": permanent_spec.model_dump(mode="json"),
        "actions": acts,
    }
    if norm_components:
        out["permanent_components"] = [{
            "key": c.key, "description": c.description,
            "nodal_loads": [_normalize_nodal_load(x).model_dump(mode="json")
                            for x in c.nodal_loads],
        } for c in norm_components]
    if rules is not None:
        out["rules"] = [_rule_dict(r) for r in rules]
    else:
        out["rule_template"] = copy.deepcopy(dict(rule_template or {}))
    return out


def _load_temperature_case_3d(obj: Any, label: str) -> TemperatureProfileCase3D:
    _exact_keys(obj, {"state_id", "values"}, {"elements"}, label)
    sid = str(obj["state_id"]).strip()
    if not sid:
        raise ActionCombination3DError(f"{label} 的 state_id 不能为空")
    vals = _normalize_temperature_values(obj["values"], f"{label}.values")
    raw_els = obj.get("elements")
    if raw_els is not None and not isinstance(raw_els, str):
        raise ActionCombination3DError(f"{label} 的 elements 必须是字符串或 null")
    els = (raw_els.strip() or None) if isinstance(raw_els, str) else None
    return TemperatureProfileCase3D(sid, vals, els)


def _load_settlement_case_3d(obj: Any, label: str) -> SettlementCase3D:
    _exact_keys(obj, {"state_id", "boundary_values"}, set(), label)
    sid = str(obj["state_id"]).strip()
    if not sid:
        raise ActionCombination3DError(f"{label} 的 state_id 不能为空")
    raw = obj["boundary_values"]
    if not isinstance(raw, list) or not raw:
        raise ActionCombination3DError(f"{label} 的 boundary_values 必须是非空数组")
    vals: dict[tuple[int, int], float] = {}
    for i, item in enumerate(raw):
        ilab = f"{label}.boundary_values[{i}]"
        _exact_keys(item, {"node", "dof", "value"}, set(), ilab)
        try:
            if isinstance(item["node"], bool) or isinstance(item["dof"], bool):
                raise ValueError
            nd, dof = int(item["node"]), int(item["dof"])
            val = float(item["value"])
        except (TypeError, ValueError) as exc:
            raise ActionCombination3DError(f"{ilab} 的 node/dof/value 非法") from exc
        if not (1 <= dof <= 6) or not math.isfinite(val):
            raise ActionCombination3DError(f"{ilab} 的 dof/value 非法")
        if (nd, dof) in vals:
            raise ActionCombination3DError(f"{label} 重复定义 ({nd}, dof={dof})")
        vals[(nd, dof)] = val
    return SettlementCase3D(sid, vals)


@dataclass(frozen=True)
class ActionProject3D:
    """已校验的 3D 命名作用工程（含可选永久分量）。"""

    spec: Any
    actions: tuple[VariableAction3D, ...]
    rules: tuple[CombinationRule, ...]
    permanent_components: tuple[PermanentLoadComponent3D, ...] = ()


def _load_permanent_component_3d(obj: Any, label: str) -> PermanentLoadComponent3D:
    _exact_keys(obj, {"key"}, {"description", "nodal_loads"}, label)
    key = str(obj["key"]).strip()
    if not key:
        raise ActionCombination3DError(f"{label} 的 key 不能为空")
    raw_loads = obj.get("nodal_loads", [])
    if not isinstance(raw_loads, list) or not raw_loads:
        raise ActionCombination3DError(f"{label} 的 nodal_loads 必须是非空数组")
    loads = tuple(_normalize_nodal_load(x) for x in raw_loads)
    return PermanentLoadComponent3D(
        key=key, nodal_loads=loads, description=str(obj.get("description", "")))


def _load_action_project_obj_3d(obj: Any) -> tuple[
        Any, list[VariableAction3D], list[CombinationRule],
        list[PermanentLoadComponent3D]]:
    from model_spec_3d import Lane3D, ModelSpec3D

    _exact_keys(obj, {"schema", "schema_version", "permanent_spec", "actions"},
                {"rules", "rule_template", "permanent_components"},
                "3D 作用组合工程")
    if obj["schema"] != ACTION_PROJECT_SCHEMA:
        raise ActionCombination3DError(
            f"不是 {ACTION_PROJECT_SCHEMA} 工程：{obj['schema']!r}")
    if isinstance(obj["schema_version"], bool) or obj["schema_version"] != ACTION_PROJECT_VERSION:
        raise ActionCombination3DError(
            f"不支持的作用组合工程版本：{obj['schema_version']!r}")
    try:
        spec = ModelSpec3D.model_validate(obj["permanent_spec"])
    except Exception as exc:  # noqa: BLE001 - pydantic 错误统一转成领域错误
        raise ActionCombination3DError(f"permanent_spec 校验失败：{exc}") from exc
    _validate_base_spec(spec)
    node_ids = {int(n.id) for n in spec.nodes}

    raw_comps = obj.get("permanent_components", [])
    if not isinstance(raw_comps, list):
        raise ActionCombination3DError("permanent_components 必须是数组")
    parsed_comps = [_load_permanent_component_3d(c, f"permanent_components[{i}]")
                    for i, c in enumerate(raw_comps)]

    raw_actions = obj["actions"]
    if not isinstance(raw_actions, list) or not raw_actions:
        raise ActionCombination3DError("actions 必须是非空数组")
    actions: list[VariableAction3D] = []
    seen_keys: set[str] = set()
    for i, a in enumerate(raw_actions):
        if not isinstance(a, dict):
            raise ActionCombination3DError(f"actions[{i}] 必须是对象")
        kind = str(a.get("kind", "")).strip().lower()
        key = str(a.get("key", "")).strip()
        if not key:
            raise ActionCombination3DError(f"actions[{i}] 缺少 key")
        if key == "G":
            raise ActionCombination3DError(f"actions[{i}] 不能使用保留名 G")
        if key in seen_keys:
            raise ActionCombination3DError(f"作用 key 重复：{key}")
        seen_keys.add(key)
        desc = str(a.get("description", ""))
        label = f"作用 {key}"
        if kind == "temperature":
            _exact_keys(a, {"kind", "key", "cases"}, {"description", "category"}, label)
            cases = a["cases"]
            if not isinstance(cases, list) or not cases:
                raise ActionCombination3DError(f"{label} 的 cases 必须是非空数组")
            parsed_t = tuple(_load_temperature_case_3d(c, f"{label}.cases[{j}]")
                             for j, c in enumerate(cases))
            _validate_case_ids(parsed_t, label)
            actions.append(TemperatureAction3D(
                key, parsed_t, desc, _parse_action_category_3d(a, "temperature", label)))
        elif kind == "settlement":
            _exact_keys(a, {"kind", "key", "cases"}, {"description", "category"}, label)
            cases = a["cases"]
            if not isinstance(cases, list) or not cases:
                raise ActionCombination3DError(f"{label} 的 cases 必须是非空数组")
            parsed_s = tuple(_load_settlement_case_3d(c, f"{label}.cases[{j}]")
                             for j, c in enumerate(cases))
            _validate_case_ids(parsed_s, label)
            actions.append(SettlementAction3D(
                key, parsed_s, desc,
                _parse_action_category_3d(a, "settlement_concrete", label)))
        elif kind == "load_delta":
            _exact_keys(a, {"kind", "key", "cases"}, {"description", "category"}, label)
            cases = a["cases"]
            if not isinstance(cases, list) or not cases:
                raise ActionCombination3DError(f"{label} 的 cases 必须是非空数组")
            parsed_l: list[NodalLoadCase3D] = []
            for j, c in enumerate(cases):
                clab = f"{label}.cases[{j}]"
                _exact_keys(c, {"state_id", "nodal_loads"}, set(), clab)
                sid = str(c["state_id"]).strip()
                if not sid:
                    raise ActionCombination3DError(f"{clab} 的 state_id 不能为空")
                raw_loads = c["nodal_loads"]
                if not isinstance(raw_loads, list) or not raw_loads:
                    raise ActionCombination3DError(f"{clab} 的 nodal_loads 必须是非空数组")
                loads = tuple(_normalize_nodal_load(x) for x in raw_loads)
                for ld in loads:
                    if int(ld.node) not in node_ids:
                        raise ActionCombination3DError(
                            f"{clab} 的节点荷载引用不存在节点 {ld.node}")
                parsed_l.append(NodalLoadCase3D(sid, loads))
            _validate_case_ids(parsed_l, label)
            actions.append(LoadDeltaAction3D(
                key, tuple(parsed_l), desc,
                _parse_action_category_3d(a, "other", label)))
        elif kind == "live":
            _exact_keys(a, {"kind", "key"},
                        {"description", "lanes", "category", "impact_mode",
                         "joint_lane_ids", "lane_group_factor"}, label)
            raw_lanes = a.get("lanes", [])
            if not isinstance(raw_lanes, list):
                raise ActionCombination3DError(f"{label} 的 lanes 必须是数组")
            try:
                lanes = tuple(Lane3D.model_validate(x) for x in raw_lanes)
            except Exception as exc:  # noqa: BLE001
                raise ActionCombination3DError(f"{label} 的 lanes 格式非法：{exc}") from exc
            mode, ids, group = _normalize_live_fields(
                a.get("impact_mode", "include"), a.get("joint_lane_ids"),
                a.get("lane_group_factor", 1.0), label)
            actions.append(LiveLoadAction3D(
                key=key, lanes=lanes, description=desc,
                category=_parse_action_category_3d(a, "vehicle", label),
                impact_mode=mode, joint_lane_ids=ids, lane_group_factor=group))
        else:
            raise ActionCombination3DError(f"未知作用 kind：{kind!r}")

    components = _validate_permanent_components_3d(spec, parsed_comps, seen_keys)
    permanent_keys = ["G", *[c.key for c in components]]

    has_rules, has_template = "rules" in obj, "rule_template" in obj
    if has_rules == has_template:
        raise ActionCombination3DError(
            "3D 作用组合工程必须且只能给 rules 或 rule_template 之一")
    if has_rules:
        raw_rules = obj["rules"]
        if not isinstance(raw_rules, list) or not raw_rules:
            raise ActionCombination3DError("rules 必须是非空数组")
        rules: list[CombinationRule] = []
        seen_rules: set[str] = set()
        for i, r in enumerate(raw_rules):
            rlab = f"rules[{i}]"
            _exact_keys(r, {"key", "name", "permanent_unfavorable",
                            "permanent_favorable", "variable_coefficients", "basis"},
                        {"use", "permanent_coefficients"}, rlab)
            rk = str(r["key"]).strip()
            if not rk or rk in seen_rules:
                raise ActionCombination3DError(f"{rlab} 的 key 为空或重复：{rk!r}")
            seen_rules.add(rk)
            vc = r["variable_coefficients"]
            if not isinstance(vc, dict):
                raise ActionCombination3DError(f"{rlab} 的 variable_coefficients 必须是对象")
            try:
                rule = CombinationRule(
                    key=rk, name=str(r["name"]),
                    permanent_unfavorable=float(r["permanent_unfavorable"]),
                    permanent_favorable=float(r["permanent_favorable"]),
                    variable_coefficients={str(k): float(v) for k, v in vc.items()},
                    basis=str(r["basis"]), use=str(r.get("use", "")),
                    permanent_coefficients=r.get("permanent_coefficients", {}))
            except (TypeError, ValueError) as exc:
                raise ActionCombination3DError(f"{rlab} 规则非法：{exc}") from exc
            rules.append(rule)
        _validate_rule_action_keys(
            rules, seen_keys, permanent_keys=set(permanent_keys))
    else:
        rules = _rules_from_template_3d(
            spec, actions, obj["rule_template"], permanent_keys=permanent_keys)
    return spec, actions, rules, components


def load_action_project_3d_bundle(
    source: str | Path | Mapping[str, Any],
) -> ActionProject3D:
    """读取 3D 工程并保留永久分量等全部字段。"""
    if isinstance(source, Mapping):
        obj = copy.deepcopy(dict(source))
    else:
        obj = json.loads(Path(source).read_text(encoding="utf-8"))
    spec, actions, rules, components = _load_action_project_obj_3d(obj)
    return ActionProject3D(
        spec=spec, actions=tuple(actions), rules=tuple(rules),
        permanent_components=tuple(components))


def load_action_project_3d(
    source: str | Path | Mapping[str, Any],
) -> tuple[Any, list[VariableAction3D], list[CombinationRule]]:
    """读取 bridgestudio.action_cases_3d v1 JSON/对象，返回 (ModelSpec3D, actions, rules)。

    工程含 ``permanent_components`` 时改用 ``load_action_project_3d_bundle()``。
    """
    bundle = load_action_project_3d_bundle(source)
    if bundle.permanent_components:
        raise ActionCombination3DError(
            "工程含 permanent_components；请改用 load_action_project_3d_bundle() "
            "或 run_action_project_3d() 以保留永久分量")
    return bundle.spec, list(bundle.actions), list(bundle.rules)


def run_action_project_3d(
    project: str | Path | Mapping[str, Any],
    out_dir: str | Path,
    output_path: str | Path | None = None,
    *,
    timeout: float = 120.0,
    max_states: int = 200_000,
) -> ActionCombination3DResult:
    """一键运行 3D 命名作用工程；可选原子写审计 JSON。"""
    bundle = load_action_project_3d_bundle(project)
    result = solve_action_combinations_3d(
        bundle.spec, list(bundle.actions), list(bundle.rules), out_dir,
        timeout=timeout, max_states=max_states,
        permanent_components=list(bundle.permanent_components))
    if output_path is not None:
        write_action_combination_3d_json(output_path, result)
    return result


_RESPONSE_SCAN_OPTIONAL_KEYS = (
    "direction", "speed_mps", "step_x_m", "y_fixed_m", "mode",
    "interpolation", "target_count", "component_count", "note",
    "x_positions", "time_s", "contact_patch", "extremes",
)


def _serialize_vehicle_response_scan(scan: Mapping[str, Any]) -> dict[str, Any]:
    from surface_load_3d import surface_state_effect_states

    comps, cmap = _validate_response_scan(scan)
    case_name = str(scan.get("case") or "").strip()
    if not case_name:
        raise ActionCombination3DError("state_scan 缺少非空 case 名称")
    try:
        states = surface_state_effect_states(scan)
    except ValueError as exc:
        raise ActionCombination3DError(f"state_scan 非法：{exc}") from exc
    if not states:
        raise ActionCombination3DError("state_scan 不含任何状态")
    tracer: list[list[float]] = []
    for i, row in enumerate(scan.get("tracer") or []):
        if not isinstance(row, (list, tuple)) or len(row) != 1 + len(comps):
            raise ActionCombination3DError(f"state_scan.tracer[{i}] 长度非法")
        nums = []
        for raw in row:
            if isinstance(raw, bool):
                raise ActionCombination3DError(f"state_scan.tracer[{i}] 含布尔值")
            try:
                val = float(raw)
            except (TypeError, ValueError) as exc:
                raise ActionCombination3DError(f"state_scan.tracer[{i}] 非数值") from exc
            if not math.isfinite(val):
                raise ActionCombination3DError(f"state_scan.tracer[{i}] 含非有限值")
            nums.append(val)
        tracer.append(nums)
    out: dict[str, Any] = {
        "case": case_name, "status": "ok",
        "simultaneous_positions": True,
        "components": list(comps),
        "component_map": copy.deepcopy(cmap),
        "tracer": tracer,
    }
    for key in _RESPONSE_SCAN_OPTIONAL_KEYS:
        if key in scan and scan[key] is not None:
            value = copy.deepcopy(scan[key])
            try:
                json.dumps(value, ensure_ascii=False, allow_nan=False)
            except (TypeError, ValueError) as exc:
                raise ActionCombination3DError(
                    f"state_scan.{key} 不是可序列化 JSON 有限值") from exc
            out[key] = value
    return out


def _serialize_vehicle_scan_action_3d(action: VehicleScanAction3D) -> dict[str, Any]:
    key = str(action.key).strip()
    if not key or key == "G":
        raise ActionCombination3DError("车辆作用 key 不能为空或保留名 G")
    mode = str(action.impact_mode or "include").strip().lower()
    if mode not in LIVE_IMPACT_MODES:
        raise ActionCombination3DError(
            f"车辆作用 {key} 的 impact_mode 只能是 include/exclude")
    cat = _action_category(action)
    if cat not in ACTION_CATEGORIES_3D:
        raise ActionCombination3DError(
            f"作用 {key} 的 category {cat!r} 不受支持")
    scans = list(action.scans or ())
    if not scans:
        raise ActionCombination3DError(f"车辆作用 {key} 至少需要一个 state_scan")
    canonical: list[dict[str, Any]] = []
    for i, scan in enumerate(scans):
        try:
            canonical.append(_serialize_vehicle_response_scan(scan))
        except ActionCombination3DError as exc:
            raise ActionCombination3DError(
                f"车辆作用 {key} 的第 {i + 1} 个 state_scan 非法：{exc}") from exc
    checked = VehicleScanAction3D(
        key=key, scans=tuple(canonical), description=str(action.description or ""),
        category=cat, impact_mode=mode)
    _prepare_vehicle_scan_action_3d(checked)
    return {
        "kind": "vehicle_scan", "key": key,
        "description": str(action.description or ""),
        "category": cat, "impact_mode": mode, "scans": canonical,
    }


def vehicle_response_project_to_dict(
    permanent_spec: Any,
    actions: Sequence[VariableAction3D],
    rules: Sequence[CombinationRule] | None = None,
    *,
    rule_template: Mapping[str, Any] | None = None,
    permanent_components: Sequence[PermanentLoadComponent3D] | None = None,
) -> dict[str, Any]:
    """把 3D 目标响应组合（含已算 state_scan）序列化为可审计工程 JSON。

    必须且只能给显式 ``rules`` 或 JTG D60-2015 ``rule_template`` 之一。
    """
    from model_spec_3d import ModelSpec3D

    if not isinstance(permanent_spec, ModelSpec3D):
        raise ActionCombination3DError("permanent_spec 必须是 ModelSpec3D")
    _validate_base_spec(permanent_spec)
    if not actions:
        raise ActionCombination3DError("actions 必须是非空数组")
    if (rules is None) == (rule_template is None):
        raise ActionCombination3DError(
            "车辆响应工程必须且只能给 rules 或 rule_template 之一")
    keys: list[str] = []
    has_vehicle = False
    for a in actions:
        key = str(getattr(a, "key", "")).strip()
        if not key:
            raise ActionCombination3DError("可变作用 key 不能为空")
        if key == "G":
            raise ActionCombination3DError("可变作用 key 不能使用保留名 G")
        if key in keys:
            raise ActionCombination3DError(f"作用 key 重复：{key}")
        if isinstance(a, LiveLoadAction3D):
            raise ActionCombination3DError(
                "目标响应工程不支持 LiveLoadAction3D；请用 VehicleScanAction3D")
        if isinstance(a, VehicleScanAction3D):
            has_vehicle = True
        elif not isinstance(a, (TemperatureAction3D, SettlementAction3D,
                                LoadDeltaAction3D)):
            raise ActionCombination3DError(
                f"无法序列化作用类型：{type(a).__name__}")
        cat = _action_category(a)
        if cat not in ACTION_CATEGORIES_3D:
            raise ActionCombination3DError(
                f"作用 {key} 的 category {cat!r} 不受支持")
        keys.append(key)
    if not has_vehicle:
        raise ActionCombination3DError(
            "目标响应工程至少需要一个 VehicleScanAction3D")
    norm_components = _validate_permanent_components_3d(
        permanent_spec, permanent_components or (), set(keys))
    permanent_keys = ["G", *[c.key for c in norm_components]]
    if rules is not None:
        if not rules:
            raise ActionCombination3DError("rules 必须是非空数组")
        _validate_rule_action_keys(
            rules, set(keys), permanent_keys=set(permanent_keys))
        resolved_rules = list(rules)
    else:
        resolved_rules = _rules_from_template_response_3d(
            actions, rule_template, permanent_keys=permanent_keys)
    acts: list[dict[str, Any]] = []
    for action in actions:
        key = str(action.key).strip()
        cat = _action_category(action)
        if isinstance(action, VehicleScanAction3D):
            acts.append(_serialize_vehicle_scan_action_3d(action))
        else:
            acts.append(_serialize_static_action_3d(action, key, cat))
    out: dict[str, Any] = {
        "schema": VEHICLE_RESPONSE_PROJECT_SCHEMA,
        "schema_version": VEHICLE_RESPONSE_PROJECT_VERSION,
        "permanent_spec": permanent_spec.model_dump(mode="json"),
        "actions": acts,
    }
    if norm_components:
        out["permanent_components"] = [{
            "key": c.key, "description": c.description,
            "nodal_loads": [_normalize_nodal_load(x).model_dump(mode="json")
                            for x in c.nodal_loads],
        } for c in norm_components]
    if rules is not None:
        out["rules"] = [_rule_dict(r) for r in resolved_rules]
    else:
        out["rule_template"] = copy.deepcopy(dict(rule_template or {}))
    return out


def _load_vehicle_scan_action_3d(obj: Mapping[str, Any], key: str,
                                 desc: str, label: str) -> VehicleScanAction3D:
    _exact_keys(obj, {"kind", "key", "scans"},
                {"description", "category", "impact_mode"}, label)
    raw_scans = obj.get("scans")
    if not isinstance(raw_scans, list) or not raw_scans:
        raise ActionCombination3DError(f"{label} 的 scans 必须是非空数组")
    canonical: list[dict[str, Any]] = []
    for j, scan in enumerate(raw_scans):
        if not isinstance(scan, Mapping):
            raise ActionCombination3DError(f"{label}.scans[{j}] 必须是对象")
        try:
            canonical.append(_serialize_vehicle_response_scan(scan))
        except ActionCombination3DError as exc:
            raise ActionCombination3DError(f"{label}.scans[{j}] 非法：{exc}") from exc
    action = VehicleScanAction3D(
        key=key, scans=tuple(canonical), description=desc,
        category=_parse_action_category_3d(obj, "vehicle", label),
        impact_mode=str(obj.get("impact_mode", "include")).strip().lower())
    _prepare_vehicle_scan_action_3d(action)
    return action


def _load_vehicle_response_action_3d(
    obj: Mapping[str, Any], kind: str, key: str, desc: str, label: str,
    node_ids: set[int],
) -> VariableAction3D:
    if kind == "temperature":
        _exact_keys(obj, {"kind", "key", "cases"},
                    {"description", "category"}, label)
        cases = obj.get("cases")
        if not isinstance(cases, list) or not cases:
            raise ActionCombination3DError(f"{label} 的 cases 必须是非空数组")
        parsed = tuple(_load_temperature_case_3d(c, f"{label}.cases[{j}]")
                       for j, c in enumerate(cases))
        _validate_case_ids(parsed, label)
        return TemperatureAction3D(
            key, parsed, desc, _parse_action_category_3d(obj, "temperature", label))
    if kind == "settlement":
        _exact_keys(obj, {"kind", "key", "cases"},
                    {"description", "category"}, label)
        cases = obj.get("cases")
        if not isinstance(cases, list) or not cases:
            raise ActionCombination3DError(f"{label} 的 cases 必须是非空数组")
        parsed_s = tuple(_load_settlement_case_3d(c, f"{label}.cases[{j}]")
                         for j, c in enumerate(cases))
        _validate_case_ids(parsed_s, label)
        return SettlementAction3D(
            key, parsed_s, desc,
            _parse_action_category_3d(obj, "settlement_concrete", label))
    if kind == "load_delta":
        _exact_keys(obj, {"kind", "key", "cases"},
                    {"description", "category"}, label)
        cases = obj.get("cases")
        if not isinstance(cases, list) or not cases:
            raise ActionCombination3DError(f"{label} 的 cases 必须是非空数组")
        parsed_l: list[NodalLoadCase3D] = []
        for j, c in enumerate(cases):
            clab = f"{label}.cases[{j}]"
            _exact_keys(c, {"state_id", "nodal_loads"}, set(), clab)
            sid = str(c["state_id"]).strip()
            if not sid:
                raise ActionCombination3DError(f"{clab} 的 state_id 不能为空")
            raw_loads = c["nodal_loads"]
            if not isinstance(raw_loads, list) or not raw_loads:
                raise ActionCombination3DError(f"{clab} 的 nodal_loads 必须是非空数组")
            loads = tuple(_normalize_nodal_load(x) for x in raw_loads)
            for ld in loads:
                if int(ld.node) not in node_ids:
                    raise ActionCombination3DError(
                        f"{clab} 的节点荷载引用不存在节点 {ld.node}")
            parsed_l.append(NodalLoadCase3D(sid, loads))
        _validate_case_ids(parsed_l, label)
        return LoadDeltaAction3D(
            key, tuple(parsed_l), desc,
            _parse_action_category_3d(obj, "other", label))
    if kind == "vehicle_scan":
        return _load_vehicle_scan_action_3d(obj, key, desc, label)
    if kind == "live":
        raise ActionCombination3DError(
            f"{label} 使用了 live 梁端活载；目标响应工程请改用 vehicle_scan")
    raise ActionCombination3DError(f"未知作用 kind：{kind!r}")


@dataclass(frozen=True)
class VehicleResponseProject3D:
    """已校验的 3D 车辆目标响应工程（含可选永久分量）。"""

    spec: Any
    actions: tuple[VariableAction3D, ...]
    rules: tuple[CombinationRule, ...]
    permanent_components: tuple[PermanentLoadComponent3D, ...] = ()


def _load_vehicle_response_project_obj_3d(obj: Any) -> tuple[
        Any, list[VariableAction3D], list[CombinationRule],
        list[PermanentLoadComponent3D]]:
    from model_spec_3d import ModelSpec3D

    _exact_keys(obj, {"schema", "schema_version", "permanent_spec", "actions"},
                {"rules", "rule_template", "permanent_components"},
                "3D 车辆响应组合工程")
    if obj["schema"] != VEHICLE_RESPONSE_PROJECT_SCHEMA:
        raise ActionCombination3DError(
            f"不是 {VEHICLE_RESPONSE_PROJECT_SCHEMA} 工程：{obj['schema']!r}")
    if isinstance(obj["schema_version"], bool) or \
            obj["schema_version"] != VEHICLE_RESPONSE_PROJECT_VERSION:
        raise ActionCombination3DError(
            f"不支持的车辆响应工程版本：{obj['schema_version']!r}")
    try:
        spec = ModelSpec3D.model_validate(obj["permanent_spec"])
    except Exception as exc:  # noqa: BLE001
        raise ActionCombination3DError(f"permanent_spec 校验失败：{exc}") from exc
    _validate_base_spec(spec)
    node_ids = {int(n.id) for n in spec.nodes}
    raw_comps = obj.get("permanent_components", [])
    if not isinstance(raw_comps, list):
        raise ActionCombination3DError("permanent_components 必须是数组")
    parsed_comps = [_load_permanent_component_3d(c, f"permanent_components[{i}]")
                    for i, c in enumerate(raw_comps)]
    raw_actions = obj["actions"]
    if not isinstance(raw_actions, list) or not raw_actions:
        raise ActionCombination3DError("actions 必须是非空数组")
    actions: list[VariableAction3D] = []
    seen_keys: set[str] = set()
    has_vehicle = False
    for i, a in enumerate(raw_actions):
        if not isinstance(a, Mapping):
            raise ActionCombination3DError(f"actions[{i}] 必须是对象")
        kind = str(a.get("kind", "")).strip().lower()
        key = str(a.get("key", "")).strip()
        if not key:
            raise ActionCombination3DError(f"actions[{i}] 缺少 key")
        if key == "G":
            raise ActionCombination3DError(f"actions[{i}] 不能使用保留名 G")
        if key in seen_keys:
            raise ActionCombination3DError(f"作用 key 重复：{key}")
        seen_keys.add(key)
        desc = str(a.get("description", ""))
        action = _load_vehicle_response_action_3d(
            a, kind, key, desc, f"作用 {key}", node_ids)
        if isinstance(action, VehicleScanAction3D):
            has_vehicle = True
        actions.append(action)
    if not has_vehicle:
        raise ActionCombination3DError("目标响应工程至少需要一个 vehicle_scan 作用")
    components = _validate_permanent_components_3d(spec, parsed_comps, seen_keys)
    permanent_keys = ["G", *[c.key for c in components]]
    has_rules, has_template = "rules" in obj, "rule_template" in obj
    if has_rules == has_template:
        raise ActionCombination3DError(
            "车辆响应工程必须且只能给 rules 或 rule_template 之一")
    if has_template:
        rules = _rules_from_template_response_3d(
            actions, obj["rule_template"], permanent_keys=permanent_keys)
    else:
        raw_rules = obj.get("rules")
        if not isinstance(raw_rules, list) or not raw_rules:
            raise ActionCombination3DError("rules 必须是非空数组")
        rules = []
        seen_rules: set[str] = set()
        for i, r in enumerate(raw_rules):
            rlab = f"rules[{i}]"
            _exact_keys(r, {"key", "name", "permanent_unfavorable",
                            "permanent_favorable", "variable_coefficients", "basis"},
                        {"use", "permanent_coefficients"}, rlab)
            rk = str(r["key"]).strip()
            if not rk or rk in seen_rules:
                raise ActionCombination3DError(f"{rlab} 的 key 为空或重复：{rk!r}")
            seen_rules.add(rk)
            vc = r["variable_coefficients"]
            if not isinstance(vc, dict):
                raise ActionCombination3DError(f"{rlab} 的 variable_coefficients 必须是对象")
            try:
                rule = CombinationRule(
                    key=rk, name=str(r["name"]),
                    permanent_unfavorable=float(r["permanent_unfavorable"]),
                    permanent_favorable=float(r["permanent_favorable"]),
                    variable_coefficients={str(k): float(v) for k, v in vc.items()},
                    basis=str(r["basis"]), use=str(r.get("use", "")),
                    permanent_coefficients=r.get("permanent_coefficients", {}))
            except (TypeError, ValueError) as exc:
                raise ActionCombination3DError(f"{rlab} 规则非法：{exc}") from exc
            rules.append(rule)
        _validate_rule_action_keys(
            rules, seen_keys, permanent_keys=set(permanent_keys))
    return spec, actions, rules, components


def load_vehicle_response_project_3d_bundle(
    source: str | Path | Mapping[str, Any],
) -> VehicleResponseProject3D:
    """读取 3D 目标响应工程并保留永久分量等全部字段。"""
    if isinstance(source, Mapping):
        obj = copy.deepcopy(dict(source))
    else:
        obj = json.loads(Path(source).read_text(encoding="utf-8"))
    spec, actions, rules, components = _load_vehicle_response_project_obj_3d(obj)
    return VehicleResponseProject3D(
        spec=spec, actions=tuple(actions), rules=tuple(rules),
        permanent_components=tuple(components))


def load_vehicle_response_project_3d(
    source: str | Path | Mapping[str, Any],
) -> tuple[Any, list[VariableAction3D], list[CombinationRule]]:
    """读取 bridgestudio.vehicle_response_cases_3d v1 工程。

    工程含 ``permanent_components`` 时改用
    ``load_vehicle_response_project_3d_bundle()``。
    """
    bundle = load_vehicle_response_project_3d_bundle(source)
    if bundle.permanent_components:
        raise ActionCombination3DError(
            "工程含 permanent_components；请改用 "
            "load_vehicle_response_project_3d_bundle() 或 "
            "run_vehicle_response_project_3d() 以保留永久分量")
    return bundle.spec, list(bundle.actions), list(bundle.rules)


def run_vehicle_response_project_3d(
    project: str | Path | Mapping[str, Any],
    out_dir: str | Path,
    output_path: str | Path | None = None,
    *,
    timeout: float = 120.0,
    max_states: int = 200_000,
) -> VehicleResponseCombination3DResult:
    """一键运行 3D 车辆目标响应工程；可选原子写审计 JSON。"""
    bundle = load_vehicle_response_project_3d_bundle(project)
    result = combine_vehicle_response_actions_3d(
        bundle.spec, list(bundle.actions), list(bundle.rules), out_dir,
        timeout=timeout, max_states=max_states,
        permanent_components=list(bundle.permanent_components))
    if output_path is not None:
        atomic_write_text(
            Path(output_path),
            json.dumps(result.to_dict(), ensure_ascii=False, indent=2,
                       allow_nan=False) + "\n")
    return result


def _cli(argv: Sequence[str] | None = None) -> int:
    import argparse
    ap = argparse.ArgumentParser(
        description="BridgeStudio 3D 命名作用/车辆目标响应完整状态组合")
    ap.add_argument("project", help=(
        "bridgestudio.action_cases_3d 或 "
        "bridgestudio.vehicle_response_cases_3d v1 JSON"))
    ap.add_argument("-o", "--output", required=True, help="输出 3D 组合包络审计 JSON")
    ap.add_argument("--work-dir", default=None,
                    help="各作用求解工作目录（默认输出旁 _work）")
    ap.add_argument("--timeout", type=float, default=120.0)
    ap.add_argument("--max-states", type=int, default=200_000)
    ap.add_argument("--report-dir", default=None,
                    help="另写 HTML/DOCX/CSV 四出口计算书目录（默认不写）")
    ap.add_argument("--report-stem", default="action_combination_3d")
    ap.add_argument("--report-pdf", action="store_true",
                    help="计算书额外生成 PDF（需要本机浏览器）")
    ap.add_argument("--report-max-rows", type=int, default=1000)
    args = ap.parse_args(argv)
    out = Path(args.output)
    work = (Path(args.work_dir) if args.work_dir else
            out.resolve().parent / (out.stem + "_work"))
    is_response = False
    try:
        raw_obj = json.loads(Path(args.project).read_text(encoding="utf-8"))
        is_response = (isinstance(raw_obj, dict) and
                       raw_obj.get("schema") == VEHICLE_RESPONSE_PROJECT_SCHEMA)
        if is_response:
            result = run_vehicle_response_project_3d(
                args.project, work, out, timeout=args.timeout,
                max_states=args.max_states)
        else:
            result = run_action_project_3d(
                args.project, work, out, timeout=args.timeout,
                max_states=args.max_states)
        if args.report_dir:
            from action_combination_report import write_action_combination_report
            paths = write_action_combination_report(
                result, args.report_dir, stem=args.report_stem,
                pdf=args.report_pdf, max_control_rows=args.report_max_rows)
            print("已写出计算书：" + "，".join(f"{k}={v}" for k, v in paths.items()))
    except (OSError, UnicodeError, json.JSONDecodeError, RuntimeError,
            ActionCombination3DError, ValueError) as exc:
        print(f"失败：{type(exc).__name__}: {exc}")
        return 1
    if is_response:
        print(f"OK：{len(result.components)} 个响应目标 × "
              f"{len(result.data['rules'])} 条规则 -> {out}")
    else:
        print(f"OK：{len(result.data['sections'])} 个梁端 × "
              f"{len(result.data['rules'])} 条规则 -> {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(_cli())
