"""2D 命名作用工况与完整状态组合（线性静力，opt-in）。

本模块把“结构 + 永久作用”基准和若干命名可变作用（活载、日照折线温度、支座
沉降、附加节点/单元荷载）分别送入 FEM-Eigen 求解，再利用线性叠加隔离每个
可变作用，最后调用 ``load_combination.combine_rules`` 在同一组完整响应状态上
做组合。每个状态同时包含 N / My / Vz 以及由同一截面属性换算的线性应力分量，
不会把不同加载位置的分量极值拼成伪并发工况。

边界：仅支持非施工阶段、``analysis='LINEAR'``、且不含 CABLE/STRUT 活动集的
二维模型；规范组合系数由调用方以 ``CombinationRule`` 显式给出并写 basis，
本模块不猜系数。
"""
from __future__ import annotations

import copy
import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping, Sequence, Union

from artifact_lineage import atomic_write_text
from load_combination import CombinationRule, CombinedEnvelope, EffectState, combine_rules

ACTION_COMBINATION_SCHEMA = "bridgestudio.action_combination_2d"
ACTION_COMBINATION_VERSION = 1
ACTION_BASIS = "linear_elastic_2d_action_superposition"


class ActionCombinationError(ValueError):
    """命名作用定义、模型前提或解结果不自洽；不做静默补零/近似。"""


@dataclass(frozen=True)
class TemperatureProfileCase2D:
    """同一温度作用下的一个完整状态（如正温差/反温差）。"""

    state_id: str
    values: Mapping[str, Any]
    elements: str = "ALL"


@dataclass(frozen=True)
class TemperatureAction2D:
    key: str
    cases: tuple[TemperatureProfileCase2D, ...]
    description: str = ""


@dataclass(frozen=True)
class SettlementCase2D:
    """一个支座沉降布置；键为 (node, dof)，值为相对基准的位移增量。"""

    state_id: str
    boundary_values: Mapping[tuple[int, int], float]


@dataclass(frozen=True)
class SettlementAction2D:
    key: str
    cases: tuple[SettlementCase2D, ...]
    description: str = ""


@dataclass(frozen=True)
class LoadDeltaCase2D:
    """在永久作用基准上追加的节点/单元荷载状态。"""

    state_id: str
    nodal_loads: tuple[Any, ...] = ()
    elem_loads: tuple[Any, ...] = ()


@dataclass(frozen=True)
class LoadDeltaAction2D:
    key: str
    cases: tuple[LoadDeltaCase2D, ...]
    description: str = ""


@dataclass(frozen=True)
class LiveLoadAction2D:
    """把模型车道荷载作为完整状态活载作用；空 lanes 使用基准模型车道。"""

    key: str = "Q"
    lanes: tuple[Any, ...] = ()
    description: str = ""


VariableAction2D = Union[
    TemperatureAction2D, SettlementAction2D, LoadDeltaAction2D, LiveLoadAction2D
]


@dataclass
class ActionCombinationResult:
    """组合结果容器；``data`` 可直接 JSON 序列化。"""

    data: dict[str, Any]
    envelopes: dict[tuple[int, str], dict[str, CombinedEnvelope]] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return copy.deepcopy(self.data)


def _kind_value(kind: Any) -> str:
    return str(getattr(kind, "value", kind)).upper()


def _elem_kind_map(spec: Any) -> dict[int, str]:
    return {int(t.id): _kind_value(t.kind) for t in getattr(spec, "elem_types", []) or []}


def _section_for_elem(spec: Any, elem_id: int) -> Any:
    by_id = {int(t.id): t for t in getattr(spec, "elem_types", []) or []}
    for e in getattr(spec, "elements", []) or []:
        if int(e.id) == elem_id:
            t = by_id.get(int(e.type_id))
            if t is not None:
                return t
            break
    raise ActionCombinationError(f"找不到单元 {elem_id} 的截面类型")


def _section_values(section: Any) -> tuple[float, float, float, float]:
    A = float(getattr(section, "A", 0.0) or 0.0)
    WT = float(getattr(section, "WT", 0.0) or 0.0)
    WB = float(getattr(section, "WB", 0.0) or 0.0)
    AW = float(getattr(section, "AW", 0.0) or 0.0)
    if not (A > 0.0 and math.isfinite(A)):
        raise ActionCombinationError("截面面积 A 必须为正的有限数")
    if WT < 0.0 or WB < 0.0 or AW < 0.0 or not all(
            math.isfinite(v) for v in (WT, WB, AW)):
        raise ActionCombinationError("WT/WB/AW 必须是非负有限数")
    return A, WT, WB, AW


def _section_functionals(section: Any) -> dict[str, tuple[float, float, float]]:
    """影响线法生成候选状态所需的线性泛函（N, My, Vz 顺序）。"""
    A, WT, WB, AW = _section_values(section)
    out: dict[str, tuple[float, float, float]] = {
        "N": (1.0, 0.0, 0.0),
        "My": (0.0, 1.0, 0.0),
        "Vz": (0.0, 0.0, 1.0),
    }
    if WT > 0.0 or WB > 0.0:
        wt = WT if WT > 0.0 else WB
        wb = WB if WB > 0.0 else WT
        out["sigma_top"] = (1.0 / A, -1.0 / wt, 0.0)
        out["sigma_bot"] = (1.0 / A, 1.0 / wb, 0.0)
    else:
        out["sigma_axial"] = (1.0 / A, 0.0, 0.0)
    if AW > 0.0:
        out["signed_shear"] = (0.0, 0.0, 1.0 / AW)
    return out


def _effect_state(section: Any, raw: Mapping[str, float], state_id: str) -> EffectState:
    A, WT, WB, AW = _section_values(section)
    try:
        N = float(raw["N"])
        My = float(raw["My"])
        Vz = float(raw["Vz"])
    except (KeyError, TypeError, ValueError) as exc:
        raise ActionCombinationError(f"状态 {state_id} 缺 N/My/Vz 完整向量") from exc
    if not all(math.isfinite(v) for v in (N, My, Vz)):
        raise ActionCombinationError(f"状态 {state_id} 的 N/My/Vz 含非有限值")
    comps: dict[str, float] = {"N": N, "My": My, "Vz": Vz}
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
        raise ActionCombinationError(f"{label} 至少需要一个完整状态")
    ids = [str(getattr(c, "state_id", "")).strip() for c in cases]
    if any(not sid for sid in ids):
        raise ActionCombinationError(f"{label} 的 state_id 不能为空")
    if len(ids) != len(set(ids)):
        raise ActionCombinationError(f"{label} 的 state_id 重复")


def _validate_base_spec(spec: Any) -> None:
    if str(getattr(spec, "analysis", "")).upper() != "LINEAR":
        raise ActionCombinationError(
            "2D 命名作用编排目前只支持 analysis='LINEAR'；非线性不按线性叠加隔离作用")
    if list(getattr(spec, "stages", []) or []):
        raise ActionCombinationError(
            "2D 命名作用编排目前只支持无施工阶段的线性静力模型；阶段模型请用既有阶段链")
    kinds = {int(t.id): _kind_value(t.kind) for t in getattr(spec, "elem_types", []) or []}
    bad = sorted({k for k in kinds.values() if k in ("CABLE", "STRUT")})
    if bad:
        raise ActionCombinationError(
            "2D 命名作用编排只支持固定线性系统（BEAM/TRUSS）；"
            f"当前含活动集单元 {bad}，请先改用无活动集的模型")
    if getattr(spec, "temp_profiles", None) or \
            getattr(spec, "uniform_temperature", None) is not None or \
            getattr(spec, "element_temperatures", None):
        raise ActionCombinationError(
            "基准模型含温度荷载；请把温度放入 TemperatureAction2D，避免与永久基准重复计入")
    for b in getattr(spec, "boundaries", []) or []:
        if float(getattr(b, "value", 0.0) or 0.0) != 0.0:
            raise ActionCombinationError(
                "基准模型已有非零支座位移；请把支座沉降放入 SettlementAction2D，"
                "以保证每个可变作用由零基准相对求解")


def _clean_base(spec: Any) -> Any:
    """只保留结构与永久作用；清空基准中不应参与单作用求解的可变输入。"""
    base = copy.deepcopy(spec)
    base.lanes = []
    base.moving_load_cases = []
    base.temp_profiles = []
    base.uniform_temperature = None
    base.element_temperatures = []
    return base


def _solve_variant(spec: Any, out_dir: Path, stem: str, timeout: float) -> Any:
    from solve_2d import solve_2d
    return solve_2d(spec, out_dir=out_dir, dat_name=f"{stem}.dat", timeout=timeout)


def _delta_from_base(base_res: Any, variant_res: Any, section: tuple[int, str]) -> dict[str, float]:
    if section not in variant_res.final_beam:
        raise ActionCombinationError(f"作用求解结果缺少截面 {section}")
    a = base_res.final_beam[section]
    b = variant_res.final_beam[section]
    return {c: float(b[c]) - float(a[c]) for c in ("N", "My", "Vz")}


def _set_boundary_delta(spec: Any, node: int, dof: int, delta: float) -> None:
    from bridge_spec import _dof_set
    hits = []
    for b in spec.boundaries:
        if int(b.node) == int(node) and int(dof) in _dof_set(b.dofs):
            hits.append(b)
    if len(hits) != 1:
        raise ActionCombinationError(
            f"支座沉降 ({node}, dof={dof}) 必须唯一对应一条现有 *BOUNDARY，"
            f"当前命中 {len(hits)} 条")
    hits[0].value = float(hits[0].value or 0.0) + float(delta)


def _combine_section(
    section: tuple[int, str],
    permanent: Sequence[EffectState],
    variable: Mapping[str, Sequence[EffectState]],
    rules: Sequence[CombinationRule],
    max_states: int,
) -> dict[str, CombinedEnvelope]:
    envs = combine_rules(
        {"G": list(permanent)}, {k: list(v) for k, v in variable.items()},
        rules, max_states=max_states)
    return {env.rule.key: env for env in envs}


def combine_section_action_states(
    section: tuple[int, str],
    permanent: Sequence[EffectState],
    variable: Mapping[str, Sequence[EffectState]],
    rules: Sequence[CombinationRule],
    *,
    max_states: int = 200_000,
) -> dict[str, CombinedEnvelope]:
    """纯组合函数：给一个截面的完整作用状态与规则，返回各组合完整包络。"""
    del section  # 截面标签由调用方/外层结果记录；组合数学与标签无关。
    return _combine_section((0, "i"), permanent, variable, rules, max_states)


def solve_action_combinations_2d(
    permanent_spec: Any,
    actions: Sequence[VariableAction2D],
    rules: Sequence[CombinationRule],
    out_dir: str | Path,
    *,
    timeout: float = 120.0,
    max_states: int = 200_000,
) -> ActionCombinationResult:
    """求解永久基准与各可变作用，返回逐截面的完整状态组合结果。"""
    from solve_2d import solve_2d
    import live_state_concurrent as lsc
    from temperature_gradient import apply_profile_to_bridge_spec

    _validate_base_spec(permanent_spec)
    if not actions:
        raise ActionCombinationError("至少需要一个可变作用（如 LiveLoadAction2D）")
    if not rules:
        raise ActionCombinationError("至少需要一个 CombinationRule")
    keys = []
    for a in actions:
        key = str(getattr(a, "key", "")).strip()
        if not key:
            raise ActionCombinationError("可变作用 key 不能为空")
        if key == "G":
            raise ActionCombinationError("可变作用 key 不能使用保留名 G")
        keys.append(key)
    if len(keys) != len(set(keys)):
        raise ActionCombinationError("可变作用 key 重复")

    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    base_spec = _clean_base(permanent_spec)
    base_res = _solve_variant(base_spec, out / "permanent", "permanent", timeout)

    kinds = _elem_kind_map(permanent_spec)
    beam_ids = {int(e.id) for e in permanent_spec.elements
                if kinds.get(int(e.type_id)) == "BEAM"}
    sections = sorted(k for k in base_res.final_beam if int(k[0]) in beam_ids)
    if not sections:
        raise ActionCombinationError("模型中没有任何可组合的 BEAM 单元")
    section_obj = {eid: _section_for_elem(permanent_spec, eid)
                   for eid in sorted({int(s[0]) for s in sections})}

    permanent_states: dict[tuple[int, str], list[EffectState]] = {}
    for sec in sections:
        sec_obj = section_obj[int(sec[0])]
        permanent_states[sec] = [
            _effect_state(sec_obj, base_res.final_beam[sec], "G:base")
        ]

    action_states: dict[str, dict[tuple[int, str], list[EffectState]]] = {}
    action_meta: list[dict[str, Any]] = []
    for ai, action in enumerate(actions):
        key = str(action.key)
        action_dir = out / key
        action_dir.mkdir(parents=True, exist_ok=True)
        by_section: dict[tuple[int, str], list[EffectState]] = {
            sec: [] for sec in sections
        }
        if isinstance(action, LiveLoadAction2D):
            lanes = list(action.lanes) if action.lanes else list(permanent_spec.lanes)
            if not lanes:
                raise ActionCombinationError(
                    f"活载作用 {key} 未给 lanes，且基准模型没有 *LANE_LOAD")
            spec = copy.deepcopy(base_spec)
            spec.lanes = lanes
            res = solve_2d(spec, out_dir=action_dir, dat_name=f"{key}.dat",
                           timeout=timeout, live_state_influence=True)
            data = res.live_state_data()
            if data is None:
                raise ActionCombinationError(f"活载作用 {key} 未产出完整状态影响线")
            for sec in sections:
                eid, end = sec
                sec_obj = section_obj[int(eid)]
                raw_states = lsc.generate_linear_response_states(
                    data, int(eid), str(end), _section_functionals(sec_obj))
                by_section[sec] = [
                    _effect_state(sec_obj, st.components, st.state_id)
                    for st in raw_states
                ]
            action_meta.append({"key": key, "kind": "live", "description": action.description,
                                "lane_count": len(lanes),
                                "state_count": len(by_section[sections[0]])})
        elif isinstance(action, TemperatureAction2D):
            _validate_case_ids(action.cases, f"温度作用 {key}")
            for ci, case in enumerate(action.cases):
                spec = copy.deepcopy(base_spec)
                apply_profile_to_bridge_spec(spec, dict(case.values),
                                             elements=case.elements, target="final")
                variant = _solve_variant(spec, action_dir / f"case_{ci}",
                                         f"{key}_{ci}", timeout)
                for sec in sections:
                    sec_obj = section_obj[int(sec[0])]
                    delta = _delta_from_base(base_res, variant, sec)
                    by_section[sec].append(_effect_state(
                        sec_obj, delta, f"{case.state_id}"))
            action_meta.append({"key": key, "kind": "temperature",
                                "description": action.description,
                                "state_count": len(action.cases)})
        elif isinstance(action, SettlementAction2D):
            _validate_case_ids(action.cases, f"沉降作用 {key}")
            for ci, case in enumerate(action.cases):
                if not case.boundary_values:
                    raise ActionCombinationError(
                        f"沉降状态 {case.state_id} 的 boundary_values 不能为空")
                spec = copy.deepcopy(base_spec)
                for (node, dof), delta in case.boundary_values.items():
                    val = float(delta)
                    if not math.isfinite(val):
                        raise ActionCombinationError(
                            f"沉降状态 {case.state_id} 含非有限值")
                    _set_boundary_delta(spec, int(node), int(dof), val)
                variant = _solve_variant(spec, action_dir / f"case_{ci}",
                                         f"{key}_{ci}", timeout)
                for sec in sections:
                    sec_obj = section_obj[int(sec[0])]
                    delta = _delta_from_base(base_res, variant, sec)
                    by_section[sec].append(_effect_state(
                        sec_obj, delta, case.state_id))
            action_meta.append({"key": key, "kind": "settlement",
                                "description": action.description,
                                "state_count": len(action.cases)})
        elif isinstance(action, LoadDeltaAction2D):
            _validate_case_ids(action.cases, f"附加荷载作用 {key}")
            for ci, case in enumerate(action.cases):
                if not case.nodal_loads and not case.elem_loads:
                    raise ActionCombinationError(
                        f"荷载状态 {case.state_id} 至少需要节点荷载或单元荷载")
                spec = copy.deepcopy(base_spec)
                spec.nodal_loads.extend(list(case.nodal_loads))
                spec.elem_loads.extend(list(case.elem_loads))
                variant = _solve_variant(spec, action_dir / f"case_{ci}",
                                         f"{key}_{ci}", timeout)
                for sec in sections:
                    sec_obj = section_obj[int(sec[0])]
                    delta = _delta_from_base(base_res, variant, sec)
                    by_section[sec].append(_effect_state(
                        sec_obj, delta, case.state_id))
            action_meta.append({"key": key, "kind": "load_delta",
                                "description": action.description,
                                "state_count": len(action.cases)})
        else:
            raise ActionCombinationError(
                f"不支持的可变作用类型：{type(action).__name__}")
        if any(not by_section[sec] for sec in sections):
            raise ActionCombinationError(f"可变作用 {key} 未生成完整状态")
        action_states[key] = by_section

    section_results: dict[str, dict[str, Any]] = {}
    envelopes: dict[tuple[int, str], dict[str, CombinedEnvelope]] = {}
    for sec in sections:
        var_map = {k: action_states[k][sec] for k in keys}
        # 同一截面各作用必须具有完全相同的完整状态分量模式。
        comp = set(permanent_states[sec][0].components)
        if any(set(st.components) != comp for states in var_map.values() for st in states):
            raise ActionCombinationError(f"截面 {sec} 各作用的分量模式不一致")
        envs = _combine_section(sec, permanent_states[sec], var_map, rules, max_states)
        envelopes[sec] = envs
        section_results[f"E{sec[0]}_{sec[1]}"] = {
            rk: env.to_dict() for rk, env in envs.items()
        }

    data = {
        "schema": ACTION_COMBINATION_SCHEMA,
        "schema_version": ACTION_COMBINATION_VERSION,
        "basis": ACTION_BASIS,
        "concurrent_states": True,
        "marginal_component_corners": False,
        "sections": section_results,
        "actions": action_meta,
        "permanent_key": "G",
        "rules": [r.key for r in rules],
    }
    return ActionCombinationResult(data=data, envelopes=envelopes)


def write_action_combination_json(path: str | Path, result: ActionCombinationResult) -> Path:
    p = Path(path)
    atomic_write_text(p, json.dumps(result.to_dict(), ensure_ascii=False,
                                    indent=2, allow_nan=False) + "\n")
    return p
