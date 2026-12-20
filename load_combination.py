"""基于完整响应状态的多作用组合引擎。

与 ``combination.py`` 的关系
----------------------------
``combination.py`` 保留现有恒载+汽车三分量包络兼容路径；其分别取 N/My/Vz
极值后拼角点只能作为保守上界。本模块定义下一阶段的通用入口：每个
``EffectState`` 是**同一阶段、同一作用布置、同一移动荷载位置**下同时产生的
完整响应向量。组合器只在这些完整向量的笛卡尔状态上做加权求和，绝不把不同
状态的 N、My、Vz 重新拼成伪并发工况。

规则系数由调用者显式提供并记录条文出处；本模块不猜规范、不把缺失作用当零。
"""

from __future__ import annotations

import itertools
import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping, Sequence

COMBINATION_SCHEMA = "bridgestudio.stateful_combination"
COMBINATION_SCHEMA_VERSION = 1
EFFECT_SET_SCHEMA = "bridgestudio.effect_states"
EFFECT_SET_SCHEMA_VERSION = 1


class CombinationInputError(ValueError):
    """输入状态或规则不自洽；不做补零、截断或静默忽略。"""


@dataclass(frozen=True)
class EffectState:
    """一个完整、并发的响应状态；``components`` 必须全部有限。"""

    state_id: str
    components: dict[str, float]

    def __post_init__(self) -> None:
        if not isinstance(self.state_id, str) or not self.state_id.strip():
            raise CombinationInputError("EffectState.state_id 必须是非空字符串")
        if not isinstance(self.components, dict) or not self.components:
            raise CombinationInputError(f"状态 {self.state_id} 的 components 不能为空")
        clean: dict[str, float] = {}
        for key, value in self.components.items():
            if not isinstance(key, str) or not key:
                raise CombinationInputError(f"状态 {self.state_id} 含空分量名")
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise CombinationInputError(
                    f"状态 {self.state_id} 分量 {key} 不是数值：{value!r}")
            val = float(value)
            if not math.isfinite(val):
                raise CombinationInputError(f"状态 {self.state_id} 分量 {key} 非有限")
            clean[key] = val
        object.__setattr__(self, "components", clean)


@dataclass(frozen=True)
class CombinationRule:
    """一个明确系数来源的组合规则。

    ``variable_coefficients[a]`` 是作用 ``a`` 乘到效应上的完整系数（已含分项
    系数、组合值系数等）；引擎不再二次乘系数。永久作用同时枚举不利/有利
    系数，分别参与包络，因此不同分量的正负号不需规则额外猜测。

    ``permanent_coefficients`` 可按永久作用分量给出各自的完整系数：键为
    永久作用名（如 ``G``、``G_pav``），值为
    ``{"unfavorable": x, "favorable": y}``。未列出的永久作用沿用
    ``permanent_unfavorable`` / ``permanent_favorable`` 标量默认值。
    引擎仍按“全部永久分量取各自不利系数”与“全部取各自有利系数”两种
    全局模式枚举，不把不同永久分量拼成独立符号组合。
    """

    key: str
    name: str
    permanent_unfavorable: float
    permanent_favorable: float
    variable_coefficients: dict[str, float]
    basis: str
    use: str = ""
    permanent_coefficients: dict[str, dict[str, float]] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if not isinstance(self.key, str) or not self.key.strip():
            raise CombinationInputError("组合规则 key 不能为空")
        for label, value in (("permanent_unfavorable", self.permanent_unfavorable),
                             ("permanent_favorable", self.permanent_favorable)):
            if isinstance(value, bool) or not isinstance(value, (int, float)) \
                    or not math.isfinite(float(value)):
                raise CombinationInputError(f"规则 {self.key} 的 {label} 非有限")
        coeffs: dict[str, float] = {}
        for action, value in dict(self.variable_coefficients).items():
            if not isinstance(action, str) or not action:
                raise CombinationInputError(f"规则 {self.key} 含空作用名")
            if isinstance(value, bool) or not isinstance(value, (int, float)) \
                    or not math.isfinite(float(value)):
                raise CombinationInputError(
                    f"规则 {self.key} 对 {action} 的系数非有限")
            coeffs[action] = float(value)
        object.__setattr__(self, "permanent_unfavorable", float(self.permanent_unfavorable))
        object.__setattr__(self, "permanent_favorable", float(self.permanent_favorable))
        object.__setattr__(self, "variable_coefficients", coeffs)
        perm_raw = self.permanent_coefficients
        if perm_raw is None:
            perm_raw = {}
        if not isinstance(perm_raw, Mapping):
            raise CombinationInputError(
                f"规则 {self.key} 的 permanent_coefficients 必须是对象")
        perm_coeffs: dict[str, dict[str, float]] = {}
        for action, pair in perm_raw.items():
            if not isinstance(action, str) or not action.strip():
                raise CombinationInputError(
                    f"规则 {self.key} 的永久作用分量名不能为空")
            if action in coeffs:
                raise CombinationInputError(
                    f"规则 {self.key} 的永久分量 {action} 与可变作用重名")
            if isinstance(pair, Mapping):
                if set(pair) != {"unfavorable", "favorable"}:
                    raise CombinationInputError(
                        f"规则 {self.key} 的永久分量 {action} 必须且只能给 "
                        "unfavorable/favorable")
                raw_unfav, raw_fav = pair["unfavorable"], pair["favorable"]
            elif isinstance(pair, Sequence) and not isinstance(pair, (str, bytes)) \
                    and len(pair) == 2:
                raw_unfav, raw_fav = pair[0], pair[1]
            else:
                raise CombinationInputError(
                    f"规则 {self.key} 的永久分量 {action} 必须给 "
                    "unfavorable/favorable 或二元系数")
            clean_pair: dict[str, float] = {}
            for label, value in (("unfavorable", raw_unfav), ("favorable", raw_fav)):
                if isinstance(value, bool) or not isinstance(value, (int, float)) \
                        or not math.isfinite(float(value)):
                    raise CombinationInputError(
                        f"规则 {self.key} 的永久分量 {action}.{label} 非有限")
                val = float(value)
                if val < 0.0:
                    raise CombinationInputError(
                        f"规则 {self.key} 的永久分量 {action}.{label} 不能为负")
                clean_pair[label] = val
            perm_coeffs[action] = clean_pair
        object.__setattr__(self, "permanent_coefficients", perm_coeffs)
        if not isinstance(self.basis, str) or not self.basis.strip():
            raise CombinationInputError(f"规则 {self.key} 缺少系数依据 basis")


@dataclass(frozen=True)
class CombinedEnvelope:
    """规则下的并发状态包络，含达到极值时实际参与组合的状态 ID。"""

    rule: CombinationRule
    components: tuple[str, ...]
    min_values: dict[str, float]
    max_values: dict[str, float]
    min_states: dict[str, dict[str, str]]
    max_states: dict[str, dict[str, str]]
    permanent_factor_min: dict[str, float]
    permanent_factor_max: dict[str, float]
    evaluated_states: int
    permanent_mode_min: dict[str, str] = field(default_factory=dict)
    permanent_mode_max: dict[str, str] = field(default_factory=dict)
    permanent_action_factors_min: dict[str, dict[str, float]] = field(default_factory=dict)
    permanent_action_factors_max: dict[str, dict[str, float]] = field(default_factory=dict)

    @property
    def concurrent_states(self) -> bool:
        return True

    @property
    def marginal_component_corners(self) -> bool:
        return False

    def to_dict(self) -> dict[str, Any]:
        rule_payload: dict[str, Any] = {
            "key": self.rule.key, "name": self.rule.name,
            "permanent_unfavorable": self.rule.permanent_unfavorable,
            "permanent_favorable": self.rule.permanent_favorable,
            "variable_coefficients": dict(self.rule.variable_coefficients),
            "basis": self.rule.basis, "use": self.rule.use,
        }
        if self.rule.permanent_coefficients:
            rule_payload["permanent_coefficients"] = {
                k: dict(v) for k, v in self.rule.permanent_coefficients.items()}
        return {
            "schema": COMBINATION_SCHEMA,
            "schema_version": COMBINATION_SCHEMA_VERSION,
            "rule": rule_payload,
            "concurrent_states": True,
            "marginal_component_corners": False,
            "components": list(self.components),
            "min_values": dict(self.min_values),
            "max_values": dict(self.max_values),
            "min_states": {k: dict(v) for k, v in self.min_states.items()},
            "max_states": {k: dict(v) for k, v in self.max_states.items()},
            "permanent_factor_min": dict(self.permanent_factor_min),
            "permanent_factor_max": dict(self.permanent_factor_max),
            "permanent_mode_min": dict(self.permanent_mode_min),
            "permanent_mode_max": dict(self.permanent_mode_max),
            "permanent_action_factors_min": {
                k: dict(v) for k, v in self.permanent_action_factors_min.items()},
            "permanent_action_factors_max": {
                k: dict(v) for k, v in self.permanent_action_factors_max.items()},
            "evaluated_states": self.evaluated_states,
        }


def _normalize_action_states(
    effects: Mapping[str, Sequence[EffectState]], label: str,
) -> tuple[tuple[str, ...], dict[str, tuple[EffectState, ...]], tuple[str, ...]]:
    if not isinstance(effects, Mapping) or not effects:
        raise CombinationInputError(f"{label} 作用集合不能为空")
    names = tuple(sorted(effects))
    if any(not isinstance(k, str) or not k for k in names):
        raise CombinationInputError(f"{label} 作用名必须是非空字符串")
    normalized: dict[str, tuple[EffectState, ...]] = {}
    expected_components: tuple[str, ...] | None = None
    for name in names:
        states = tuple(effects[name])
        if not states or any(not isinstance(s, EffectState) for s in states):
            raise CombinationInputError(f"{label} 作用 {name} 至少需要一个 EffectState")
        ids = [s.state_id for s in states]
        if len(ids) != len(set(ids)):
            raise CombinationInputError(f"{label} 作用 {name} 的 state_id 重复")
        comps = tuple(sorted(states[0].components))
        if expected_components is None:
            expected_components = comps
        if comps != expected_components or any(tuple(sorted(s.components)) != comps for s in states):
            raise CombinationInputError(f"{label} 作用 {name} 的响应分量模式不一致")
        normalized[name] = states
    assert expected_components is not None
    return names, normalized, expected_components


def combine_state_envelope(
    permanent: Mapping[str, Sequence[EffectState]],
    variable: Mapping[str, Sequence[EffectState]],
    rule: CombinationRule,
    *,
    max_states: int = 200_000,
) -> CombinedEnvelope:
    """按一个规则对完整状态做组合，返回每个分量的并发最小/最大值。"""
    if not isinstance(rule, CombinationRule):
        raise CombinationInputError("rule 必须是 CombinationRule")
    if not isinstance(max_states, int) or max_states <= 0:
        raise CombinationInputError("max_states 必须是正整数")
    p_names, p_states, p_comps = _normalize_action_states(permanent, "永久作用")
    v_names, v_states, v_comps = _normalize_action_states(variable, "可变作用")
    if set(p_names) & set(v_names):
        raise CombinationInputError("永久与可变作用名称不能重复")
    if p_comps != v_comps:
        raise CombinationInputError(
            f"永久/可变作用响应分量模式不一致：{p_comps!r} vs {v_comps!r}")
    if set(rule.variable_coefficients) != set(v_names):
        missing = sorted(set(v_names) - set(rule.variable_coefficients))
        extra = sorted(set(rule.variable_coefficients) - set(v_names))
        raise CombinationInputError(
            f"规则 {rule.key} 可变作用集合不匹配；缺少 {missing}，多余 {extra}；"
            "不使用的作用必须显式给 0 系数")
    unknown_perm = sorted(set(rule.permanent_coefficients) - set(p_names))
    if unknown_perm:
        raise CombinationInputError(
            f"规则 {rule.key} 的 permanent_coefficients 引用了未知永久作用："
            f"{unknown_perm}；当前永久作用为 {list(p_names)}")

    per_action = [len(p_states[n]) for n in p_names]
    var_action = [len(v_states[n]) for n in v_names]
    total = math.prod(per_action) * math.prod(var_action)
    if total > max_states:
        raise CombinationInputError(
            f"完整状态笛卡尔积 {total} 超过 max_states={max_states}，"
            "不截断或改为分量组合；请分批/缩减状态集合")

    components = p_comps
    v_min = {c: math.inf for c in components}
    v_max = {c: -math.inf for c in components}
    v_min_ids: dict[str, dict[str, str]] = {}
    v_max_ids: dict[str, dict[str, str]] = {}
    p_factor_min: dict[str, float] = {}
    p_factor_max: dict[str, float] = {}
    p_mode_min: dict[str, str] = {}
    p_mode_max: dict[str, str] = {}
    p_action_min: dict[str, dict[str, float]] = {}
    p_action_max: dict[str, dict[str, float]] = {}
    evaluated = 0

    p_lists = [p_states[n] for n in p_names]
    v_lists = [v_states[n] for n in v_names]
    p_modes: list[tuple[str, float, dict[str, float]]] = []
    for mode_name, scalar in (("unfavorable", rule.permanent_unfavorable),
                              ("favorable", rule.permanent_favorable)):
        factors = {
            n: float(rule.permanent_coefficients.get(n, {}).get(mode_name, scalar))
            for n in p_names
        }
        p_modes.append((mode_name, float(scalar), factors))
    for p_combo in itertools.product(*p_lists):
        for v_combo in itertools.product(*v_lists):
            evaluated += 1
            state_ids = {
                **{n: s.state_id for n, s in zip(p_names, p_combo)},
                **{n: s.state_id for n, s in zip(v_names, v_combo)},
            }
            # 永久作用按各分量系数同时评估不利/有利两种全局模式；max/min
            # 在完整状态值上取，不预设某分量永远有利或不利。
            for mode_name, mode_scalar, p_factors in p_modes:
                vals: dict[str, float] = {}
                for c in components:
                    total_val = sum(
                        p_factors[n] * s.components[c]
                        for n, s in zip(p_names, p_combo))
                    for n, s in zip(v_names, v_combo):
                        total_val += rule.variable_coefficients[n] * s.components[c]
                    vals[c] = total_val
                    if total_val < v_min[c]:
                        v_min[c] = total_val
                        v_min_ids[c] = dict(state_ids)
                        p_factor_min[c] = mode_scalar
                        p_mode_min[c] = mode_name
                        p_action_min[c] = dict(p_factors)
                    if total_val > v_max[c]:
                        v_max[c] = total_val
                        v_max_ids[c] = dict(state_ids)
                        p_factor_max[c] = mode_scalar
                        p_mode_max[c] = mode_name
                        p_action_max[c] = dict(p_factors)

    return CombinedEnvelope(
        rule=rule, components=components, min_values=v_min, max_values=v_max,
        min_states=v_min_ids, max_states=v_max_ids,
        permanent_factor_min=p_factor_min, permanent_factor_max=p_factor_max,
        evaluated_states=evaluated,
        permanent_mode_min=p_mode_min, permanent_mode_max=p_mode_max,
        permanent_action_factors_min=p_action_min,
        permanent_action_factors_max=p_action_max,
    )


def combine_rules(
    permanent: Mapping[str, Sequence[EffectState]],
    variable: Mapping[str, Sequence[EffectState]],
    rules: Sequence[CombinationRule],
    *,
    max_states: int = 200_000,
) -> list[CombinedEnvelope]:
    if not rules:
        raise CombinationInputError("至少需要一个 CombinationRule")
    keys = [r.key for r in rules]
    if len(keys) != len(set(keys)):
        raise CombinationInputError("组合规则 key 重复")
    return [combine_state_envelope(permanent, variable, r, max_states=max_states)
            for r in rules]


def verify_controlling_state(
    envelope: CombinedEnvelope,
    component: str,
    side: str,
    permanent: Mapping[str, Sequence[EffectState]],
    variable: Mapping[str, Sequence[EffectState]],
) -> float:
    """独立回算某控制状态 ID 的响应值，用于报告/审计交叉核对。"""
    if side not in ("min", "max"):
        raise CombinationInputError("side 只能是 min 或 max")
    if component not in envelope.components:
        raise CombinationInputError(f"未知分量：{component}")
    ids = (envelope.min_states if side == "min" else envelope.max_states)[component]
    factor = (envelope.permanent_factor_min if side == "min"
              else envelope.permanent_factor_max)[component]
    action_factors = (envelope.permanent_action_factors_min if side == "min"
                      else envelope.permanent_action_factors_max).get(component, {})
    by_action: dict[str, Sequence[EffectState]] = {**dict(permanent), **dict(variable)}
    lookup = {name: {s.state_id: s for s in states} for name, states in by_action.items()}
    total = 0.0
    for name, sid in ids.items():
        if sid not in lookup.get(name, {}):
            raise CombinationInputError(f"控制状态 {name}:{sid} 不在输入集合中")
        if name in permanent:
            coef = float(action_factors.get(name, factor))
        else:
            coef = envelope.rule.variable_coefficients[name]
        total += coef * lookup[name][sid].components[component]
    expected = (envelope.min_values if side == "min" else envelope.max_values)[component]
    if abs(total - expected) > 1e-9 * max(1.0, abs(expected)):
        raise CombinationInputError(
            f"控制状态回算不一致：{total} vs {expected}")
    return total


def _parse_state_dicts(raw: Any, label: str) -> dict[str, list[EffectState]]:
    if not isinstance(raw, dict) or not raw:
        raise CombinationInputError(f"{label} 必须是非空对象")
    out: dict[str, list[EffectState]] = {}
    for action, rows in raw.items():
        if not isinstance(action, str) or not action or not isinstance(rows, list):
            raise CombinationInputError(f"{label} 的 {action!r} 必须是状态数组")
        parsed: list[EffectState] = []
        for i, row in enumerate(rows):
            if not isinstance(row, dict):
                raise CombinationInputError(f"{label}.{action}[{i}] 不是对象")
            try:
                parsed.append(EffectState(
                    state_id=row["state_id"], components=row["components"]))
            except KeyError as exc:
                raise CombinationInputError(
                    f"{label}.{action}[{i}] 缺少 {exc.args[0]}") from exc
        out[action] = parsed
    return out


def parse_effect_document(
    doc: Mapping[str, Any],
) -> tuple[dict[str, list[EffectState]], dict[str, list[EffectState]],
           list[CombinationRule]]:
    """解析外部作用状态集 JSON；模式版本/字段错误全部显式拒绝。"""
    if not isinstance(doc, Mapping):
        raise CombinationInputError("作用状态文件根节点必须是对象")
    if doc.get("schema") != EFFECT_SET_SCHEMA:
        raise CombinationInputError(f"作用状态 schema 应为 {EFFECT_SET_SCHEMA!r}")
    if doc.get("schema_version") != EFFECT_SET_SCHEMA_VERSION:
        raise CombinationInputError(
            f"不支持的作用状态版本：{doc.get('schema_version')!r}")
    permanent = _parse_state_dicts(doc.get("permanent"), "permanent")
    variable = _parse_state_dicts(doc.get("variable"), "variable")
    raw_rules = doc.get("rules")
    if not isinstance(raw_rules, list) or not raw_rules:
        raise CombinationInputError("rules 必须是非空数组")
    rules: list[CombinationRule] = []
    for i, row in enumerate(raw_rules):
        if not isinstance(row, dict):
            raise CombinationInputError(f"rules[{i}] 不是对象")
        try:
            rules.append(CombinationRule(
                key=row["key"], name=row["name"],
                permanent_unfavorable=row["permanent_unfavorable"],
                permanent_favorable=row["permanent_favorable"],
                variable_coefficients=row["variable_coefficients"],
                basis=row["basis"], use=row.get("use", ""),
                permanent_coefficients=row.get("permanent_coefficients", {})))
        except KeyError as exc:
            raise CombinationInputError(f"rules[{i}] 缺少 {exc.args[0]}") from exc
    return permanent, variable, rules


def combine_effect_document(
    doc: Mapping[str, Any], *, max_states: int = 200_000,
) -> dict[str, Any]:
    permanent, variable, rules = parse_effect_document(doc)
    envs = combine_rules(permanent, variable, rules, max_states=max_states)
    return {
        "schema": COMBINATION_SCHEMA,
        "schema_version": COMBINATION_SCHEMA_VERSION,
        "source_effect_schema": EFFECT_SET_SCHEMA,
        "source_effect_version": EFFECT_SET_SCHEMA_VERSION,
        "concurrency": "complete_state_vectors",
        "results": [e.to_dict() for e in envs],
    }


def _cli(argv: Sequence[str] | None = None) -> int:
    import argparse

    from artifact_lineage import atomic_write_text

    ap = argparse.ArgumentParser(description="BridgeStudio 完整状态多作用组合")
    ap.add_argument("input", help="bridgestudio.effect_states v1 JSON")
    ap.add_argument("-o", "--output", required=True, help="输出组合包络 JSON")
    ap.add_argument("--max-states", type=int, default=200_000)
    args = ap.parse_args(argv)
    try:
        doc = json.loads(Path(args.input).read_text(encoding="utf-8"))
        result = combine_effect_document(doc, max_states=args.max_states)
        atomic_write_text(args.output, json.dumps(
            result, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    except (OSError, UnicodeError, json.JSONDecodeError, CombinationInputError) as exc:
        print(f"失败：{type(exc).__name__}: {exc}")
        return 1
    print(f"OK：{len(result['results'])} 个组合 -> {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(_cli())
