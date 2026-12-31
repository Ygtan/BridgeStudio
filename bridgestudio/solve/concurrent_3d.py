"""3D 默认并发设计状态适配层（阶段 B / P1 口径对齐）。

现有 ``combination.beam_combinations`` 是分量包络角点：N/My/Vz 分别取各
加载位置的极值，不能保证来自同一车辆位置。``action_combinations_3d`` 已经
具备完整状态 ``EffectState`` 引擎，但默认 3D 求解没有调用它。本模块把该引擎
接到默认 GUI 路径（``solver_3d.solve(..., concurrent_3d=True)``），产出
``(单元, 端) → 规则 → 并发完整状态向量``，供 ``result_3d._checks_strength`` /
``_checks_capacity`` 逐状态验算，不再拼 N×My×Vz 角点。

纪律：
* 不修改 ``.dat``、``.result``、``combination.beam_combinations`` 兼容表与
  冻结归档；``solver_3d.solve`` 的函数签名默认仍为 ``False``，严格回归不变。
* 组合规则与 ``load_combination.combine_state_envelope`` 逐项一致：永久作用
  按分量系数枚举不利/有利两种全局模式，可变作用按规则系数叠加。
* 无车道、非梁格或内核不可用时返回 ``not_defined`` / ``failed`` 并写明原因，
  绝不把分量包络角点冒充并发设计值。
"""
from __future__ import annotations

import itertools
import math
from pathlib import Path
from typing import Any, Iterable, Mapping, Sequence

SOURCE = "bridgestudio.concurrent_3d"
MAX_STATES = 200_000


def iter_concurrent_vectors(
    permanent: Mapping[str, Sequence[Any]],
    variable: Mapping[str, Sequence[Any]],
    rule: Any,
    *,
    max_states: int = MAX_STATES,
) -> Iterable[dict[str, float]]:
    """按规则产出每个完整并发状态的六分量向量（与 combine_state_envelope 同源）。

    只返回实际参与组合的 ``EffectState`` 并发向量，不构造分量极值角点。
    """
    p_names = list(permanent)
    v_names = list(variable)
    p_lists = [list(permanent[n]) for n in p_names]
    v_lists = [list(variable[n]) for n in v_names]
    total = math.prod(len(x) for x in p_lists) * math.prod(len(x) for x in v_lists)
    if total > max_states:
        raise ValueError(f"并发状态笛卡尔积 {total} 超过 max_states={max_states}")
    p_modes: list[dict[str, float]] = []
    for mode_name, scalar in (("unfavorable", float(rule.permanent_unfavorable)),
                              ("favorable", float(rule.permanent_favorable))):
        p_modes.append({
            n: float(rule.permanent_coefficients.get(n, {}).get(mode_name, scalar))
            for n in p_names
        })
    for p_combo in itertools.product(*p_lists):
        for v_combo in itertools.product(*v_lists):
            for p_factors in p_modes:
                vals: dict[str, float] = {}
                for c in p_combo[0].components:
                    total_val = sum(
                        p_factors[n] * s.components[c]
                        for n, s in zip(p_names, p_combo))
                    total_val += sum(
                        float(rule.variable_coefficients[n]) * s.components[c]
                        for n, s in zip(v_names, v_combo))
                    if not math.isfinite(total_val):
                        raise ValueError("并发状态含非有限分量")
                    vals[c] = total_val
                yield vals


def _rules_for_q() -> tuple[list[Any], list[Any]]:
    from action_combinations_3d import (
        jtg_d60_2015_basic_rules, jtg_d60_2015_frequent_rules,
        jtg_d60_2015_quasi_rules)

    categories = {"Q": "vehicle"}
    basic = list(jtg_d60_2015_basic_rules(categories).rules)
    sls = [*jtg_d60_2015_frequent_rules(categories).rules,
           *jtg_d60_2015_quasi_rules(categories).rules]
    return basic, sls


def _is_grillage_3d(model: Any) -> bool:
    etypes = getattr(model, "etypes", None)
    if etypes is None:
        etypes = getattr(model, "elem_types", None) or []
    kinds = {}
    for et in etypes:
        kinds[int(getattr(et, "id", -1))] = str(getattr(et, "kind", "")).upper()
    return any(kinds.get(int(getattr(e, "etype", -1))) == "BEAM"
               for e in getattr(model, "elements", None) or [])


def solve_concurrent_3d(
    model: Any,
    out_dir: str | Path,
    *,
    timeout: float = 120.0,
    max_states: int = MAX_STATES,
    cable_live_state: Mapping[str, Any] | None = None,
    girder_ends: Mapping[tuple[int, int], Mapping[str, float]] | None = None,
    girder_live: Mapping[tuple[int, int], Mapping[str, float]] | None = None,
) -> dict[str, Any]:
    """在默认 3D 求解结果上追加完整状态并发设计值（不写回 model / .dat）。"""
    if getattr(model, "cable_bridge", None) is not None \
            and cable_live_state is None:
        return {"status": "not_supported", "source": SOURCE,
                "basis": "concurrent_state", "sections": {},
                "note": ("索承体系需开启 *CABLE_BRIDGE LIVE_STATE=1 并传入 "
                         "cable_live_state 才能走 B-7b 并发组合，"
                         "未验项如实披露。")}

    if getattr(model, "cable_bridge", None) is not None \
            and cable_live_state is not None:
        from cable_concurrent_combo_3d import evaluate as _eval_cable

        basic, sls = _rules_for_q()
        return _eval_cable(
            cable_live_state, model, girder_ends=girder_ends,
            girder_live=girder_live, rules=[*basic, *sls],
            max_states=max_states)

    from action_combinations_3d import (
        LiveLoadAction3D, solve_action_combinations_3d)

    lanes = getattr(model, "lanes", None) or []
    if not lanes:
        return {"status": "not_defined", "source": SOURCE,
                "basis": "concurrent_state", "sections": {},
                "note": "模型未定义车道，无汽车并发状态；未虚构设计值。"}
    if not _is_grillage_3d(model):
        return {"status": "not_supported", "source": SOURCE,
                "basis": "concurrent_state", "sections": {},
                "note":                 "非梁格（索承/组合体系）默认路径未接入完整状态并发组合；"
                "开启 *CABLE_BRIDGE LIVE_STATE=1 并传入 cable_live_state 时可走 "
                "B-7b 索承并发路径。未验项如实披露。"}
    basic, sls = _rules_for_q()
    out = Path(out_dir) / "concurrent_3d"
    out.mkdir(parents=True, exist_ok=True)
    try:
        res = solve_action_combinations_3d(
            model, [LiveLoadAction3D(key="Q", impact_mode="include")],
            [*basic, *sls], out, timeout=timeout, max_states=max_states)
        sections: dict[tuple[int, str], dict[str, list[dict[str, float]]]] = {}
        for sec in res.permanent_states:
            by_rule: dict[str, list[dict[str, float]]] = {}
            perm = {"G": res.permanent_states[sec]}
            var = {"Q": res.action_states.get("Q", {}).get(sec, [])}
            if not var["Q"]:
                continue
            for rule in (*basic, *sls):
                vecs = [{"state_id": f"{rule.key}#{i}",
                         "N": v["N"], "My": v["My"], "Vz": v["Vz"]}
                        for i, v in enumerate(iter_concurrent_vectors(
                            perm, var, rule, max_states=max_states))]
                by_rule[rule.key] = vecs
            sections[sec] = by_rule
        if not sections:
            return {"status": "failed", "source": SOURCE,
                    "basis": "concurrent_state", "sections": {},
                    "note": "并发组合未产出梁端截面，未回退到分量包络角点。"}
        return {"status": "ok", "source": SOURCE, "basis": "concurrent_state",
                "rules": [str(r.key) for r in (*basic, *sls)],
                "uls_rules": [str(r.key) for r in basic],
                "sls_rules": [str(r.key) for r in sls],
                "sections": sections,
                "note": "N/My/Vz 来自同一加载位置的并发完整状态；"
                        "γ_G 按不利 1.2 / 有利 1.0 枚举，γ_Q=1.4，ψ1=0.7，ψ2=0.4。"}
    except Exception as exc:  # noqa: BLE001  显式降级，不把包络角点冒充并发值
        return {"status": "failed", "source": SOURCE,
                "basis": "concurrent_state", "sections": {},
                "note": f"3D 并发完整状态求解失败：{type(exc).__name__}: {exc}"}
