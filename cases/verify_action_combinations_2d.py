#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""2D 命名作用工况与完整状态组合守卫。"""
from __future__ import annotations

import copy
import json
import math
import sys
import tempfile
from types import SimpleNamespace
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import action_combinations_2d as AC  # noqa: E402
import live_state_concurrent as LSC  # noqa: E402
from load_combination import (CombinationInputError, CombinationRule,  # noqa: E402
                              EffectState, verify_controlling_state)

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def close(a: float, b: float, rel: float = 1e-6) -> bool:
    return abs(a - b) <= max(1.0, abs(b)) * rel


def group_offline() -> None:
    print("\n[1] 纯组合数学与负例")
    perm = [EffectState("G:base", {"N": 100.0, "My": 10.0, "Vz": 2.0,
                                    "sigma_top_pa": 1.0, "sigma_bot_pa": 2.0})]
    var = {
        "T": [EffectState("T_pos", {"N": 20.0, "My": 5.0, "Vz": 0.5,
                                      "sigma_top_pa": 0.2, "sigma_bot_pa": 0.4}),
              EffectState("T_neg", {"N": -10.0, "My": -2.5, "Vz": -0.25,
                                       "sigma_top_pa": -0.1, "sigma_bot_pa": -0.2})],
        "Q": [EffectState("Q:max", {"N": 40.0, "My": 20.0, "Vz": 3.0,
                                      "sigma_top_pa": 0.8, "sigma_bot_pa": 1.2}),
              EffectState("Q:min", {"N": -20.0, "My": -10.0, "Vz": -1.5,
                                      "sigma_top_pa": -0.4, "sigma_bot_pa": -0.6})],
    }
    rule = CombinationRule(
        key="test", name="测试组合", permanent_unfavorable=1.2,
        permanent_favorable=1.0, variable_coefficients={"T": 1.2, "Q": 1.4},
        basis="验证用独立系数")
    envs = AC.combine_section_action_states((1, "i"), perm, var, [rule])
    env = envs["test"]
    check("完整状态组合保留并发标记且不造边际角点",
          env.concurrent_states and not env.marginal_component_corners
          and env.evaluated_states == 2 * 2)
    ok_recalc = True
    for comp in env.components:
        for side in ("min", "max"):
            try:
                got = verify_controlling_state(env, comp, side, {"G": perm}, var)
                exp = (env.min_values if side == "min" else env.max_values)[comp]
                ok_recalc &= close(got, exp)
            except Exception:
                ok_recalc = False
    check("每个控制分量均可按控制状态 ID 独立回算", ok_recalc)
    try:
        AC.combine_section_action_states((1, "i"), perm, var, [CombinationRule(
            key="bad", name="缺作用", permanent_unfavorable=1.0,
            permanent_favorable=1.0, variable_coefficients={"T": 1.0},
            basis="负例")])
        missing_rejected = False
    except CombinationInputError:
        missing_rejected = True
    check("规则漏掉 Q 作用显式拒绝而非补零", missing_rejected)

    from bridge_spec import NodalLoadDef, ReleaseDef, build_beam_bridge
    from temperature_gradient import jtg_d60_profile_values
    project_spec = build_beam_bridge(span=10.0, n_spans=1, lane=True)
    project_actions = [
        AC.TemperatureAction2D("T", (
            AC.TemperatureProfileCase2D(
                "T_pos", jtg_d60_profile_values(2.0, paving="asphalt_100")),)),
        AC.LiveLoadAction2D("Q"),
    ]
    project_rule = CombinationRule(
        key="r", name="工程往返", permanent_unfavorable=1.2,
        permanent_favorable=1.0, variable_coefficients={"T": 1.2, "Q": 1.4},
        basis="测试")
    proj = AC.action_project_to_dict(project_spec, project_actions, [project_rule])
    loaded_spec, loaded_actions, loaded_rules = AC.load_action_project_2d(
        json.loads(json.dumps(proj, ensure_ascii=False)))
    check("作用组合 JSON 工程往返保留模型/作用/规则",
          loaded_spec.to_dat() == project_spec.to_dat()
          and {a.key for a in loaded_actions} == {"T", "Q"}
          and loaded_rules[0].variable_coefficients == {"T": 1.2, "Q": 1.4})
    bad_unknown = copy.deepcopy(proj)
    bad_unknown["surprise"] = 1
    bad_ver = copy.deepcopy(proj)
    bad_ver["schema_version"] = 99
    bad_kind = copy.deepcopy(proj)
    bad_kind["actions"][0]["kind"] = "bogus"
    rejected = []
    for bad_doc in (bad_unknown, bad_ver, bad_kind):
        try:
            AC.load_action_project_2d(bad_doc)
            rejected.append(False)
        except AC.ActionCombinationError:
            rejected.append(True)
    check("未知字段/未来版本/未知作用 kind 显式拒绝", all(rejected), str(rejected))

    staged = build_beam_bridge(span=10.0, n_spans=2, staged=True, lane=False)
    staged_info = AC._validate_base_spec(staged)
    bad_time = copy.deepcopy(staged)
    bad_time.stages[0].time = 1.0
    bad_deact = copy.deepcopy(staged)
    bad_deact.stages[-1].deactivate = [bad_deact.stages[-1].activate[-1]]
    bad_stage = []
    for sp in (bad_time, bad_deact):
        try:
            AC._validate_base_spec(sp)
            bad_stage.append(False)
        except AC.ActionCombinationError:
            bad_stage.append(True)
    check("施工阶段固定线性基准可接受；无时变模型阶段龄期/最终未全激活显式拒绝",
          staged_info.get("staged") is True
          and staged_info.get("stage_count") == len(staged.stages)
          and all(bad_stage))
    nonlinear = build_beam_bridge(span=10.0, n_spans=1, lane=False)
    nonlinear.analysis = "NONLINEAR"
    try:
        AC.solve_action_combinations_2d(
            nonlinear, [AC.LoadDeltaAction2D("L", (AC.LoadDeltaCase2D("L1"),),)],
            [rule], tempfile.gettempdir())
        nonlin_rejected = False
    except AC.ActionCombinationError:
        nonlin_rejected = True
    check("NONLINEAR 基准显式拒绝线性作用叠加", nonlin_rejected)

    rel_spec = build_beam_bridge(span=10.0, n_spans=2, staged=False,
                                  lane=False, n_elem=10)
    rel_spec.releases = [
        ReleaseDef(elem=3, end="J", types=["M"]),
        ReleaseDef(elem=4, end="I", types=["M", "V"]),
    ]
    rel_info = AC._validate_base_spec(rel_spec)["release_condensation"]
    rel_actions = [AC.LoadDeltaAction2D("L", (AC.LoadDeltaCase2D(
        "L1", nodal_loads=(NodalLoadDef(node=2, dof=2, value=-100.0),)),))]
    rel_rule = CombinationRule(
        "R_REL", "释放往返", 1.2, 1.0, {"L": 1.0}, "离线释放工程")
    rel_proj = AC.action_project_to_dict(rel_spec, rel_actions, [rel_rule])
    loaded_rel, _, _ = AC.load_action_project_2d(
        json.loads(json.dumps(rel_proj, ensure_ascii=False, allow_nan=False)))
    check("2D 释放元数据校验且作用工程 JSON 往返保留 *RELEASE",
          rel_info.get("enabled") is True
          and rel_info.get("release_count") == 2
          and rel_info.get("released_dofs") == 3
          and rel_info.get("ends") == [
              {"elem": 3, "end": "J", "components": ["My"]},
              {"elem": 4, "end": "I", "components": ["My", "Vz"]},
          ]
          and "*RELEASE\n3 J M\n4 I M V\n" in loaded_rel.to_dat()
          and loaded_rel.to_dat() == rel_spec.to_dat()
          and AC._validate_base_spec(loaded_rel)["release_condensation"] == rel_info)

    bad_rel = copy.deepcopy(rel_spec)
    bad_rel.releases = [SimpleNamespace(elem=999, end="J", types=["M"])]
    dup_rel = copy.deepcopy(rel_spec)
    dup_rel.releases = [SimpleNamespace(elem=3, end="J", types=["M", "M"])]
    rejects = []
    for sp in (bad_rel, dup_rel):
        try:
            AC._validate_base_spec(sp)
            rejects.append(False)
        except AC.ActionCombinationError:
            rejects.append(True)
    audit_bad = False
    try:
        AC._audit_release_condensation_2d(
            {"enabled": True, "release_count": 1, "released_dofs": 1,
             "ends": [{"elem": 3, "end": "J", "components": ["My"]}]},
            {(3, "j"): [EffectState("G:base", {"My": 5.0})]}, {}, {})
    except AC.ActionCombinationError:
        audit_bad = True
    check("2D 非法释放引用/重复分量与释放端非零残差显式拒绝",
          all(rejects) and audit_bad)


def group_jtg_rules() -> None:
    print("\n[2] JTG D60-2015 基本组合规则模板与覆盖")
    cats = {"Q": "vehicle", "T": "temperature", "W": "wind",
            "L": "other", "S": "settlement_concrete"}
    book = AC.jtg_d60_2015_basic_rules(cats, safety_class="II")
    by_key = {r.key: r for r in book.rules}
    check("安全等级 II 默认生成 4 条主导可变作用基本组合",
          set(by_key) == {f"JTG_D60_2015_ULS__{k}" for k in ("Q", "T", "W", "L")})
    rq = by_key["JTG_D60_2015_ULS__Q"]
    check("Q 主导基本组合系数符合 §4.1.5 通用式",
          close(rq.permanent_unfavorable, 1.2)
          and close(rq.permanent_favorable, 1.0)
          and close(rq.variable_coefficients["Q"], 1.4)
          and close(rq.variable_coefficients["T"], 1.05)
          and close(rq.variable_coefficients["L"], 1.05)
          and close(rq.variable_coefficients["W"], 0.825)
          and close(rq.variable_coefficients["S"], 0.5))
    check("规则 basis 写明条文/安全等级/覆盖状态",
          "§4.1.5" in rq.basis and "γ0=1" in rq.basis
          and "ψc=0.75" in rq.basis and "覆盖：无" in rq.basis)
    rt = by_key["JTG_D60_2015_ULS__T"]
    check("温度主导时温度系数 1.4、汽车作为伴随 1.05",
          close(rt.variable_coefficients["T"], 1.4)
          and close(rt.variable_coefficients["Q"], 1.05))
    book1 = AC.jtg_d60_2015_basic_rules(
        cats, safety_class="I", leading_actions=["Q"],
        coefficient_overrides={"T": 0.9, "permanent_unfavorable": 1.25})
    r1 = book1.rules[0]
    check("安全等级 I / 指定主导 / 工程师覆盖生效",
          len(book1.rules) == 1 and close(book1.safety_factor, 1.1)
          and close(r1.permanent_unfavorable, 1.25)
          and close(r1.permanent_favorable, 1.1)
          and close(r1.variable_coefficients["Q"], 1.54)
          and close(r1.variable_coefficients["T"], 0.9)
          and "T=0.9" in r1.basis and "permanent_unfavorable=1.25" in r1.basis)

    book_imp = AC.jtg_d60_2015_basic_rules(
        cats, leading_actions=["Q"], vehicle_impact_factor=1.25)
    rimp = book_imp.rules[0]
    check("基本组合 vehicle 冲击系数按 1.4×1.25 进入系数与 basis",
          close(rimp.variable_coefficients["Q"], 1.75)
          and close(rimp.variable_coefficients["T"], 1.05)
          and "车辆冲击系数=1.25" in rimp.basis)

    freq = AC.jtg_d60_2015_frequent_rules(cats).rules[0]
    quasi = AC.jtg_d60_2015_quasi_rules(cats).rules[0]
    check("频遇组合系数：Q=0.7、人群/汽车=0.4、风=0.75、温度=0.8、其他=1",
          close(freq.permanent_unfavorable, 1.0)
          and close(freq.variable_coefficients["Q"], 0.7)
          and close(freq.variable_coefficients["T"], 0.8)
          and close(freq.variable_coefficients["W"], 0.75)
          and close(freq.variable_coefficients["L"], 1.0)
          and close(freq.variable_coefficients["S"], 1.0)
          and "§4.1.6-1" in freq.basis and "不计冲击" in freq.basis)
    check("准永久组合系数：Q=0.4、温度=0.8、风=0.75、其他=1",
          close(quasi.permanent_unfavorable, 1.0)
          and close(quasi.variable_coefficients["Q"], 0.4)
          and close(quasi.variable_coefficients["T"], 0.8)
          and close(quasi.variable_coefficients["W"], 0.75)
          and close(quasi.variable_coefficients["S"], 1.0)
          and "§4.1.6-2" in quasi.basis)

    # 完整状态生成器：include_impact=False 只除掉 impact，不改变其余车道系数。
    live_txt = "\n".join([
        "live state influence", "schema=bridgestudio.live_state_influence",
        "schema_version=1", "basis=linear_elastic_2d_lane_model", "lane_count=1",
        "L0 npos=2 q=-10500 p=-270000 impact=1.25 reduction=1 lane_count=1 eccentricity=1 factor=1.25 weights=5,5",
        "T 0 E1 i N=0,1 My=2,3 Vz=4,5", "end"])
    ld = LSC.parse_live_state_text(live_txt)
    inc = LSC.generate_linear_response_states(ld, 1, "i", {"My": (0.0, 1.0, 0.0)})
    exc = LSC.generate_linear_response_states(
        ld, 1, "i", {"My": (0.0, 1.0, 0.0)}, include_impact=False)
    check("generate_linear_response_states 可分离车辆冲击",
          len(inc) == len(exc) == 2
          and all(close(a.components["My"], b.components["My"] * 1.25)
                  for a, b in zip(inc, exc)))

    bad_cat = dict(cats, Z="bogus")
    rejects = []
    for fn in (
        lambda: AC.jtg_d60_2015_basic_rules(bad_cat),
        lambda: AC.jtg_d60_2015_basic_rules(cats, safety_class="IV"),
        lambda: AC.jtg_d60_2015_basic_rules(cats, leading_actions=["S"]),
        lambda: AC.jtg_d60_2015_basic_rules(cats, coefficient_overrides={"X": 1.0}),
    ):
        try:
            fn()
            rejects.append(False)
        except AC.ActionCombinationError:
            rejects.append(True)
    check("非法类别/安全等级/主导支座/未知覆盖显式拒绝", all(rejects), str(rejects))

    from bridge_spec import build_beam_bridge
    from temperature_gradient import jtg_d60_profile_values
    spec = build_beam_bridge(span=10.0, n_spans=1, lane=True)
    acts = [AC.TemperatureAction2D("T", (
        AC.TemperatureProfileCase2D(
            "T_pos", jtg_d60_profile_values(2.0, paving="asphalt_100")),)),
        AC.LiveLoadAction2D("Q")]
    templ_proj = AC.action_project_to_dict(
        spec, acts, rule_template={"standard": "JTG D60-2015", "limit_state": "basic",
                                   "safety_class": "II"})
    _, _, loaded_rules = AC.load_action_project_2d(templ_proj)
    check("JSON 工程 rule_template 自动生成基本组合规则",
          {r.key for r in loaded_rules}
          == {"JTG_D60_2015_ULS__T", "JTG_D60_2015_ULS__Q"})
    acts_exc = [
        AC.TemperatureAction2D("T", (
            AC.TemperatureProfileCase2D(
                "T_pos", jtg_d60_profile_values(2.0, paving="asphalt_100")),)),
        AC.LiveLoadAction2D("Q", impact_mode="exclude"),
    ]
    proj_all = AC.action_project_to_dict(
        spec, acts_exc, rule_template={
            "standard": "JTG D60-2015", "limit_state": "all",
            "safety_class": "II", "vehicle_impact_factor": 1.25})
    _, _, all_rules = AC.load_action_project_2d(proj_all)
    all_by_key = {r.key: r for r in all_rules}
    check("impact_mode=exclude + 显式冲击系数生成 ULS/频遇/准永久全套规则",
          len(all_rules) == 4
          and close(all_by_key["JTG_D60_2015_ULS__Q"].variable_coefficients["Q"], 1.75)
          and close(all_by_key["JTG_D60_2015_SL_FREQUENT"].variable_coefficients["Q"], 0.7)
          and close(all_by_key["JTG_D60_2015_SL_QUASI"].variable_coefficients["Q"], 0.4))
    proj_no_factor = copy.deepcopy(proj_all)
    del proj_no_factor["rule_template"]["vehicle_impact_factor"]
    try:
        AC.load_action_project_2d(proj_no_factor)
        no_factor_rejected = False
    except AC.ActionCombinationError as exc:
        no_factor_rejected = "vehicle_impact_factor" in str(exc)
    check("自动冲击系数未给且车道为自动冲击时显式拒绝", no_factor_rejected)
    spec_explicit_imp = copy.deepcopy(spec)
    spec_explicit_imp.lanes[0].impact = 1.25
    proj_infer = AC.action_project_to_dict(
        spec_explicit_imp, acts_exc,
        rule_template={"standard": "JTG D60-2015", "limit_state": "basic"})
    _, _, infer_rules = AC.load_action_project_2d(proj_infer)
    infer_q = next(r for r in infer_rules if r.key.endswith("__Q"))
    check("显式且一致的车道冲击系数可自动用于 ULS",
          close(infer_q.variable_coefficients["Q"], 1.75))
    bad_freq = copy.deepcopy(templ_proj)
    bad_freq["rule_template"]["limit_state"] = "frequent"
    try:
        AC.load_action_project_2d(bad_freq)
        freq_rejected = False
    except AC.ActionCombinationError as exc:
        freq_rejected = "不计冲击" in str(exc)
    check("频遇/准永久自动模板显式拒绝并说明冲击边界", freq_rejected)


def group_live() -> None:
    print("\n[3] 真跑：恒载 + 温度 + 沉降 + 活载完整状态组合")
    from bridge_spec import _dof_set, NodalLoadDef, build_beam_bridge
    from solve_2d import solve_2d, static_solver_available, influence_solver_available
    from temperature_gradient import jtg_d60_profile_values, apply_profile_to_bridge_spec

    if not (static_solver_available() and influence_solver_available()):
        print("  SKIP 2D 命名作用真跑（缺 example_mixed / example_influence）")
        return

    spec = build_beam_bridge(
        span=20.0, n_spans=1, n_elem=4, shape="box", h=2.0, b=8.0,
        tw=0.4, tf=0.25, material="混凝土 C50", udl_kN=10.0, gravity=0.0,
        lane=True)
    spec.lanes[0].impact = 1.25
    pos = jtg_d60_profile_values(2.0, paving="asphalt_100", reverse=False)
    neg = jtg_d60_profile_values(2.0, paving="asphalt_100", reverse=True)
    last_node = max(int(n.id) for n in spec.nodes)
    mid_node = int(spec.nodes[len(spec.nodes) // 2].id)
    actions = [
        AC.TemperatureAction2D("T", (
            AC.TemperatureProfileCase2D("T_pos", pos, "ALL"),
            AC.TemperatureProfileCase2D("T_neg", neg, "ALL")), "日照温度"),
        AC.SettlementAction2D("S", (
            AC.SettlementCase2D("S_down", {(last_node, 2): -0.01}),), "右端沉降"),
        AC.LiveLoadAction2D("Q"),
        AC.LoadDeltaAction2D("L", (
            AC.LoadDeltaCase2D("L_center", nodal_loads=(
                NodalLoadDef(node=mid_node, dof=2, value=-1000.0),)),),
            "附加集中荷载"),
    ]
    anchor_rule = CombinationRule(
        key="anchor_T_S", name="温度+沉降锚点",
        permanent_unfavorable=1.0, permanent_favorable=1.0,
        variable_coefficients={"T": 1.0, "S": 1.0, "Q": 0.0, "L": 0.0},
        basis="锚点复核：Q 系数显式 0")
    main_rule = CombinationRule(
        key="ULS", name="测试基本组合",
        permanent_unfavorable=1.2, permanent_favorable=1.0,
        variable_coefficients={"T": 1.2, "S": 1.0, "Q": 1.4, "L": 0.5},
        basis="测试用独立系数（不是规范发布值）")
    with tempfile.TemporaryDirectory(prefix="bs_action2d_") as td:
        result = AC.solve_action_combinations_2d(
            spec, actions, [anchor_rule, main_rule], Path(td) / "actions")
        data = result.to_dict()
        check("命名作用结果模式/并发标记/动作元数据",
              data["schema"] == AC.ACTION_COMBINATION_SCHEMA
              and data["concurrent_states"] and not data["marginal_component_corners"]
              and {a["key"] for a in data["actions"]} == {"T", "S", "Q", "L"}
              and len(data["sections"]) == len(spec.elements) * 2,
              str(data.get("actions")))

        # 独立直接求解锚点：基准 + T_pos/T_neg + S（无活载），与 Q=0 组合包络逐端一致。
        direct_vals = []
        for vals in (pos, neg):
            sp = copy.deepcopy(spec)
            sp.lanes = []
            apply_profile_to_bridge_spec(sp, vals, elements="ALL", target="final")
            for b in sp.boundaries:
                if int(b.node) == last_node and 2 in _dof_set(b.dofs):
                    b.value = -0.01
            direct_vals.append(solve_2d(sp, out_dir=Path(td) / f"direct_{len(direct_vals)}",
                                        dat_name="direct.dat").final_beam)
        max_rel = 0.0
        for sec_key, by_rule in data["sections"].items():
            eid_s, end = sec_key[1:].split("_")
            sec = (int(eid_s), end)
            env = by_rule["anchor_T_S"]
            for comp in ("N", "My", "Vz"):
                want = [float(d[sec][comp]) for d in direct_vals]
                got = (env["min_values"][comp], env["max_values"][comp])
                exp = (min(want), max(want))
                for got_v, exp_v in zip(got, exp):
                    max_rel = max(max_rel, abs(got_v - exp_v) / max(1.0, abs(exp_v)))
        check("Q=0 时温度+沉降组合包络 = 独立直接求解",
              max_rel < 1e-6, f"max_rel={max_rel:.3e}")

        # 主规则：所有分量控制状态保留 G/T/S/Q，证明多可变作用真实并发组合。
        all_ctrl_ok = True
        for sec_key, by_rule in data["sections"].items():
            env = by_rule["ULS"]
            all_ctrl_ok &= env["concurrent_states"] and not env["marginal_component_corners"]
            for comp in env["components"]:
                for side in ("min_states", "max_states"):
                    ids = env[side][comp]
                    all_ctrl_ok &= set(ids) == {"G", "T", "S", "Q", "L"}
                    all_ctrl_ok &= ids["G"] == "G:base"
                    all_ctrl_ok &= ids["T"] in ("T_pos", "T_neg")
                    all_ctrl_ok &= ids["S"] == "S_down"
                    all_ctrl_ok &= ids["Q"].startswith("L0:E")
                    all_ctrl_ok &= ids["L"] == "L_center"
        check("多作用主规则保留 G/T/S/Q/L 完整状态 ID 与应力分量", all_ctrl_ok)

        json_path = AC.write_action_combination_json(
            Path(td) / "result.json", result)
        loaded = json.loads(json_path.read_text(encoding="utf-8"))
        check("组合结果可原子写 JSON 并回读",
              loaded["schema"] == AC.ACTION_COMBINATION_SCHEMA
              and loaded["concurrent_states"] is True
              and len(loaded["sections"]) == len(spec.elements) * 2)

        actions_cli = [
            actions[0], actions[1],
            AC.LiveLoadAction2D("Q", impact_mode="exclude"), actions[3],
        ]
        project = AC.action_project_to_dict(
            spec, actions_cli, rule_template={
                "standard": "JTG D60-2015", "limit_state": "all",
                "safety_class": "II", "vehicle_impact_factor": 1.25})
        project_path = Path(td) / "project.json"
        project_path.write_text(json.dumps(project, ensure_ascii=False, indent=2),
                                encoding="utf-8")
        cli_out = Path(td) / "cli_result.json"
        report_dir = Path(td) / "report_out"
        rc = AC._cli([str(project_path), "-o", str(cli_out),
                      "--work-dir", str(Path(td) / "cli_work"),
                      "--report-dir", str(report_dir)])
        cli_doc = json.loads(cli_out.read_text(encoding="utf-8")) if cli_out.is_file() else {}
        first_env = next(iter(cli_doc.get("sections", {}).values()), {})
        check("JSON 作用工程经 CLI 真跑并输出 ULS/频遇/准永久审计结果",
              rc == 0 and cli_doc.get("schema") == AC.ACTION_COMBINATION_SCHEMA
              and len(cli_doc.get("sections", {})) == len(spec.elements) * 2
              and set(cli_doc.get("rules", [])) == {
                  "JTG_D60_2015_ULS__T", "JTG_D60_2015_ULS__Q",
                  "JTG_D60_2015_ULS__L", "JTG_D60_2015_SL_FREQUENT",
                  "JTG_D60_2015_SL_QUASI"}
              and close(first_env["JTG_D60_2015_ULS__Q"]["rule"]
                        ["variable_coefficients"]["Q"], 1.75)
              and close(first_env["JTG_D60_2015_SL_FREQUENT"]["rule"]
                        ["variable_coefficients"]["Q"], 0.7)
              and close(first_env["JTG_D60_2015_SL_QUASI"]["rule"]
                        ["variable_coefficients"]["Q"], 0.4)
              and (report_dir / "action_combination.html").is_file()
              and (report_dir / "action_combination.docx").is_file()
              and (report_dir / "action_combination_数据表.zip").is_file())

        # 多规则同时返回，且温度反向状态确实参与了包络。
        t_states_seen = set()
        for by_rule in data["sections"].values():
            env = by_rule["anchor_T_S"]
            for side in ("min_states", "max_states"):
                for comp in env["components"]:
                    t_states_seen.add(env[side][comp].get("T"))
        check("正/反温差状态均进入组合枚举",
              t_states_seen == {"T_pos", "T_neg"})


def group_release() -> None:
    print("\n[4] 真跑：2D 释放模型命名作用组合与车道自动冲击")
    from bridge_spec import ReleaseDef, build_beam_bridge
    from solve_2d import influence_solver_available, static_solver_available

    if not (static_solver_available() and influence_solver_available()):
        print("  SKIP 2D 释放组合真跑（缺 example_mixed / example_influence）")
        return
    spec = build_beam_bridge(span=10.0, n_spans=2, n_elem=10,
                             staged=False, lane=True)
    for lane in spec.lanes:
        lane.impact = 1.0
    spec.releases = [
        ReleaseDef(elem=3, end="J", types=["M"]),
        ReleaseDef(elem=4, end="I", types=["M"]),
    ]
    rule = CombinationRule(
        "R", "2D释放组合", 1.2, 1.0, {"Q": 1.4}, "释放模型自动冲击验证")
    with tempfile.TemporaryDirectory(prefix="bs_action2d_rel_") as td:
        res = AC.solve_action_combinations_2d(
            spec, [AC.LiveLoadAction2D("Q")], [rule], Path(td) / "out")
        data = res.to_dict()
        rc = data.get("release_condensation") or {}
        zc = rc.get("zero_check") or {}
        rel_secs = [(3, "j"), (4, "i")]
        zero_ok = all(
            abs(res.permanent_states[sec][0].components["My"]) <= 1e-6
            and all(abs(st.components["My"]) <= 1e-6
                    for st in res.action_states["Q"][sec])
            and all(abs(env.min_values["My"]) <= 1e-6
                    and abs(env.max_values["My"]) <= 1e-6
                    for env in res.envelopes[sec].values())
            for sec in rel_secs)
        fixed_env = res.envelopes[(3, "i")]["R"]
        fixed_ok = max(abs(fixed_env.min_values["My"]),
                       abs(fixed_env.max_values["My"])) > 1.0
        check("2D 释放模型命名组合释放端全状态/包络归零",
              rc.get("enabled") is True
              and rc.get("release_count") == 2
              and rc.get("released_dofs") == 2
              and zc.get("ok") is True
              and zc.get("checked_dofs") == 2
              and zc.get("all_checked") is True
              and zero_ok and fixed_ok,
              f"residual_ratio={zc.get('max_residual_ratio')}")
        live = rc.get("live_lane_factors") or []
        check("2D 释放模型组合回显车道自动冲击因子>1",
              len(live) == 1 and live[0].get("action") == "Q"
              and live[0].get("impact_mode") == "include"
              and float(live[0].get("factor", 1.0)) > 1.0,
              str(live))


def main() -> int:
    print("2D 命名作用与完整状态组合守卫")
    group_offline()
    group_jtg_rules()
    group_live()
    group_release()
    bad = [n for n, ok, _ in CHECKS if not ok]
    for n, ok, d in CHECKS:
        print(("PASS " if ok else "FAIL ") + n + (f"  — {d}" if not ok and d else ""))
    print(f"\n汇总: {len(CHECKS) - len(bad)}/{len(CHECKS)} 通过"
          + (f"；失败: {bad}" if bad else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
