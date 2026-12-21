#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""3D 命名作用与完整状态组合守卫（离线契约 + 真跑叠加对拍）。"""
from __future__ import annotations

import copy
import contextlib
import io
import json
import math
import sys
import tempfile
from types import SimpleNamespace
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from console_utf8 import setup_console  # noqa: E402
setup_console()

import action_combinations_3d as A3  # noqa: E402
import fem_eigen_3d  # noqa: E402
import live_state_concurrent as LSC  # noqa: E402
from grillage_3d import build_box_grillage_3d  # noqa: E402
from load_combination import (CombinationRule, EffectState,  # noqa: E402
                              verify_controlling_state)
from model_spec_3d import (ElemLoad3D, NodalLoad3D, Release3D,  # noqa: E402
                           TempProfile3D)
from temperature_gradient import (apply_profile_to_model3d,  # noqa: E402
                                  default_3d_element_selector)

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def close(a: float, b: float, rel: float = 2e-5, abs_tol: float = 1e-4) -> bool:
    return abs(a - b) <= max(abs_tol, rel * max(abs(a), abs(b)))


def raises(fn, needle: str = "") -> bool:
    try:
        fn()
    except (ValueError, KeyError) as exc:
        return needle in str(exc)
    return False


SPANS = (10.0, 10.0, 10.0)
TEMPERATURE = {"T1": 14.0, "T2": 5.5, "A": 0.10, "B": 0.40, "H": 2.5}


def make_model(*, staged: bool = False):
    return build_box_grillage_3d(
        spans=SPANS, B=12.0, n_lines=5, panel=5.0, q_deck=100e3,
        staged=staged, lane_code="JTG_D60",
        lane_ys=None if staged else (-3.0, 3.0),
        lane_impacts=None if staged else (1.25, 1.25))


def make_actions(model):
    mid = next(n for n in model.nodes
               if abs(n.x - 15.0) < 1e-9 and abs(n.y) < 1e-9)
    settle_node = next(b.node for b in model.boundaries if b.dofs == (2, 3))
    actions = [
        A3.TemperatureAction3D("T", (
            A3.TemperatureProfileCase3D("T_pos", TEMPERATURE),
            A3.TemperatureProfileCase3D(
                "T_neg", {**TEMPERATURE, "T1": -7.0, "T2": -2.75}),
        )),
        A3.SettlementAction3D("S", (
            A3.SettlementCase3D("S1", {(settle_node, 3): 0.001}),
        )),
        A3.LoadDeltaAction3D("L", (
            A3.NodalLoadCase3D("L1", (
                NodalLoad3D(node=mid.id, dof=3, value=-100e3),)),
        )),
        A3.LiveLoadAction3D("Q", joint_lane_ids=(0, 1), lane_group_factor=0.78),
    ]
    rule = CombinationRule(
        "ALL", "四类作用完整状态组合", 1.2, 1.0,
        {"T": 0.8, "S": 0.5, "L": 1.0, "Q": 1.4}, "验证用显式系数")
    return actions, rule


def offline_checks() -> None:
    print("[1] 固定线性边界与拒绝条件")
    base = make_model()
    errs: list[str] = []
    for label, fn, needle in [
        ("基准含温度", lambda: A3._validate_base_spec(_with_temperature(base)), "温度"),
        ("基准含非零沉降", lambda: A3._validate_base_spec(_with_settlement(base)), "非零支座位移"),
        ("基准含单元荷载", lambda: A3._validate_base_spec(_with_elem_load(base)), "ELEMENT_LOAD"),
        ("非 BEAM 单元", lambda: A3._validate_base_spec(_with_truss(base)), "BEAM"),
        ("基准含徐变", lambda: A3._validate_base_spec(_with_creep(base)), "徐变/收缩"),
        ("基准含 K0", lambda: A3._validate_base_spec(_with_k0(base)), "K0Y/K0Z"),
    ]:
        if not raises(fn, needle):
            errs.append(label)
    check("既有温度/非零沉降/单元荷载/非BEAM/徐变/K0 全部显式拒绝",
          not errs, "缺失 " + "/".join(errs) if errs else "6/6")

    rel = copy.deepcopy(base)
    rel.releases = [Release3D(elem=1, end="J", types=["MY", "VZ"])]
    rel_info = A3._validate_base_spec(rel)["release_condensation"]
    rel_rule = CombinationRule(
        "R_REL", "释放往返", 1.2, 1.0, {"Q": 1.4}, "离线释放工程")
    rel_proj = A3.action_project_to_dict(
        rel, [A3.LiveLoadAction3D("Q")], [rel_rule])
    rel_loaded, _, _ = A3.load_action_project_3d(
        json.loads(json.dumps(rel_proj, ensure_ascii=False, allow_nan=False)))
    check("3D 释放元数据校验且作用工程 JSON 往返保留 *RELEASE",
          rel_info.get("enabled") is True
          and rel_info.get("release_count") == 1
          and rel_info.get("released_dofs") == 2
          and rel_info.get("ends") == [
              {"elem": 1, "end": "J", "components": ["Vz", "My"]}]
          and "*RELEASE\n1 J MY VZ\n" in rel_loaded.to_dat()
          and rel_loaded.to_dat() == rel.to_dat()
          and A3._validate_base_spec(rel_loaded)["release_condensation"] == rel_info)

    bad_release = copy.deepcopy(base)
    bad_release.releases = [SimpleNamespace(elem=999, end="J", types=["MY"])]
    dup_release = copy.deepcopy(base)
    dup_release.releases = [SimpleNamespace(elem=1, end="J", types=["MY", "MY"])]
    audit_bad = False
    try:
        A3._audit_release_condensation_3d(
            {"enabled": True, "release_count": 1, "released_dofs": 1,
             "ends": [{"elem": 1, "end": "J", "components": ["My"]}]},
            {(1, "j"): [EffectState("G:base", {"My": 5.0})]}, {}, {})
    except A3.ActionCombination3DError:
        audit_bad = True
    check("3D 非法释放引用/重复分量与释放端非零残差显式拒绝",
          raises(lambda: A3._validate_base_spec(bad_release), "不存在")
          and raises(lambda: A3._validate_base_spec(dup_release), "重复")
          and audit_bad)

    staged = make_model(staged=True)
    staged_info = A3._validate_base_spec(staged)
    dphi_ok = copy.deepcopy(staged)
    dphi_ok.stages[1].creep_dphi = 0.2
    dphi_info = A3._validate_base_spec(dphi_ok)
    creep_ok = copy.deepcopy(staged)
    creep_ok.creep_phi = 0.2
    creep_ok.shrinkage_ecs = 1.0e-4
    creep_info = A3._validate_base_spec(creep_ok)
    bad_stage_specs = []
    for mutate in (
        lambda sp: setattr(sp.stages[1], "time", 28.0),
        lambda sp: setattr(sp.stages[1], "creep_dphi", -0.1),
        lambda sp: setattr(sp.stages[1], "ce_constants", {1: 0.01}),
        lambda sp: setattr(sp.stages[-1], "deactivate",
                           [sp.stages[-1].activate[-1]]),
    ):
        bad = copy.deepcopy(staged)
        mutate(bad)
        bad_stage_specs.append(raises(lambda b=bad: A3._validate_base_spec(b)))
    curve_bad = copy.deepcopy(staged)
    curve_bad.creep_phi0 = 1.0
    curve_ok = copy.deepcopy(staged)
    curve_ok.creep_phi0 = 0.2
    for st, tm in zip(curve_ok.stages, (7.0, 30.0, 100.0)):
        st.time = tm
    curve_info = A3._validate_base_spec(curve_ok)
    k0_bad = copy.deepcopy(staged)
    k0_bad.k0_creep_couple = True
    check("施工阶段基准接纳 DPHI/模型徐变收缩/完整龄期曲线；缺 TIME/负 DPHI/K0/CE/未全激活拒绝",
          staged_info.get("staged") is True
          and staged_info.get("stage_count") == len(staged.stages)
          and dphi_info.get("base_time_effects", {}).get("creep") is True
          and creep_info.get("base_time_effects", {}).get("creep") is True
          and creep_info.get("base_time_effects", {}).get("shrinkage") is True
          and curve_info.get("base_time_effects", {}).get("age_curve") is True
          and curve_info.get("base_time_effects", {}).get("stage_times")
          == [7.0, 30.0, 100.0]
          and all(bad_stage_specs)
          and raises(lambda: A3._validate_base_spec(curve_bad), "TIME>0")
          and raises(lambda: A3._validate_base_spec(k0_bad), "K0"),
          str(bad_stage_specs))

    stage_temp = copy.deepcopy(staged)
    stage_temp.stages[-1].temp_profiles = [TempProfile3D(
        elements="ALL", T1=14.0, T2=5.5, A=0.1, B=0.3, H=2.5)]
    stage_temp_info = A3._validate_base_spec(stage_temp)
    one_stage_temp = copy.deepcopy(base)
    one_stage_temp.stages[0].temp_profiles = [TempProfile3D(
        elements="ALL", T1=14.0, T2=5.5, A=0.1, B=0.3, H=2.5)]
    check("3D 多阶段接纳阶段温度梯度并写审计，单阶段阶段温度仍显式拒绝",
          stage_temp_info.get("base_temperature_effects", {}).get("enabled") is True
          and stage_temp_info["base_temperature_effects"].get("stage_ids")
          == [int(stage_temp.stages[-1].id)]
          and raises(lambda: A3._validate_base_spec(one_stage_temp), "单阶段"),
          str(stage_temp_info.get("base_temperature_effects")))

    rule = CombinationRule("R", "测试", 1.2, 1.0, {"Q": 1.4}, "显式测试")
    act = A3.LiveLoadAction3D("Q")
    check("空作用/空规则/重复作用/保留名 G 在求解前拒绝",
          raises(lambda: A3.solve_action_combinations_3d(base, [], [rule], "out"), "可变作用")
          and raises(lambda: A3.solve_action_combinations_3d(base, [act], [], "out"), "CombinationRule")
          and raises(lambda: A3.solve_action_combinations_3d(
              base, [act, A3.LiveLoadAction3D("Q")], [rule], "out"), "重复")
          and raises(lambda: A3.solve_action_combinations_3d(
              base, [A3.LiveLoadAction3D("G")], [rule], "out"), "保留名"))

    print("[2] 支座沉降按自由度拆行，不连带其它约束自由度")
    sn = next(b.node for b in base.boundaries if b.dofs == (2, 3))
    split = copy.deepcopy(base)
    A3._apply_settlement_deltas(split, {(sn, 3): 0.001})
    rows = [b for b in split.boundaries if b.node == sn]
    txt = split.to_dat().splitlines()
    check("原 2-3 共用约束拆为 2 与 3 单自由度行，仅竖向写入 0.001",
          len(rows) == 2
          and {(b.dofs[0], b.dofs[1], round(b.value, 9)) for b in rows}
              == {(2, 2, 0.0), (3, 3, 0.001)}
          and f"{sn} 2" in txt and f"{sn} 3 0.001" in txt
          and f"{sn} 2-3" not in txt)
    check("沉降引用缺失/重复约束节点时拒绝",
          raises(lambda: A3._apply_settlement_deltas(copy.deepcopy(base), {(99999, 3): 0.001}), "不存在")
          and raises(lambda: A3._apply_settlement_deltas(copy.deepcopy(base), {(sn, 1): 0.001}), "唯一对应"))

    print("[3] 附加荷载与状态/组合纯函数")
    bad_elem = copy.deepcopy(base)
    check("附加荷载拒绝 ELEMENT_LOAD/缺失节点/越界自由度",
          raises(lambda: A3._add_nodal_loads(
              copy.deepcopy(base), [ElemLoad3D(e_from=1, dir="GZ", q1=-1, q2=-1)]), "ELEMENT_LOAD")
          and raises(lambda: A3._add_nodal_loads(
              copy.deepcopy(base), [NodalLoad3D(node=99999, dof=3, value=-1.0)]), "不存在")
          and raises(lambda: A3._add_nodal_loads(
              copy.deepcopy(base), [NodalLoad3D(node=base.nodes[0].id, dof=7, value=-1.0)]), "越界"))
    check("空状态 ID 与重复状态 ID 拒绝",
          raises(lambda: A3._validate_case_ids([], "作用"), "至少")
          and raises(lambda: A3._validate_case_ids(
              [A3.NodalLoadCase3D("", ()), A3.NodalLoadCase3D("", ())], "作用"), "不能为空")
          and raises(lambda: A3._validate_case_ids(
              [A3.NodalLoadCase3D("A", ()), A3.NodalLoadCase3D("A", ())], "作用"), "重复"))
    g = EffectState("G:base", {"N": 10.0, "My": 100.0, "Vz": 20.0})
    q = EffectState("L0:E1:i:My:max", {"N": 2.0, "My": 50.0, "Vz": -5.0})
    env = A3.combine_section_action_states_3d(
        [g], {"Q": [q]}, [rule], max_states=100)["R"]
    check("纯组合函数在完整 N/My/Vz 状态上取并发极值",
          env.concurrent_states and not env.marginal_component_corners
          and close(env.max_values["My"], 1.2 * 100.0 + 1.4 * 50.0, 1e-12, 1e-12))

    print("[4] 3D 作用工程 JSON：可审计往返、严格拒绝与非法 CLI")
    actions, project_rule = make_actions(base)
    project = A3.action_project_to_dict(base, actions, [project_rule])
    project_text = json.dumps(project, ensure_ascii=False, allow_nan=False)
    spec2, actions2, rules2 = A3.load_action_project_3d(json.loads(project_text))
    roundtrip_ok = (
        project.get("schema") == A3.ACTION_PROJECT_SCHEMA
        and project.get("schema_version") == A3.ACTION_PROJECT_VERSION
        and spec2.to_dat() == base.to_dat()
        and isinstance(actions2[0], A3.TemperatureAction3D)
        and actions2[0].cases[0].elements is None
        and isinstance(actions2[1], A3.SettlementAction3D)
        and actions2[1].cases[0].boundary_values == {(sn, 3): 0.001}
        and isinstance(actions2[2], A3.LoadDeltaAction3D)
        and isinstance(actions2[2].cases[0].nodal_loads[0], NodalLoad3D)
        and isinstance(actions2[3], A3.LiveLoadAction3D)
        and actions2[3].joint_lane_ids == (0, 1)
        and close(actions2[3].lane_group_factor, 0.78, 1e-12, 1e-12)
        and rules2[0].variable_coefficients == project_rule.variable_coefficients
        and rules2[0].basis == project_rule.basis
    )
    with tempfile.TemporaryDirectory(prefix="bs_action3d_json_") as td:
        jp = Path(td) / "project.json"
        jp.write_text(project_text, encoding="utf-8")
        spec3, actions3, rules3 = A3.load_action_project_3d(jp)
        roundtrip_ok &= (spec3.to_dat() == base.to_dat()
                         and len(actions3) == 4 and len(rules3) == 1)
    check("基准 ModelSpec3D、四类作用与规则 JSON 往返且 DAT 逐字节一致",
          roundtrip_ok)

    def bad_project(mutate, needle: str) -> bool:
        obj = copy.deepcopy(project)
        mutate(obj)
        try:
            A3.load_action_project_3d(obj)
        except (A3.ActionCombination3DError, ValueError) as exc:
            return needle in str(exc)
        return False

    bad_stage_model = make_model(staged=True)
    bad_stage_model.stages[1].time = 28.0
    negs = [
        bad_project(lambda o: o.__setitem__("schema", "bad"), "不是"),
        bad_project(lambda o: o.__setitem__("schema_version", 2), "版本"),
        bad_project(lambda o: o.__setitem__("extra", 1), "未知字段"),
        bad_project(lambda o: o["actions"][1].__setitem__("key", "T"), "重复"),
        bad_project(lambda o: o["actions"][0].__setitem__("kind", "bogus"), "未知作用"),
        bad_project(lambda o: o["actions"][0]["cases"][0]["values"].pop("T2"), "缺少字段"),
        bad_project(lambda o: o["actions"][0]["cases"][0]["values"].__setitem__("T1", float("inf")), "非有限"),
        bad_project(lambda o: o["actions"][1]["cases"][0]["boundary_values"][0].__setitem__("dof", 7), "dof/value"),
        bad_project(lambda o: o["actions"][1]["cases"][0]["boundary_values"].append(
            {"node": sn, "dof": 3, "value": 0.001}), "重复"),
        bad_project(lambda o: o["actions"][2]["cases"][0].__setitem__("elem_loads", []), "未知字段"),
        bad_project(lambda o: o["actions"][3].__setitem__("impact_mode", "bad"), "include/exclude"),
        bad_project(lambda o: o["actions"][3].__setitem__("joint_lane_ids", None), "仅能配合"),
        bad_project(lambda o: o["actions"][3].__setitem__("joint_lane_ids", [0, 0]), "重复"),
        bad_project(lambda o: o["rules"][0]["variable_coefficients"].pop("L"), "不匹配"),
        bad_project(lambda o: o["rules"].append(copy.deepcopy(o["rules"][0])), "重复"),
        bad_project(lambda o: o.__setitem__(
            "permanent_spec", bad_stage_model.model_dump(mode="json")),
            "DPHI"),
    ]
    check("错误 schema/版本/字段/作用/温度/沉降/荷载/活载/规则/非法阶段均拒绝",
          all(negs), f"{sum(negs)}/{len(negs)}")

    ser_bad: list[bool] = []
    try:
        A3.action_project_to_dict(
            base, actions, [CombinationRule("BAD", "x", 1.0, 1.0,
                                            {"Q": 1.0}, "x")])
        ser_bad.append(False)
    except A3.ActionCombination3DError as exc:
        ser_bad.append("不匹配" in str(exc))
    bad_cat_actions = [A3.TemperatureAction3D(
        "T", actions[0].cases, category="bogus"), *actions[1:]]
    try:
        A3.action_project_to_dict(base, bad_cat_actions, [project_rule])
        ser_bad.append(False)
    except A3.ActionCombination3DError as exc:
        ser_bad.append("不受支持" in str(exc))
    bad_temp_actions = [A3.TemperatureAction3D(
        "T", (A3.TemperatureProfileCase3D("T_pos", {"T1": 1.0}),)), *actions[1:]]
    try:
        A3.action_project_to_dict(base, bad_temp_actions, [project_rule])
        ser_bad.append(False)
    except A3.ActionCombination3DError as exc:
        ser_bad.append("缺少字段" in str(exc))
    check("序列化入口同样核对规则作用集合/类别/温度字段",
          all(ser_bad), f"{sum(ser_bad)}/3")

    with tempfile.TemporaryDirectory(prefix="bs_action3d_badcli_") as td:
        bad_path = Path(td) / "bad.json"
        bad_out = Path(td) / "out.json"
        bad_path.write_text('{"schema":"bad"}', encoding="utf-8")
        with contextlib.redirect_stdout(io.StringIO()):
            rc_bad = A3._cli([str(bad_path), "-o", str(bad_out)])
        check("CLI 遇到非法工程返回非零且不落半成品输出",
              rc_bad != 0 and not bad_out.exists())

    print("[5] JTG D60-2015 3D 规则模板：基本/频遇/准永久与 3D 冲击推断")
    cats = A3.categories_from_actions(actions)
    basic_book = A3.jtg_d60_2015_basic_rules(
        cats, safety_class="II", leading_actions=["Q"], vehicle_impact_factor=1.0)
    rb = basic_book.rules[0]
    frequent_book = A3.jtg_d60_2015_frequent_rules(cats)
    quasi_book = A3.jtg_d60_2015_quasi_rules(cats)
    rf, rq = frequent_book.rules[0], quasi_book.rules[0]
    basic_i = A3.jtg_d60_2015_basic_rules(
        cats, safety_class="I", leading_actions=["Q"]).rules[0]
    check("基本/频遇/准永久系数与安全等级缩放遵循 JTG D60-2015",
          rb.key == "JTG_D60_2015_ULS__Q"
          and close(rb.permanent_unfavorable, 1.2, 1e-12, 1e-12)
          and close(rb.variable_coefficients["Q"], 1.4, 1e-12, 1e-12)
          and close(rb.variable_coefficients["T"], 1.05, 1e-12, 1e-12)
          and close(rb.variable_coefficients["L"], 1.05, 1e-12, 1e-12)
          and close(rb.variable_coefficients["S"], 0.5, 1e-12, 1e-12)
          and "§4.1.5" in rb.basis
          and close(basic_i.permanent_unfavorable, 1.32, 1e-12, 1e-12)
          and close(basic_i.variable_coefficients["Q"], 1.54, 1e-12, 1e-12)
          and close(rf.variable_coefficients["Q"], 0.7, 1e-12, 1e-12)
          and close(rf.variable_coefficients["T"], 0.8, 1e-12, 1e-12)
          and close(rf.variable_coefficients["L"], 1.0, 1e-12, 1e-12)
          and close(rq.variable_coefficients["Q"], 0.4, 1e-12, 1e-12)
          and "§4.1.6" in rf.basis and "§4.1.6" in rq.basis)

    actions_excl = [*actions[:3], A3.LiveLoadAction3D(
        "Q", impact_mode="exclude", joint_lane_ids=(0, 1), lane_group_factor=0.78)]
    tmpl_all = {
        "standard": "JTG D60-2015", "limit_state": "all",
        "safety_class": "II", "leading_actions": ["Q"]}
    tpl_project = A3.action_project_to_dict(
        base, actions_excl, rule_template=tmpl_all)
    _, _, tpl_rules = A3.load_action_project_3d(tpl_project)
    by_key = {r.key: r for r in tpl_rules}
    uls = by_key.get("JTG_D60_2015_ULS__Q")
    check("rule_template=all 按显式车道冲击 1.25 推断 ULS 并生成三类规则",
          "rules" not in tpl_project and tpl_project.get("rule_template") == tmpl_all
          and set(by_key) == {"JTG_D60_2015_ULS__Q", "JTG_D60_2015_SL_FREQUENT",
                              "JTG_D60_2015_SL_QUASI"}
          and uls is not None
          and close(uls.variable_coefficients["Q"], 1.4 * 1.25, 1e-12, 1e-12)
          and close(by_key["JTG_D60_2015_SL_FREQUENT"].variable_coefficients["Q"], 0.7, 1e-12, 1e-12)
          and close(by_key["JTG_D60_2015_SL_QUASI"].variable_coefficients["Q"], 0.4, 1e-12, 1e-12))

    def tmpl_bad(acts, tmpl, needle: str) -> bool:
        try:
            A3._rules_from_template_3d(base, acts, tmpl)
        except A3.ActionCombination3DError as exc:
            return needle in str(exc)
        return False

    auto_base = copy.deepcopy(base)
    for lane in auto_base.lanes:
        lane.impact = 1.0
    tmpl_negs = [
        tmpl_bad(actions, {"standard": "BOGUS", "limit_state": "basic"}, "不支持"),
        tmpl_bad(actions, {"standard": "JTG D60-2015", "limit_state": "x"}, "basic/frequent"),
        tmpl_bad(actions, {**tmpl_all, "leading_actions": "Q"}, "数组或 null"),
        tmpl_bad(actions, {**tmpl_all, "coefficient_overrides": []}, "必须是对象"),
        tmpl_bad(actions_excl, {"standard": "JTG D60-2015", "limit_state": "frequent",
                                "vehicle_impact_factor": 1.25}, "不能设置"),
        tmpl_bad(actions, {"standard": "JTG D60-2015", "limit_state": "all"}, "limit_state='all'"),
        tmpl_bad(actions_excl, {"standard": "JTG D60-2015", "limit_state": "basic",
                                "leading_actions": ["S"]}, "不能作为基本组合主导"),
        tmpl_bad(actions_excl, {"standard": "JTG D60-2015", "limit_state": "basic",
                                "coefficient_overrides": {"X": 1.0}}, "未知项"),
    ]
    try:
        A3._rules_from_template_3d(
            auto_base, actions_excl,
            {"standard": "JTG D60-2015", "limit_state": "basic", "leading_actions": ["Q"]})
        auto_reject = False
    except A3.ActionCombination3DError as exc:
        auto_reject = "vehicle_impact_factor" in str(exc)
    check("模板拒绝未知标准/状态/覆盖/含冲击 SLS/all 主导沉降/自动冲击缺因子",
          all(tmpl_negs) and auto_reject, f"{sum(tmpl_negs)}/{len(tmpl_negs)} + auto")
    check("action_project_to_dict 必须且只能给 rules 或 rule_template",
          raises(lambda: A3.action_project_to_dict(base, actions),
                 "只能给 rules 或 rule_template")
          and raises(lambda: A3.action_project_to_dict(
              base, actions, [project_rule], rule_template=tmpl_all),
              "只能给 rules 或 rule_template"))

    print("[5b] 3D 六分量活载状态影响线解析与候选状态")
    six_sample = "\n".join([
        "live state influence",
        "schema=bridgestudio.live_state_influence",
        "schema_version=1",
        "basis=linear_elastic_final_stage_lane_model",
        "lane_count=1",
        "L0 npos=2 q=-1000 p=-5000 impact=1.2 reduction=1 lane_count=1 "
        "eccentricity=1 factor=1.2 weights=5,5 nodes=1,2",
        "T 0 E1 i N=0,1 Vy=2,3 Vz=4,5 T=6,7 My=8,9 Mz=10,11",
        "end",
    ])
    old_sample = "\n".join([
        "live state influence",
        "schema=bridgestudio.live_state_influence",
        "schema_version=1",
        "basis=linear_elastic_final_stage_lane_model",
        "lane_count=1",
        "L0 npos=2 q=-1000 p=-5000 impact=1.2 reduction=1 lane_count=1 "
        "eccentricity=1 factor=1.2 weights=5,5 nodes=1,2",
        "T 0 E1 i N=0,1 My=8,9 Vz=4,5",
        "end",
    ])
    six = LSC.parse_live_state_text(six_sample)
    old = LSC.parse_live_state_text(old_sample)
    inp6 = six.targets[(0, 1, "i")]
    inp3 = old.targets[(0, 1, "i")]
    check("六分量影响线解析保留 N/Vy/Vz/T/My/Mz 且旧三力文件兼容",
          inp6.has_full_forces and inp6.Vy == (2.0, 3.0)
          and inp6.T == (6.0, 7.0) and inp6.Mz == (10.0, 11.0)
          and not inp3.has_full_forces and inp3.Vy == () and inp3.T == ()
          and inp3.vector("My") == (8.0, 9.0))
    bad_partial = six_sample.replace(" Vy=2,3 Vz=4,5 T=6,7 My=8,9 Mz=10,11",
                                     " Vy=2,3 Vz=4,5 My=8,9")
    bad_len = six_sample.replace("Vy=2,3", "Vy=2,3,4")
    check("六分量影响线缺项(T/Mz)或向量长度不一致显式拒绝",
          raises(lambda: LSC.parse_live_state_text(bad_partial), "Vy/T/Mz")
          and raises(lambda: LSC.parse_live_state_text(bad_len), "六分量向量长度"))

    sec_obj = A3._section_for_elem(base, 1)
    funcs = A3._section_functionals(sec_obj)
    func3 = {"My": (0.0, 1.0, 0.0)}
    func6 = {"My": (0.0, 0.0, 0.0, 0.0, 1.0, 0.0)}
    states6 = LSC.generate_linear_response_states(six, 1, "i", func6)
    states3 = LSC.generate_linear_response_states(six, 1, "i", func3)
    s6 = next(s for s in states6 if s.state_id.endswith(":My:max"))
    s3 = next(s for s in states3 if s.state_id.endswith(":My:max"))
    check("六元泛函输出六分量，三元泛函保持 N/My/Vz 且 My 同值",
          set(funcs) >= {"N", "Vy", "Vz", "T", "My", "Mz"}
          and all(len(funcs[k]) == 6 for k in ("N", "Vy", "Vz", "T", "My", "Mz"))
          and set(s6.components) == {"N", "Vy", "Vz", "T", "My", "Mz"}
          and set(s3.components) == {"N", "My", "Vz"}
          and close(s6.components["My"], s3.components["My"], 1e-12, 1e-12))
    check("混合 3/6 元泛函与旧三力文件请求六分量均显式拒绝",
          raises(lambda: LSC.generate_linear_response_states(
              six, 1, "i", {"My": (0.0, 1.0, 0.0), "T": (0.0, 0.0, 0.0, 1.0, 0.0, 0.0)}),
              "长度必须一致")
          and raises(lambda: LSC.generate_linear_response_states(old, 1, "i", func6),
                     "缺少 Vy"))

    raw6 = {"N": 1.0, "Vy": 2.0, "Vz": 3.0, "T": 4.0, "My": 5.0, "Mz": 6.0}
    st6 = A3._effect_state(sec_obj, raw6, "raw6")
    check("3D 六分量状态换算保留 Vy/T/Mz 且差值与状态缺项显式拒绝",
          {"N", "Vy", "Vz", "T", "My", "Mz"} <= set(st6.components)
          and close(st6.components["Vy"], 2.0)
          and close(st6.components["T"], 4.0) and close(st6.components["Mz"], 6.0)
          and raises(lambda: A3._effect_state(
              sec_obj, {k: v for k, v in raw6.items() if k != "T"}, "bad"),
              "N/Vy/Vz/T/My/Mz")
          and raises(lambda: A3._delta_from_base(
              {"final_beam": {(1, "i"): {"N": 0.0, "My": 0.0, "Vz": 0.0}}},
              {"final_beam": {(1, "i"): {"N": 0.0, "My": 0.0, "Vz": 0.0}}},
              (1, "i")), "六分量"))


def _with_temperature(base):
    m = copy.deepcopy(base)
    m.lanes = []
    apply_profile_to_model3d(m, TEMPERATURE, elements=None, target="final")
    return m


def _with_settlement(base):
    m = A3._clean_base(base)
    m.boundaries[0].value = 0.001
    return m


def _with_elem_load(base):
    m = A3._clean_base(base)
    m.elem_loads = [ElemLoad3D(e_from=1, dir="GZ", q1=-1.0, q2=-1.0)]
    return m


def _with_truss(base):
    m = A3._clean_base(base)
    m.etypes[0].kind = "TRUSS"
    return m


def _with_creep(base):
    m = A3._clean_base(base)
    m.creep_phi = 1.0
    return m


def _with_k0(base):
    m = A3._clean_base(base)
    m.elements[0].k0y = 0.001
    return m


def kernel_checks() -> None:
    print("[6] FEM-Eigen 真跑：四类作用 → 完整状态组合 → 直接静力叠加对拍")
    if not fem_eigen_3d.fem_eigen_3d_available():
        print("  SKIP 未找到 example_3d_grillage.exe（CI 源码检出环境不计为通过）")
        return

    model = make_model()
    mid = next(n for n in model.nodes
               if abs(n.x - 15.0) < 1e-9 and abs(n.y) < 1e-9)
    settle_node = next(b.node for b in model.boundaries if b.dofs == (2, 3))
    actions, rule = make_actions(model)

    with tempfile.TemporaryDirectory(prefix="bs_actions3d_") as td:
        tmp = Path(td)
        result = A3.solve_action_combinations_3d(
            model, actions, [rule], tmp / "actions", max_states=200_000)
        doc = result.to_dict()
        check("schema/版本/basis/完整状态口径与梁端截面数",
              doc.get("schema") == A3.ACTION_COMBINATION_SCHEMA
              and doc.get("schema_version") == A3.ACTION_COMBINATION_VERSION
              and doc.get("basis") == A3.ACTION_BASIS
              and doc.get("concurrent_states") is True
              and doc.get("marginal_component_corners") is False
              and doc.get("component_scope") == ["N", "Vy", "Vz", "T", "My", "Mz"]
              and len(result.envelopes) == 2 * len(model.elements)
              and len(doc.get("sections", {})) == len(result.envelopes),
              f"{len(result.envelopes)} 梁端")

        amap = {a["key"]: a for a in doc["actions"]}
        check("四类作用元数据：T2/S1/L1、Q 联合 2 车道×0.78",
              amap["T"]["kind"] == "temperature" and amap["T"]["state_count"] == 2
              and amap["S"]["kind"] == "settlement" and amap["S"]["state_count"] == 1
              and amap["L"]["kind"] == "load_delta" and amap["L"]["state_count"] == 1
              and amap["Q"]["load_layout"] == "multilane_joint"
              and amap["Q"]["joint_lane_ids"] == [0, 1]
              and close(amap["Q"]["lane_group_factor"], 0.78, 1e-12, 1e-12))

        comps_ok = True
        for sec, sec_envs in result.envelopes.items():
            real = A3._section_for_elem(model, int(sec[0]))
            want = {"N", "Vy", "Vz", "T", "My", "Mz"}
            if float(real.WT) > 0.0 or float(real.WB) > 0.0:
                want |= {"sigma_top_pa", "sigma_bot_pa"}
            else:
                want.add("sigma_axial_pa")
            if float(real.AW) > 0.0:
                want.add("signed_shear_pa")
            comps_ok &= all(set(env.components) == want for env in sec_envs.values())
        check("每个梁端按自身截面属性生成一致的六分量内力与应力分量", comps_ok)

        keys = [a.key for a in actions]
        all_verify = True
        for sec, envs in result.envelopes.items():
            p_states = {"G": result.permanent_states[sec]}
            v_states = {k: result.action_states[k][sec] for k in keys}
            for env in envs.values():
                for comp in env.components:
                    for side in ("min", "max"):
                        try:
                            verify_controlling_state(env, comp, side, p_states, v_states)
                        except Exception:
                            all_verify = False
        check("每个控制状态的 G/T/S/L/Q 状态 ID 可独立回算全部内力/应力分量", all_verify)

        s_dat = tmp / "actions" / "S" / "case_0" / "S_0.dat"
        s_lines = s_dat.read_text(encoding="utf-8").splitlines() if s_dat.is_file() else []
        untouched = next(b.node for b in model.boundaries
                         if b.dofs == (2, 3) and b.node != settle_node)
        check("沉降真跑 DAT 拆开目标节点且保留未沉降支座的 2-3 共用约束",
              f"{settle_node} 2" in s_lines
              and f"{settle_node} 3 0.001" in s_lines
              and f"{settle_node} 2-3" not in s_lines
              and f"{untouched} 2-3" in s_lines)

        t_dat = tmp / "actions" / "T" / "case_0" / "T_0.dat"
        t_lines = t_dat.read_text(encoding="utf-8").splitlines() if t_dat.is_file() else []
        want_sel = default_3d_element_selector(model)
        check("温度默认只施加到带宽度剖面的梁格纵梁，不漏到横梁",
              any(f"1 {want_sel} " in ln for ln in t_lines)
              and want_sel != "ALL")

        # 选一个组合信号最大的梁端，逐项构造直接静力模型对拍。
        chosen = None
        for sec in result.envelopes:
            g = result.permanent_states[sec][0]
            t = next(s for s in result.action_states["T"][sec] if s.state_id == "T_pos")
            s = result.action_states["S"][sec][0]
            l = result.action_states["L"][sec][0]
            q = next(s for s in result.action_states["Q"][sec]
                     if s.state_id.endswith(":My:max"))
            exp = {c: (1.2 * g.components[c] + 0.8 * t.components[c]
                       + 0.5 * s.components[c] + 1.0 * l.components[c]
                       + 1.4 * q.components[c])
                   for c in ("N", "Vy", "Vz", "T", "My", "Mz")}
            score = max(abs(v) for v in exp.values())
            if chosen is None or score > chosen[0]:
                chosen = (score, sec, exp, q.state_id)
        assert chosen is not None
        _, sec, expected, q_state_id = chosen

        direct = copy.deepcopy(model)
        direct.lanes = []
        direct.influences = []
        direct.lane_surface = None
        for ld in direct.stages[0].loads:
            ld.value = 1.2 * float(ld.value)
        scaled_temp = {**TEMPERATURE,
                       "T1": 0.8 * TEMPERATURE["T1"],
                       "T2": 0.8 * TEMPERATURE["T2"]}
        apply_profile_to_model3d(direct, scaled_temp, elements=None, target="final")
        A3._apply_settlement_deltas(direct, {(settle_node, 3): 0.5 * 0.001})
        direct.stages[0].loads.append(
            NodalLoad3D(node=mid.id, dof=3, value=-100e3))

        live_data = fem_eigen_3d.solve_live_state_influences(
            model, tmp / "live_probe", timeout=120)["data"]
        eid, end = sec
        for li in (0, 1):
            lane = live_data.lanes[li]
            phi = live_data.targets[(li, eid, end)].My
            active = [i for i, v in enumerate(phi) if lane.q * v > 0.0]
            pidx = max(range(len(phi)), key=lambda i: lane.p * phi[i])
            scale = lane.factor * 0.78 * 1.4
            for i in active:
                direct.stages[0].loads.append(NodalLoad3D(
                    node=model.lanes[li].nodes[i], dof=3,
                    value=scale * lane.q * lane.weights[i]))
            direct.stages[0].loads.append(NodalLoad3D(
                node=model.lanes[li].nodes[pidx], dof=3, value=scale * lane.p))

        solved = fem_eigen_3d.solve_3d(direct, tmp / "direct", dat_name="direct.dat")
        got = solved["final_beam"][sec]
        check("四类作用按规则系数的完整状态 = 同时施加的 3D 直接静力解",
              all(close(got[c], expected[c]) for c in expected),
              f"{sec} Q={q_state_id}")

        # 冲击排除 + 单车道路径：状态 ID 必须保留真实车道，且无冲击结果一致。
        rx = A3.solve_action_combinations_3d(
            model, [A3.LiveLoadAction3D(
                "Q", impact_mode="exclude", joint_lane_ids=None)],
            [CombinationRule("QX", "去冲击单车道路径", 0.0, 0.0,
                             {"Q": 1.0}, "验证显式系数")],
            tmp / "exclude", max_states=200_000)
        q_states = rx.action_states["Q"][sec]
        l0 = next(s for s in q_states if s.state_id.startswith("L0:")
                  and s.state_id.endswith(":My:max"))
        single = LSC.generate_linear_response_states(
            live_data, eid, end, {"My": (0.0, 1.0, 0.0)}, include_impact=False)
        single_l0 = next(s for s in single if s.state_id.startswith("L0:")
                         and s.state_id.endswith(":My:max"))
        meta_x = rx.data["actions"][0]
        check("impact_mode=exclude + per-lane 候选保留 L0/L1 状态且与完整影响线一致",
              meta_x["load_layout"] == "per_lane_candidates"
              and meta_x["impact_mode"] == "exclude"
              and len(q_states) == 2 * 9 * 2
              and any(s.state_id.startswith("L1:") for s in q_states)
              and close(l0.components["My"], single_l0.components["My"], 1e-10, 1e-10))

        jp = tmp / "result.json"
        A3.write_action_combination_3d_json(jp, result)
        saved = json.loads(jp.read_text(encoding="utf-8"))
        check("结果 JSON 可往返且保留 schema/规则/作用/梁端",
              saved.get("schema") == A3.ACTION_COMBINATION_SCHEMA
              and saved.get("rules") == ["ALL"]
              and saved.get("rule_details", [{}])[0].get("variable_coefficients")
              == {"T": 0.8, "S": 0.5, "L": 1.0, "Q": 1.4}
              and saved.get("rule_details", [{}])[0].get("basis") == "验证用显式系数"
              and set(saved.get("sections", {})) == set(doc["sections"])
              and len(saved.get("actions", [])) == 4)

        # 工程 JSON 路径与内存调用同源：CLI 独立读工程、重跑并写审计 JSON。
        proj_doc = A3.action_project_to_dict(model, actions, [rule])
        proj_path = tmp / "action_cases_3d.json"
        proj_path.write_text(json.dumps(
            proj_doc, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
        cli_out = tmp / "cli_result.json"
        rc_cli = A3._cli([
            str(proj_path), "-o", str(cli_out),
            "--work-dir", str(tmp / "cli_work"), "--max-states", "200000",
        ])
        cli_doc = (json.loads(cli_out.read_text(encoding="utf-8"))
                   if cli_out.is_file() else {})
        key_sec = f"E{sec[0]}_{sec[1]}"
        cli_env = cli_doc.get("sections", {}).get(key_sec, {}).get("ALL", {})
        mem_env = result.envelopes[sec]["ALL"]
        same_env = (
            cli_env.get("concurrent_states") is True
            and cli_env.get("marginal_component_corners") is False
            and cli_env.get("components") == list(mem_env.components)
            and all(close(float(cli_env.get("min_values", {}).get(c, math.nan)),
                          mem_env.min_values[c])
                    and close(float(cli_env.get("max_values", {}).get(c, math.nan)),
                              mem_env.max_values[c])
                    and cli_env.get("min_states", {}).get(c) == mem_env.min_states[c]
                    and cli_env.get("max_states", {}).get(c) == mem_env.max_states[c]
                    for c in mem_env.components)
        )
        check("3D 作用工程 CLI 真跑与内存结果同源且输出审计字段完整",
              rc_cli == 0
              and cli_doc.get("schema") == A3.ACTION_COMBINATION_SCHEMA
              and len(cli_doc.get("sections", {})) == len(result.envelopes)
              and cli_doc.get("rule_details", [{}])[0].get("basis") == "验证用显式系数"
              and same_env,
              f"{key_sec} 六分量内力+应力 min/max/state ID")

        jtg_actions = [A3.LiveLoadAction3D("Q", impact_mode="include")]
        jtg_template = {
            "standard": "JTG D60-2015", "limit_state": "basic",
            "safety_class": "II", "leading_actions": ["Q"]}
        jtg_proj = A3.action_project_to_dict(
            model, jtg_actions, rule_template=jtg_template)
        jtg_path = tmp / "jtg_basic_project.json"
        jtg_path.write_text(json.dumps(
            jtg_proj, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
        jtg_out = tmp / "jtg_result.json"
        rc_jtg = A3._cli([
            str(jtg_path), "-o", str(jtg_out),
            "--work-dir", str(tmp / "jtg_work"), "--max-states", "200000",
        ])
        jtg_doc = (json.loads(jtg_out.read_text(encoding="utf-8"))
                   if jtg_out.is_file() else {})
        jr = jtg_doc.get("rule_details", [{}])[0]
        check("JTG 基本组合模板工程经 CLI 真跑生成 ULS 规则与依据",
              rc_jtg == 0
              and jtg_doc.get("rules") == ["JTG_D60_2015_ULS__Q"]
              and jr.get("name") == "JTG D60-2015 基本组合（主导：Q）"
              and close(float(jr.get("permanent_unfavorable", 0)), 1.2, 1e-12, 1e-12)
              and close(float(jr.get("variable_coefficients", {}).get("Q", 0)), 1.4, 1e-12, 1e-12)
              and "JTG D60-2015 §4.1.5" in str(jr.get("basis", ""))
              and len(jtg_doc.get("sections", {})) == len(result.envelopes))

        # 释放模型：四类作用 + 自动冲击 + 释放端全状态/包络归零审计。
        rel_model = make_model()
        for lane in rel_model.lanes:
            lane.impact = 1.0
        node_by_id = {n.id: n for n in rel_model.nodes}
        center_elems = []
        for elem in rel_model.elements:
            n1, n2 = node_by_id[elem.n1], node_by_id[elem.n2]
            if abs(n1.y) < 1e-9 and abs(n2.y) < 1e-9:
                center_elems.append((elem.id, n1.x, n2.x))
        left = next(e for e in center_elems if abs(e[2] - 10.0) < 1e-9)
        right = next(e for e in center_elems if abs(e[1] - 10.0) < 1e-9)
        rel_model.releases = [
            Release3D(elem=left[0], end="J", types=["MY"]),
            Release3D(elem=right[0], end="I", types=["MY"]),
        ]
        rel_actions, rel_rule = make_actions(rel_model)
        rel_res = A3.solve_action_combinations_3d(
            rel_model, rel_actions, [rel_rule], tmp / "release_actions",
            max_states=200_000)
        rel_doc = rel_res.to_dict()
        rel_rc = rel_doc.get("release_condensation") or {}
        rel_zero = rel_rc.get("zero_check") or {}
        rel_secs = [(left[0], "j"), (right[0], "i")]
        fixed_secs = [(left[0], "i"), (right[0], "j")]
        release_zero_ok = all(
            abs(rel_res.permanent_states[sec][0].components["My"]) <= 1e-6
            and all(abs(st.components["My"]) <= 1e-6
                    for by_sec in rel_res.action_states.values()
                    for st in by_sec.get(sec, []))
            and all(abs(env.min_values["My"]) <= 1e-6
                    and abs(env.max_values["My"]) <= 1e-6
                    for env in rel_res.envelopes[sec].values())
            for sec in rel_secs)
        fixed_nonzero = all(
            max([abs(rel_res.permanent_states[sec][0].components["My"])]
                + [max(abs(env.min_values["My"]), abs(env.max_values["My"]))
                   for env in rel_res.envelopes[sec].values()]) > 1.0
            for sec in fixed_secs)
        check("3D 释放模型进入命名作用组合且释放端全状态/包络归零",
              rel_rc.get("enabled") is True
              and rel_rc.get("release_count") == 2
              and rel_rc.get("released_dofs") == 2
              and rel_zero.get("ok") is True
              and rel_zero.get("checked_dofs") == 2
              and rel_zero.get("all_checked") is True
              and rel_zero.get("max_residual_ratio", 1.0) <= 1.0
              and release_zero_ok and fixed_nonzero,
              f"release={rel_rc.get('release_count')} "
              f"residual_ratio={rel_zero.get('max_residual_ratio')}")
        lane_factors = rel_rc.get("live_lane_factors") or []
        check("3D 释放模型组合回显车道自动冲击因子且各车道一致",
              len(lane_factors) == 2
              and all(row.get("action") == "Q"
                      and row.get("impact_mode") == "include"
                      and float(row.get("factor", 1.0)) > 1.0
                      and close(float(row.get("impact", 0.0)),
                                float(row.get("factor", 0.0)), 1e-12, 1e-12)
                      for row in lane_factors),
              str(lane_factors))


def main() -> int:
    print("3D 命名作用与完整状态组合守卫")
    offline_checks()
    kernel_checks()
    bad = [name for name, ok, _ in CHECKS if not ok]
    print(f"\n汇总: {len(CHECKS) - len(bad)}/{len(CHECKS)} 通过"
          + (f"；失败: {bad}" if bad else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
