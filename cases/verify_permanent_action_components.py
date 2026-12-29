#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""阶段 2 第六十三批：永久作用分量与逐分量分项系数守卫。

覆盖：组合内核逐分量系数与独立回算、JTG D60-2015 表 4.1.5-2 永久作用分类、
2D/3D 永久分量求解与工程 JSON/CLI/主界面、3D 车辆目标响应永久分量、计算书
同源表。离线部分用替身静力变体验证解析关系；本机有 FEM-Eigen 内核时追加
真实 2D/3D 求解对拍。无内核时明确 SKIP。
"""
from __future__ import annotations

import copy
import json
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from console_utf8 import setup_console  # noqa: E402

setup_console()

import action_combination_report as ACR  # noqa: E402
from bridgestudio.solve import action_combinations_2d as A2  # noqa: E402
from bridgestudio.solve import action_combinations_3d as A3  # noqa: E402
import ui_action_combinations as UI  # noqa: E402
from bridge_spec import ElemLoadDef, NodalLoadDef, build_beam_bridge  # noqa: E402
from grillage_3d import build_box_grillage_3d  # noqa: E402
from load_combination import (CombinationInputError, CombinationRule,  # noqa: E402
                              EFFECT_SET_SCHEMA, EFFECT_SET_SCHEMA_VERSION,
                              EffectState, combine_effect_document,
                              combine_state_envelope, verify_controlling_state)
from model_spec_3d import ElemLoad3D, NodalLoad3D  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def raises(fn, exc=Exception, contains: str = "") -> bool:
    try:
        fn()
    except exc as err:
        return (contains in str(err)) if contains else True
    return False


def close(a: float, b: float, rel: float = 1e-9, abs_tol: float = 1e-9) -> bool:
    return abs(float(a) - float(b)) <= max(abs_tol, rel * max(abs(float(a)), abs(float(b))))


def _beam_sections_2d(spec) -> list[tuple[int, str]]:
    kinds = {int(t.id): str(getattr(t.kind, "value", t.kind)).upper()
             for t in spec.elem_types}
    return sorted((int(e.id), end) for e in spec.elements
                  if kinds.get(int(e.type_id)) == "BEAM" for end in ("i", "j"))


def _beam_sections_3d(spec) -> list[tuple[int, str]]:
    kinds = {int(t.id): str(getattr(t.kind, "value", t.kind)).upper()
             for t in spec.etypes}
    return sorted((int(e.id), end) for e in spec.elements
                  if kinds.get(int(e.etype)) == "BEAM" for end in ("i", "j"))


def group_engine() -> None:
    print("\n[1] 组合内核：逐永久分量系数、有利/不利模式与控制状态回算")
    perm = {
        "G": [EffectState("G:base", {"N": 100.0, "My": 50.0, "Vz": 5.0})],
        "G_pav": [EffectState("G_pav:base", {"N": -10.0, "My": -20.0, "Vz": -2.0})],
    }
    var = {"P": [EffectState("P1", {"N": 30.0, "My": 40.0, "Vz": 4.0})]}
    rule = CombinationRule(
        key="ULS", name="逐分量永久系数", permanent_unfavorable=1.2,
        permanent_favorable=1.0, variable_coefficients={"P": 1.4},
        basis="测试显式逐分量系数",
        permanent_coefficients={
            "G": {"unfavorable": 1.1, "favorable": 1.0},
            "G_pav": (1.4, 1.0),
        })
    env = combine_state_envelope(perm, var, rule)
    expected_min = {"N": 132.0, "My": 83.0, "Vz": 8.3}
    expected_max = {"N": 138.0, "My": 86.0, "Vz": 8.6}
    ok_vals = all(close(env.min_values[c], expected_min[c]) and
                  close(env.max_values[c], expected_max[c]) for c in expected_min)
    check("不利/有利两种永久模式 × 各分量系数与闭式值逐项一致", ok_vals,
          f"max={env.max_values}")
    check("不同响应分量可选择不同永久模式",
          env.permanent_mode_max["N"] == "unfavorable"
          and env.permanent_mode_max["My"] == "favorable"
          and env.permanent_mode_min["My"] == "unfavorable")
    ok_factors = (
        env.permanent_action_factors_max["N"] == {"G": 1.1, "G_pav": 1.4}
        and env.permanent_action_factors_max["My"] == {"G": 1.0, "G_pav": 1.0}
        and env.permanent_action_factors_min["My"] == {"G": 1.1, "G_pav": 1.4})
    check("包络记录每个永久分量实际应用系数", ok_factors)
    ok_recalc = all(
        close(verify_controlling_state(env, c, side, perm, var),
              (env.min_values if side == "min" else env.max_values)[c])
        for c in expected_min for side in ("min", "max"))
    check("逐分量系数下所有控制分量仍可由状态 ID 独立回算", ok_recalc)
    check("单永久分量旧口径保持标量系数与输出兼容",
          combine_state_envelope(
              {"G": perm["G"]}, var,
              CombinationRule("OLD", "旧单G", 1.2, 1.0, {"P": 1.4}, "旧口径")
          ).max_values["N"] == 1.2 * 100.0 + 1.4 * 30.0)

    payload = env.to_dict()
    doc = {
        "schema": EFFECT_SET_SCHEMA, "schema_version": EFFECT_SET_SCHEMA_VERSION,
        "permanent": {k: [{"state_id": s.state_id, "components": s.components}
                           for s in v] for k, v in perm.items()},
        "variable": {k: [{"state_id": s.state_id, "components": s.components}
                          for s in v] for k, v in var.items()},
        "rules": [{
            "key": rule.key, "name": rule.name,
            "permanent_unfavorable": 1.2, "permanent_favorable": 1.0,
            "variable_coefficients": {"P": 1.4}, "basis": rule.basis,
            "permanent_coefficients": rule.permanent_coefficients,
        }],
    }
    out = combine_effect_document(doc)
    check("作用状态 JSON 往返保留 permanent_coefficients 与逐分量系数",
          out["results"][0]["rule"].get("permanent_coefficients")
          == rule.permanent_coefficients
          and close(out["results"][0]["max_values"]["N"], 138.0)
          and payload["permanent_action_factors_max"]["N"] == {"G": 1.1, "G_pav": 1.4})

    bad_cases = [
        ("未知永久分量", lambda: combine_state_envelope(
            perm, var, CombinationRule(
                "B1", "x", 1.2, 1.0, {"P": 1.4}, "t",
                permanent_coefficients={"NOPE": {"unfavorable": 1.0, "favorable": 1.0}})),
         CombinationInputError, "未知永久作用"),
        ("永久/可变重名", lambda: CombinationRule(
            "B2", "x", 1.2, 1.0, {"P": 1.4}, "t",
            permanent_coefficients={"P": {"unfavorable": 1.0, "favorable": 1.0}}),
         CombinationInputError, "重名"),
        ("缺 favorable", lambda: CombinationRule(
            "B3", "x", 1.2, 1.0, {"P": 1.4}, "t",
            permanent_coefficients={"G": {"unfavorable": 1.0}}),
         CombinationInputError, "unfavorable/favorable"),
        ("负系数", lambda: CombinationRule(
            "B4", "x", 1.2, 1.0, {"P": 1.4}, "t",
            permanent_coefficients={"G": (1.0, -0.1)}),
         CombinationInputError, "不能为负"),
        ("非有限/布尔", lambda: CombinationRule(
            "B5", "x", 1.2, 1.0, {"P": 1.4}, "t",
            permanent_coefficients={"G": (True, 1.0)}),
         CombinationInputError, "非有限"),
    ]
    bad_ok = []
    for label, fn, exc, needle in bad_cases:
        bad_ok.append(raises(fn, exc, needle))
    check("未知分量/重名/缺键/负值/布尔系数全部显式拒绝", all(bad_ok), str(bad_ok))


def group_jtg_templates() -> None:
    print("\n[2] JTG D60-2015 永久作用分类与逐分量模板系数")
    cats = {"Q": "vehicle"}
    book = A2.jtg_d60_2015_basic_rules(
        cats, safety_class="I",
        permanent_actions=["G", "G_steel", "G_earth", "G_buoy"],
        permanent_categories={
            "G": "concrete_gravity", "G_steel": "steel_gravity",
            "G_earth": "earth_pressure", "G_buoy": "buoyancy",
        })
    r = book.rules[0]
    pc = r.permanent_coefficients
    ok = (
        close(pc["G"]["unfavorable"], 1.32) and close(pc["G"]["favorable"], 1.1)
        and close(pc["G_steel"]["unfavorable"], 1.21)
        and close(pc["G_earth"]["unfavorable"], 1.54)
        and close(pc["G_buoy"]["unfavorable"], 1.1))
    check("表4.1.5-2 分类系数乘 γ0 生成逐分量完整系数", ok, str(pc))
    check("basis 写明逐分量最终系数与分类来源",
          "永久分量最终系数" in r.basis and "steel_gravity" in r.basis
          and "earth_pressure" in r.basis)

    book_ov = A2.jtg_d60_2015_basic_rules(
        cats, permanent_actions=["G", "G_pav"],
        permanent_coefficients={"G_pav": {"unfavorable": 1.3, "favorable": 0.8}})
    pc_ov = book_ov.rules[0].permanent_coefficients
    check("显式永久分量系数不再乘 γ0，未列分量沿用标量默认",
          pc_ov["G_pav"] == {"unfavorable": 1.3, "favorable": 0.8}
          and close(pc_ov["G"]["unfavorable"], 1.2)
          and close(pc_ov["G"]["favorable"], 1.0))
    book_direct = A2.jtg_d60_2015_basic_rules(
        cats, permanent_categories={"G": "steel_gravity"})
    check("不预列 permanent_actions 时分类仍可生成 G 分量系数",
          close(book_direct.rules[0].permanent_coefficients["G"]["unfavorable"], 1.1))

    spec = build_beam_bridge(span=10.0, n_spans=1, lane=True)
    acts = [A2.TemperatureAction2D("T", (
        A2.TemperatureProfileCase2D("T_pos", {"T1": 14, "T2": 5.5,
                                               "A": 0.1, "B": 0.4, "H": 2.5}),))]
    all_rules = A2._rules_from_template_2d(
        spec, acts,
        {"standard": "JTG D60-2015", "limit_state": "all",
         "safety_class": "II", "permanent_categories": {"G": "steel_gravity"}},
        permanent_keys=["G"])
    by_key = {x.key: x for x in all_rules}
    check("all 模板仅把永久分类用于 ULS，频遇/准永久保持标准值 1.0",
          close(by_key["JTG_D60_2015_ULS__T"].permanent_coefficients["G"]["unfavorable"], 1.1)
          and not by_key["JTG_D60_2015_SL_FREQUENT"].permanent_coefficients
          and close(by_key["JTG_D60_2015_SL_FREQUENT"].permanent_unfavorable, 1.0))

    bad_t = [
        lambda: A2.jtg_d60_2015_basic_rules(
            cats, permanent_actions=["G"], permanent_categories={"G": "bogus"}),
        lambda: A2.jtg_d60_2015_basic_rules(
            cats, permanent_actions=["G"], permanent_categories={"NOPE": "buoyancy"}),
        lambda: A2.jtg_d60_2015_basic_rules(
            cats, permanent_actions=["G"],
            permanent_categories={"G": "buoyancy"},
            permanent_coefficients={"G": (1.0, 1.0)}),
        lambda: A2._parse_rule_template_header_2d(
            {"standard": "JTG D60-2015", "limit_state": "frequent",
             "permanent_categories": {"G": "steel_gravity"}}),
    ]
    check("未知永久类别/未知分量/分类与覆盖冲突/SLS 分类均拒绝",
          all(raises(fn, A2.ActionCombinationError) for fn in bad_t))

    spec0 = build_beam_bridge(span=10.0, n_spans=1, lane=False)
    mid0 = sorted(int(n.id) for n in spec0.nodes)[len(spec0.nodes) // 2]
    comp0 = A2.PermanentLoadComponent2D(
        "G_pav", (NodalLoadDef(node=mid0, dof=2, value=-1000.0),))
    acts0 = [A2.TemperatureAction2D("T", (
        A2.TemperatureProfileCase2D("T_pos", {"T1": 14, "T2": 5.5,
                                               "A": 0.1, "B": 0.4, "H": 2.5}),))]
    proj0 = A2.action_project_to_dict(
        spec0, acts0, permanent_components=[comp0],
        rule_template={"standard": "JTG D60-2015", "limit_state": "basic",
                       "safety_class": "I",
                       "permanent_categories": {"G": "steel_gravity",
                                                "G_pav": "concrete_gravity"}})
    r0 = A2.load_action_project_2d_bundle(proj0).rules[0]
    check("2D 工程规则模板结合永久分量生成 ULS 逐分量系数",
          close(r0.permanent_coefficients["G"]["unfavorable"], 1.21)
          and close(r0.permanent_coefficients["G_pav"]["unfavorable"], 1.32)
          and close(r0.variable_coefficients["T"], 1.4 * 1.1))


def group_2d_fake() -> None:
    print("\n[3] 2D 永久分量求解、工程 JSON/CLI/UI 与旧加载器保护（替身求解）")
    spec = build_beam_bridge(span=10.0, n_spans=1, n_elem=2, gravity=0.0,
                             udl_kN=0.0, lane=False)
    secs = _beam_sections_2d(spec)
    nodes = sorted(int(n.id) for n in spec.nodes)
    mid = nodes[len(nodes) // 2]
    comp = A2.PermanentLoadComponent2D(
        key="G_pav", description="桥面铺装",
        nodal_loads=(NodalLoadDef(node=mid, dof=2, value=-1000.0),))
    actions = [A2.LoadDeltaAction2D("P", (
        A2.LoadDeltaCase2D("P1", nodal_loads=(
            NodalLoadDef(node=mid, dof=2, value=-500.0),)),))]
    rule = CombinationRule(
        "ULS", "逐分量基本组合", 1.2, 1.0, {"P": 1.4},
        "显式逐分量系数",
        permanent_coefficients={"G": (1.1, 1.0), "G_pav": (1.4, 1.0)})

    def fake_solve(sp, out_dir, stem, timeout):
        del out_dir, stem, timeout
        vals = {sec: {"N": 100.0, "My": 50.0, "Vz": 5.0} for sec in secs}
        for ld in sp.nodal_loads:
            v = float(ld.value)
            delta = ({"N": -10.0, "My": -20.0, "Vz": -2.0}
                     if abs(v + 1000.0) < 1e-9 else
                     {"N": 30.0, "My": 40.0, "Vz": 4.0}
                     if abs(v + 500.0) < 1e-9 else None)
            if delta:
                for sec in secs:
                    for c, dv in delta.items():
                        vals[sec][c] += dv
        return SimpleNamespace(final_beam=vals)

    orig = A2._solve_variant
    try:
        A2._solve_variant = fake_solve
        with tempfile.TemporaryDirectory(prefix="bs_perm2d_") as td:
            res = A2.solve_action_combinations_2d(
                spec, actions, [rule], Path(td) / "work",
                permanent_components=[comp])
            project = A2.action_project_to_dict(
                spec, actions, [rule], permanent_components=[comp])
            bundle = A2.load_action_project_2d_bundle(project)
            legacy_reject = raises(lambda: A2.load_action_project_2d(project),
                                   A2.ActionCombinationError, "permanent_components")
            run_res = A2.run_action_project_2d(project, Path(td) / "run")
            payload = {"actions": project["actions"], "rules": project["rules"],
                       "permanent_components": project["permanent_components"]}
            ui_proj = UI.build_project_payload(spec, payload, "2d")
            ui_res = UI.run_from_ui(spec, payload, "2d", Path(td) / "ui")
            cli_json = Path(td) / "cli.json"
            cli_proj = Path(td) / "proj.json"
            cli_proj.write_text(json.dumps(project, ensure_ascii=False),
                                encoding="utf-8")
            rc = A2._cli([str(cli_proj), "-o", str(cli_json),
                          "--work-dir", str(Path(td) / "cli_work")])
            cli_doc = json.loads(cli_json.read_text(encoding="utf-8")) if cli_json.is_file() else {}
    finally:
        A2._solve_variant = orig

    sec = secs[0]
    env = res.envelopes[sec]["ULS"]
    check("2D 永久分量元数据与状态 ID 写入结果",
          res.permanent_keys == ("G", "G_pav")
          and [x["key"] for x in res.data["permanent_components"]] == ["G", "G_pav"]
          and res.permanent_states[sec][1].state_id == "G_pav:base")
    check("2D 逐分量组合闭式值、模式与控制回算一致",
          close(env.min_values["N"], 132.0) and close(env.max_values["N"], 138.0)
          and close(env.min_values["My"], 83.0) and close(env.max_values["My"], 86.0)
          and env.permanent_mode_max["My"] == "favorable"
          and close(verify_controlling_state(
              env, "My", "max",
              {"G": [res.permanent_states[sec][0]],
               "G_pav": [res.permanent_states[sec][1]]},
              {"P": res.action_states["P"][sec]}), 86.0))
    check("2D 工程 JSON 往返保留永久分量与规则逐分量系数",
          len(bundle.permanent_components) == 1
          and bundle.permanent_components[0].key == "G_pav"
          and bundle.rules[0].permanent_coefficients == rule.permanent_coefficients
          and legacy_reject)
    check("run/CLI/主界面均保留 permanent_components 并输出同源结果",
          run_res.to_dict()["permanent_keys"] == ["G", "G_pav"]
          and ui_proj.get("permanent_components") == project["permanent_components"]
          and ui_res.to_dict()["permanent_keys"] == ["G", "G_pav"]
          and rc == 0 and cli_doc.get("permanent_keys") == ["G", "G_pav"])
    tabs = ACR.action_combination_tables(res)
    check("2D 计算书单列追加永久分量并显示逐分量最终系数",
          any(r[0] == "G_pav" and r[1] == "permanent_load_delta"
              for r in tabs["action_states_table"]["rows"])
          and "G=1.1；G_pav=1.4" in tabs["combination_factors_table"]["rows"][0][2]
          and "G_pav=G_pav:base" in tabs["combination_control_table"]["rows"][0][6])

    bad_specs = [
        ("保留名 G", A2.PermanentLoadComponent2D("G", (NodalLoadDef(node=mid, dof=2, value=-1),))),
        ("重复 key", None),
        ("空荷载", A2.PermanentLoadComponent2D("G_empty")),
        ("坏节点", A2.PermanentLoadComponent2D("G_node", (NodalLoadDef(node=99999, dof=2, value=-1),))),
        ("越界 dof", A2.PermanentLoadComponent2D("G_dof", (NodalLoadDef(node=mid, dof=9, value=-1),))),
        ("非有限", A2.PermanentLoadComponent2D("G_nan", (NodalLoadDef(node=mid, dof=2, value=float("nan")),))),
        ("非数组荷载", A2.PermanentLoadComponent2D(
            "G_scalar", NodalLoadDef(node=mid, dof=2, value=-1.0))),
    ]
    rejected = []
    for label, c in bad_specs:
        if label == "重复 key":
            rejected.append(raises(lambda: A2._validate_permanent_components_2d(
                spec, [comp, comp], {"P"}), A2.ActionCombinationError, "重复"))
        else:
            rejected.append(raises(lambda c=c: A2._validate_permanent_components_2d(
                spec, [c], {"P"}), A2.ActionCombinationError))
    rejected.append(raises(lambda: A2._validate_permanent_components_2d(
        spec, [A2.PermanentLoadComponent2D("P", comp.nodal_loads)], {"P"}),
        A2.ActionCombinationError, "重名"))
    check("2D 永久分量保留名/重复/重名/空荷载/坏引用/非有限全部拒绝",
          all(rejected), str(rejected))
    elem_comp = A2.PermanentLoadComponent2D(
        "G_udl", elem_loads=(ElemLoadDef(e_from=1, e_to=2, q=-1000.0),))
    proj_e = A2.action_project_to_dict(
        spec, actions,
        [CombinationRule("E", "e", 1.2, 1.0, {"P": 1.4}, "elem 往返")],
        permanent_components=[elem_comp])
    bundle_e = A2.load_action_project_2d_bundle(proj_e)
    bad_elem = raises(lambda: A2._validate_permanent_components_2d(
        spec, [A2.PermanentLoadComponent2D(
            "G_bad", elem_loads=(ElemLoadDef(e_from=999, e_to=1000, q=-1.0),))],
        {"P"}), A2.ActionCombinationError, "没有单元")
    check("2D 永久分量单元荷载 JSON 往返与越界区间拒绝",
          bundle_e.permanent_components[0].elem_loads[0].q == -1000.0
          and bad_elem)


def _fake_3d(spec, out_dir, stem, timeout):
    del out_dir, stem, timeout
    secs = _beam_sections_3d(spec)
    vals = {sec: {"N": 100.0, "Vy": 20.0, "Vz": 50.0, "T": 10.0,
                  "My": 50.0, "Mz": 30.0} for sec in secs}
    loads = spec.stages[0].loads
    if any(abs(float(ld.value) + 1000.0) < 1e-9 for ld in loads):
        for sec in secs:
            vals[sec]["N"] -= 10.0
            vals[sec]["Vy"] -= 4.0
            vals[sec]["My"] -= 20.0
            vals[sec]["Vz"] -= 20.0
            vals[sec]["T"] -= 2.0
            vals[sec]["Mz"] -= 6.0
    if any(abs(float(ld.value) + 500.0) < 1e-9 for ld in loads):
        for sec in secs:
            vals[sec]["N"] += 30.0
            vals[sec]["Vy"] += 6.0
            vals[sec]["My"] += 40.0
            vals[sec]["Vz"] += 40.0
            vals[sec]["T"] += 3.0
            vals[sec]["Mz"] += 12.0
    return {"final_beam": vals}


def group_3d_fake() -> None:
    print("\n[4] 3D 永久分量求解、工程 JSON/CLI/UI 与 JTG 模板（替身求解）")
    model = build_box_grillage_3d(
        spans=(10.0, 10.0, 10.0), B=12.0, n_lines=3, panel=5.0,
        q_deck=10e3, staged=False)
    secs = _beam_sections_3d(model)
    mid = min(model.nodes, key=lambda n: (n.x - 15.0) ** 2 + n.y ** 2)
    comp = A3.PermanentLoadComponent3D(
        "G_pav", (NodalLoad3D(node=mid.id, dof=3, value=-1000.0),), "桥面铺装")
    actions = [A3.LoadDeltaAction3D(
        "P", (A3.NodalLoadCase3D(
            "P1", (NodalLoad3D(node=mid.id, dof=3, value=-500.0),)),),
        "附加荷载", "other")]
    rule = CombinationRule(
        "ULS", "逐分量基本组合", 1.2, 1.0, {"P": 1.4},
        "显式逐分量系数",
        permanent_coefficients={"G": (1.1, 1.0), "G_pav": (1.4, 1.0)})

    orig = A3._solve_variant
    try:
        A3._solve_variant = _fake_3d
        with tempfile.TemporaryDirectory(prefix="bs_perm3d_") as td:
            res = A3.solve_action_combinations_3d(
                model, actions, [rule], Path(td) / "work",
                permanent_components=[comp])
            project = A3.action_project_to_dict(
                model, actions, [rule], permanent_components=[comp])
            bundle = A3.load_action_project_3d_bundle(project)
            legacy_reject = raises(
                lambda: A3.load_action_project_3d(project),
                A3.ActionCombination3DError, "permanent_components")
            run_res = A3.run_action_project_3d(project, Path(td) / "run")
            payload = {"actions": project["actions"], "rules": project["rules"],
                       "permanent_components": project["permanent_components"]}
            ui_res = UI.run_from_ui(model, payload, "3d", Path(td) / "ui")
            cli_json = Path(td) / "cli.json"
            cli_proj = Path(td) / "proj.json"
            cli_proj.write_text(json.dumps(project, ensure_ascii=False),
                                encoding="utf-8")
            rc = A3._cli([str(cli_proj), "-o", str(cli_json),
                          "--work-dir", str(Path(td) / "cli_work")])
            cli_doc = json.loads(cli_json.read_text(encoding="utf-8")) if cli_json.is_file() else {}

            tpl_proj = A3.action_project_to_dict(
                model, actions,
                rule_template={
                    "standard": "JTG D60-2015", "limit_state": "all",
                    "safety_class": "I",
                    "permanent_categories": {"G": "steel_gravity",
                                             "G_pav": "concrete_gravity"}},
                permanent_components=[comp])
            tpl_bundle = A3.load_action_project_3d_bundle(tpl_proj)
            tpl_by = {r.key: r for r in tpl_bundle.rules}
    finally:
        A3._solve_variant = orig

    sec = secs[0]
    env = res.envelopes[sec]["ULS"]
    check("3D 永久分量元数据、状态 ID 与逐分量组合一致",
          res.permanent_keys == ("G", "G_pav")
          and [x["key"] for x in res.data["permanent_components"]] == ["G", "G_pav"]
          and {"N", "Vy", "Vz", "T", "My", "Mz"} <= set(env.components)
          and close(env.min_values["N"], 132.0) and close(env.max_values["N"], 138.0)
          and close(env.min_values["Vy"], 24.4) and close(env.max_values["Vy"], 24.8)
          and close(env.min_values["My"], 83.0) and close(env.max_values["My"], 86.0)
          and close(env.min_values["Mz"], 40.8) and close(env.max_values["Mz"], 41.4)
          and close(env.min_values["T"], 12.2) and close(env.max_values["T"], 12.4)
          and close(verify_controlling_state(
              env, "My", "max",
              {"G": [res.permanent_states[sec][0]],
               "G_pav": [res.permanent_states[sec][1]]},
              {"P": res.action_states["P"][sec]}), 86.0))
    check("3D 工程 JSON/run/CLI/UI 保留永久分量且旧加载器显式保护",
          len(bundle.permanent_components) == 1 and legacy_reject
          and run_res.to_dict()["permanent_keys"] == ["G", "G_pav"]
          and ui_res.to_dict()["permanent_keys"] == ["G", "G_pav"]
          and rc == 0 and cli_doc.get("permanent_keys") == ["G", "G_pav"])
    uls = tpl_by["JTG_D60_2015_ULS__P"]
    sls = tpl_by["JTG_D60_2015_SL_FREQUENT"]
    check("3D 工程 JTG all 模板按永久分类生成 ULS 分量系数",
          close(uls.permanent_coefficients["G"]["unfavorable"], 1.21)
          and close(uls.permanent_coefficients["G_pav"]["unfavorable"], 1.32)
          and close(uls.variable_coefficients["P"], 1.4 * 1.1)
          and close(sls.permanent_unfavorable, 1.0) and not sls.permanent_coefficients)

    bad = []
    bad.append(raises(lambda: A3._validate_permanent_components_3d(
        model, [A3.PermanentLoadComponent3D("G", comp.nodal_loads)], {"P"}),
        A3.ActionCombination3DError, "保留名"))
    bad.append(raises(lambda: A3._validate_permanent_components_3d(
        model, [A3.PermanentLoadComponent3D("G_x", ())], {"P"}),
        A3.ActionCombination3DError, "至少"))
    bad.append(raises(lambda: A3._validate_permanent_components_3d(
        model, [A3.PermanentLoadComponent3D(
            "G_x", (NodalLoad3D(node=99999, dof=3, value=-1),))], {"P"}),
        A3.ActionCombination3DError, "不存在节点"))
    bad.append(raises(lambda: A3._validate_permanent_components_3d(
        model, [A3.PermanentLoadComponent3D(
            "G_x", (NodalLoad3D(node=mid.id, dof=7, value=-1),))], {"P"}),
        A3.ActionCombination3DError, "越界"))
    bad.append(raises(lambda: A3._validate_permanent_components_3d(
        model, [A3.PermanentLoadComponent3D(
            "G_x", (ElemLoad3D(e_from=1, dir="GZ", q1=-1, q2=-1),))], {"P"}),
        A3.ActionCombination3DError, "ELEMENT_LOAD"))
    bad.append(raises(lambda: A3._validate_permanent_components_3d(
        model, [A3.PermanentLoadComponent3D(
            "G_scalar", NodalLoad3D(node=mid.id, dof=3, value=-1.0))], {"P"}),
        A3.ActionCombination3DError, "必须是荷载数组"))
    bad_rule = CombinationRule(
        "BAD", "坏分量", 1.2, 1.0, {"P": 1.4}, "测试",
        permanent_coefficients={"NOPE": (1.0, 1.0)})
    bad.append(raises(lambda: A3.action_project_to_dict(
        model, actions, [bad_rule], permanent_components=[comp]),
        A3.ActionCombination3DError, "未知永久作用"))
    check("3D 永久分量保留名/空荷载/坏节点/越界 dof/未知规则分量拒绝",
          all(bad), str(bad))


def _scan_fixture(nodes: list[int]) -> dict:
    comps = [f"T{n}_3" for n in nodes]
    cmap = {f"T{n}_3": {"component": f"T{n}_3", "label": f"目标{n}",
                         "node": int(n), "dof": 3} for n in nodes}
    return {
        "case": "CAR_A", "status": "ok", "simultaneous_positions": True,
        "components": comps, "component_map": cmap,
        "tracer": [[0.0, 1.0, 2.0], [1.0, 3.0, 4.0]],
        "x_positions": [0.0, 1.0],
    }


def group_response_fake() -> None:
    print("\n[5] 3D 车辆目标响应永久分量、工程与计算书（替身求解）")
    model = build_box_grillage_3d(
        spans=(10.0, 10.0, 10.0), B=12.0, n_lines=3, panel=5.0,
        q_deck=10e3, staged=False)
    near = sorted(model.nodes, key=lambda n: (n.x - 15.0) ** 2 + n.y ** 2)[:2]
    targets = [int(n.id) for n in near]
    scan = _scan_fixture(targets)
    vr = SimpleNamespace(surface_vehicle={"status": "ok", "state_scans": [scan]})
    vehicle = A3.vehicle_scan_action_3d(vr, key="Q", impact_mode="exclude")
    comp = A3.PermanentLoadComponent3D(
        "G_pav", (NodalLoad3D(node=targets[0], dof=3, value=-1000.0),), "桥面铺装")
    actions = [vehicle, A3.LoadDeltaAction3D(
        "P", (A3.NodalLoadCase3D(
            "P1", (NodalLoad3D(node=targets[0], dof=3, value=-500.0),)),),
        "附加荷载", "other")]
    rule = CombinationRule(
        "ULS", "逐分量响应组合", 1.2, 1.0, {"Q": 1.4, "P": 1.0},
        "显式逐分量系数",
        permanent_coefficients={"G": (1.1, 1.0), "G_pav": (1.4, 1.0)})

    def fake_resp2(sp, out_dir, stem, timeout):
        del out_dir, stem, timeout
        loads = [float(ld.value) for ld in sp.stages[0].loads]
        fd = {(targets[0], 3): -1.0, (targets[1], 3): -2.0}
        if any(abs(v + 1000.0) < 1e-9 for v in loads):
            fd[(targets[0], 3)] -= 0.5
            fd[(targets[1], 3)] -= 0.25
        if any(abs(v + 500.0) < 1e-9 for v in loads):
            fd[(targets[0], 3)] -= 0.1
            fd[(targets[1], 3)] -= 0.2
        return {"final_disp": fd}

    orig = A3._solve_variant
    try:
        A3._solve_variant = fake_resp2
        with tempfile.TemporaryDirectory(prefix="bs_permresp_") as td:
            res = A3.combine_vehicle_response_actions_3d(
                model, actions, [rule], Path(td) / "work",
                permanent_components=[comp])
            project = A3.vehicle_response_project_to_dict(
                model, actions, [rule], permanent_components=[comp])
            bundle = A3.load_vehicle_response_project_3d_bundle(project)
            legacy_reject = raises(
                lambda: A3.load_vehicle_response_project_3d(project),
                A3.ActionCombination3DError, "permanent_components")
            run_res = A3.run_vehicle_response_project_3d(project, Path(td) / "run")
            tpl_project = A3.vehicle_response_project_to_dict(
                model, actions,
                rule_template={
                    "standard": "JTG D60-2015", "limit_state": "all",
                    "safety_class": "II", "vehicle_impact_factor": 1.25,
                    "permanent_categories": {"G": "steel_gravity",
                                             "G_pav": "earth_pressure"}},
                permanent_components=[comp])
            tpl_bundle = A3.load_vehicle_response_project_3d_bundle(tpl_project)
    finally:
        A3._solve_variant = orig

    c1, c2 = f"T{targets[0]}_3", f"T{targets[1]}_3"
    env = res.envelopes["ULS"]
    check("车辆目标响应永久分量状态、系数与闭式包络一致",
          res.permanent_states["G_pav"].components[c1] == -0.5
          and res.permanent_states["G_pav"].components[c2] == -0.25
          and close(env.max_values[c1], 2.6) and close(env.min_values[c1], -0.5)
          and close(env.max_values[c2], 3.15) and close(env.min_values[c2], 0.05)
          and env.permanent_mode_max[c1] == "favorable")
    recomputed = all(
        close(verify_controlling_state(
            env, c, side,
            {k: [v] for k, v in res.permanent_states.items()},
            {k: res.action_states[k] for k in ("Q", "P")}),
            (env.min_values if side == "min" else env.max_values)[c])
        for c in (c1, c2) for side in ("min", "max"))
    check("车辆目标响应控制分量可逐分量独立回算", recomputed)
    check("车辆响应工程/旧加载器保护/run 保留永久分量",
          len(bundle.permanent_components) == 1 and legacy_reject
          and run_res.to_dict()["permanent_keys"] == ["G", "G_pav"]
          and run_res.permanent_states["G_pav"].components[c1] == -0.5)
    tpl_by = {r.key: r for r in tpl_bundle.rules}
    check("车辆响应工程 JTG 模板支持永久分类并只作用于 ULS",
          close(tpl_by["JTG_D60_2015_ULS__Q"].permanent_coefficients["G"]["unfavorable"], 1.1)
          and close(tpl_by["JTG_D60_2015_ULS__Q"].permanent_coefficients["G_pav"]["unfavorable"], 1.4)
          and close(tpl_by["JTG_D60_2015_ULS__Q"].variable_coefficients["Q"], 1.75)
          and close(tpl_by["JTG_D60_2015_SL_FREQUENT"].variable_coefficients["Q"], 0.7)
          and not tpl_by["JTG_D60_2015_SL_FREQUENT"].permanent_coefficients)
    tabs = ACR.action_combination_tables(res)
    check("车辆响应计算书单列永久分量并显示逐分量系数",
          any(r[0] == "G_pav" and r[1] == "permanent_load_delta"
              for r in tabs["action_states_table"]["rows"])
          and "G=1.1；G_pav=1.4" in tabs["combination_factors_table"]["rows"][0][2]
          and "G_pav=G_pav:base" in tabs["combination_control_table"]["rows"][0][6])


def group_real_kernels() -> None:
    print("\n[6] 真实 FEM-Eigen 2D/3D 永久分量加法对拍（无内核自动 SKIP）")
    from solve_2d import solve_2d, static_solver_available
    if not static_solver_available():
        print("  SKIP 真实 2D 永久分量（缺 example_mixed.exe）")
    else:
        spec = build_beam_bridge(
            span=20.0, n_spans=1, n_elem=4, shape="box", h=2.0, b=8.0,
            tw=0.4, tf=0.25, material="混凝土 C50", udl_kN=10.0,
            gravity=0.0, lane=False)
        mid = sorted(int(n.id) for n in spec.nodes)[len(spec.nodes) // 2]
        comp = A2.PermanentLoadComponent2D(
            "G_pav", (NodalLoadDef(node=mid, dof=2, value=-5000.0),))
        act = A2.LoadDeltaAction2D("P", (
            A2.LoadDeltaCase2D("P1", nodal_loads=(
                NodalLoadDef(node=mid, dof=2, value=-2000.0),)),))
        rule = CombinationRule(
            "ULS", "真实2D", 1.2, 1.0, {"P": 1.4}, "真实2D对拍",
            permanent_coefficients={"G": (1.2, 1.0), "G_pav": (1.4, 1.0)})
        with tempfile.TemporaryDirectory(prefix="bs_perm2d_live_") as td:
            res = A2.solve_action_combinations_2d(
                spec, [act], [rule], Path(td) / "res",
                permanent_components=[comp])
            sec = sorted(res.envelopes)[0]
            base_spec = A2._clean_base(spec)
            base_res = solve_2d(base_spec, out_dir=Path(td) / "base", dat_name="base.dat")
            comp_spec = copy.deepcopy(base_spec)
            comp_spec.nodal_loads.extend(comp.nodal_loads)
            comp_res = solve_2d(comp_spec, out_dir=Path(td) / "comp", dat_name="comp.dat")
            want_my = comp_res.final_beam[sec]["My"] - base_res.final_beam[sec]["My"]
            got_my = res.permanent_states[sec][1].components["My"]
            check("真实 2D 永久分量差值 = 独立静力解之差",
                  close(got_my, want_my, 2e-5, 1e-3), f"{got_my} vs {want_my}")
            env = res.envelopes[sec]["ULS"]
            check("真实 2D 逐分量组合控制状态独立回算一致",
                  all(close(verify_controlling_state(
                      env, c, side,
                      {"G": [res.permanent_states[sec][0]],
                       "G_pav": [res.permanent_states[sec][1]]},
                      {"P": res.action_states["P"][sec]}),
                      (env.min_values if side == "min" else env.max_values)[c],
                      2e-6, 1e-4)
                      for c in ("N", "My", "Vz") for side in ("min", "max")))

    import fem_eigen_3d
    if not fem_eigen_3d.fem_eigen_3d_available():
        print("  SKIP 真实 3D 永久分量（缺 example_3d_grillage.exe）")
    else:
        model = build_box_grillage_3d(
            spans=(10.0, 10.0, 10.0), B=12.0, n_lines=3, panel=5.0,
            q_deck=10e3, staged=False)
        mid = min(model.nodes, key=lambda n: (n.x - 15.0) ** 2 + n.y ** 2)
        comp = A3.PermanentLoadComponent3D(
            "G_pav", (NodalLoad3D(node=mid.id, dof=3, value=-20e3),))
        act = A3.LoadDeltaAction3D(
            "P", (A3.NodalLoadCase3D(
                "P1", (NodalLoad3D(node=mid.id, dof=3, value=-10e3),)),))
        rule = CombinationRule(
            "ULS", "真实3D", 1.2, 1.0, {"P": 1.4}, "真实3D对拍",
            permanent_coefficients={"G": (1.2, 1.0), "G_pav": (1.4, 1.0)})
        with tempfile.TemporaryDirectory(prefix="bs_perm3d_live_") as td:
            res = A3.solve_action_combinations_3d(
                model, [act], [rule], Path(td) / "res",
                permanent_components=[comp])
            sec = sorted(res.envelopes)[0]
            base_spec = A3._clean_base(model)
            base_res = A3._solve_variant(base_spec, Path(td) / "base", "base", 120.0)
            comp_spec = copy.deepcopy(base_spec)
            A3._add_nodal_loads(comp_spec, comp.nodal_loads)
            comp_res = A3._solve_variant(comp_spec, Path(td) / "comp", "comp", 120.0)
            want_my = comp_res["final_beam"][sec]["My"] - base_res["final_beam"][sec]["My"]
            got_my = res.permanent_states[sec][1].components["My"]
            check("真实 3D 永久分量差值 = 独立静力解之差",
                  close(got_my, want_my, 2e-5, 1e-2), f"{got_my} vs {want_my}")
            env = res.envelopes[sec]["ULS"]
            check("真实 3D 逐分量组合控制状态独立回算一致",
                  all(close(verify_controlling_state(
                      env, c, side,
                      {"G": [res.permanent_states[sec][0]],
                       "G_pav": [res.permanent_states[sec][1]]},
                      {"P": res.action_states["P"][sec]}),
                      (env.min_values if side == "min" else env.max_values)[c],
                      2e-6, 1e-3)
                      for c in ("N", "Vy", "Vz", "T", "My", "Mz")
                      for side in ("min", "max")))


def main() -> int:
    group_engine()
    group_jtg_templates()
    group_2d_fake()
    group_3d_fake()
    group_response_fake()
    group_real_kernels()
    bad = [n for n, ok, _ in CHECKS if not ok]
    print(f"\n{len(CHECKS) - len(bad)}/{len(CHECKS)} 通过")
    if bad:
        print("失败项：" + "、".join(bad))
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
