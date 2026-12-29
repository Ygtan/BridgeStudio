#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""3D 车行道面实际车辆目标响应 → 命名作用组合守卫。

离线部分用合成 state_scan + 替身静力变体验证提取、目标分量映射、组合与
计算书；本机有 FEM-Eigen 3D/影响面内核时追加真实求解 → 响应状态 → JTG
基本组合 → 控制状态独立回算。无内核时明确 SKIP。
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
from bridgestudio.solve import action_combinations_3d as AC  # noqa: E402
from load_combination import verify_controlling_state  # noqa: E402
from grillage_3d import build_box_grillage_3d  # noqa: E402
from model_spec_3d import NodalLoad3D  # noqa: E402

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


def _scan(name: str, rows: list[list[float]], *, comps=("T24_3", "T34_3")) -> dict:
    cmap = {
        "T24_3": {"component": "T24_3", "label": "左目标", "node": 24, "dof": 3},
        "T34_3": {"component": "T34_3", "label": "右目标", "node": 34, "dof": 3},
    }
    return {
        "case": name, "status": "ok", "simultaneous_positions": True,
        "components": list(comps), "component_map": cmap,
        "tracer": rows, "x_positions": [r[0] for r in rows],
    }


def _vehicle_result() -> SimpleNamespace:
    scans = [
        _scan("CAR_A", [[0.0, 1.0, 2.0], [1.0, 3.0, 4.0]]),
        _scan("CAR_B", [[0.0, 5.0, -1.0], [2.0, 6.0, -2.0]]),
        {"case": "ERR", "status": "error", "error": "坏工况"},
    ]
    return SimpleNamespace(surface_vehicle={"status": "ok", "state_scans": scans})


def offline_checks() -> None:
    print("[1] 已算 3D 并发状态提取与负例")
    vr = _vehicle_result()
    both = AC.vehicle_scan_action_3d(vr, key="Q", impact_mode="exclude")
    one = AC.vehicle_scan_action_3d(vr, key="Q", names=["CAR_B"],
                                     impact_mode="exclude")
    check("默认收集全部 ok 扫描并跳过 error 项，保留 case 与固定横向元数据",
          both.key == "Q" and len(both.scans) == 2
          and [s["case"] for s in both.scans] == ["CAR_A", "CAR_B"]
          and one.scans[0]["case"] == "CAR_B" and one.impact_mode == "exclude"
          and both.scans[0]["component_map"]["T24_3"]["node"] == 24)
    check("names 非法、缺失、error 项、名称数组错误均显式拒绝",
          raises(lambda: AC.vehicle_scan_action_3d(vr, names="CAR_A"),
                 AC.ActionCombination3DError, "名称数组")
          and raises(lambda: AC.vehicle_scan_action_3d(vr, names=["NOPE"]),
                     AC.ActionCombination3DError, "找不到")
          and raises(lambda: AC.vehicle_scan_action_3d(vr, names=["ERR"]),
                     AC.ActionCombination3DError, "未成功")
          and raises(lambda: AC.vehicle_scan_action_3d(vr, names=["CAR_A", "CAR_A"]),
                     AC.ActionCombination3DError, "重复")
          and raises(lambda: AC.vehicle_scan_action_3d(
              SimpleNamespace(surface_vehicle={"status": "ok", "state_scans": []})),
              AC.ActionCombination3DError, "没有可用"))
    bad_vr = copy.deepcopy(vr)
    bad_vr.surface_vehicle["state_scans"][1]["components"] = ["T24_3", "T34_4"]
    bad_vr.surface_vehicle["state_scans"][1]["component_map"]["T34_4"] = {
        "component": "T34_4", "label": "右目标", "node": 34, "dof": 4}
    check("多个 state_scan 目标分量或节点/DOF 不一致时拒绝合并",
          raises(lambda: AC.vehicle_scan_action_3d(bad_vr), AC.ActionCombination3DError,
                 "不一致"))
    dup_vr = copy.deepcopy(vr)
    dup_vr.surface_vehicle["state_scans"].append(copy.deepcopy(
        dup_vr.surface_vehicle["state_scans"][0]))
    check("重复 case 名称拒绝而不是覆盖",
          raises(lambda: AC.vehicle_scan_action_3d(dup_vr), AC.ActionCombination3DError,
                 "重复"))

    print("[2] 离线目标响应组合：永久/车辆/附加/沉降完整状态与计算书")
    model = build_box_grillage_3d(
        spans=(10.0, 10.0, 10.0), B=12.0, n_lines=5, panel=5.0,
        q_deck=10e3, staged=False)
    base_disp = {(24, 3): -1.0, (34, 3): -2.0}

    def _fake_solve(spec, out_dir, stem, timeout):
        del out_dir, stem, timeout
        fd = dict(base_disp)
        loads = spec.stages[0].loads if getattr(spec, "stages", None) else []
        if any(abs(float(ld.value) + 50e3) < 1e-9 for ld in loads):
            fd = {(24, 3): -1.5, (34, 3): -2.25}
        if any(abs(float(b.value or 0.0)) > 1e-12
               for b in (getattr(spec, "boundaries", []) or [])):
            fd = {(24, 3): -1.1, (34, 3): -2.3}
        return {"final_disp": fd}

    settle_boundary = next(b for b in model.boundaries
                           if int(b.dofs[0]) <= 3 <= int(b.dofs[1]))
    actions = [
        AC.vehicle_scan_action_3d(vr, key="Q", impact_mode="exclude"),
        AC.LoadDeltaAction3D(
            key="P", description="附加节点荷载",
            cases=(AC.NodalLoadCase3D(
                state_id="P1",
                nodal_loads=(NodalLoad3D(node=24, dof=3, value=-50e3),)),)),
        AC.SettlementAction3D(
            key="S", description="支座沉降",
            cases=(AC.SettlementCase3D(
                state_id="S1",
                boundary_values={(int(settle_boundary.node), 3): -0.01}),)),
    ]
    rule = AC.CombinationRule(
        key="ULS", name="测试组合", permanent_unfavorable=1.2,
        permanent_favorable=1.0,
        variable_coefficients={"Q": 1.4, "P": 1.0, "S": 1.0},
        basis="测试用显式系数")
    orig = AC._solve_variant
    try:
        AC._solve_variant = _fake_solve
        with tempfile.TemporaryDirectory(prefix="bs_vresp3d_") as td:
            combo = AC.combine_vehicle_response_actions_3d(
                model, actions, [rule], td)
    finally:
        AC._solve_variant = orig
    data = combo.to_dict()
    q_meta = next(a for a in data["actions"] if a["key"] == "Q")
    env = combo.envelopes["ULS"]
    recomputed = verify_controlling_state(
        env, "T24_3", "max", {"G": [combo.permanent_state]},
        {k: combo.action_states[k] for k in ("Q", "P", "S")})
    check("目标响应分量/目标映射完整，车辆扫描保留 case@x 状态 ID",
          tuple(combo.components) == ("T24_3", "T34_3")
          and set(combo.component_map) == {"T24_3", "T34_3"}
          and len(combo.action_states["Q"]) == 4
          and [s.state_id for s in combo.action_states["Q"]]
          == ["CAR_A@x0", "CAR_A@x1", "CAR_B@x0", "CAR_B@x2"]
          and q_meta.get("kind") == "vehicle_scan"
          and q_meta.get("source") == "precomputed_surface_vehicle_state_scan"
          and q_meta.get("state_count") == 4)
    check("静态变体按同一目标节点/DOF 取差值，控制状态可独立回算",
          close(combo.permanent_state.components["T24_3"], -1.0)
          and close(combo.action_states["P"][0].components["T24_3"], -0.5)
          and close(combo.action_states["P"][0].components["T34_3"], -0.25)
          and close(combo.action_states["S"][0].components["T24_3"], -0.1)
          and close(combo.action_states["S"][0].components["T34_3"], -0.3)
          and close(recomputed, env.max_values["T24_3"])
          and env.max_states["T24_3"]["G"] == "G:base"
          and env.max_states["T24_3"]["Q"].startswith("CAR_")
          and env.max_states["T24_3"]["P"] == "P1"
          and env.max_states["T24_3"]["S"] == "S1")
    tabs = ACR.action_combination_tables(combo)
    rep = ACR.build_action_combination_document(combo)
    check("响应组合接入同源计算书：响应目标列与来源标注",
          rep.kind == "3d_vehicle_response_combination" and len(rep.tables) == 4
          and tabs["combination_control_table"]["headers"][0] == "响应目标"
          and tabs["combination_control_table"]["rows"][0][0] == "左目标"
          and "来源=已算车辆完整状态扫描" in tabs["action_states_table"]["rows"][0][4]
          and dict(rep.meta)["作用数 / 目标数 / 规则数"] == "3 / 2 / 1",
          str(dict(rep.meta)))
    check("无车辆扫描/LiveLoadAction/空规则均拒绝",
          raises(lambda: AC.combine_vehicle_response_actions_3d(
              model, [actions[1]], [rule], tempfile.gettempdir()),
              AC.ActionCombination3DError, "至少需要一个 VehicleScanAction")
          and raises(lambda: AC.combine_vehicle_response_actions_3d(
              model, [AC.LiveLoadAction3D(key="Q")], [rule], tempfile.gettempdir()),
              AC.ActionCombination3DError, "目标节点/DOF")
          and raises(lambda: AC.combine_vehicle_response_actions_3d(
              model, actions, [], tempfile.gettempdir()),
              AC.ActionCombination3DError, "至少需要一个 CombinationRule"))
    bad_map = copy.deepcopy(actions[0])
    bad_scan = copy.deepcopy(dict(bad_map.scans[0]))
    bad_scan["component_map"] = {
        "T24_3": {"component": "T24_3", "label": "左目标", "node": 999, "dof": 3},
        "T34_3": {"component": "T34_3", "label": "右目标", "node": 34, "dof": 3},
    }
    bad_action = AC.VehicleScanAction3D(
        key="Q", scans=(bad_scan,), impact_mode="exclude")
    rule_q = AC.CombinationRule(
        key="ULS", name="测试组合", permanent_unfavorable=1.2,
        permanent_favorable=1.0, variable_coefficients={"Q": 1.4},
        basis="测试用显式系数")
    orig = AC._solve_variant
    try:
        AC._solve_variant = _fake_solve
        bad_node_rejected = raises(
            lambda: AC.combine_vehicle_response_actions_3d(
                model, [bad_action], [rule_q], tempfile.gettempdir()),
            AC.ActionCombination3DError, "不存在的节点")
    finally:
        AC._solve_variant = orig
    check("state_scan 引用不存在目标节点在求解前拒绝", bad_node_rejected)

    print("[3] 3D 响应组合工程 JSON / CLI / 主界面入口")
    project = AC.vehicle_response_project_to_dict(model, actions, [rule])
    loaded_spec, loaded_actions, loaded_rules = AC.load_vehicle_response_project_3d(project)
    check("车辆响应工程 JSON 往返保留模型、vehicle_scan 与静态作用/规则",
          project.get("schema") == AC.VEHICLE_RESPONSE_PROJECT_SCHEMA
          and project.get("schema_version") == AC.VEHICLE_RESPONSE_PROJECT_VERSION
          and sorted(a["kind"] for a in project["actions"])
          == ["load_delta", "settlement", "vehicle_scan"]
          and len(loaded_actions) == 3 and len(loaded_rules) == 1
          and isinstance(loaded_actions[0], AC.VehicleScanAction3D)
          and len(loaded_actions[0].scans) == 2
          and loaded_rules[0].variable_coefficients == rule.variable_coefficients
          and loaded_spec.to_dat() == model.to_dat())

    tpl_all = {
        "standard": "JTG D60-2015", "limit_state": "all",
        "safety_class": "II", "vehicle_impact_factor": 1.3,
    }
    tpl_project = AC.vehicle_response_project_to_dict(
        model, actions, rule_template=tpl_all)
    _, _, tpl_rules = AC.load_vehicle_response_project_3d(tpl_project)
    tpl_by_key = {r.key: r for r in tpl_rules}
    check("车辆响应工程支持 JTG all 模板（ULS/频遇/准永久）与显式冲击系数",
          "rule_template" in tpl_project and "rules" not in tpl_project
          and {"JTG_D60_2015_ULS__Q", "JTG_D60_2015_SL_FREQUENT",
               "JTG_D60_2015_SL_QUASI"} <= set(tpl_by_key)
          and close(tpl_by_key["JTG_D60_2015_ULS__Q"]
                    .variable_coefficients["Q"], 1.82, 1e-12)
          and close(tpl_by_key["JTG_D60_2015_SL_FREQUENT"]
                    .variable_coefficients["Q"], 0.7, 1e-12)
          and close(tpl_by_key["JTG_D60_2015_SL_QUASI"]
                    .variable_coefficients["Q"], 0.4, 1e-12))

    bad_proj = copy.deepcopy(project)
    bad_proj["rules"][0]["variable_coefficients"].pop("S")
    no_vehicle = copy.deepcopy(project)
    no_vehicle["actions"] = [a for a in no_vehicle["actions"]
                             if a["kind"] != "vehicle_scan"]
    bad_scan = copy.deepcopy(project)
    bad_scan["actions"][0]["scans"][0]["component_map"].pop("T34_3")
    bad_kind = copy.deepcopy(project)
    bad_kind["actions"][1]["kind"] = "live"
    check("规则缺作用/无车辆扫描/坏 state_scan/梁端 live 均显式拒绝",
          raises(lambda: AC.load_vehicle_response_project_3d(bad_proj),
                 AC.ActionCombination3DError, "可变作用集合不匹配")
          and raises(lambda: AC.load_vehicle_response_project_3d(no_vehicle),
                     AC.ActionCombination3DError, "至少需要一个 vehicle_scan")
          and raises(lambda: AC.load_vehicle_response_project_3d(bad_scan),
                     AC.ActionCombination3DError, "component_map")
          and raises(lambda: AC.load_vehicle_response_project_3d(bad_kind),
                     AC.ActionCombination3DError, "live 梁端活载"))

    actions_inc = [copy.copy(actions[0]), actions[1], actions[2]]
    actions_inc[0] = AC.VehicleScanAction3D(
        key="Q", scans=actions[0].scans, impact_mode="include")
    check("响应模板拒绝缺冲击系数/含冲击 SLS/include 叠加冲击系数",
          raises(lambda: AC.vehicle_response_project_to_dict(
              model, actions, rule_template={
                  "standard": "JTG D60-2015", "limit_state": "basic"}),
              AC.ActionCombination3DError, "vehicle_impact_factor")
          and raises(lambda: AC.vehicle_response_project_to_dict(
              model, actions_inc, rule_template={
                  "standard": "JTG D60-2015", "limit_state": "frequent"}),
              AC.ActionCombination3DError, "仍含冲击")
          and raises(lambda: AC.vehicle_response_project_to_dict(
              model, actions_inc, rule_template={
                  "standard": "JTG D60-2015", "limit_state": "basic",
                  "vehicle_impact_factor": 1.3}),
              AC.ActionCombination3DError, "已含冲击"))

    orig = AC._solve_variant
    try:
        AC._solve_variant = _fake_solve
        with tempfile.TemporaryDirectory(prefix="bs_vresp3d_project_") as ptd:
            ptd = Path(ptd)
            project_path = ptd / "project.json"
            audit_path = ptd / "audit.json"
            cli_path = ptd / "cli_audit.json"
            project_path.write_text(
                json.dumps(project, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8")
            run_res = AC.run_vehicle_response_project_3d(
                project_path, ptd / "work" / "run", audit_path)
            audit = json.loads(audit_path.read_text(encoding="utf-8"))
            report_dir = ptd / "cli_report"
            rc = AC._cli([
                str(project_path), "-o", str(cli_path),
                "--report-dir", str(report_dir), "--report-stem", "vresp",
            ])
            cli_doc = (json.loads(cli_path.read_text(encoding="utf-8"))
                       if cli_path.is_file() else {})
            report_files = sorted(p.name for p in report_dir.iterdir()) if report_dir.is_dir() else []
            ui_payload = {"actions": project["actions"], "rules": project["rules"]}
            import ui_action_combinations as UI
            ui_res = UI.run_from_ui(
                model, ui_payload, "3d", ptd / "work" / "ui")
            ui_proj = UI.build_project_payload(model, ui_payload, "3d")
            ui_tables = UI.result_tables(ui_res)
            ui_tpl_payload = {
                "actions": project["actions"], "rule_template": tpl_all,
            }
            ui_tpl_proj = UI.build_project_payload(model, ui_tpl_payload, "3d")
            ui_tpl_res = UI.run_from_ui(
                model, ui_tpl_payload, "3d", ptd / "work" / "ui_tpl")
            ui_tpl_tables = UI.result_tables(ui_tpl_res)
    finally:
        AC._solve_variant = orig
    check("run_vehicle_response_project_3d 与 CLI 输出响应组合审计 JSON",
          run_res.to_dict().get("schema") == AC.VEHICLE_RESPONSE_COMBINATION_SCHEMA
          and audit.get("schema") == AC.VEHICLE_RESPONSE_COMBINATION_SCHEMA
          and audit.get("components") == ["T24_3", "T34_3"]
          and rc == 0
          and cli_doc.get("schema") == AC.VEHICLE_RESPONSE_COMBINATION_SCHEMA
          and any(a.get("source") == "precomputed_surface_vehicle_state_scan"
                  for a in cli_doc.get("actions") or []))
    check("CLI 生成响应目标计算书，主界面 3D payload 识别 vehicle_scan",
          any(n.endswith(".html") for n in report_files)
          and any(n.endswith(".docx") for n in report_files)
          and any(n.endswith(".zip") for n in report_files)
          and ui_proj.get("schema") == AC.VEHICLE_RESPONSE_PROJECT_SCHEMA
          and ui_res.to_dict().get("schema") == AC.VEHICLE_RESPONSE_COMBINATION_SCHEMA
          and ui_tables["combination_control_table"]["headers"][0] == "响应目标"
          and ui_tpl_proj.get("schema") == AC.VEHICLE_RESPONSE_PROJECT_SCHEMA
          and "rule_template" in ui_tpl_proj
          and ui_tpl_res.to_dict().get("schema") == AC.VEHICLE_RESPONSE_COMBINATION_SCHEMA
          and {"JTG_D60_2015_ULS__Q", "JTG_D60_2015_SL_FREQUENT",
               "JTG_D60_2015_SL_QUASI"} <= set(ui_tpl_res.to_dict()["rules"])
          and ui_tpl_tables["combination_control_table"]["headers"][0] == "响应目标")


def real_fem_checks() -> None:
    import fem_eigen_3d
    import solver_3d
    caps = solver_3d.capabilities()
    if not (fem_eigen_3d.fem_eigen_3d_available() and caps.get("influence_surface")):
        print("  SKIP 真实 3D 响应组合：3D/影响面内核不可用")
        return
    print("[4] 真实 FEM-Eigen：3D 车行道面多目标并发状态 → JTG 命名作用组合")
    from influence_surface_2d import SurfaceAxle, SurfaceVehicleCase
    from model_spec_3d import Influence3D, LaneSurface3D

    model = build_box_grillage_3d(
        spans=(10.0, 10.0, 10.0), B=12.0, n_lines=5, panel=5.0,
        q_deck=10e3, staged=False)
    xs = sorted((n for n in model.nodes if abs(n.y) < 1e-9), key=lambda n: n.x)
    ys = sorted((n for n in model.nodes if abs(n.x) < 1e-9), key=lambda n: n.y)
    t1 = xs[len(xs) // 2]
    t2 = next(n for n in model.nodes
              if abs(n.x - 15.0) < 1e-9 and abs(n.y - 3.0) < 1e-9)
    model.lane_surface = LaneSurface3D(
        x_nodes=[n.id for n in xs], y_nodes=[n.id for n in ys],
        q=0.0, p=0.0, dof=3, impact=1.0)
    model.influences = [Influence3D(node=t1.id, dof=3),
                        Influence3D(node=t2.id, dof=3)]
    model.surface_vehicle_cases = [SurfaceVehicleCase(
        name="CAR",
        axles=[SurfaceAxle(load_N=100e3, dx_m=0.0, dy_m=-0.9),
               SurfaceAxle(load_N=100e3, dx_m=0.0, dy_m=0.9)],
        step_x_m=1.0, step_y_m=1.0, scan_y=False, y_fixed_m=1.5,
        direction="FORWARD")]
    dat0 = model.to_dat()
    with tempfile.TemporaryDirectory(prefix="bs_vresp3d_real_") as td:
        td = Path(td)
        res = solver_3d.solve(model, out_dir=td, dat_name="vresp3d.dat")
        sv = res.surface_vehicle or {}
        scan = (sv.get("state_scans") or [{}])[0]
        check("真实 3D 固定横向双目标生成同位置并发 state_scan",
              sv.get("status") == "ok" and sv.get("n_state_scans") == 1
              and scan.get("status") == "ok"
              and scan.get("simultaneous_positions") is True
              and scan.get("components") == [f"T{t1.id}_3", f"T{t2.id}_3"]
              and len(scan.get("tracer") or []) >= 10,
              str(scan.get("components")))
        action = AC.vehicle_scan_action_3d(
            res, key="Q", names=["CAR"], impact_mode="exclude")
        action_p = AC.LoadDeltaAction3D(
            key="P", description="附加节点荷载",
            cases=(AC.NodalLoadCase3D(
                state_id="P1",
                nodal_loads=(NodalLoad3D(node=t1.id, dof=3, value=-50e3),)),))
        rules = AC.jtg_d60_2015_basic_rules(
            {"Q": "vehicle", "P": "other"}, safety_class="II",
            vehicle_impact_factor=1.3).rules
        combo = AC.combine_vehicle_response_actions_3d(
            model, [action, action_p], rules, td / "combo")
        data = combo.to_dict()
        q_meta = next(a for a in data["actions"] if a["key"] == "Q")
        ok_recalc = True
        for env in combo.envelopes.values():
            for comp in combo.components:
                for side in ("min", "max"):
                    val = verify_controlling_state(
                        env, comp, side, {"G": [combo.permanent_state]},
                        {k: combo.action_states[k] for k in ("Q", "P")})
                    target = ((env.min_values if side == "min"
                               else env.max_values)[comp])
                    ok_recalc = ok_recalc and close(val, target, 1e-9, 1e-8)
        check("真实 3D 永久+车辆+附加荷载控制状态含 G/Q/P 且可独立回算",
              ok_recalc and len(combo.components) == 2
              and len(combo.action_states["Q"]) == len(scan["tracer"])
              and all(s.state_id.startswith("CAR@x")
                      for s in combo.action_states["Q"])
              and q_meta.get("kind") == "vehicle_scan"
              and q_meta.get("source") == "precomputed_surface_vehicle_state_scan"
              and all(env.max_states[f"T{t1.id}_3"]["Q"].startswith("CAR@x")
                      for env in combo.envelopes.values()),
              f"Q={len(combo.action_states['Q'])} rules={len(combo.envelopes)}")
        check("真实车辆状态组合不修改原模型 .dat/车辆登记",
              model.to_dat() == dat0 and len(model.surface_vehicle_cases) == 1
              and model.lane_surface is not None)
        rep = ACR.build_action_combination_document(combo)
        tabs = ACR.action_combination_tables(combo)
        check("真实 3D 响应组合生成同源四表与计算书",
              rep.kind == "3d_vehicle_response_combination"
              and len(rep.tables) == 4
              and len(tabs["combination_control_table"]["rows"]) > 0
              and any("已算车辆完整状态扫描" in r[4]
                      for r in tabs["action_states_table"]["rows"]
                      if r[0] == "Q"))


def _gh_error(title: str, message: str) -> None:
    st = str(title).replace("%", "%25").replace("\r", "%0D").replace("\n", "%0A")
    sm = str(message).replace("%", "%25").replace("\r", "%0D").replace("\n", "%0A")
    print(f"::error title={st}::{sm[:1500]}")


def main() -> int:
    print("3D 实际车辆目标响应 → 命名作用组合守卫")
    try:
        offline_checks()
        real_fem_checks()
    except Exception as exc:                       # noqa: BLE001
        import traceback
        tb = traceback.format_exc()
        print(tb)
        check("守卫执行未抛出未处理异常", False, f"{type(exc).__name__}: {exc}")
        _gh_error("3D车辆响应组合守卫异常", f"{type(exc).__name__}: {exc} | {tb[-1300:]}")
        return 1
    bad = [n for n, ok, _ in CHECKS if not ok]
    for n, ok, d in CHECKS:
        if not ok:
            _gh_error("3D车辆响应组合守卫失败", f"{n} | {d}")
    print(f"\n汇总: {len(CHECKS) - len(bad)}/{len(CHECKS)} 通过"
          + (f"；失败: {bad}" if bad else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
