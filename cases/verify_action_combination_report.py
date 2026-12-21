#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""2D 命名作用组合计算书与四出口守卫。"""
from __future__ import annotations

import copy
import json
import sys
import tempfile
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import action_combination_report as ACR  # noqa: E402
from action_combinations_2d import ACTION_COMBINATION_SCHEMA  # noqa: E402
from load_combination import (CombinationRule, EffectState,  # noqa: E402
                              combine_state_envelope)
from report_3d import render_html  # noqa: E402

CHECKS: list[tuple[str, bool]] = []


def check(name: str, ok: bool) -> None:
    CHECKS.append((name, bool(ok)))


def synthetic_result() -> dict:
    def st(sid, n, m, v):
        return EffectState(sid, {"N": n, "My": m, "Vz": v,
                                 "sigma_top_pa": n - m, "sigma_bot_pa": n + m})
    perm = [st("G:base", 100.0, 10.0, 2.0)]
    var = {
        "T": [st("T_pos", 20.0, 5.0, 0.5), st("T_neg", -10.0, -2.5, -0.25)],
        "Q": [st("Q:max", 40.0, 20.0, 3.0), st("Q:min", -20.0, -10.0, -1.5)],
    }
    rule = CombinationRule(
        key="ULS_GQ", name="基本组合", permanent_unfavorable=1.2,
        permanent_favorable=1.0, variable_coefficients={"T": 1.2, "Q": 1.4},
        basis="JTG D60-2015 §4.1.5（验证用）", use="承载力基本组合")
    env = combine_state_envelope({"G": perm}, var, rule)
    return {
        "schema": ACTION_COMBINATION_SCHEMA,
        "schema_version": 1,
        "basis": "linear_elastic_2d_action_superposition",
        "concurrent_states": True,
        "marginal_component_corners": False,
        "actions": [
            {"key": "T", "kind": "temperature", "category": "temperature",
             "state_count": 2, "description": "日照温度"},
            {"key": "Q", "kind": "live", "category": "vehicle",
             "state_count": 2, "impact_mode": "exclude", "description": "活载"},
        ],
        "rules": ["ULS_GQ"],
        "sections": {"E1_i": {"ULS_GQ": env.to_dict()}},
        "boundaries": ["合成测试结果，不代表真实规范验算结论。"],
    }


def main() -> int:
    data = synthetic_result()
    tables = ACR.action_combination_tables(data)
    check("生成四张同源表：作用/系数/依据/逐截面控制",
          set(tables) == {"action_states_table", "combination_factors_table",
                          "combination_basis_table", "combination_control_table"})
    check("作用表保留 impact_mode=exclude 与状态数",
          len(tables["action_states_table"]["rows"]) == 2
          and "冲击口径=exclude" in tables["action_states_table"]["rows"][1][4])
    frow = tables["combination_factors_table"]["rows"][0]
    check("系数表列出永久/可变最终系数",
          frow[2] == "1.2" and frow[3] == "1" and "Q=1.4" in frow[4]
          and "T=1.2" in frow[4])
    check("依据表保留规范条文与用途",
          "§4.1.5" in tables["combination_basis_table"]["rows"][0][1]
          and "基本组合" in tables["combination_basis_table"]["rows"][0][2])
    crows = tables["combination_control_table"]["rows"]
    check("控制表逐分量保留真实控制状态 ID",
          len(crows) == 5 and "G=G:base" in crows[0][5]
          and "Q=Q:max" in crows[0][6]
          and "T=T_pos" in crows[0][6])

    rep = ACR.build_action_combination_document(data)
    check("Report 内容/表/指纹同源",
          len(rep.fingerprint) == 12 and all(
              b.get("key") in rep.tables for b in rep.blocks
              if b.get("type") == "table"))
    rep2 = ACR.build_action_combination_document(data)
    check("同输入两次构建指纹一致", rep.fingerprint == rep2.fingerprint)
    html = render_html(rep)
    check("HTML 含控制状态 ID、规范依据与并发语义",
          "Q:max" in html and "§4.1.5" in html and "完整状态" in html
          and "合成测试结果" in html)

    rel_data = copy.deepcopy(data)
    rel_data["release_condensation"] = {
        "enabled": True, "release_count": 2, "released_dofs": 2,
        "ends": [{"elem": 1, "end": "J", "components": ["My"]}],
        "zero_check": {"ok": True, "checked_dofs": 1,
                       "unchecked_dofs": [], "all_checked": True,
                       "max_residual_ratio": 0.0},
        "live_lane_factors": [{"action": "Q", "lane": 0,
                               "impact": 1.45, "factor": 1.45,
                               "impact_mode": "include"}],
    }
    rel_tables = ACR.action_combination_tables(rel_data)
    rel_rep = ACR.build_action_combination_document(rel_data)
    rel_html = render_html(rel_rep)
    check("释放模型在作用表注与报告边界写清零值审计和冲击回显",
          "梁端释放" in rel_tables["action_states_table"]["note"]
          and "最大残差/容差=0" in rel_tables["action_states_table"]["note"]
          and "live_lane_factors" in rel_tables["action_states_table"]["note"]
          and "release_condensation" in rel_html)

    time_data = copy.deepcopy(data)
    time_data["base_time_effects"] = {
        "enabled": True, "creep": True, "shrinkage": True,
        "model_creep": True, "stage_creep": False,
        "model_shrinkage": True, "stage_shrinkage": False,
        "stage_times": [7.0, 100.0],
    }
    time_tables = ACR.action_combination_tables(time_data)
    time_html = render_html(ACR.build_action_combination_document(time_data))
    time_note = time_tables["action_states_table"]["note"]
    check("阶段时变在表注与报告边界写明 G 含徐变/收缩、增量清时变且不重演",
          "含徐变、收缩、阶段龄期 7、100效应" in time_note
          and "清除时变参数后的成桥弹性结构上瞬时增量求解" in time_note
          and "组合侧不重演时变" in time_note
          and "组合侧不重演时变" in time_html)

    temp_data = copy.deepcopy(data)
    temp_data["base_temperature_effects"] = {
        "enabled": True, "profile_count": 2, "stage_count": 2,
        "stage_ids": [2, 3],
        "profiles": [
            {"stage": 2, "elements": "ALL", "resolved_element_count": 4,
             "T1": 14.0, "T2": 5.5, "A": 0.1, "B": 0.3, "H": 2.0},
            {"stage": 3, "elements": "ALL", "resolved_element_count": 4,
             "T1": -7.0, "T2": -2.75, "A": 0.1, "B": 0.3, "H": 2.0},
        ],
    }
    temp_tables = ACR.action_combination_tables(temp_data)
    temp_html = render_html(ACR.build_action_combination_document(temp_data))
    temp_note = temp_tables["action_states_table"]["note"]
    check("阶段温度梯度在表注与报告边界写明 G 已含阶段温度且组合侧不重算",
          "含施工阶段温度梯度（2 条，阶段 2、3）" in temp_note
          and "命名温度作用在清除阶段温度后的成桥弹性结构上独立增量求解"
          in temp_note
          and "组合侧不重算阶段温度" in temp_note
          and "阶段温度梯度" in temp_html)

    bound_data = copy.deepcopy(data)
    bound_data["base_stage_boundary_changes"] = {
        "enabled": True, "stage_count": 2, "stage_ids": [1, 2],
        "changes": [
            {"stage": 1, "removed": [],
             "added": [{"node": 2, "dof": 2, "value": 0.0}]},
            {"stage": 2, "removed": [[3, 2]],
             "added": [{"node": 4, "dof": 2, "value": -0.001}]},
        ],
        "final_stage": 2, "final_removed": [[3, 2]],
        "final_added": [{"node": 4, "dof": 2, "value": -0.001}],
        "base_boundary_dof_count": 4, "final_boundary_dof_count": 4,
    }
    bound_tables = ACR.action_combination_tables(bound_data)
    bound_html = render_html(ACR.build_action_combination_document(bound_data))
    bound_note = bound_tables["action_states_table"]["note"]
    check("阶段支座增减在表注与报告边界写明 G 已含体系转换、增量用最终约束",
          "阶段支座增减（最终累计 G 已反映）" in bound_note
          and "阶段 1 新增 N2/DOF2" in bound_note
          and "阶段 2 解除 N3/DOF2 / 新增 N4/DOF2" in bound_note
          and "约束值归零，共 4 个约束自由度" in bound_note
          and "组合侧不重演阶段支座变换" in bound_note
          and "阶段支座变换" in bound_html)

    unload_data = copy.deepcopy(data)
    unload_data["base_stage_unloads"] = {
        "enabled": True, "stage_count": 1, "stage_ids": [2],
        "changes": [{
            "stage": 2,
            "unloads": [{"elems": [1, 2]}, {"node": 5, "dof": 2}],
            "cleared": [{"elems": [1], "load_count": 1},
                        {"node": 5, "dof": 2, "value": -1000.0}],
        }],
        "total_unloaded_dofs": 1, "total_unloaded_elems": 2,
        "total_cleared_nodal_loads": 1, "total_cleared_elem_loads": 1,
        "final_nodal_load_dof_count": 0, "final_elem_load_count": 1,
    }
    unload_tables = ACR.action_combination_tables(unload_data)
    unload_html = render_html(ACR.build_action_combination_document(unload_data))
    unload_note = unload_tables["action_states_table"]["note"]
    check("阶段卸荷在表注与报告边界写明 G 已含卸荷并支持单元/节点写法",
          "施工阶段卸荷（最终累计 G 已反映）" in unload_note
          and "阶段 2 卸除 单元 1,2、N5/DOF2" in unload_note
          and "组合侧不重演阶段卸荷" in unload_note
          and "阶段卸荷" in unload_html)

    elem_data = copy.deepcopy(data)
    elem_data["base_stage_elem_loads"] = {
        "enabled": True, "stage_count": 1, "stage_ids": [1],
        "changes": [{"stage": 1, "loads": [
            {"elems": [1, 2], "dir": "GZ", "q1": -5000.0, "q2": -5000.0}]}],
        "load_entry_count": 1, "element_load_count": 2,
        "final_element_load_count": 2,
    }
    elem_tables = ACR.action_combination_tables(elem_data)
    elem_html = render_html(ACR.build_action_combination_document(elem_data))
    elem_note = elem_tables["action_states_table"]["note"]
    check("阶段单元分布荷载在表注与报告边界写明 G 已含且组合侧不重演",
          "施工阶段单元分布荷载（最终累计 G 已反映）" in elem_note
          and "阶段 1 施加 单元 1,2 (GZ -5000/-5000)" in elem_note
          and "组合侧不重演阶段荷载" in elem_note
          and "阶段单元分布荷载" in elem_html)

    load_data = copy.deepcopy(data)
    load_data["base_stage_loads"] = {
        "enabled": True, "stage_count": 1, "stage_ids": [1],
        "changes": [{"stage": 1, "loads": [
            {"node": 3, "dof": 2, "value": -1000.0},
            {"node": 4, "dof": 2, "value": -2000.0}]}],
        "load_entry_count": 2, "final_nodal_load_dof_count": 0,
    }
    load_tables = ACR.action_combination_tables(load_data)
    load_html = render_html(ACR.build_action_combination_document(load_data))
    load_note = load_tables["action_states_table"]["note"]
    check("阶段节点荷载在表注与报告边界写明 G 已含且组合侧不重演",
          "施工阶段节点荷载（最终累计 G 已反映）" in load_note
          and "阶段 1 施加 N3/DOF2=-1000、N4/DOF2=-2000" in load_note
          and "组合侧不重演阶段荷载" in load_note
          and "阶段节点荷载" in load_html)

    grav_data = copy.deepcopy(data)
    grav_data["base_stage_gravity"] = {
        "enabled": True, "stage_count": 1, "stage_ids": [1],
        "changes": [{"stage": 1, "gravity": [0.0, 0.0, -9.81],
                     "magnitude": 9.81}],
        "auto_weight_element_count": 2, "auto_weight_elements": [1, 2],
    }
    grav_data["base_stage_self_weights"] = {
        "enabled": True, "stage_count": 1, "stage_ids": [2],
        "changes": [{"stage": 2, "weights": [
            {"elems": None, "rule": "MASS", "value": 12000.0},
            {"elems": [1, 2], "rule": "RHO", "value": 2500.0}]}],
        "rule_count": 2, "all_rule_count": 1, "element_rule_count": 1,
        "explicit_element_count": 2, "targeted_element_count": 2,
        "targeted_elements": [1, 2],
    }
    grav_tables = ACR.action_combination_tables(grav_data)
    grav_html = render_html(ACR.build_action_combination_document(grav_data))
    grav_note = grav_tables["action_states_table"]["note"]
    check("阶段重力/自重在表注与报告边界写明 G 已含且组合侧不重演",
          "施工阶段重力/自重（最终累计 G 已反映）" in grav_note
          and "阶段 1 G=(0,0,-9.81)" in grav_note
          and "自动计重单元 2 个" in grav_note
          and "施工阶段显式自重（最终累计 G 已反映）" in grav_note
          and "阶段 2 叠加 单元 ALL MASS 12000、单元 1,2 RHO 2500" in grav_note
          and "组合侧不重演阶段重力/自重" in grav_note
          and "阶段重力/自重" in grav_html)

    temp_data = copy.deepcopy(data)
    temp_data["base_stage_temperatures"] = {
        "enabled": True, "stage_count": 2, "stage_ids": [1, 2],
        "uniform_changes": [{"stage": 1, "dt": 15.0}],
        "element_changes": [{"stage": 2, "loads": [
            {"elems": [1, 2], "kind": "GRADIENT", "dt": 10.0}]}],
        "uniform_entry_count": 1, "element_entry_count": 1,
        "element_reference_count": 2,
    }
    temp_tables = ACR.action_combination_tables(temp_data)
    temp_html = render_html(ACR.build_action_combination_document(temp_data))
    temp_note = temp_tables["action_states_table"]["note"]
    check("阶段均匀/线性温度在表注与报告边界写明 G 已含且组合侧不重演",
          "施工阶段均匀/线性温度（最终累计 G 已反映）" in temp_note
          and "阶段 1 均匀 DT=15" in temp_note
          and "阶段 2 单元 1,2 GRADIENT DT=10" in temp_note
          and "组合侧不重演阶段温度" in temp_note
          and "阶段均匀/线性温度" in temp_html)

    trunc = ACR.action_combination_tables(data, max_control_rows=2)
    check("控制表可限行且明确标注截断",
          len(trunc["combination_control_table"]["rows"]) == 2
          and "仅显示前 2 行" in trunc["combination_control_table"]["note"])

    with tempfile.TemporaryDirectory(prefix="bs_ac_report_") as td:
        paths = ACR.write_action_combination_report(
            data, td, stem="review", pdf=False)
        check("四出口（无 PDF）写出 HTML/DOCX/CSV ZIP",
              set(paths) == {"html", "docx", "zip"}
              and all(Path(p).is_file() and Path(p).stat().st_size > 0
                      for p in paths.values()))
        with zipfile.ZipFile(paths["zip"]) as z:
            names = z.namelist()
            check("CSV 包每张表独立文件且含控制结果",
                  any(n.endswith("action_states_table.csv") for n in names)
                  and any(n.endswith("combination_control_table.csv") for n in names))

    bad = dict(data, schema="wrong.schema")
    try:
        ACR.build_action_combination_document(bad)
        bad_rejected = False
    except ACR.ActionCombinationReportError:
        bad_rejected = True
    check("不受支持的组合结果 schema 显式拒绝", bad_rejected)

    bad_cases = [n for n, ok in CHECKS if not ok]
    for n, ok in CHECKS:
        print(("PASS " if ok else "FAIL ") + n)
    print(f"\n汇总: {len(CHECKS) - len(bad_cases)}/{len(CHECKS)} 通过"
          + (f"；失败: {bad_cases}" if bad_cases else ""))
    return 1 if bad_cases else 0


if __name__ == "__main__":
    raise SystemExit(main())
