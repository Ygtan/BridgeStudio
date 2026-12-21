#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""3D 命名作用组合计算书四出口守卫（合成同源 + 可选内核 CLI 真跑）。"""
from __future__ import annotations

import contextlib
import copy
import io
import json
import sys
import tempfile
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from console_utf8 import setup_console  # noqa: E402
setup_console()

import action_combination_report as ACR  # noqa: E402
import action_combinations_3d as A3  # noqa: E402
import fem_eigen_3d  # noqa: E402
from grillage_3d import build_box_grillage_3d  # noqa: E402
from load_combination import (CombinationRule, EffectState,  # noqa: E402
                              combine_state_envelope)
from model_spec_3d import NodalLoad3D  # noqa: E402
from report_3d import render_html  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def synthetic_result() -> dict:
    def st(sid, n, m, v):
        return EffectState(sid, {
            "N": n, "My": m, "Vz": v,
            "sigma_top_pa": n - m, "sigma_bot_pa": n + m,
            "signed_shear_pa": v,
        })
    perm = [st("G:base", 100.0, 10.0, 2.0)]
    var = {
        "T": [st("T_pos", 20.0, 5.0, 0.5), st("T_neg", -10.0, -2.5, -0.25)],
        "S": [st("S1", 30.0, 4.0, 0.2)],
        "Q": [st("ML[0,1]:E1:i:My:max", 40.0, 20.0, 3.0),
              st("ML[0,1]:E1:i:My:min", -20.0, -10.0, -1.5)],
    }
    rule = CombinationRule(
        key="JTG_D60_2015_ULS__Q", name="JTG D60-2015 基本组合（主导：Q）",
        permanent_unfavorable=1.2, permanent_favorable=1.0,
        variable_coefficients={"T": 1.05, "S": 0.5, "Q": 1.75},
        basis="JTG D60-2015 §4.1.5 基本组合（验证用）",
        use="承载能力极限状态基本组合（自动生成规则；覆盖值须工程师复核）")
    env = combine_state_envelope({"G": perm}, var, rule)
    return {
        "schema": A3.ACTION_COMBINATION_SCHEMA,
        "schema_version": A3.ACTION_COMBINATION_VERSION,
        "basis": A3.ACTION_BASIS,
        "concurrent_states": True,
        "marginal_component_corners": False,
        "actions": [
            {"key": "T", "kind": "temperature", "category": "temperature",
             "state_count": 2, "description": "日照温度"},
            {"key": "S", "kind": "settlement",
             "category": "settlement_concrete", "state_count": 1},
            {"key": "Q", "kind": "live", "category": "vehicle",
             "state_count": 2, "impact_mode": "include",
             "load_layout": "multilane_joint", "joint_lane_ids": [0, 1],
             "lane_group_factor": 0.78, "description": "双车道联合"},
        ],
        "rules": ["JTG_D60_2015_ULS__Q"],
        "sections": {"E1_i": {"JTG_D60_2015_ULS__Q": env.to_dict()}},
        "boundaries": ["合成 3D 测试结果，不构成规范合格判定。"],
    }


def offline_checks() -> None:
    print("[1] 3D 组合结果只读整理与四表同源")
    data = synthetic_result()
    tables = ACR.action_combination_tables(data)
    check("生成作用/最终系数/规范依据/控制结果四张同源表",
          set(tables) == {"action_states_table", "combination_factors_table",
                          "combination_basis_table", "combination_control_table"})
    q_extra = tables["action_states_table"]["rows"][2][4]
    check("作用表保留 3D 活载冲击/联合车道/组系数元数据",
          "冲击口径=include" in q_extra
          and "加载方式=multilane_joint" in q_extra
          and "联合车道=0,1" in q_extra and "组系数=0.78" in q_extra)
    frow = tables["combination_factors_table"]["rows"][0]
    check("系数表列出 JTG 规则最终系数",
          frow[0] == "JTG_D60_2015_ULS__Q" and frow[2] == "1.2"
          and frow[3] == "1" and "Q=1.75" in frow[4]
          and "T=1.05" in frow[4] and "S=0.5" in frow[4])
    brow = tables["combination_basis_table"]["rows"][0]
    check("依据表保留 §4.1.5 与规范用途",
          "§4.1.5" in brow[1] and "承载能力极限状态基本组合" in brow[2])
    crows = tables["combination_control_table"]["rows"]
    my_row = next((r for r in crows if r[2] == "My"), None)
    check("控制表逐分量保留同一完整状态的真实 G/T/S/Q ID",
          len(crows) == 6 and my_row is not None
          and "G=G:base" in my_row[6]
          and "Q=ML[0,1]:E1:i:My:max" in my_row[6]
          and "T=T_pos" in my_row[6] and "S=S1" in my_row[6])

    print("[2] 3D 报告装配、指纹与四出口")
    rep = ACR.build_action_combination_document(data)
    rep2 = ACR.build_action_combination_document(data)
    meta = dict(rep.meta)
    check("默认标题/kind/schema/口径与并发状态来自 3D 结果",
          rep.title == "3D 命名作用完整状态组合计算书"
          and rep.kind == "3d_action_combination"
          and A3.ACTION_COMBINATION_SCHEMA in meta.get("结果模式", "")
          and A3.ACTION_BASIS in meta.get("计算口径", "")
          and "marginal_component_corners=false" in meta.get("并发状态", ""))
    check("同输入重复构建指纹稳定且表块均引用已装配表",
          len(rep.fingerprint) == 12 and rep.fingerprint == rep2.fingerprint
          and all(b.get("key") in rep.tables for b in rep.blocks
                  if b.get("type") == "table"))
    html = render_html(rep)
    check("HTML 保留真实状态 ID、规范依据与“不自动判定”边界",
          "ML[0,1]:E1:i:My:max" in html and "§4.1.5" in html
          and "不自动判定承载力" in html and "合成 3D 测试结果" in html
          and "校核完成" not in html and "验算通过" not in html)
    time_data = copy.deepcopy(data)
    time_data["base_time_effects"] = {
        "enabled": True, "creep": True, "shrinkage": True,
        "creep_phi": 0.2, "creep_chi": 0.8, "shrinkage_ecs": 1.0e-4,
        "stage_dphis": [0.0, 0.1, 0.0], "stage_times": [],
    }
    time_tables = ACR.action_combination_tables(time_data)
    time_html = render_html(ACR.build_action_combination_document(time_data))
    time_note = time_tables["action_states_table"]["note"]
    check("3D 阶段时变在表注与报告边界写明 G 含徐变/收缩且组合侧不重演",
          "含徐变、收缩效应" in time_note
          and "清除时变参数后的成桥弹性结构上瞬时增量求解" in time_note
          and "组合侧不重演时变" in time_note
          and "组合侧不重演时变" in time_html)
    temp_data = copy.deepcopy(data)
    temp_data["base_temperature_effects"] = {
        "enabled": True, "profile_count": 1, "stage_count": 1,
        "stage_ids": [3],
        "profiles": [
            {"stage": 3, "elements": "ALL", "resolved_element_count": 30,
             "T1": 14.0, "T2": 5.5, "A": 0.1, "B": 0.3, "H": 2.5},
        ],
    }
    temp_tables = ACR.action_combination_tables(temp_data)
    temp_html = render_html(ACR.build_action_combination_document(temp_data))
    temp_note = temp_tables["action_states_table"]["note"]
    check("3D 阶段温度梯度在表注与报告边界写明 G 已含阶段温度且组合侧不重算",
          "含施工阶段温度梯度（1 条，阶段 3）" in temp_note
          and "命名温度作用在清除阶段温度后的成桥弹性结构上独立增量求解"
          in temp_note
          and "组合侧不重算阶段温度" in temp_note
          and "阶段温度梯度" in temp_html)
    trunc = ACR.action_combination_tables(data, max_control_rows=2)
    check("控制表可限行并明确标注完整结果见 JSON",
          len(trunc["combination_control_table"]["rows"]) == 2
          and "仅显示前 2 行" in trunc["combination_control_table"]["note"])

    with tempfile.TemporaryDirectory(prefix="bs_ac3_report_") as td:
        paths = ACR.write_action_combination_report(
            data, td, stem="review3d", pdf=False, max_control_rows=20)
        check("3D 计算书四出口（无 PDF）写出 HTML/DOCX/CSV ZIP",
              set(paths) == {"html", "docx", "zip"}
              and all(Path(p).is_file() and Path(p).stat().st_size > 0
                      for p in paths.values()))
        with zipfile.ZipFile(paths["zip"]) as z:
            names = z.namelist()
            check("CSV ZIP 每张同源表独立文件且含 3D 控制结果",
                  all(any(n.endswith(f"{k}.csv") for n in names)
                      for k in ("action_states_table", "combination_factors_table",
                                "combination_basis_table", "combination_control_table")))

    bad = dict(data, schema="wrong.schema")
    bad_rejected = False
    try:
        ACR.build_action_combination_document(bad)
    except ACR.ActionCombinationReportError:
        bad_rejected = True
    check("未知 schema 结果显式拒绝", bad_rejected)


def kernel_checks() -> None:
    print("[3] FEM-Eigen + CLI 真跑生成 3D 计算书四出口")
    if not fem_eigen_3d.fem_eigen_3d_available():
        print("  SKIP 未找到 example_3d_grillage.exe（CI 源码检出环境不计为通过）")
        return
    model = build_box_grillage_3d(
        spans=(10.0, 10.0, 10.0), B=12.0, n_lines=5, panel=5.0,
        q_deck=100e3, staged=False, lane_code="JTG_D60",
        lane_ys=(-3.0, 3.0), lane_impacts=(1.25, 1.25))
    mid = next(n for n in model.nodes
               if abs(n.x - 15.0) < 1e-9 and abs(n.y) < 1e-9)
    actions = [
        A3.TemperatureAction3D("T", (
            A3.TemperatureProfileCase3D(
                "T_pos", {"T1": 14.0, "T2": 5.5, "A": 0.1, "B": 0.4, "H": 2.5}),
        )),
        A3.LoadDeltaAction3D("L", (
            A3.NodalLoadCase3D("L1", (
                NodalLoad3D(node=mid.id, dof=3, value=-100e3),)),
        )),
        A3.LiveLoadAction3D("Q", impact_mode="include",
                            joint_lane_ids=(0, 1), lane_group_factor=0.78),
    ]
    cats = A3.categories_from_actions(actions)
    rule = A3.jtg_d60_2015_basic_rules(
        cats, safety_class="II", leading_actions=["Q"]).rules[0]
    project = A3.action_project_to_dict(model, actions, [rule])
    with tempfile.TemporaryDirectory(prefix="bs_ac3_cli_") as td:
        tmp = Path(td)
        proj = tmp / "project.json"
        proj.write_text(json.dumps(project, ensure_ascii=False, allow_nan=False) + "\n",
                        encoding="utf-8")
        result_json = tmp / "result.json"
        report_dir = tmp / "report"
        with contextlib.redirect_stdout(io.StringIO()):
            rc = A3._cli([
                str(proj), "-o", str(result_json),
                "--work-dir", str(tmp / "work"), "--max-states", "200000",
                "--report-dir", str(report_dir), "--report-stem", "calc3d",
                "--report-max-rows", "30",
            ])
        paths = {"html": report_dir / "calc3d.html",
                 "docx": report_dir / "calc3d.docx",
                 "zip": report_dir / "calc3d_数据表.zip"}
        # CSV ZIP 使用 report_3d.write_all 的同源命名；按目录实际查找以兼容中文日期后缀。
        zips = sorted(report_dir.glob("calc3d*.zip"))
        check("CLI 一次产出 3D 结果 JSON、HTML、DOCX 与 CSV ZIP",
              rc == 0 and result_json.is_file()
              and paths["html"].is_file() and paths["docx"].is_file()
              and len(zips) == 1,
              f"zips={[p.name for p in zips]}")
        html_text = paths["html"].read_text(encoding="utf-8") if paths["html"].is_file() else ""
        check("真实 3D 报告含联合活载状态、JTG 依据且不含自动合格结论",
              "3D 命名作用完整状态组合计算书" in html_text
              and "ML[0,1]" in html_text and "§4.1.5" in html_text
              and "不自动判定承载力" in html_text
              and "校核完成" not in html_text and "验算通过" not in html_text)


def main() -> int:
    print("3D 命名作用组合计算书四出口守卫")
    offline_checks()
    kernel_checks()
    bad = [n for n, ok, _ in CHECKS if not ok]
    print(f"\n汇总: {len(CHECKS) - len(bad)}/{len(CHECKS)} 通过"
          + (f"；失败: {bad}" if bad else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
