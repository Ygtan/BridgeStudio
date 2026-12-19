#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""P1-2 车辆列阵 / Tracer 守卫。

只验证影响线复用、轴重扫描、零污染、负例与报告表闭环；不冒充
Midas 移动荷载对拍，也不把 1D 影响线写成二维影响面。
"""
from __future__ import annotations

import math
import sys
import tempfile
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FEM = ROOT.parent / "FEM-Eigen"
sys.path.insert(0, str(ROOT))

from pydantic import ValidationError

import vehicle_load_2d as vl
from bridge_spec import BridgeSpec
from solve_2d import Solve2DResult

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def raises(fn, exc=Exception) -> bool:
    try:
        fn()
    except exc:
        return True
    return False


def close(a: float, b: float, rtol: float = 1e-9) -> bool:
    return math.isclose(float(a), float(b), rel_tol=rtol, abs_tol=1e-9)


def triangular() -> dict:
    return {"kind": "FORCE", "meta": {}, "s": [0.0, 1.0, 2.0, 3.0, 4.0],
            "eta": [0.0, 1.0, 2.0, 1.0, 0.0],
            "max": 2.0, "min": 0.0, "smax": 2.0, "smin": 0.0}


def nl02_spec():
    from nl_parser import parse_full
    from nl_to_bridge import model_spec_to_bridge
    notes: list[str] = []
    ms = parse_full("40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载", notes)
    spec, _ = model_spec_to_bridge(ms, notes=notes)
    return spec


def main() -> int:
    curve = triangular()
    one = vl.MovingLoadCase2D(
        name="one", label="E1_M1", step_m=0.5,
        axles=[vl.Axle2D(load=100.0, offset=0.0)])
    r1 = vl.moving_load_response(curve, one)
    check("单轴峰值 = P·ηmax", abs(r1["max_N"] - 200.0) < 1e-12,
          f"{r1['max_N']:.6g}")
    check("单轴控制位置", abs(r1["s_max"] - 2.0) < 1e-12)

    two = vl.MovingLoadCase2D(
        name="two", label="E1_M1", step_m=0.5,
        axles=[vl.Axle2D(load=100.0, offset=0.0),
               vl.Axle2D(load=100.0, offset=1.0)])
    r2 = vl.moving_load_response(curve, two)
    check("双轴线性叠加", abs(r2["max_N"] - 300.0) < 1e-12,
          f"{r2['max_N']:.6g}")
    check("双轴总轴重", abs(r2["total_load_N"] - 200.0) < 1e-12)

    back = vl.MovingLoadCase2D(
        name="back", label="E1_M1", step_m=0.5, direction="BACKWARD",
        axles=[vl.Axle2D(load=100.0, offset=0.0),
               vl.Axle2D(load=100.0, offset=1.0)])
    rb = vl.moving_load_response(curve, back)
    # 三角影响线上有两个轴，1/2/3 m 三处都能并列拿到 300 kN，取先到者。
    check("反向扫描对称", abs(rb["max_N"] - 300.0) < 1e-12
          and 1.0 <= rb["s_max"] <= 3.0, f"s={rb['s_max']}")

    fast = vl.MovingLoadCase2D(
        name="fast", label="E1_M1", step_m=0.5, speed_mps=20.0,
        axles=[vl.Axle2D(load=100.0)])
    rf = vl.moving_load_response(curve, fast)
    check("速度写进 Tracer 时间列",
          abs(rf["tracer"][4][1] - 2.0 / 20.0) < 1e-12,
          f"t={rf['tracer'][4][1]:.6g}")
    check("无速度时时间列为 0", r1["tracer"][4][1] == 0.0)
    check("里程外轮重不产生响应", vl.eta_at(curve, -1.0) == 0.0
          and vl.eta_at(curve, 9.0) == 0.0)
    check("负轴重拒绝", raises(
        lambda: vl.Axle2D(load=-1.0), ValidationError))
    check("非法步长拒绝", raises(
        lambda: vl.MovingLoadCase2D(name="x", label="E1_M1", step_m=0.0,
                                    axles=[vl.Axle2D(load=1.0)]),
        ValidationError))
    check("非法方向拒绝", raises(
        lambda: vl.MovingLoadCase2D(name="x", label="E1_M1", direction="SIDE",
                                    axles=[vl.Axle2D(load=1.0)]),
        ValidationError))
    check("默认 0 接触长度不写 contact_patch，点轴载逐值不变",
          "contact_patch" not in r1 and abs(r1["max_N"] - 200.0) < 1e-12)
    check("非法接触长度/积分阶数拒绝",
          raises(lambda: vl.MovingLoadCase2D(
              name="x", label="E1_M1", contact_length_m=-0.1,
              axles=[vl.Axle2D(load=1.0)]), ValidationError)
          and raises(lambda: vl.MovingLoadCase2D(
              name="x", label="E1_M1", contact_length_m=0.6,
              contact_order=6, axles=[vl.Axle2D(load=1.0)]), ValidationError))
    ref2 = 0.0
    nsub = 2000
    for k in range(nsub):
        ref2 += vl.eta_at(curve, 2.0 + (k + 0.5 - nsub / 2) / nsub) / nsub
    a3 = vl.line_patch_average(curve, 2.0, 1.0, 3)
    a5 = vl.line_patch_average(curve, 2.0, 1.0, 5)
    check("2D 接触长度沿影响线平均：低于点峰值且高阶趋近参考",
          abs(ref2 - 1.75) < 1e-3 and a3 < 2.0 and a5 < a3
          and abs(a5 - ref2) < abs(a3 - ref2) < abs(2.0 - ref2),
          f"ref={ref2:.5f} o3={a3:.5f} o5={a5:.5f}")
    patched = vl.MovingLoadCase2D(
        name="patch2d", label="E1_M1", step_m=0.5,
        contact_length_m=1.0, contact_order=5,
        axles=[vl.Axle2D(load=100.0)])
    rp = vl.moving_load_response(curve, patched)
    check("2D 轴载接触长度扫描峰值/位置/元数据同源",
          abs(rp["max_N"] - 100.0 * a5) < 1e-10
          and abs(rp["s_max"] - 2.0) < 1e-12
          and rp.get("contact_patch", {}).get("active") is True
          and rp["contact_patch"]["samples_per_axle"] == 5
          and rp["interpolation"].startswith("gauss_legendre"),
          f"{rp['max_N']:.6f} vs {100*a5:.6f}")
    ptab = vl.moving_load_tables({"status": "ok", "cases": [rp]})
    check("2D 接触长度写入包络表说明且自检通过",
          "接触长度" in ptab["vehicle_envelope_table"]["rows"][0][-1]
          and vl.validate_moving_load({"status": "ok", "cases": [rp]}) == [])

    # ---- 同位置完整状态 N/My/Vz 与并发线弹性应力 ------------------------
    def _mc(label: str, elem: int, end: int, comp: str,
            eta: list[float], *, s_vals: list[float] | None = None) -> dict:
        return {"kind": "FORCE",
                "meta": {"elem": str(elem), "end": str(end), "comp": comp},
                "s": list(s_vals if s_vals is not None else curve["s"]),
                "eta": list(eta), "max": max(eta), "min": min(eta),
                "smax": 2.0, "smin": 0.0}

    state_curves = {
        "MV": _mc("MV", 2, 2, "M", [0.0, -2.0, -4.0, -2.0, 0.0]),
        "NV": _mc("NV", 2, 2, "N", [0.0, 10.0, 20.0, 10.0, 0.0]),
        "VV": _mc("VV", 2, 2, "V", [0.0, 0.5, 1.0, 0.5, 0.0]),
    }
    state_case = vl.MovingLoadCase2D(
        name="STATE", label="MV", step_m=0.5,
        axles=[vl.Axle2D(load=100.0)])
    section = {"A": 2.0, "WT": 0.5, "WB": 0.5, "AW": 0.2}
    group = vl.force_state_group(state_curves, "MV")
    check("FORCE 完整状态组按 elem/end 识别 N/M/V 三曲线",
          group is not None and group["elem"] == 2 and group["end"] == 2
          and group["labels"] == {"N": "NV", "My": "MV", "Vz": "VV"}
          and vl.force_state_group({"MV": state_curves["MV"]}, "MV") is None)
    state = vl.moving_load_state_response(state_curves, state_case, section=section)
    row_s2 = next(r for r in state["tracer"] if abs(r[0] - 2.0) < 1e-12)
    check("同位置完整状态：s=2 得 N=2000 N / My=-400 N·m / Vz=100 N",
          state["status"] == "ok"
          and close(row_s2[1], 2000.0) and close(row_s2[2], -400.0)
          and close(row_s2[3], 100.0)
          and state["extremes"]["N"]["max_s"] == 2.0
          and state["extremes"]["My"]["min_s"] == 2.0
          and state["extremes"]["Vz"]["max_s"] == 2.0)
    stress = state["stress"]
    srow2 = next(r for r in stress["tracer"] if abs(r[0] - 2.0) < 1e-12)
    check("由同位置 N/My/Vz 派生上/下缘正应力与有符号剪应力",
          stress["status"] == "ok"
          and stress["components"]
          == ["sigma_top_pa", "sigma_bot_pa", "signed_shear_pa"]
          and close(srow2[1], 1800.0) and close(srow2[2], 200.0)
          and close(srow2[3], 500.0)
          and close(stress["extremes"]["sigma_top_pa"]["max"], 1800.0))
    case_result = {"name": "STATE", "state_scan": state}
    force_states = vl.moving_load_effect_states(case_result)
    stress_states = vl.moving_load_effect_states(case_result, stress=True)
    check("完整状态可转为 EffectState 列表（内力与应力两套）",
          len(force_states) == 9 and len(stress_states) == 9
          and force_states[4].state_id == "STATE@s2"
          and close(force_states[4].components["N"], 2000.0)
          and close(stress_states[4].components["sigma_top_pa"], 1800.0))
    from load_combination import (CombinationRule, EffectState,
                                  combine_state_envelope)
    rule = CombinationRule(
        "ULS", "1.4Q", 1.0, 1.0, {"Q": 1.4}, "verify vehicle state")
    perm_f = EffectState("G", {"N": 0.0, "My": 0.0, "Vz": 0.0})
    env_f = combine_state_envelope(
        {"G": [perm_f]}, {"Q": force_states}, rule)
    perm_s = EffectState("G", {
        "sigma_top_pa": 0.0, "sigma_bot_pa": 0.0, "signed_shear_pa": 0.0})
    env_s = combine_state_envelope(
        {"G": [perm_s]}, {"Q": stress_states}, rule)
    check("完整状态接入既有组合引擎：1.4Q 并发极值同来自 s=2",
          close(env_f.max_values["N"], 2800.0)
          and close(env_f.min_values["My"], -560.0)
          and close(env_f.max_values["Vz"], 140.0)
          and env_f.max_states["N"]["Q"] == "STATE@s2"
          and env_f.min_states["My"]["Q"] == "STATE@s2"
          and close(env_s.max_values["sigma_top_pa"], 2520.0)
          and close(env_s.max_values["sigma_bot_pa"], 280.0)
          and close(env_s.max_values["signed_shear_pa"], 700.0)
          and env_s.max_states["sigma_top_pa"]["Q"] == "STATE@s2")
    pc = vl.MovingLoadCase2D(
        name="PATCHSTATE", label="MV", step_m=0.5,
        contact_length_m=1.0, contact_order=5,
        axles=[vl.Axle2D(load=100.0)])
    pstate = vl.moving_load_state_response(state_curves, pc, section=section)
    prow2 = next(r for r in pstate["tracer"] if abs(r[0] - 2.0) < 1e-12)
    check("接触长度对 N/My/Vz 使用同一车头位置与同一高斯积分",
          close(prow2[1], 100.0 * vl.line_patch_average(
              state_curves["NV"], 2.0, 1.0, 5))
          and close(prow2[2], 100.0 * vl.line_patch_average(
              state_curves["MV"], 2.0, 1.0, 5))
          and close(prow2[3], 100.0 * vl.line_patch_average(
              state_curves["VV"], 2.0, 1.0, 5))
          and pstate["extremes"]["N"]["max_s"] == 2.0)
    no_sec = vl.moving_load_state_response(state_curves, state_case)
    check("无截面参数仅出内力且应力显式 unavailable；无状态组不造零值",
          no_sec["stress"]["status"] == "unavailable"
          and raises(lambda: vl.moving_load_effect_states(
              {"name": "STATE", "state_scan": no_sec}, stress=True), ValueError)
          and vl.moving_load_state_response(
              {"MV": state_curves["MV"]}, state_case) is None)
    bad_grid = dict(state_curves)
    bad_grid["NV"] = _mc("NV", 2, 2, "N", [0.0, 10.0, 20.0, 10.0, 0.0],
                         s_vals=[0.0, 1.0, 2.1, 3.0, 4.0])
    dup_curves = {**state_curves, "MV2": _mc(
        "MV2", 2, 2, "M", [0.0, -1.0, -2.0, -1.0, 0.0])}
    check("完整状态拒绝不一致里程网格与重复分量",
          raises(lambda: vl.force_state_group(bad_grid, "MV"), ValueError)
          and raises(lambda: vl.force_state_group(dup_curves, "MV"), ValueError))
    state_case_result = {
        **vl.moving_load_response(state_curves["MV"], state_case),
        "state_scan": state,
    }
    st_tabs = vl.moving_load_tables({"status": "ok", "cases": [state_case_result]})
    check("完整状态摘要表含 3 内力和 3 应力分量行且自检通过",
          "vehicle_state_envelope_table" in st_tabs
          and len(st_tabs["vehicle_state_envelope_table"]["rows"]) == 6
          and vl.validate_moving_load(
              {"status": "ok", "cases": [state_case_result]}) == [])

    # ---- 内核影响线真文件解析 ------------------------------------------
    baseline = (FEM / "tests" / "regression" / "baselines"
                / "verify_influence_influence_lane1.txt")
    if baseline.is_file():
        parsed = vl.parse_influence_file(baseline)
        label = next(iter(parsed))
        c = parsed[label]
        check("内核影响线文件解析",
              bool(c["s"]) and len(c["s"]) == len(c["eta"])
              and c["max"] is not None,
              f"label={label}, n={len(c['s'])}")
        rc = vl.moving_load_response(
            c, vl.MovingLoadCase2D(name="base", label=label, step_m=0.5,
                                   axles=[vl.Axle2D(load=100.0)]))
        check("真影响线上扫描有峰值", rc["max_N"] > 0.0,
              f"{rc['max_N']:.6g}")
    else:
        check("内核影响线基线缺席（跳过）", True, str(baseline))

    # ---- 零污染与 skipped -----------------------------------------------
    spec = nl02_spec()
    spec.moving_load_cases.append(vl.MovingLoadCase2D(
        name="T", label="E1_M1", axles=[vl.Axle2D(load=100.0)]))
    plain = nl02_spec()
    check("车队工况不进 .dat", plain.to_dat() == spec.to_dat())

    res = Solve2DResult(dat_path="out/no_such_influence/model.dat")
    vl.apply_vehicle_cases(spec, res, ROOT / "out" / "no_such_influence")
    check("影响线缺失显式 skipped",
          res.moving_load.get("status") == "skipped"
          and any("车辆列阵工况已声明" in d for d in res.diagnostics))
    check("skipped 有自检提示", bool(vl.validate_moving_load(res.moving_load)))

    # 用合成影响线模拟一次"内核已写出"的结果
    outdir = ROOT / "out" / "vehicle_load_guard"
    outdir.mkdir(parents=True, exist_ok=True)
    (outdir / "synthetic_influence_lane1.txt").write_text(
        "# 影响线（测试）\n# FORCE id=E1_M1 node=1 dof=2\n"
        "# max=2 @s=2 min=0 @s=0\ns\teta\n"
        + "\n".join(f"{s}\t{eta}" for s, eta in zip(curve["s"], curve["eta"]))
        + "\n", encoding="utf-8")
    res2 = Solve2DResult(dat_path=str(outdir / "synthetic.dat"))
    vl.apply_vehicle_cases(spec, res2, outdir)
    cases = res2.moving_load.get("cases") or []
    check("合成影响线扫描闭环",
          res2.moving_load.get("status") == "ok" and len(cases) == 1
          and abs(cases[0]["max_N"] - 200.0) < 1e-12)
    check("自检无问题", vl.validate_moving_load(res2.moving_load) == [])
    tabs = vl.moving_load_tables(res2.moving_load)
    check("包络表与 Tracer 表齐全",
          {"vehicle_envelope_table", "vehicle_tracer_table"} <= set(tabs))
    check("单曲线旧结果不增加完整状态表",
          "vehicle_state_envelope_table" not in tabs)
    check("结果层同源表",
          "vehicle_envelope_table" in res2.moving_load_tables())

    import report_2d
    from report_2d import build_2d_document

    # ---- 完整状态文件 → apply_vehicle_cases → 报告/工作台 ---------------
    spec_state = nl02_spec()
    elem_id = int(spec_state.elements[0].id)
    state_file = outdir / "state_model_influence_lane1.txt"
    blocks = []
    for lab, elem, comp, eta in (
        ("1", elem_id, "M", [0.0, -2.0, -4.0, -2.0, 0.0]),
        ("2", elem_id, "N", [0.0, 10.0, 20.0, 10.0, 0.0]),
        ("3", elem_id, "V", [0.0, 0.5, 1.0, 0.5, 0.0]),
    ):
        blocks.append(
            f"# FORCE id={lab} elem={elem} comp={comp} end=2\n"
            f"# max={max(eta)} @s=2 min={min(eta)} @s=0\ns\teta\n"
            + "\n".join(f"{s}\t{v}" for s, v in zip(curve["s"], eta)))
    state_file.write_text("\n\n".join(blocks) + "\n", encoding="utf-8")
    spec_state.moving_load_cases = [vl.MovingLoadCase2D(
        name="FULL", label="1", step_m=0.5,
        axles=[vl.Axle2D(load=100.0)])]
    res_state = Solve2DResult(dat_path=str(outdir / "state_model.dat"))
    vl.apply_vehicle_cases(spec_state, res_state, outdir)
    full = res_state.moving_load["cases"][0]
    check("同文件完整三曲线自动产出 state_scan 与截面应力",
          full.get("state_scan", {}).get("status") == "ok"
          and full["state_scan"]["stress"]["status"] == "ok"
          and full["state_scan"]["section_ref"]["elem"] == elem_id
          and close(next(r for r in full["state_scan"]["tracer"]
                        if abs(r[0] - 2.0) < 1e-12)[1], 2000.0)
          and vl.validate_moving_load(res_state.moving_load) == [])
    full_tabs = vl.moving_load_tables(res_state.moving_load)
    check("结果表新增完整状态并发包络且原两表保持",
          {"vehicle_envelope_table", "vehicle_tracer_table",
           "vehicle_state_envelope_table",
           "vehicle_static_load_summary_table",
           "vehicle_static_load_table"} <= set(full_tabs))
    import workbench_config as wc
    adv = wc.collect_advanced_tables(res_state, spec_state, is_3d=False)
    check("完整状态表进入工作台车辆列阵专业结果分组",
          adv.get("vehicle_state_envelope_table")
          == full_tabs["vehicle_state_envelope_table"]
          and "vehicle_state_envelope_table"
          in wc.group_tables(adv).get("车辆列阵", []))
    rep_state = build_2d_document(res_state, spec_state)
    check("2D 报告挂出完整状态并发包络表",
          rep_state.tables.get("vehicle_state_envelope_table")
          == full_tabs["vehicle_state_envelope_table"]
          and any(b.get("type") == "table"
                  and b.get("key") == "vehicle_state_envelope_table"
                  for b in rep_state.blocks))
    with tempfile.TemporaryDirectory(prefix="bs_vehstate_") as td:
        paths_s = report_2d.write_2d_all(
            rep_state, Path(td), stem="state", pdf=False)
        tbl_i = next(i for i, b in enumerate(rep_state.blocks)
                     if b.get("type") == "table"
                     and b.get("key") == "vehicle_state_envelope_table")
        fig_i = next(i for i, b in enumerate(rep_state.blocks)
                     if b.get("type") == "figure"
                     and b.get("key") == "vehicle_tracer")
        html_s = paths_s["html"].read_text(encoding="utf-8")
        check("完整状态表位于 Tracer 图前并进入 HTML/CSV",
              tbl_i < fig_i
              and "2D 车辆列阵完整状态并发包络" in html_s
              and "未把不同位置边际极值拼成角点" in html_s)

    # ---- 每工况 lane 读取对应内核影响线 --------------------------------
    check("车道号 lane 默认 1，非法 0/布尔值拒绝，结果写回 lane",
          r1.get("lane") == 1 and "车道 1" in r1["note"]
          and raises(lambda: vl.MovingLoadCase2D(
              name="bad", label="1", lane=0,
              axles=[vl.Axle2D(load=1.0)]), ValidationError)
          and raises(lambda: vl.MovingLoadCase2D(
              name="bad", label="1", lane=True,
              axles=[vl.Axle2D(load=1.0)]), ValidationError))

    def _curve_file(path: Path, curves: dict[str, dict]) -> None:
        blocks: list[str] = []
        for lab, cc in curves.items():
            mm_ = cc["meta"]
            eta = cc["eta"]
            blocks.append(
                f"# FORCE id={lab} elem={mm_['elem']} comp={mm_['comp']} end={mm_['end']}\n"
                f"# max={max(eta)} @s=2 min={min(eta)} @s=0\ns\teta\n"
                + "\n".join(f"{s}\t{v}" for s, v in zip(cc["s"], eta)))
        path.write_text("\n\n".join(blocks) + "\n", encoding="utf-8")

    lane1_curves = {"1": _mc("1", elem_id, 2, "M", [0.0, 1.0, 2.0, 1.0, 0.0])}
    lane2_curves = {
        "1": _mc("1", elem_id, 2, "M", [0.0, 2.0, 4.0, 2.0, 0.0]),
        "2": _mc("2", elem_id, 2, "N", [0.0, 10.0, 20.0, 10.0, 0.0]),
        "3": _mc("3", elem_id, 2, "V", [0.0, 0.5, 1.0, 0.5, 0.0]),
    }
    _curve_file(outdir / "lanes_model_influence_lane1.txt", lane1_curves)
    _curve_file(outdir / "lanes_model_influence_lane2.txt", lane2_curves)
    spec_lanes = nl02_spec()
    if spec_lanes.lanes:
        spec_lanes.lanes.append(spec_lanes.lanes[0].model_copy(deep=True))
    spec_lanes.moving_load_cases = [
        vl.MovingLoadCase2D(
            name="L1", label="1", lane=1, step_m=0.5,
            axles=[vl.Axle2D(load=100.0)]),
        vl.MovingLoadCase2D(
            name="L2", label="1", lane=2, step_m=0.5,
            axles=[vl.Axle2D(load=100.0)]),
    ]
    res_lanes = Solve2DResult(dat_path=str(outdir / "lanes_model.dat"))
    vl.apply_vehicle_cases(spec_lanes, res_lanes, outdir)
    lm = res_lanes.moving_load or {}
    lcases = lm.get("cases") or []
    check("多车道按工况 lane 读取 lane1/lane2，峰值与来源各自对应",
          lm.get("status") == "ok" and lm.get("lanes") == [1, 2]
          and [c.get("lane") for c in lcases] == [1, 2]
          and close(lcases[0]["max_N"], 200.0)
          and close(lcases[1]["max_N"], 400.0)
          and "车道 1" in lcases[0]["note"]
          and "车道 2" in lcases[1]["note"]
          and Path(lm["sources"]["1"]).name.endswith("lane1.txt")
          and Path(lm["sources"]["2"]).name.endswith("lane2.txt")
          and vl.validate_moving_load(lm) == [])
    check("完整状态只在 lane2 三曲线组生效且摘要表标车道",
          "state_scan" not in lcases[0]
          and lcases[1].get("state_scan", {}).get("lane") == 2
          and close(lcases[1]["state_scan"]["extremes"]["My"]["max"], 400.0)
          and close(lcases[1]["state_scan"]["extremes"]["N"]["max"], 2000.0)
          and lcases[1]["state_scan"]["stress"]["status"] == "ok")
    ltabs = vl.moving_load_tables(lm)
    st_rows = (ltabs.get("vehicle_state_envelope_table") or {}).get("rows") or []
    check("多车道完整状态摘要表含车道列且 5 行均属 lane2",
          len(st_rows) == 5 and all(row[1] == "2" for row in st_rows)
          and "车道" in ltabs["vehicle_state_envelope_table"]["headers"])
    spec_miss1 = nl02_spec()
    spec_miss1.moving_load_cases = [vl.MovingLoadCase2D(
        name="M3", label="1", lane=3, axles=[vl.Axle2D(load=100.0)])]
    res_m1 = Solve2DResult(dat_path=str(outdir / "lanes_model.dat"))
    vl.apply_vehicle_cases(spec_miss1, res_m1, outdir)
    spec_miss2 = nl02_spec()
    spec_miss2.moving_load_cases = [
        vl.MovingLoadCase2D(name="M1", label="1", lane=1,
                            axles=[vl.Axle2D(load=100.0)]),
        vl.MovingLoadCase2D(name="M4", label="1", lane=4,
                            axles=[vl.Axle2D(load=100.0)]),
    ]
    res_m2 = Solve2DResult(dat_path=str(outdir / "lanes_model.dat"))
    vl.apply_vehicle_cases(spec_miss2, res_m2, outdir)
    check("缺失引用车道文件显式 skipped，多车道不留部分伪结果",
          res_m1.moving_load.get("status") == "skipped"
          and res_m1.moving_load.get("reason") == "no_influence_file"
          and res_m1.moving_load.get("lane") == 3
          and res_m1.moving_load.get("detail", "").endswith("lane3.txt")
          and any("车道 3" in d for d in res_m1.diagnostics)
          and res_m2.moving_load.get("status") == "skipped"
          and res_m2.moving_load.get("reason") == "missing_lane_influence"
          and res_m2.moving_load.get("missing_lanes") == [4]
          and "cases" not in res_m2.moving_load
          and any("lane 4" in d for d in res_m2.diagnostics))

    # ---- 2D 多车道车辆分组：独立纵向叠加 / 同步并排 --------------------
    gl1 = {
        "1": _mc("1", elem_id, 2, "M", [0.0, 1.0, 2.0, 1.0, 0.0]),
        "2": _mc("2", elem_id, 2, "N", [0.0, 10.0, 20.0, 10.0, 0.0]),
        "3": _mc("3", elem_id, 2, "V", [0.0, 0.5, 1.0, 0.5, 0.0]),
    }
    gl2 = {
        "1": _mc("1", elem_id, 2, "M", [0.0, 2.0, 4.0, 2.0, 0.0]),
        "2": _mc("2", elem_id, 2, "N", [0.0, 20.0, 40.0, 20.0, 0.0]),
        "3": _mc("3", elem_id, 2, "V", [0.0, 1.0, 2.0, 1.0, 0.0]),
    }
    _curve_file(outdir / "group_model_influence_lane1.txt", gl1)
    _curve_file(outdir / "group_model_influence_lane2.txt", gl2)
    gc1 = vl.MovingLoadCase2D(
        name="G1", label="1", lane=1, step_m=0.5,
        axles=[vl.Axle2D(load=100.0)])
    gc2 = vl.MovingLoadCase2D(
        name="G2", label="1", lane=2, step_m=0.5,
        axles=[vl.Axle2D(load=100.0)])
    check("多车道分组模型拒绝重复车道/标签不一致/同步方向不一致",
          raises(lambda: vl.MovingLoadLaneGroup2D(
              name="BAD", label="1", mode="independent",
              lanes=[gc1, gc2.model_copy(update={"lane": 1})]), ValidationError)
          and raises(lambda: vl.MovingLoadLaneGroup2D(
              name="BAD", label="1", mode="independent",
              lanes=[gc1, gc2.model_copy(update={"label": "2"})]), ValidationError)
          and raises(lambda: vl.MovingLoadLaneGroup2D(
              name="BAD", label="1", mode="synchronous",
              lanes=[gc1, gc2.model_copy(update={"direction": "BACKWARD"})]),
              ValidationError))
    spec_g = nl02_spec()
    if spec_g.lanes:
        spec_g.lanes.append(spec_g.lanes[0].model_copy(deep=True))
    grp_sync = vl.MovingLoadLaneGroup2D(
        name="SYNC", label="1", mode="synchronous", lanes=[gc1, gc2])
    spec_g.moving_load_cases = []
    spec_g.moving_load_groups = [grp_sync]
    res_g = Solve2DResult(dat_path=str(outdir / "group_model.dat"))
    vl.apply_vehicle_cases(spec_g, res_g, outdir)
    gsync = (res_g.moving_load.get("groups") or [{}])[0]
    grow2 = next((r for r in (gsync.get("tracer") or []) if close(r[0], 2.0)), [])
    strow2 = next((r for r in (gsync.get("state_scan", {}).get("tracer") or [])
                   if close(r[0], 2.0)), [])
    check("同步多车道组共用同 s，标量/完整状态均为各车道相加",
          gsync.get("mode") == "synchronous_convoy"
          and gsync.get("simultaneous_positions") is True
          and gsync.get("n_lanes") == 2 and close(gsync["max_N"], 600.0)
          and close(gsync["s_max"], 2.0) and close(grow2[2], 600.0)
          and gsync.get("state_scan", {}).get("status") == "ok"
          and strow2[1:] == [6000.0, 600.0, 300.0]
          and gsync["state_scan"]["stress"]["status"] == "ok"
          and len(gsync["state_scan"]["stress"]["tracer"]) == 9,
          f"max={gsync.get('max_N')} state={strow2}")
    grp_ind = vl.MovingLoadLaneGroup2D(
        name="IND", label="1", mode="independent", lanes=[gc1, gc2])
    spec_ind = nl02_spec()
    if spec_ind.lanes:
        spec_ind.lanes.append(spec_ind.lanes[0].model_copy(deep=True))
    spec_ind.moving_load_cases = []
    spec_ind.moving_load_groups = [grp_ind]
    res_ind = Solve2DResult(dat_path=str(outdir / "group_model.dat"))
    vl.apply_vehicle_cases(spec_ind, res_ind, outdir)
    gind = (res_ind.moving_load.get("groups") or [{}])[0]
    check("独立纵向多车道组逐车道取 s 极值后求和，不造并发状态",
          gind.get("mode") == "independent_longitudinal_lanes"
          and gind.get("simultaneous_positions") is False
          and close(gind["max_N"], 600.0) and close(gind["min_N"], 0.0)
          and [l["s_max"] for l in gind["lanes"]] == [2.0, 2.0]
          and "state_scan" not in gind
          and vl.validate_moving_load(res_ind.moving_load) == [])
    gtabs = vl.moving_load_tables(res_g.moving_load)
    grows = (gtabs.get("vehicle_group_envelope_table") or {}).get("rows") or []
    gst_rows = (gtabs.get("vehicle_state_envelope_table") or {}).get("rows") or []
    gtr_rows = (gtabs.get("vehicle_group_tracer_table") or {}).get("rows") or []
    adv_g = wc.collect_advanced_tables(res_g, spec_g, is_3d=False)
    rep_g = build_2d_document(res_g, spec_g)
    check("同步多车道组进入分组包络表与完整状态表（车道列 1+2）",
          "vehicle_envelope_table" not in gtabs
          and "vehicle_tracer_table" not in gtabs
          and len(grows) == 3 and grows[0][1] == "合计"
          and grows[0][2] == "同步并排" and grows[0][3] == 2
          and len(gtr_rows) == 27
          and sum(1 for r in gtr_rows if r[1] == "合计") == 9
          and len(gst_rows) >= 3 and all(r[0] == "SYNC" and r[1] == "1+2"
                                         for r in gst_rows)
          and adv_g.get("vehicle_group_tracer_table")
          == gtabs["vehicle_group_tracer_table"]
          and "vehicle_group_tracer_table"
          in wc.group_tables(adv_g).get("车辆列阵", [])
          and rep_g.tables.get("vehicle_group_envelope_table")
          == gtabs["vehicle_group_envelope_table"]
          and any(b.get("type") == "table"
                  and b.get("key") == "vehicle_group_envelope_table"
                  for b in rep_g.blocks)
          and vl.validate_moving_load(res_g.moving_load) == [])
    with tempfile.TemporaryDirectory(prefix="bs_grp_sync_") as td:
        paths_g = report_2d.write_2d_all(
            rep_g, Path(td), stem="grp", pdf=False)
        gfig = [k for k in rep_g.figures
                if k.startswith(report_2d.VEHICLE_GROUP_TRACER_FIGURE_PREFIX)]
        html_g = paths_g["html"].read_text(encoding="utf-8")
        tbl_gi = rep_g.blocks.index(
            {"type": "table", "key": "vehicle_group_tracer_table"})
        fig_gi = rep_g.blocks.index(
            {"type": "figure", "key": "vehicle_group_tracer"})
        check("同步分组生成同源合计+逐车道 Tracer 图并进入 HTML",
              gfig == ["vehicle_group_tracer"]
              and Path(rep_g.figures[gfig[0]].path).stat().st_size > 1000
              and "多车道车辆分组 Tracer（SYNC · 同步并排）"
              in rep_g.figures[gfig[0]].caption
              and "同一车头 s" in rep_g.figures[gfig[0]].note
              and tbl_gi < fig_gi
              and "多车道车辆分组 Tracer（SYNC · 同步并排）" in html_g
              and "vehicle_group_tracer_table" in str(
                  [b.get("key") for b in rep_g.blocks]))
    # 一条车道只有 M 曲线、另一条有完整三曲线 -> 组仍可标量叠加，但不造并发状态。
    spec_inc = nl02_spec()
    if spec_inc.lanes:
        spec_inc.lanes.append(spec_inc.lanes[0].model_copy(deep=True))
    inc_l1 = vl.MovingLoadCase2D(
        name="G1", label="1", lane=1, step_m=0.5,
        axles=[vl.Axle2D(load=100.0)])
    inc_l2 = vl.MovingLoadCase2D(
        name="G2", label="1", lane=2, step_m=0.5,
        axles=[vl.Axle2D(load=100.0)])
    spec_inc.moving_load_cases = []
    spec_inc.moving_load_groups = [vl.MovingLoadLaneGroup2D(
        name="SYNC_INC", label="1", mode="synchronous",
        lanes=[inc_l1, inc_l2])]
    res_inc = Solve2DResult(dat_path=str(outdir / "lanes_model.dat"))
    vl.apply_vehicle_cases(spec_inc, res_inc, outdir)
    ginc = (res_inc.moving_load.get("groups") or [{}])[0]
    check("同步组缺一车道完整三曲线时只出标量，不造并发状态",
          close(ginc.get("max_N"), 600.0) and "state_scan" not in ginc
          and vl.validate_moving_load(res_inc.moving_load) == [])
    gtabs_ind = vl.moving_load_tables(res_ind.moving_load)
    gtr_ind = (gtabs_ind.get("vehicle_group_tracer_table") or {}).get("rows") or []
    rep_ind = build_2d_document(res_ind, spec_ind)
    with tempfile.TemporaryDirectory(prefix="bs_grp_ind_") as td:
        paths_ind = report_2d.write_2d_all(
            rep_ind, Path(td), stem="grp_ind", pdf=False)
        html_ind = paths_ind["html"].read_text(encoding="utf-8")
        ifig = rep_ind.figures.get("vehicle_group_tracer")
        check("独立纵向分组只画逐车道曲线并叠加独立包络，不伪造合计",
              len(gtr_ind) == 18
              and all(r[1] != "合计" for r in gtr_ind)
              and ifig is not None and Path(ifig.path).is_file()
              and "独立纵向叠加" in ifig.caption
              and "不伪造同一 s 的合计曲线" in ifig.note
              and "多车道车辆分组 Tracer（IND · 独立纵向叠加）" in html_ind)

    # ---- 2D 控制位置 → 等效静力节点荷载 --------------------------------
    from types import SimpleNamespace
    from bridge_spec import Lane2D, NodeDef

    tiny_nodes = [NodeDef(id=i + 1, x=float(i), y=0.0) for i in range(5)]
    tiny = SimpleNamespace(
        nodes=tiny_nodes,
        lanes=[Lane2D(nodes=[1, 2, 3, 4, 5]),
               Lane2D(nodes=[1, 2, 3, 4, 5])],
        moving_load_cases=[], moving_load_groups=[])
    sc = vl.MovingLoadCase2D(
        name="S", label="1", lane=1, step_m=0.5,
        axles=[vl.Axle2D(load=100.0)])
    sn = vl.moving_load_nodal_loads(tiny, sc, head_s=1.5)
    sn_weighted = sum(f * vl.eta_at(curve, float(n - 1))
                      for n, _d, f in sn["loads"])
    check("2D 单轴中点线性分配：相邻节点各 50 N 且影响线响应同值",
          sn["status"] == "ok" and sn["dof"] == 2
          and sn["loads"] == [[2, 2, 50.0], [3, 2, 50.0]]
          and close(sn["assigned_load_N"], 100.0)
          and close(sn_weighted, 100.0 * vl.eta_at(curve, 1.5)))
    sc_patch = vl.MovingLoadCase2D(
        name="SP", label="1", lane=1, step_m=0.5,
        contact_length_m=1.0, contact_order=5,
        axles=[vl.Axle2D(load=100.0)])
    spn = vl.moving_load_nodal_loads(tiny, sc_patch, head_s=2.0)
    sp_weighted = sum(f * vl.eta_at(curve, float(n - 1))
                      for n, _d, f in spn["loads"])
    check("2D 接触长度高斯点逐点分配：加权响应=line_patch_average",
          spn.get("contact_patch", {}).get("samples_per_axle") == 5
          and close(spn["assigned_load_N"], 100.0)
          and close(sp_weighted, 100.0 * vl.line_patch_average(
              curve, 2.0, 1.0, 5), 1e-10))
    sc_back = vl.MovingLoadCase2D(
        name="SB", label="1", lane=1, step_m=0.5, direction="BACKWARD",
        axles=[vl.Axle2D(load=60.0), vl.Axle2D(load=40.0, offset=3.0)])
    sbn = vl.moving_load_nodal_loads(tiny, sc_back, head_s=1.0)
    outn = vl.moving_load_nodal_loads(tiny, sc, head_s=-5.0)
    check("2D 反向多轴分配、面外荷载与非法车道/DOF 拒绝",
          sbn["loads"] == [[2, 2, 60.0], [5, 2, 40.0]]
          and close(sbn["outside_load_N"], 0.0)
          and outn["loads"] == [] and close(outn["outside_load_N"], 100.0)
          and raises(lambda: vl.moving_load_nodal_loads(
              tiny, sc.model_copy(update={"lane": 3}), head_s=1.0), ValueError)
          and raises(lambda: vl.moving_load_nodal_loads(
              tiny, sc, head_s=1.0, dof=4), ValueError))
    _curve_file(outdir / "tiny_model_influence_lane1.txt", gl1)
    _curve_file(outdir / "tiny_model_influence_lane2.txt", gl2)
    tiny_sc = vl.MovingLoadCase2D(
        name="TS", label="1", lane=1, step_m=0.5,
        axles=[vl.Axle2D(load=100.0)])
    tiny.moving_load_cases = [tiny_sc]
    res_t = Solve2DResult(dat_path=str(outdir / "tiny_model.dat"))
    vl.apply_vehicle_cases(tiny, res_t, outdir)
    ts = res_t.moving_load["cases"][0]
    ts_esl = ts.get("equivalent_static_loads") or {}
    ts_max = ts_esl.get("max") or {}
    ts_val = sum(f * vl.eta_at(gl1["1"], float(n - 1))
                 for n, _d, f in ts_max.get("loads") or [])
    ttabs = vl.moving_load_tables(res_t.moving_load)
    rep_t = build_2d_document(res_t, tiny)
    check("2D 扫描自动生成静力节点荷载、摘要/明细表并进入报告且自检通过",
          ts_max.get("status") == "ok" and close(ts_val, ts["max_N"])
          and {"vehicle_static_load_summary_table",
               "vehicle_static_load_table"} <= set(ttabs)
          and len(ttabs["vehicle_static_load_summary_table"]["rows"]) == 2
          and len(ttabs["vehicle_static_load_table"]["rows"]) >= 2
          and "vehicle_static_load_summary_table" in rep_t.tables
          and any(b.get("type") == "table"
                  and b.get("key") == "vehicle_static_load_summary_table"
                  for b in rep_t.blocks)
          and vl.validate_moving_load(res_t.moving_load) == [])
    tiny.moving_load_cases = []
    tiny.moving_load_groups = [vl.MovingLoadLaneGroup2D(
        name="TINY_SYNC", label="1", mode="synchronous", lanes=[gc1, gc2])]
    res_ts = Solve2DResult(dat_path=str(outdir / "tiny_model.dat"))
    vl.apply_vehicle_cases(tiny, res_ts, outdir)
    tgs = (res_ts.moving_load.get("groups") or [{}])[0]
    tg_static = (tgs.get("equivalent_static_loads") or {}).get("max") or {}
    tiny.moving_load_groups = [vl.MovingLoadLaneGroup2D(
        name="TINY_IND", label="1", mode="independent", lanes=[gc1, gc2])]
    res_ti = Solve2DResult(dat_path=str(outdir / "tiny_model.dat"))
    vl.apply_vehicle_cases(tiny, res_ti, outdir)
    tgi = (res_ti.moving_load.get("groups") or [{}])[0]
    check("同步分组生成合并静力节点荷载，独立分组不造单一静力轮位",
          tg_static.get("status") == "ok"
          and tg_static.get("lane_group") == "1+2"
          and close(tg_static["total_wheel_load_N"], 200.0)
          and close(tg_static["assigned_load_N"], 200.0)
          and close(sum(f for _n, _d, f in tg_static["loads"]), 200.0)
          and "equivalent_static_loads" not in tgi
          and vl.validate_moving_load(res_ts.moving_load) == []
          and vl.validate_moving_load(res_ti.moving_load) == [])

    rep = build_2d_document(res2, spec)
    h1 = [b.get("text") for b in rep.blocks if b.get("type") == "h1"]
    check("报告动力章 opt-in 出现", "车辆列阵与移动荷载 Tracer" in h1)
    check("默认报告无该章",
          "车辆列阵与移动荷载 Tracer" not in [
              b.get("text") for b in build_2d_document(Solve2DResult(), plain).blocks
              if b.get("type") == "h1"])
    check("口径说明含边界",
          "Midas 移动荷载端点未验证" in vl.SCOPE_NOTE
          and "横向影响面" in vl.SCOPE_NOTE)

    # ---- 多工况 Tracer 曲线同源进入 HTML / DOCX 四出口 ------------------
    spec_multi = nl02_spec()
    spec_multi.moving_load_cases = [
        vl.MovingLoadCase2D(
            name="T1", label="E1_M1", step_m=0.5, speed_mps=10.0,
            direction="FORWARD", axles=[vl.Axle2D(load=100.0)]),
        vl.MovingLoadCase2D(
            name="T2", label="E1_M1", step_m=0.5, speed_mps=0.0,
            direction="BACKWARD", contact_length_m=1.0, contact_order=5,
            axles=[vl.Axle2D(load=100.0, offset=0.5)]),
    ]
    res_multi = Solve2DResult(dat_path=str(outdir / "synthetic.dat"))
    vl.apply_vehicle_cases(spec_multi, res_multi, outdir)
    rep_multi = build_2d_document(res_multi, spec_multi)
    check("build_2d_document 仍不写图/不改报告表",
          rep_multi.figures == {}
          and rep_multi.tables["vehicle_envelope_table"]["rows"][0][0] == "T1"
          and rep_multi.tables["vehicle_envelope_table"]["rows"][1][0] == "T2")
    with tempfile.TemporaryDirectory(prefix="bs_veh2d_") as td:
        paths = report_2d.write_2d_all(
            rep_multi, Path(td), stem="veh", pdf=False)
        fkeys = [k for k in rep_multi.figures
                 if k.startswith(report_2d.VEHICLE_TRACER_FIGURE_PREFIX)]
        fig_blocks = [b["key"] for b in rep_multi.blocks
                      if b.get("type") == "figure"]
        check("两条工况生成两张同号 Tracer PNG",
              fkeys == ["vehicle_tracer", "vehicle_tracer_2"]
              and all(Path(rep_multi.figures[k].path).is_file()
                      and Path(rep_multi.figures[k].path).stat().st_size > 1000
                      for k in fkeys))
        check("图块紧跟 Tracer 表且顺序为表→图",
              fig_blocks == ["vehicle_tracer", "vehicle_tracer_2"]
              and rep_multi.blocks.index(
                  {"type": "table", "key": "vehicle_tracer_table"})
              < rep_multi.blocks.index(
                  {"type": "figure", "key": "vehicle_tracer"}))
        note2 = rep_multi.figures["vehicle_tracer_2"].note
        check("图注保留接触长度/离散步长/不自动判定边界",
              "轴载接触长度 1 m" in note2 and "5 点 Gauss-Legendre" in note2
              and "离散扫描位置" in note2 and "不构成承载力/裂缝合格判定" in note2)
        html = paths["html"].read_text(encoding="utf-8")
        check("HTML 嵌入两张 Tracer 图与图注",
              html.count("<figure>") >= 2
              and "移动荷载 Tracer（E1_M1 · T1）" in html
              and "移动荷载 Tracer（E1_M1 · T2）" in html
              and "速度 10 m/s" in html)
        with zipfile.ZipFile(paths["docx"]) as z:
            media = [n for n in z.namelist() if n.startswith("word/media/")]
        with zipfile.ZipFile(paths["zip"]) as z:
            csv_names = set(z.namelist())
        check("DOCX 含两张图、CSV ZIP 保留两张原表",
              len(media) >= 2
              and any(n.endswith("vehicle_envelope_table.csv")
                      for n in csv_names)
              and any(n.endswith("vehicle_tracer_table.csv")
                      for n in csv_names))
        n_blocks = len(rep_multi.blocks)
        report_2d.write_2d_all(rep_multi, Path(td), stem="veh2", pdf=False)
        check("重复写四出口不重复挂图块/图键",
              len(rep_multi.blocks) == n_blocks
              and len([k for k in rep_multi.figures if k.startswith("vehicle_tracer")]) == 2)

    # ---- 可选真跑：内核影响线 exe 在场时 -------------------------------
    from solve_2d import _find_exe, _run, static_solver_available
    exe = _find_exe("example_influence.exe")
    if exe is not None and static_solver_available():
        # 归档 NL02 只想车道、未声明 *INFLUENCE，内核不会写影响线文件；
        # 真跑时在临时 .dat 末尾追加一条 opt-in 影响线请求，不碰归档。
        realdir = outdir / "real"
        realdir.mkdir(parents=True, exist_ok=True)
        dat_text = (plain.to_dat()
                    + "\n*INFLUENCE\n1 FORCE 1 M 2\n2 FORCE 1 N 2\n3 FORCE 1 V 2\n")
        (realdir / "vehicle_real.dat").write_text(dat_text, encoding="utf-8")
        _run(exe, "vehicle_real.dat", realdir, 180)
        infl = realdir / "vehicle_real_influence_lane1.txt"
        check("内核真写出影响线文件", infl.is_file(), str(infl))
        if infl.is_file():
            real_spec = nl02_spec()
            real_spec.moving_load_cases.append(vl.MovingLoadCase2D(
                name="REAL", label="1", step_m=1.0,
                axles=[vl.Axle2D(load=100.0e3, offset=0.0),
                       vl.Axle2D(load=100.0e3, offset=2.0)]))
            stub = Solve2DResult(dat_path=str(realdir / "vehicle_real.dat"))
            vl.apply_vehicle_cases(real_spec, stub, realdir)
            st = stub.moving_load.get("status")
            check("真跑车队同链", st == "ok",
                  f"status={st}, detail={stub.moving_load.get('detail', '')}")
            if st == "ok":
                rc = stub.moving_load["cases"][0]
                check("真跑峰值有限且为正",
                      math.isfinite(rc["max_N"]) and rc["max_N"] > 0.0,
                      f"{rc['max_N']:.6g}")
                check("真跑同文件三条影响线自动形成完整状态与截面应力",
                      rc.get("state_scan", {}).get("status") == "ok"
                      and rc["state_scan"].get("group", {}).get("elem") == 1
                      and rc["state_scan"].get("stress", {}).get("status")
                      == "ok"
                      and len(rc["state_scan"]["tracer"])
                      == len(rc["tracer"]))
                real_curve = vl.parse_influence_file(infl)["1"]
                node_pos = {int(n.id): (float(n.x), float(n.y))
                            for n in real_spec.nodes}
                mile: dict[int, float] = {}
                acc_m = 0.0
                lane_nodes = list(real_spec.lanes[0].nodes)
                for j, nid in enumerate(lane_nodes):
                    if j:
                        xa, ya = node_pos[lane_nodes[j - 1]]
                        xb, yb = node_pos[nid]
                        acc_m += math.hypot(xb - xa, yb - ya)
                    mile[int(nid)] = acc_m
                esl = (rc.get("equivalent_static_loads") or {}).get("max") or {}
                w_resp = sum(float(f) * vl.eta_at(real_curve, mile[int(n)])
                             for n, _d, f in (esl.get("loads") or [])
                             if int(n) in mile)
                check("真跑控制位置二维节点荷载加权响应=扫描峰值",
                      esl.get("status") == "ok"
                      and esl.get("nodes_loaded", 0) > 0
                      and close(w_resp, rc["max_N"], 1e-9))
            lane_spec = nl02_spec()
            if lane_spec.lanes:
                lane_spec.lanes.append(lane_spec.lanes[0].model_copy(deep=True))
            (realdir / "vehicle_lanes.dat").write_text(
                lane_spec.to_dat() + "\n*INFLUENCE\n1 FORCE 1 M 2\n",
                encoding="utf-8")
            _run(exe, "vehicle_lanes.dat", realdir, 180)
            l1p = realdir / "vehicle_lanes_influence_lane1.txt"
            l2p = realdir / "vehicle_lanes_influence_lane2.txt"
            check("真跑两车道分别写出 lane1/lane2 影响线",
                  l1p.is_file() and l2p.is_file(),
                  f"{l1p.is_file()}/{l2p.is_file()}")
            if l1p.is_file() and l2p.is_file():
                lane_spec.moving_load_cases = [
                    vl.MovingLoadCase2D(
                        name="RL1", label="1", lane=1, step_m=1.0,
                        axles=[vl.Axle2D(load=100.0e3)]),
                    vl.MovingLoadCase2D(
                        name="RL2", label="1", lane=2, step_m=1.0,
                        axles=[vl.Axle2D(load=100.0e3)]),
                ]
                lstub = Solve2DResult(dat_path=str(realdir / "vehicle_lanes.dat"))
                vl.apply_vehicle_cases(lane_spec, lstub, realdir)
                lm = lstub.moving_load
                check("真跑两车道按 lane 分别扫描且无补零",
                      lm.get("status") == "ok" and lm.get("lanes") == [1, 2]
                      and [c["lane"] for c in lm["cases"]] == [1, 2]
                      and all(math.isfinite(c["max_N"]) and c["max_N"] > 0.0
                              for c in lm["cases"])
                      and vl.validate_moving_load(lm) == [])
                lane_spec.moving_load_cases = []
                lane_spec.moving_load_groups = [vl.MovingLoadLaneGroup2D(
                    name="RL_SYNC", label="1", mode="synchronous",
                    lanes=[vl.MovingLoadCase2D(
                        name="RL1", label="1", lane=1, step_m=1.0,
                        axles=[vl.Axle2D(load=100.0e3)]),
                        vl.MovingLoadCase2D(
                            name="RL2", label="1", lane=2, step_m=1.0,
                            axles=[vl.Axle2D(load=100.0e3)])])]
                gstub = Solve2DResult(dat_path=str(realdir / "vehicle_lanes.dat"))
                vl.apply_vehicle_cases(lane_spec, gstub, realdir)
                gr = (gstub.moving_load.get("groups") or [{}])[0]
                check("真跑两车道同步分组叠加且缺完整三曲线时不造并发状态",
                      gr.get("mode") == "synchronous_convoy"
                      and gr.get("n_lanes") == 2
                      and close(gr.get("max_N"), 2.0 * lm["cases"][0]["max_N"])
                      and "state_scan" not in gr
                      and vl.validate_moving_load(gstub.moving_load) == [])
    else:
        check("可选真跑（2D 内核缺席，跳过）", True)

    ok = sum(1 for _, passed, _ in CHECKS if passed)
    for name, passed, detail in CHECKS:
        print(f"{'PASS' if passed else 'FAIL'} {name}" + (f"  {detail}" if detail else ""))
    print(f"PASS verify_vehicle_load_2d: {ok}/{len(CHECKS)}")
    return 0 if ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
