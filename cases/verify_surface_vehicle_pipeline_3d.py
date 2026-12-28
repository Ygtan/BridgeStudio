#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""3D 车行道面实际轮位扫描主链守卫：solver_3d → SolveResult → report_3d。"""
from __future__ import annotations

import json
import sys
import tempfile
from types import SimpleNamespace
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from console_utf8 import setup_console  # noqa: E402
setup_console()

import fem_eigen_3d  # noqa: E402
import report_3d as R  # noqa: E402
import solver_3d  # noqa: E402
import surface_load_3d as SL  # noqa: E402
from grillage_3d import build_box_grillage_3d  # noqa: E402
from influence_surface_2d import SurfaceAxle, SurfaceVehicleCase  # noqa: E402
from model_spec_3d import Influence3D, LaneSurface3D  # noqa: E402
from result_3d import SolveResult  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def close(a: float, b: float, rel: float = 1e-9, abs_tol: float = 1e-6) -> bool:
    return abs(float(a) - float(b)) <= max(abs_tol, rel * max(abs(float(a)), abs(float(b))))


def docx_text(path: Path) -> str:
    from docx import Document

    d = Document(str(path))
    parts = [p.text for p in d.paragraphs]
    for t in d.tables:
        for row in t.rows:
            for c in row.cells:
                parts.append(c.text)
    return "\n".join(parts)


def _grid_model():
    m = build_box_grillage_3d(
        spans=(10.0, 10.0, 10.0), B=12.0, n_lines=5, panel=5.0,
        q_deck=0.0, staged=False)
    xline = sorted((n for n in m.nodes if abs(n.y) < 1e-9), key=lambda n: n.x)
    yline = sorted((n for n in m.nodes if abs(n.x) < 1e-9), key=lambda n: n.y)
    x_ids = [n.id for n in xline]
    y_ids = [n.id for n in yline]
    node_xy = {n.id: (float(n.x), float(n.y)) for n in m.nodes}
    return m, xline, yline, x_ids, y_ids, node_xy


def _case_fixed(name: str = "MID_AXLE", y: float = 1.5) -> SurfaceVehicleCase:
    return SurfaceVehicleCase(
        name=name,
        axles=[SurfaceAxle(load_N=100e3, dx_m=0.0, dy_m=-0.9),
               SurfaceAxle(load_N=100e3, dx_m=0.0, dy_m=0.9)],
        step_x_m=1.0, step_y_m=1.0, scan_y=False, y_fixed_m=y,
        direction="FORWARD")


def _case_scan(name: str = "SCAN_Y") -> SurfaceVehicleCase:
    return SurfaceVehicleCase(
        name=name,
        axles=[SurfaceAxle(load_N=50e3, dx_m=0.0, dy_m=0.0)],
        step_x_m=2.0, step_y_m=1.0, scan_y=True,
        y_lo_m=-3.0, y_hi_m=3.0, direction="FORWARD")


def _eta_values(x_ids, y_ids, node_xy, *, scale: float = 1.0, flip: bool = False):
    """合成的单位荷载影响面：沿纵向三角形、横向抛物线，节点编号乱序也能按坐标算。"""
    vals = {}
    for xn in x_ids:
        x = node_xy[xn][0]
        fx = max(0.0, 1.0 - abs(x - 15.0) / 15.0)
        for yn in y_ids:
            y = node_xy[yn][1]
            fy = 1.0 - 0.25 * (y / 6.0) ** 2
            v = scale * fx * fy
            vals[(xn, yn)] = -v if flip else v
    return vals


def _synthetic_result(model, x_ids, y_ids, node_xy, *, n_targets: int = 1):
    targets = []
    for i in range(n_targets):
        vals = _eta_values(x_ids, y_ids, node_xy, scale=1.0 + 0.25 * i,
                           flip=bool(i % 2))
        targets.append({
            "node": x_ids[3 + i] if 3 + i < len(x_ids) else x_ids[3],
            "dof": 3, "label": f"T{i + 1}:3", "status": "ok",
            "values": vals, "table": {}, "csv": "",
        })
    first = targets[0]
    sf = {
        "status": "ok", "source": "synthetic", "values": dict(first["values"]),
        "y_nodes": list(y_ids), "n_targets": len(targets), "n_ok": len(targets),
        "targets": targets, "count": len(first["values"]),
        "rows": [{"x_node": xn, "max": 1.0, "min": 0.0} for xn in x_ids],
        "max": 1.0, "max_x": x_ids[3], "min": 0.0, "min_x": x_ids[0],
        "load": {"code": "", "q": 0.0, "p": 0.0, "dof": 3,
                 "impact": 1.0, "reduction": 1.0, "lanes": 1},
    }
    res = SolveResult(kind="grillage3d", title="合成实际轮位扫描模型")
    res.influence_surface = sf
    return res


def offline_checks() -> None:
    m, xline, yline, x_ids, y_ids, node_xy = _grid_model()
    m.lane_surface = LaneSurface3D(x_nodes=x_ids, y_nodes=y_ids, q=0.0, p=0.0,
                                   dof=3, impact=1.0)

    print("[1] 零污染与默认状态")
    dat0 = m.to_dat()
    m.surface_vehicle_cases = [_case_fixed()]
    dat1 = m.to_dat()
    check("surface_vehicle_cases 只存在 Python 侧，.dat 逐字节不变",
          dat0 == dat1 and "surface_vehicle" not in dat1
          and "MID_AXLE" not in dat1)

    m_none = build_box_grillage_3d(spans=(10.0, 10.0, 10.0), B=12.0, n_lines=5,
                                   panel=5.0, q_deck=0.0, staged=False)
    r_none = SolveResult(kind="grillage3d")
    solver_3d._adapt_surface_vehicle_cases(m_none, r_none)
    check("未给车辆工况：surface_vehicle = not_requested",
          r_none.surface_vehicle.get("status") == "not_requested"
          and not [k for k in r_none.tables(m_none) if k.startswith("surface_vehicle_table")])
    check("默认模型不触发出章判定（修复 not_requested 误出章）",
          not R._surface_requested(r_none, m_none))
    with tempfile.TemporaryDirectory(prefix="bs_no_sv_") as _td0:
        _f0 = R.figures(r_none, m_none, _td0)
        check("未请求模型不生成实际轮位 Tracer 图（零污染）",
              not [k for k in _f0 if "surface_vehicle_tracer" in str(k)])

    print("[2] 车辆工况非法 / 无影响面")
    r_bad = SolveResult(kind="grillage3d")
    m_bad = m.model_copy(deep=True)
    m_bad.surface_vehicle_cases = [{"name": "BAD", "axles": [], "step_x_m": 0.0}]
    solver_3d._adapt_surface_vehicle_cases(m_bad, r_bad)
    check("无可用影响面时显式 unavailable，不抛异常、不补表",
          r_bad.surface_vehicle.get("status") == "unavailable"
          and "影响面" in str(r_bad.surface_vehicle.get("reason") or "")
          and not [k for k in r_bad.tables(m_bad) if k.startswith("surface_vehicle_table")])

    print("[3] 结果适配器：单目标 × 单车辆与手算一致")
    res1 = _synthetic_result(m, x_ids, y_ids, node_xy, n_targets=1)
    m.surface_vehicle_cases = [_case_fixed()]
    solver_3d._adapt_surface_vehicle_cases(m, res1)
    sv1 = res1.surface_vehicle
    got1 = sv1["targets"][0]["results"][0]
    eff1 = got1["effects"]
    manual1 = SL.vehicle_effects(res1.influence_surface["targets"][0]["values"],
                                 x_ids, y_ids, node_xy, _case_fixed())
    check("适配器产出 ok：1 工况 × 1 目标，结构与元数据完整",
          sv1.get("status") == "ok" and sv1.get("n_cases") == 1
          and sv1.get("n_targets") == 1 and sv1.get("n_ok") == 1
          and sv1.get("n_error") == 0 and got1.get("status") == "ok"
          and sv1["cases"][0].get("name") == "MID_AXLE"
          and sv1["cases"][0].get("total_load_N") == 200e3)
    check("扫描极值/位置/Tracer 与 surface_load_3d 手算逐值一致（非网格 y=1.5）",
          close(eff1["max_N"], manual1["max_N"])
          and close(eff1["min_N"], manual1["min_N"])
          and close(eff1["x_max"], manual1["x_max"])
          and close(eff1["y_max"], 1.5)
          and eff1["tracer"] == manual1["tracer"])
    surf1 = SL.surface_from_nodes(
        res1.influence_surface["targets"][0]["values"],
        x_ids, y_ids, node_xy, label="T1:3")

    def _static_response(rec: dict) -> float:
        return sum(float(force) * surf1.eta_at(*node_xy[int(node)])
                   for node, _dof, force in (rec.get("loads") or []))

    es1 = got1.get("equivalent_static_loads") or {}
    s1max, s1min = es1.get("max") or {}, es1.get("min") or {}
    check("控制轮位等效静力节点荷载：加权影响面响应=扫描极值",
          s1max.get("status") == "ok" and s1min.get("status") == "ok"
          and s1max.get("nodes_loaded", 0) > 0
          and close(_static_response(s1max), eff1["max_N"])
          and close(_static_response(s1min), eff1["min_N"])
          and close(s1max["total_wheel_load_N"]
                    + 0.0, 200e3))

    tabs1 = res1.tables(m)
    vk1 = [k for k in tabs1 if k.startswith("surface_vehicle_table")]
    vt1 = tabs1.get("surface_vehicle_table") or {}
    ex1 = vt1.get("extrema") or {}
    check("result_3d.tables 产出 surface_vehicle_table（极值/位置与 effects 同源）",
          vk1 == ["surface_vehicle_table"] and len(vt1.get("rows") or []) == 2
          and "MID_AXLE" in str(vt1.get("title")) and "T1:3" in str(vt1.get("title"))
          and close(ex1.get("max_N"), eff1["max_N"])
          and close(ex1.get("min_N"), eff1["min_N"])
          and close(ex1.get("y_max"), 1.5)
          and "不乘隐藏横向分布系数" in str(vt1.get("note"))
          and "双线性插值" in str(vt1.get("note")))
    d1 = res1.to_dict()
    check("to_dict 暴露 surface_vehicle 状态与计数",
          d1.get("surface_vehicle_status") == "ok"
          and d1.get("n_surface_vehicle_cases") == 1
          and d1.get("n_surface_vehicle_results") == 1
          and d1.get("n_surface_vehicle_static_load_sets") == 2)

    print("[4] 多目标 × 多车辆与部分失败")
    res2 = _synthetic_result(m, x_ids, y_ids, node_xy, n_targets=2)
    m.surface_vehicle_cases = [_case_fixed("MID_AXLE"), _case_scan("SCAN_Y")]
    solver_3d._adapt_surface_vehicle_cases(m, res2)
    sv2 = res2.surface_vehicle
    check("2 目标 × 2 车型 = 4 项 ok",
          sv2.get("status") == "ok" and sv2.get("n_ok") == 4
          and sv2.get("n_error") == 0 and sv2.get("n_targets") == 2)
    tabs2 = res2.tables(m)
    vk2 = [k for k in tabs2 if k.startswith("surface_vehicle_table")]
    check("多目标多车型生成 4 张同源表（主键 + _2/_3/_4）",
          vk2 == ["surface_vehicle_table", "surface_vehicle_table_2",
                  "surface_vehicle_table_3", "surface_vehicle_table_4"],
          str(vk2))
    summary2 = tabs2.get("surface_vehicle_static_load_summary_table") or {}
    detail2 = tabs2.get("surface_vehicle_static_load_table") or {}
    stat_ok = True
    for ti, t in enumerate(sv2["targets"]):
        sft = SL.surface_from_nodes(
            res2.influence_surface["targets"][ti]["values"],
            x_ids, y_ids, node_xy)
        for r in t["results"]:
            if r.get("status") != "ok" or r.get("kind") != "single_vehicle":
                continue
            for side, keyval in (("max", "max_N"), ("min", "min_N")):
                rec = (r.get("equivalent_static_loads") or {}).get(side) or {}
                val = sum(float(force) * sft.eta_at(*node_xy[int(node)])
                          for node, _dof, force in (rec.get("loads") or []))
                stat_ok = stat_ok and rec.get("status") == "ok" and close(
                    val, r["effects"][keyval], 1e-10, 1e-5)
    check("多目标×固定/横向扫描均生成等效静力节点荷载并精确复原极值",
          stat_ok and len(summary2.get("rows") or []) == 8
          and len(detail2.get("rows") or []) >= 8
          and all(row[5] == 3 for row in (summary2.get("rows") or [])))
    pairs = [(t.get("label"), r.get("case"))
             for t in sv2["targets"] for r in t["results"]]
    titles = [str(tabs2[k].get("title")) for k in vk2]
    check("每张表标题保留响应目标与车型，Tracer 长度随跨长/步长",
          all(f"{lab} · {case}" in ti for (lab, case), ti in zip(pairs, titles))
          and len(pairs) == 4
          and all(len(r["effects"]["tracer"]) == 31
                  for t in sv2["targets"] for r in t["results"] if r["case"] == "MID_AXLE")
          and all(len(r["effects"]["tracer"]) == 16
                  for t in sv2["targets"] for r in t["results"] if r["case"] == "SCAN_Y"))
    ss2 = sv2.get("state_scans") or []
    s0 = ss2[0] if ss2 else {}
    st_key = "surface_vehicle_state_table"
    st_tab = tabs2.get(st_key) or {}
    state_vecs = SL.surface_state_effect_states(
        {**s0, "case": "MID_AXLE"}) if s0 else []
    check("多目标固定横向工况生成并发 state_scan，横向扫描不混拼",
          sv2.get("n_state_scans") == 1 and len(ss2) == 1
          and s0.get("case") == "MID_AXLE" and s0.get("status") == "ok"
          and s0.get("simultaneous_positions") is True
          and close(s0.get("y_fixed_m"), 1.5)
          and len(s0.get("components") or []) == 2
          and all(cm.get("dof") == 3 for cm in s0.get("component_map", {}).values()))
    check("同 x=15 两个目标同时取得相反符号峰，可转 EffectState 并组合",
          len(state_vecs) == 31
          and close(s0["extremes"][s0["components"][0]]["max_x"], 15.0)
          and close(s0["extremes"][s0["components"][1]]["min_x"], 15.0)
          and state_vecs[15].components[s0["components"][0]] > 0.0
          and state_vecs[15].components[s0["components"][1]] < 0.0)
    from load_combination import CombinationRule, EffectState, combine_state_envelope
    c0, c1 = s0["components"] if s0 else ("A", "B")
    g0 = EffectState("G", {c0: 0.0, c1: 0.0})
    rule0 = CombinationRule("ULS", "1.4Q", 1.0, 1.0, {"Q": 1.4}, "test")
    env0 = combine_state_envelope({"G": [g0]}, {"Q": state_vecs}, rule0)
    check("3D 完整状态组合两目标极值均来自同一车头 x=15",
          env0.max_states[c0]["Q"] == "MID_AXLE@x15"
          and env0.min_states[c1]["Q"] == "MID_AXLE@x15"
          and close(env0.max_values[c0], 1.4 * state_vecs[15].components[c0])
          and close(env0.min_values[c1], 1.4 * state_vecs[15].components[c1]))
    check("并发状态摘要表两行、同位置口径与 to_dict 计数同源",
          len(st_tab.get("rows") or []) == 2
          and st_tab.get("simultaneous_positions") is True
          and "同一车头 x" in st_tab.get("note", "")
          and res2.to_dict().get("n_surface_vehicle_state_scans") == 1)

    res3 = _synthetic_result(m, x_ids, y_ids, node_xy, n_targets=1)
    m_part = m.model_copy(deep=True)
    m_part.surface_vehicle_cases = [_case_fixed(),
                                    {"name": "BAD", "axles": [], "step_x_m": 0.0}]
    solver_3d._adapt_surface_vehicle_cases(m_part, res3)
    sv3 = res3.surface_vehicle
    rr = sv3["targets"][0]["results"]
    check("非法工况单独记 error、合法工况保留（partial，不补零）",
          sv3.get("status") == "partial" and sv3.get("n_ok") == 1
          and sv3.get("n_error") == 1 and len(rr) == 2
          and rr[0].get("status") == "ok" and rr[0].get("effects")
          and rr[1].get("status") == "error" and rr[1].get("effects") is None
          and "BAD" in str(rr[1].get("error") or ""))
    tabs3 = res3.tables(m_part)
    check("partial 仍只为成功工况出表（1 张），失败项不伪造行",
          [k for k in tabs3 if k.startswith("surface_vehicle_table")]
          == ["surface_vehicle_table"]
          and len(tabs3["surface_vehicle_table"].get("rows") or []) == 2)

    print("[4b] 多车道独立纵向分组：主链、表与边界")
    res4 = _synthetic_result(m, x_ids, y_ids, node_xy, n_targets=2)
    m_grp = m.model_copy(deep=True)
    group = SL.SurfaceLaneGroup(name="ML_INDEP", lanes=[
        _case_fixed("LANE_A", 1.5), _case_fixed("LANE_B", -1.5)])
    m_grp.surface_vehicle_cases = [group]
    solver_3d._adapt_surface_vehicle_cases(m_grp, res4)
    sv4 = res4.surface_vehicle
    check("独立车道分组经 solver_3d 适配：kind/effects 非同步、2 目标 ok",
          sv4.get("status") == "ok" and sv4.get("n_ok") == 2
          and sv4.get("n_error") == 0
          and sv4["cases"][0].get("kind") == "independent_lanes"
          and sv4["cases"][0].get("lane_count") == 2
          and all(r["status"] == "ok"
                  and r["effects"].get("mode") == "independent_longitudinal_lanes"
                  and r["effects"].get("simultaneous_positions") is False
                  for t in sv4["targets"] for r in t["results"]))
    check("独立纵向车道组不生成并发 state_scan/摘要表",
          "state_scans" not in sv4
          and all("equivalent_static_loads" not in r
                  for t in sv4["targets"] for r in t["results"])
          and not [k for k in res4.tables(m_grp)
                   if k.startswith("surface_vehicle_state_table")])
    res_one = _synthetic_result(m, x_ids, y_ids, node_xy, n_targets=2)
    res_one.influence_surface["targets"][1]["status"] = "empty"
    m_one = m.model_copy(deep=True)
    m_one.surface_vehicle_cases = [_case_fixed()]
    solver_3d._adapt_surface_vehicle_cases(m_one, res_one)
    check("响应目标不齐时不出并发状态，避免缺分量拼状态",
          "state_scans" not in (res_one.surface_vehicle or {})
          and not [k for k in res_one.tables(m_one)
                   if k.startswith("surface_vehicle_state_table")])
    vals0 = res4.influence_surface["targets"][0]["values"]
    manual_a = SL.vehicle_effects(vals0, x_ids, y_ids, node_xy, group.lanes[0])
    manual_b = SL.vehicle_effects(vals0, x_ids, y_ids, node_xy, group.lanes[1])
    got4 = sv4["targets"][0]["results"][0]["effects"]
    check("独立分组 max/min = 逐车道 vehicle_effects 包络之和（逐值一致）",
          close(got4["max_N"], manual_a["max_N"] + manual_b["max_N"])
          and close(got4["min_N"], manual_a["min_N"] + manual_b["min_N"])
          and [l["x_max"] for l in got4["lanes"]]
          == [manual_a["x_max"], manual_b["x_max"]]
          and got4["total_load_N"] == 400e3
          and got4["n_lanes"] == 2)
    tabs4 = res4.tables(m_grp)
    vk4 = [k for k in tabs4 if k.startswith("surface_vehicle_table")]
    vt4 = tabs4.get("surface_vehicle_table") or {}
    ex4 = vt4.get("extrema") or {}
    check("独立分组生成 2 张同源表：逐车道行+合计行，extrema 标明非同步",
          vk4 == ["surface_vehicle_table", "surface_vehicle_table_2"]
          and len(vt4.get("rows") or []) == 3
          and "多车道独立纵向最不利叠加" in str(vt4.get("title"))
          and "ML_INDEP" in str(vt4.get("title"))
          and ex4.get("simultaneous_positions") is False
          and ex4.get("lanes") == 2
          and "不是同一纵向车头位置的同步车队" in str(vt4.get("note")))
    res5 = _synthetic_result(m, x_ids, y_ids, node_xy, n_targets=1)
    m_badgrp = m.model_copy(deep=True)
    m_badgrp.surface_vehicle_cases = [
        _case_fixed("GOOD"),
        {"name": "BAD_GRP", "lanes": [{
            "name": "S", "axles": [{"load_N": 1.0}],
            "step_x_m": 1.0, "step_y_m": 1.0,
            "scan_y": True, "y_fixed_m": 0.0}]},
    ]
    solver_3d._adapt_surface_vehicle_cases(m_badgrp, res5)
    sv5 = res5.surface_vehicle
    rr5 = sv5["targets"][0]["results"]
    check("非法独立分组按项记 error、合法工况保留（partial，不补零）",
          sv5.get("status") == "partial" and sv5.get("n_ok") == 1
          and sv5.get("n_error") == 1
          and sv5["cases"][1].get("name") == "BAD_GRP"
          and rr5[0].get("status") == "ok" and rr5[0].get("effects")
          and rr5[1].get("status") == "error"
          and rr5[1].get("effects") is None
          and "scan_y" in str(rr5[1].get("error") or ""))

    print("[5] 报告章节与 HTML/DOCX/CSV 四出口")
    with tempfile.TemporaryDirectory(prefix="bs_svpipe_report_") as td:
        out = Path(td)
        # 用多目标多车型结果检查报告；先保证 res2 的 tables 可重复构建。
        rep = R.build_document(res2, m, project="实际轮位扫描端到端", out_dir=out)
        h1 = [b.get("text") for b in rep.blocks if b.get("type") == "h1"]
        h2 = [b.get("text") for b in rep.blocks if b.get("type") == "h2"]
        check("报告出现「车行道面影响面」章与「实际轴列/轮位影响面扫描」小节",
              "车行道面影响面" in h1 and "实际轴列/轮位影响面扫描" in h2)
        sec_tables: list[str] = []
        start = next((i for i, b in enumerate(rep.blocks)
                      if b.get("type") == "h2"
                      and "实际轴列/轮位影响面扫描" in str(b.get("text"))), -1)
        for b in rep.blocks[start + 1:]:
            if b.get("type") in ("h1", "h2"):
                break
            if b.get("type") == "table":
                sec_tables.append(str(b.get("key")))
        check("报告小节按顺序挂上 4 张实际轮位表", sec_tables == vk2, str(sec_tables))
        ss_sec = next((i for i, b in enumerate(rep.blocks)
                       if b.get("type") == "h2"
                       and b.get("text") == "固定横向多目标并发状态"), -1)
        ss_tables = [b.get("key") for b in rep.blocks[ss_sec + 1:]
                     if ss_sec >= 0 and b.get("type") == "table"] \
            if ss_sec >= 0 else []
        check("报告独立小节挂并发状态表，不混入单目标表序列",
              ss_sec >= 0 and ss_tables[:1] == ["surface_vehicle_state_table"]
              and "surface_vehicle_state_table" in rep.tables)
        paths = R.write_all(rep, out / "exports", stem="veh3d", pdf=False)
        check("HTML/DOCX/CSV ZIP 三出口写出",
              set(paths) == {"html", "docx", "zip"}
              and all(Path(p).is_file() and Path(p).stat().st_size > 0
                      for p in paths.values()))
        html = Path(paths["html"]).read_text(encoding="utf-8")
        dx = docx_text(Path(paths["docx"]))
        need = ["实际轴列/轮位影响面扫描", "MID_AXLE", "SCAN_Y", "双线性插值",
                "不乘隐藏横向分布系数", "不自动判定承载力", "Tracer"]
        check("HTML 保留车型、插值边界与“不自动判定”声明",
              all(s in html for s in need)
              and "校核完成" not in html and "验算通过" not in html)
        check("DOCX 保留同一套章节/车型/边界文本",
              all(s in dx for s in need)
              and "校核完成" not in dx and "验算通过" not in dx)
        check("HTML/DOCX 含控制轮位→等效静力节点荷载小节与双表",
              "移动荷载控制轮位 → 等效静力节点荷载" in html
              and "移动荷载控制轮位 → 等效静力节点荷载" in dx
              and "等效静力节点荷载（汇总）" in html
              and "等效静力节点荷载（明细）" in dx)
        check("HTML/DOCX 含固定横向多目标并发状态小节与同位置口径",
              "固定横向多目标并发状态" in html
              and "固定横向多目标并发状态" in dx
              and "同一车头纵向位置 x" in html
              and "同一车头纵向位置 x" in dx)
        with zipfile.ZipFile(paths["zip"]) as z:
            names = z.namelist()
            vcsv = [n for n in names if "surface_vehicle_table" in n]
            csv_body = "\n".join(z.read(n).decode("utf-8-sig") for n in vcsv)
            scsv = [n for n in names if "surface_vehicle_state_table" in n]
            scsv_body = "\n".join(z.read(n).decode("utf-8-sig") for n in scsv)
            slsum = [n for n in names
                     if "surface_vehicle_static_load_summary_table" in n]
            sldet = [n for n in names
                     if "surface_vehicle_static_load_table" in n]
            slbody = "\n".join(
                z.read(n).decode("utf-8-sig") for n in slsum + sldet)
        check("CSV ZIP 含 4 张 surface_vehicle_table*.csv 且行内容同源",
              len(vcsv) == 4
              and csv_body.count("最大") == 4 and csv_body.count("最小") == 4
              and "车头 x (m)" in csv_body and "车头 y (m)" in csv_body)
        check("CSV ZIP 另含并发状态摘要表且数值/位置同源",
              len(scsv) == 1
              and "T1:3" in scsv_body and "T2:3" in scsv_body
              and "15" in scsv_body and "MID_AXLE" in scsv_body)
        check("CSV ZIP 含等效静力节点荷载汇总与明细且同源",
              len(slsum) == 1 and len(sldet) == 1
              and "已分配节点荷载" in slbody and "面外轮载" in slbody
              and "荷载 (N)" in slbody and "MID_AXLE" in slbody)
        tkeys = [f"surface_vehicle_tracer{'' if i == 1 else '_' + str(i)}"
                 for i in range(1, 5)]
        check("2 目标 × 2 车型生成 4 张同号 Tracer 图并按表→图顺序挂接",
              all(k in rep.figures and rep.figures[k].path.is_file()
                  and rep.figures[k].path.stat().st_size > 8000 for k in tkeys)
              and all(f"移动荷载 Tracer（{lab} · {case}）" in rep.figures[k].caption
                      for k, (lab, case) in zip(tkeys, pairs))
              and [b.get("key") for b in rep.blocks
                   if b.get("type") == "figure"
                   and "surface_vehicle_tracer" in str(b.get("key"))] == tkeys
              and sum(1 for b in rep.blocks if b.get("type") == "figure"
                      and b.get("key") == tkeys[0]) == 1
              and "移动荷载 Tracer（T1:3 · MID_AXLE）" in html
              and "移动荷载 Tracer（T1:3 · MID_AXLE）" in dx
              and "折线连接离散扫描位置" in html
              and "折线连接离散扫描位置" in dx)

        rep_grp = R.build_document(res4, m_grp, project="独立纵向叠加", out_dir=out)
        h2g = [b.get("text") for b in rep_grp.blocks if b.get("type") == "h2"]
        pg = " ".join(str(b.get("text")) for b in rep_grp.blocks
                       if b.get("type") in ("p", "note"))
        grp_sec = next((i for i, b in enumerate(rep_grp.blocks)
                        if b.get("type") == "h2"
                        and "实际轴列/轮位影响面扫描" in str(b.get("text"))), -1)
        grp_tabs: list[str] = []
        for b in rep_grp.blocks[grp_sec + 1:]:
            if b.get("type") in ("h1", "h2"):
                break
            if b.get("type") == "table":
                grp_tabs.append(str(b.get("key")))
        gpaths = R.write_all(rep_grp, out / "exports_grp", stem="veh3d_grp", pdf=False)
        ghtml = Path(gpaths["html"]).read_text(encoding="utf-8")
        gdx = docx_text(Path(gpaths["docx"]))
        check("报告独立纵向分组：标题/边界/非同步声明进入 HTML/DOCX 与表格顺序",
              "实际轴列/轮位影响面扫描" in h2g
              and grp_tabs == vk4
              and "ML_INDEP" in pg and "多车道独立纵向分组" in pg
              and "不是同一纵向车头位置" in pg
              and all(s in ghtml for s in ("多车道独立纵向最不利叠加", "ML_INDEP",
                                           "不是同一纵向车头位置", "不自动判定承载力"))
              and all(s in gdx for s in ("多车道独立纵向最不利叠加", "ML_INDEP",
                                         "不是同一纵向车头位置", "不自动判定承载力"))
              and "校核完成" not in ghtml and "验算通过" not in ghtml
              and "校核完成" not in gdx and "验算通过" not in gdx)
        gtkeys = ["surface_vehicle_tracer", "surface_vehicle_tracer_2"]
        check("独立纵向分组生成 2 张 Tracer 图：逐车道曲线与非同步说明",
              all(k in rep_grp.figures and rep_grp.figures[k].path.is_file()
                  and rep_grp.figures[k].path.stat().st_size > 8000 for k in gtkeys)
              and all("多车道独立纵向 Tracer" in rep_grp.figures[k].caption
                      for k in gtkeys)
              and all("不是同一纵向车头位置的同步车队" in rep_grp.figures[k].note
                      for k in gtkeys)
              and "多车道独立纵向 Tracer（T1:3 · ML_INDEP）" in ghtml
              and "多车道独立纵向 Tracer（T1:3 · ML_INDEP）" in gdx)

        rep_part = R.build_document(res3, m_part, project="部分失败", out_dir=out)
        ptext = " ".join(str(b.get("text")) for b in rep_part.blocks
                         if b.get("type") in ("p", "note"))
        check("报告写明失败工况且成功表仍保留",
              "BAD" in ptext and "不补零" in ptext
              and any(b.get("type") == "table"
                      and b.get("key") == "surface_vehicle_table"
                      for b in rep_part.blocks))

    print("[5b] 工作台/专项入口（optin_spec lane_surface.vehicles）")
    import optin_spec as O

    m_opt, _x, _y, ox_ids, oy_ids, _nxy = _grid_model()
    target_id = next(n.id for n in m_opt.nodes
                     if abs(n.x - 15.0) < 1e-9 and abs(n.y) < 1e-9)
    doc = SimpleNamespace(kind="beam_bridge", is_3d=True, model=m_opt)
    def _read_ui_optins() -> str:
        _t = (ROOT / "ui_optins.py").read_text(encoding="utf-8")
        if _t.startswith('"""兼容 shim：'):
            # B3c-3：根目录 shim → bridgestudio/ui/ 实现文件
            _tg = _t.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
            if (ROOT / _tg).is_file():
                return (ROOT / _tg).read_text(encoding="utf-8")
        return _t

    check("专项面板登记 vehicles 文本字段且默认空、高度可配",
          any(f["key"] == "vehicles" and f["type"] == "text"
              and f["default"] == "" and f.get("height") == 150
              for f in O.BY_KEY["lane_surface"].fields)
          and 'f.get("height"' in _read_ui_optins())
    cfg_a = O.default_config()
    cfg_a["items"]["lane_surface"].update({
        "enabled": True,
        "x_nodes": ",".join(map(str, ox_ids)),
        "y_nodes": ",".join(map(str, oy_ids)),
        "target": f"{target_id}:3", "code": "JTG_D60",
    })
    rep_a = O.apply_all(doc, cfg_a)
    dat_a = m_opt.to_dat()
    check("勾选车行道面但 vehicles 留空：可应用且 surface_vehicle_cases=[]",
          not rep_a["errors"] and m_opt.lane_surface is not None
          and m_opt.surface_vehicle_cases == [])
    single_json = {
        "name": "TRUCK",
        "axles": [{"load_N": 100e3, "dx_m": 0.0, "dy_m": -0.9},
                  {"load_N": 100e3, "dx_m": 0.0, "dy_m": 0.9}],
        "step_x_m": 1.0, "step_y_m": 1.0, "scan_y": False,
        "y_fixed_m": 1.5, "speed_mps": 10.0, "direction": "FORWARD",
    }
    group_json = {
        "name": "ML_INDEP", "lanes": [
            {"name": "L1", "axles": [{"load_N": 100e3}],
             "step_x_m": 1.0, "step_y_m": 1.0, "scan_y": False,
             "y_fixed_m": -1.5, "direction": "FORWARD"},
            {"name": "L2", "axles": [{"load_N": 100e3}],
             "step_x_m": 1.0, "step_y_m": 1.0, "scan_y": False,
             "y_fixed_m": 1.5, "direction": "FORWARD"},
        ],
    }
    m_opt2, *_ = _grid_model()
    doc2 = SimpleNamespace(kind="beam_bridge", is_3d=True, model=m_opt2)
    cfg_b = O.default_config()
    cfg_b["items"]["lane_surface"].update({
        "enabled": True,
        "x_nodes": ",".join(map(str, ox_ids)),
        "y_nodes": ",".join(map(str, oy_ids)),
        "target": f"{target_id}:3", "code": "JTG_D60",
        "vehicles": json.dumps([single_json, group_json], ensure_ascii=False),
    })
    rep_b = O.apply_all(doc2, cfg_b)
    cases_b = m_opt2.surface_vehicle_cases
    check("面板 JSON 同时接受单车况与多车道独立分组并落到模型",
          not rep_b["errors"] and len(cases_b) == 2
          and cases_b[0].__class__.__name__ == "SurfaceVehicleCase"
          and cases_b[1].__class__.__name__ == "SurfaceLaneGroup"
          and cases_b[1].name == "ML_INDEP" and len(cases_b[1].lanes) == 2,
          str(rep_b["errors"])[:120])
    contact_json = {**single_json, "contact_length_m": 0.6,
                    "contact_width_m": 0.3, "contact_order": 2}
    contact_cases = O._surface_vehicle_cases_from_text(
        {"vehicles": json.dumps([contact_json], ensure_ascii=False)})
    check("界面车辆 JSON 接受接触面三键并落到 SurfaceVehicleCase",
          len(contact_cases) == 1
          and contact_cases[0].contact_length_m == 0.6
          and contact_cases[0].contact_width_m == 0.3
          and contact_cases[0].contact_order == 2)
    check("登记实际轮位工况不改变 .dat（与 vehicles 留空逐字节一致）",
          m_opt2.to_dat() == dat_a
          and "TRUCK" not in m_opt2.to_dat()
          and "ML_INDEP" not in m_opt2.to_dat())
    lines_opt = O.describe(m_opt2)
    check("describe() 从模型反推实际轮位扫描登记（单工况/独立分组/总车道数）",
          any("实际轮位扫描" in x and "TRUCK" in x and "ML_INDEP" in x
              and "单工况 1" in x and "多车道独立分组 1" in x
              and "共 3 条车道" in x for x in lines_opt),
          str(lines_opt)[:160])
    item_ok = dict(cfg_b["items"]["lane_surface"])
    err_bad_json = O.BY_KEY["lane_surface"].check(
        m_opt2, {**item_ok, "vehicles": "[{bad"})
    err_not_list = O.BY_KEY["lane_surface"].check(
        m_opt2, {**item_ok, "vehicles": '{"name":"X"}'})
    err_bad_group = O.BY_KEY["lane_surface"].check(m_opt2, {
        **item_ok, "vehicles": json.dumps([{
            "name": "BAD_GRP", "lanes": [{
                "name": "S", "axles": [{"load_N": 1.0}],
                "step_x_m": 1.0, "step_y_m": 1.0,
                "scan_y": True, "y_fixed_m": 0.0}]}])})
    check("车辆 JSON 语法/非数组/非法分组均给出中文预检错误",
          any("JSON" in e for e in err_bad_json)
          and any("数组" in e for e in err_not_list)
          and any("scan_y" in e for e in err_bad_group),
          f"{err_bad_json[:1]}{err_not_list[:1]}{err_bad_group[:1]}"[:160])
    m_bad, *_ = _grid_model()
    doc_bad = SimpleNamespace(kind="beam_bridge", is_3d=True, model=m_bad)
    cfg_bad = O.default_config()
    cfg_bad["items"]["lane_surface"].update({
        "enabled": True,
        "x_nodes": ",".join(map(str, ox_ids)),
        "y_nodes": ",".join(map(str, oy_ids)),
        "target": f"{target_id}:3", "code": "JTG_D60",
        "vehicles": json.dumps([{
            "name": "BAD_GRP", "lanes": [{
                "name": "S", "axles": [{"load_N": 1.0}],
                "step_x_m": 1.0, "step_y_m": 1.0,
                "scan_y": True, "y_fixed_m": 0.0}]}]),
    })
    rep_bad = O.apply_all(doc_bad, cfg_bad)
    check("非法分组在 apply_all 预检阶段即拦截且不写入模型",
          any("scan_y" in e for e in rep_bad["errors"])
          and not rep_bad["applied"]
          and getattr(m_bad, "surface_vehicle_cases", []) == [],
          str(rep_bad["errors"])[:140])


def kernel_checks() -> None:
    print("[6] FEM-Eigen 真跑：solver_3d 自动补跑影响面 → 实际轮位扫描 → 报告")
    if not (fem_eigen_3d.fem_eigen_3d_available()
            and solver_3d._surface_available()):
        print("  SKIP 未找到 example_3d_grillage.exe / example_3d_influence_surface.exe"
              "（CI 源码检出环境不计为通过）")
        return
    m, xline, yline, x_ids, y_ids, node_xy = _grid_model()
    target_mid = next(n for n in m.nodes
                      if abs(n.x - 15.0) < 1e-9 and abs(n.y) < 1e-9)
    target_q = next(n for n in m.nodes
                    if abs(n.x - 10.0) < 1e-9 and abs(n.y) < 1e-12)
    m.lane_surface = LaneSurface3D(x_nodes=x_ids, y_nodes=y_ids, q=0.0, p=0.0,
                                   dof=3, impact=1.0)
    m.influences = [Influence3D(node=target_mid.id, dof=3),
                    Influence3D(node=target_q.id, dof=3)]
    case_fixed = _case_fixed("MID_FIXED", 1.5)
    case_scan = _case_scan("SINGLE_SCAN")
    case_group = SL.SurfaceLaneGroup(name="ML_REAL", lanes=[
        _case_fixed("LANE_L", 1.5), _case_fixed("LANE_R", -1.5)])
    dat0 = m.to_dat()
    m.surface_vehicle_cases = [case_fixed, case_scan, case_group]
    dat1 = m.to_dat()
    check("真实模型：登记车辆工况后 .dat 仍逐字节不变", dat0 == dat1)

    with tempfile.TemporaryDirectory(prefix="bs_svpipe_real_") as td:
        out = Path(td)
        res = solver_3d.solve(m, out_dir=out, dat_name="veh_pipeline.dat")
        sf = res.influence_surface or {}
        sv = res.surface_vehicle or {}
        check("真实求解同时产出影响面与实际轮位扫描（2 目标 × 2 车型 + 1 独立车道分组）",
              sf.get("status") == "ok" and sf.get("n_ok") == 2
              and sv.get("status") == "ok" and sv.get("n_ok") == 6
              and sv.get("n_error") == 0 and sv.get("n_cases") == 3,
              f"sf={sf.get('status')} sv={sv.get('status')} ok={sv.get('n_ok')}")
        got = sv["targets"][0]["results"][0]["effects"]
        manual = SL.vehicle_effects(
            sf["targets"][0]["values"], x_ids, y_ids, node_xy, case_fixed)
        check("真实影响面上非网格轮位（y=1.5 m）极值/Tracer 与手算一致",
              close(got["max_N"], manual["max_N"])
              and close(got["min_N"], manual["min_N"])
              and close(got["x_max"], manual["x_max"])
              and close(got["y_max"], 1.5)
              and got["tracer"] == manual["tracer"])
        surf_real = SL.surface_from_nodes(
            sf["targets"][0]["values"], x_ids, y_ids, node_xy)
        er = sv["targets"][0]["results"][0].get(
            "equivalent_static_loads", {}).get("max") or {}
        rv = sum(float(force) * surf_real.eta_at(*node_xy[int(node)])
                 for node, _dof, force in (er.get("loads") or []))
        check("真实内核控制轮位节点荷载加权响应=扫描极值",
              er.get("status") == "ok" and er.get("nodes_loaded", 0) > 0
              and close(rv, got["max_N"], 1e-10, 1e-5))
        got_g = sv["targets"][0]["results"][2]["effects"]
        manual_g = SL.independent_lane_effects(
            sf["targets"][0]["values"], x_ids, y_ids, node_xy, case_group)
        check("真实影响面独立车道分组极值 = 逐车道包络之和且非同步",
              got_g.get("mode") == "independent_longitudinal_lanes"
              and got_g.get("simultaneous_positions") is False
              and got_g.get("n_lanes") == 2
              and close(got_g["max_N"], manual_g["max_N"])
              and close(got_g["min_N"], manual_g["min_N"]))
        tabs = res.tables(m)
        vkeys = [k for k in tabs if k.startswith("surface_vehicle_table")]
        check("真实结果生成 6 张实际轮位表（含独立车道分组）",
              vkeys == [f"surface_vehicle_table{'' if i == 1 else '_' + str(i)}"
                        for i in range(1, 7)]
              and len(tabs["surface_vehicle_table_3"].get("rows") or []) == 3
              and "多车道独立纵向最不利叠加" in str(
                  tabs["surface_vehicle_table_3"].get("title")),
              str(vkeys))
        rss = sv.get("state_scans") or []
        rs0 = rss[0] if rss else {}
        rt0 = sv["targets"][0]["results"][0]["effects"]["tracer"]
        rt1 = sv["targets"][1]["results"][0]["effects"]["tracer"]
        r_row = next((r for r in (rs0.get("tracer") or []) if close(r[0], 15.0)), [])
        check("真实 2 目标固定横向工况生成同 x 并发状态，扫描/独立组被排除",
              len(rss) == 1 and sv.get("n_state_scans") == 1
              and rs0.get("case") == "MID_FIXED" and rs0.get("status") == "ok"
              and len(rs0.get("components") or []) == 2
              and len(rs0.get("tracer") or []) == 31
              and len(r_row) == 3 and close(r_row[1], rt0[15][2])
              and close(r_row[2], rt1[15][2])
              and "surface_vehicle_state_table" in tabs
              and len(tabs["surface_vehicle_state_table"].get("rows") or []) == 2)
        rep = R.build_document(res, m, project="真实实际轮位扫描", out_dir=out)
        h2 = [b.get("text") for b in rep.blocks if b.get("type") == "h2"]
        sec0 = next((i for i, b in enumerate(rep.blocks)
                     if b.get("type") == "h2"
                     and "实际轴列/轮位影响面扫描" in str(b.get("text"))), -1)
        sec_text: list[str] = []
        for b in rep.blocks[sec0 + 1:]:
            if b.get("type") in ("h1", "h2"):
                break
            if b.get("type") in ("p", "note"):
                sec_text.append(str(b.get("text")))
        sec_all = " ".join(sec_text)
        paths = R.write_all(rep, out / "exp", stem="real_veh3d", pdf=False)
        html = Path(paths["html"]).read_text(encoding="utf-8")
        dx = docx_text(Path(paths["docx"]))
        # 整份真实报告另有既有的「承载力计算书」章，不能把那里的既有文字
        # 当成本小节自动判定；只对本小节正文/表注检查“不自动判定”。
        check("真实报告挂上实际轮位小节且三出口含车型/独立分组与边界",
              "实际轴列/轮位影响面扫描" in h2
              and "固定横向多目标并发状态" in h2
              and all(s in html for s in ("MID_FIXED", "SINGLE_SCAN",
                                          "ML_REAL", "多车道独立纵向最不利叠加",
                                          "不自动判定承载力",
                                          "固定横向多目标并发状态"))
              and all(s in dx for s in ("MID_FIXED", "SINGLE_SCAN",
                                         "ML_REAL", "多车道独立纵向最不利叠加",
                                        "不自动判定承载力",
                                        "固定横向多目标并发状态"))
              and all(s in sec_all for s in ("双线性插值", "不自动判定承载力"))
              and "校核完成" not in sec_all and "验算通过" not in sec_all)
        rtkeys = [f"surface_vehicle_tracer{'' if i == 1 else '_' + str(i)}"
                  for i in range(1, 7)]
        check("真实报告生成 6 张 Tracer 图且独立分组图保留非同步边界",
              all(k in rep.figures and rep.figures[k].path.is_file()
                  and rep.figures[k].path.stat().st_size > 8000 for k in rtkeys)
              and "多车道独立纵向 Tracer" in rep.figures["surface_vehicle_tracer_3"].caption
              and "ML_REAL" in rep.figures["surface_vehicle_tracer_3"].caption
              and "不是同一纵向车头位置的同步车队" in rep.figures["surface_vehicle_tracer_3"].note
              and "多车道独立纵向 Tracer" in html and "ML_REAL" in html
              and "多车道独立纵向 Tracer" in dx and "ML_REAL" in dx
              and [b.get("key") for b in rep.blocks[sec0 + 1:]
                   if b.get("type") == "figure"
                   and "surface_vehicle_tracer" in str(b.get("key"))] == rtkeys)


def main() -> int:
    print("3D 实际轮位扫描主链（solver_3d → result_3d → report_3d）守卫")
    offline_checks()
    kernel_checks()
    bad = [n for n, ok, _ in CHECKS if not ok]
    print(f"\n汇总: {len(CHECKS) - len(bad)}/{len(CHECKS)} 通过"
          + (f"；失败: {bad}" if bad else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
