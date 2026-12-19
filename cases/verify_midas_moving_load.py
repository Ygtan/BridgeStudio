#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""G05 Midas 车辆/工况 → 2D/3D 车队与二维影响面守卫（离线）。

检查官方端点登记、显式单位/间距口径、轴列与车面解析、二维插值与退化一致性、
负例拒绝、默认零污染；``out/midas_moving_load_result.json`` 存在时锁定解析
锚点与内核影响线真跑证据。不调用 Midas API，不宣称 FEM≡Midas 移动荷载一致。
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for p in (ROOT, HERE):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import influence_surface_2d as is2  # noqa: E402
import midas_moving_load_transfer as mm  # noqa: E402
import surface_load_3d as SL  # noqa: E402
import vehicle_load_2d as vl  # noqa: E402
import workbench_config as wc  # noqa: E402

EVIDENCE = ROOT / "out" / "midas_moving_load_result.json"
LIVE = ROOT / "midas_compare_moving_load.py"


def close(a: float, b: float, rtol: float = 1e-9) -> bool:
    return math.isclose(float(a), float(b), rel_tol=rtol, abs_tol=1e-9)


def rejects(fn) -> bool:
    try:
        fn()
    except (ValueError, TypeError):
        return True
    return False


def payloads() -> tuple[dict, dict, dict]:
    veh = {"MVHL": {"Assign": {"1": {
        "MVLD_CODE": 3, "VEHICLE_LOAD_NAME": "V", "VEHICLE_LOAD_NUM": 2,
        "VEHICLE_TYPE_NAME": "T", "STANDARD_CODE": "JTGB01-2014",
        "USER_LOAD_TYPE": "Truck/Lane",
        "VEH_CN": {"TRUCK_TYPE": 6, "LOAD_ITEMS": [
            {"POINT_LOAD": 100.0, "POINT_DIST": 2.0},
            {"POINT_LOAD": 100.0, "POINT_DIST": 0.0}]}}}}}
    lane = {"SLAN": {"Assign": {"1": {
        "NAME": "L", "WIDTH": 3.0, "WHEEL_SPACE": 0.0, "MV_DIR": "BOTH",
        "LANE_ITEMS": [{"NODE": 1, "OFFSET": 0.0},
                       {"NODE": 2, "OFFSET": 0.0}]}}}}
    case = {"MVLDTR": {"Assign": {"1": {
        "LCNAME": "C", "MVHL_NAME": "V", "LLAN_NAME": "L",
        "SCALEFACTOR": 1.0, "NUM_LANE": 2, "ITEMS": [1.0, 0.9, 0.8]}}}}
    return veh, lane, case


def main() -> int:
    checks: list[tuple[str, bool]] = []

    # ---- 官方端点登记 ----
    for key in ("/db/MVHL", "/db/SLAN", "/db/SLANch", "/db/SINF", "/db/MVLDtr",
                "/db/MVCT", "/db/DYLA", "/db/IMPF"):
        checks.append((f"登记端点 {key}", key in mm.MOVING_LOAD_ENDPOINTS))
    checks.append(("不登记不存在的旧端点", "/db/SPECTR" not in mm.MOVING_LOAD_ENDPOINTS))
    checks.append(("仅登记不调用", "API" not in mm.SCOPE_NOTE.upper()
                   or "不调用" in mm.SCOPE_NOTE))

    # ---- 显式单位与间距口径 ----
    vp, lp, cp = payloads()
    checks.append(("kN→N", close(mm.parse_vehicles(
        vp, load_unit="kN")[0].axles[0].load_N, 100_000.0)))
    checks.append(("mm→m", close(mm.parse_vehicles(
        vp, length_unit="mm")[0].axles[1].offset_m, 0.002)))
    checks.append(("next 间距口径", [a.offset_m for a in mm.parse_vehicles(
        vp, spacing_mode="next")[0].axles] == [0.0, 2.0]))
    checks.append(("cumulative 间距口径", close(mm.parse_vehicles(
        {"MVHL": {"Assign": {"1": {**vp["MVHL"]["Assign"]["1"],
         "VEH_CN": {"TRUCK_TYPE": 6, "LOAD_ITEMS": [
             {"POINT_LOAD": 1.0, "POINT_DIST": 0.0},
             {"POINT_LOAD": 1.0, "POINT_DIST": 3.0}]}}}}},
        spacing_mode="cumulative")[0].axles[1].offset_m, 3.0)))
    checks.append(("未知单位拒绝", rejects(lambda: mm.parse_vehicles(
        vp, load_unit="kg"))))
    checks.append(("未知口径拒绝", rejects(lambda: mm.parse_vehicles(
        vp, spacing_mode="auto"))))

    # ---- 解析与映射 ----
    veh = mm.parse_vehicles(vp)[0]
    lane = mm.parse_surface_lanes(lp)[0]
    mcase = mm.parse_moving_load_cases(cp)[0]
    checks.append(("车面 WIDTH/OFFSET 解析", close(lane.width_m, 3.0)
                   and close(lane.lane_y_m, 0.0)))
    checks.append(("工况车道系数解析", mcase.factors == [1.0, 0.9, 0.8]))
    sinf = mm.parse_influence_surface({"SINF": {"Assign": {
        "1": {"ELEM_LISTS": [1, 2]}}}})
    checks.append(("SINF 单元号解析", sinf.elem_ids == [1, 2]))
    built = mm.build_surface_case(veh, lane, mcase, direction="FORWARD")
    checks.append(("BOTH 须显式方向", rejects(lambda: mm.build_surface_case(
        veh, lane, mcase))))
    fwd = mm.parse_surface_lanes({"SLAN": {"Assign": {"1": {
        **lp["SLAN"]["Assign"]["1"], "MV_DIR": "FORWARD"}}}})[0]
    checks.append(("方向冲突拒绝", rejects(lambda: mm.build_surface_case(
        veh, fwd, mcase, direction="BACKWARD"))))
    checks.append(("车辆名不匹配拒绝", rejects(lambda: mm.build_surface_case(
        veh, lane, mm.parse_moving_load_cases({"MVLDTR": {"Assign": {"1": {
            **cp["MVLDTR"]["Assign"]["1"], "MVHL_NAME": "X"}}}})[0],
        direction="FORWARD"))))
    checks.append(("折减系数生效", close(mm.build_surface_case(
        veh, lane, mcase, direction="FORWARD", lane_index=1,
        split_wheels=False).axles[0].load_N, 90.0)))
    checks.append(("轮距拆左右轮", len(mm.build_surface_case(
        veh, mm.parse_surface_lanes({"SLAN": {"Assign": {"1": {
            **lp["SLAN"]["Assign"]["1"], "WHEEL_SPACE": 1.8}}}})[0],
        mcase, direction="FORWARD").axles) == 4))

    # ---- Midas 多工况 → 3D 实际轮位/独立车道分组 -------------------------
    groups = mm.build_surface_cases(
        veh, lane, mcase, lane_indices=(0, 1),
        lane_centers_y_m=(-0.8, 0.8), layout="independent_group")
    checks.append(("批量独立分组：BOTH 展开 FORWARD/BACKWARD 两个分组",
                   len(groups) == 2
                   and all(g.__class__.__name__ == "SurfaceLaneGroup" for g in groups)
                   and [g.name for g in groups] == ["C_FWD", "C_BWD"]
                   and [g.lanes[0].direction for g in groups]
                   == ["FORWARD", "BACKWARD"]))
    g0 = groups[0] if groups else None
    checks.append(("独立分组：显式车道中心/ITEMS折减/固定横向/唯一名称",
                   g0 is not None
                   and [c.y_fixed_m for c in g0.lanes] == [-0.8, 0.8]
                   and [sum(a.load_N for a in c.axles) for c in g0.lanes]
                   == [200.0, 180.0]
                   and all(not c.scan_y for c in g0.lanes)
                   and [c.name for c in g0.lanes] == ["C_FWD_L0", "C_FWD_L1"]))
    convoys = mm.build_surface_cases(
        veh, lane, mcase, lane_indices=(0, 1),
        lane_centers_y_m=(-0.8, 0.8), layout="synchronous_convoy",
        direction="FORWARD")
    checks.append(("同步并排：合并为 1 个 SurfaceVehicleCase（4 轴、总载 380 N）",
                   len(convoys) == 1
                   and convoys[0].__class__.__name__ == "SurfaceVehicleCase"
                   and convoys[0].name == "C" and len(convoys[0].axles) == 4
                   and sorted(round(a.dy_m, 9) for a in convoys[0].axles)
                   == [-0.8, -0.8, 0.8, 0.8]
                   and close(sum(a.load_N for a in convoys[0].axles), 380.0)))
    per = mm.build_surface_cases(
        veh, lane, mcase, lane_indices=(0, 1),
        lane_centers_y_m=(-0.8, 0.8), layout="per_lane",
        direction="BACKWARD")
    checks.append(("per_lane 显式方向：逐车道 2 个固定横向工况、无方向后缀",
                   len(per) == 2
                   and all(c.__class__.__name__ == "SurfaceVehicleCase" for c in per)
                   and [c.name for c in per] == ["C_L0", "C_L1"]
                   and all(c.direction == "BACKWARD" for c in per)
                   and [c.y_fixed_m for c in per] == [-0.8, 0.8]))
    checks.append(("多车道未给车道中心拒绝（不猜车道中心布置）",
                   rejects(lambda: mm.build_surface_cases(
                       veh, lane, mcase, lane_indices=(0, 1)))))
    checks.append(("车道中心数量不符/越出车面条带/重复下标/未知layout/scan_y=True 拒绝",
                   rejects(lambda: mm.build_surface_cases(
                       veh, lane, mcase, lane_indices=(0, 1),
                       lane_centers_y_m=(-0.5,)))
                   and rejects(lambda: mm.build_surface_cases(
                       veh, lane, mcase, lane_indices=(0, 1),
                       lane_centers_y_m=(-2.0, 0.0)))
                   and rejects(lambda: mm.build_surface_cases(
                       veh, lane, mcase, lane_indices=(0, 0),
                       lane_centers_y_m=(-0.5, 0.5)))
                   and rejects(lambda: mm.build_surface_cases(
                       veh, lane, mcase, layout="nope"))
                   and rejects(lambda: mm.build_surface_cases(
                       veh, lane, mcase, lane_indices=(0, 1),
                       lane_centers_y_m=(-0.5, 0.5), scan_y=True))))
    batch = mm.build_moving_load_surface_cases(
        [veh], [lane], [mcase], lane_indices=(0, 1),
        lane_centers_by_case={"C": (-0.8, 0.8)}, layout="independent_group")
    checks.append(("批量入口按名称解析并生成独立分组（BOTH→2）",
                   len(batch) == 2 and all(
                       g.__class__.__name__ == "SurfaceLaneGroup" for g in batch)))
    checks.append(("批量入口拒绝未知车辆/未知工况中心映射/空工况/重名",
                   rejects(lambda: mm.build_moving_load_surface_cases(
                       [veh], [lane], [mcase], lane_indices=(0, 1),
                       lane_centers_by_case={"NO": (-0.8, 0.8)}))
                   and rejects(lambda: mm.build_moving_load_surface_cases(
                       [veh], [lane], []))
                   and rejects(lambda: mm.build_moving_load_surface_cases(
                       [veh, veh], [lane], [mcase]))
                   and rejects(lambda: mm.build_moving_load_surface_cases(
                       [veh], [lane], [mcase, mcase]))))
    # 端到端：Midas 独立分组 → 3D 车行道面实际轮位扫描（解析面，不调用内核）
    nx = [1, 2, 3]
    ny = [11, 12, 13]
    nxy = {1: (0.0, 0.0), 2: (1.0, 0.0), 3: (2.0, 0.0),
           11: (0.0, -2.0), 12: (0.0, 0.0), 13: (0.0, 2.0)}
    fx = {1: 0.0, 2: 1.0, 3: 0.0}
    fy = {11: 1.0, 12: 1.0, 13: 1.0}
    vals2 = {(x, y): fx[x] * fy[y] for x in nx for y in ny}
    eff_m = SL.vehicle_effects(
        vals2, nx, ny, nxy,
        mm.build_surface_case(veh, lane, mcase, lane_index=0,
                              direction="FORWARD", split_wheels=False))
    ind_m = SL.independent_lane_effects(
        vals2, nx, ny, nxy,
        mm.build_surface_cases(veh, lane, mcase, lane_indices=(0, 1),
                               lane_centers_y_m=(-0.8, 0.8),
                               layout="independent_group",
                               direction="FORWARD", split_wheels=False)[0])
    checks.append(("Midas 独立分组端到端扫描：max=单车道 100 N + 折减 90 N",
                   ind_m.get("n_lanes") == 2
                   and ind_m.get("simultaneous_positions") is False
                   and close(ind_m["max_N"], 190.0)
                   and close(eff_m["max_N"], 100.0)))

    # ---- Midas → 2D 纵向影响线工况 ------------------------------------
    line_fwd = mm.build_line_case(
        veh, mcase, label="E1_M1", direction="FORWARD", lane=2, lane_index=1,
        step_m=0.25, speed_mps=10.0, contact_length_m=1.0, contact_order=5)
    checks.append(("2D 单工况：轴载/折减/步长/速度/接触长度透传",
                   line_fwd.name == "C" and line_fwd.label == "E1_M1"
                   and line_fwd.direction == "FORWARD" and line_fwd.lane == 2
                   and [a.load for a in line_fwd.axles] == [90.0, 90.0]
                   and [a.offset for a in line_fwd.axles] == [0.0, 2.0]
                   and close(line_fwd.step_m, 0.25)
                   and close(line_fwd.speed_mps, 10.0)
                   and close(line_fwd.contact_length_m, 1.0)
                   and line_fwd.contact_order == 5))
    both2 = mm.build_line_cases(
        veh, mcase, label="E1_M1", direction="BOTH", lane=2, lane_index=1)
    checks.append(("2D BOTH 展开双向并加 _FWD/_BWD 后缀",
                   [c.name for c in both2] == ["C_FWD", "C_BWD"]
                   and [c.direction for c in both2]
                   == ["FORWARD", "BACKWARD"]
                   and all(c.lane == 2 for c in both2)
                   and all([a.load for a in c.axles] == [90.0, 90.0]
                           for c in both2)))
    batch2 = mm.build_moving_load_line_cases(
        [veh], [mcase], label="E1_M1", direction="BOTH", lane=2, lane_index=1)
    checks.append(("2D 批量入口与单车入口一致",
                   [c.model_dump() for c in batch2]
                   == [c.model_dump() for c in both2]))
    mcase2 = mcase.model_copy(update={"name": "C2"})
    mapped = mm.build_moving_load_line_cases(
        [veh], [mcase, mcase2], direction="FORWARD", label="E1_M1",
        labels_by_case={"C": "D3_2"})
    checks.append(("2D labels_by_case 覆盖单工况、公共 label 兜底其余工况",
                   [(c.name, c.label) for c in mapped]
                   == [("C", "D3_2"), ("C2", "E1_M1")]))
    curve2 = {"kind": "FORCE", "meta": {},
              "s": [0.0, 1.0, 2.0, 3.0, 4.0],
              "eta": [0.0, 1.0, 2.0, 1.0, 0.0],
              "max": 2.0, "min": 0.0, "smax": 2.0, "smin": 0.0}
    direct2 = vl.MovingLoadCase2D(
        name="C_FWD", label="E1_M1", lane=2, step_m=0.5,
        direction="FORWARD",
        axles=[vl.Axle2D(load=90.0), vl.Axle2D(load=90.0, offset=2.0)])
    r_auto = vl.moving_load_response(curve2, batch2[0])
    r_manual = vl.moving_load_response(curve2, direct2)
    checks.append(("Midas→2D 扫描端到端：峰值 180 N 且与手建工况逐值一致",
                   close(r_auto["max_N"], 180.0)
                   and r_auto["tracer"] == r_manual["tracer"]))
    r_patch = vl.moving_load_response(curve2, line_fwd)
    r_point = vl.moving_load_response(
        curve2, line_fwd.model_copy(update={"contact_length_m": 0.0}))
    checks.append(("Midas→2D 接触长度进入扫描元数据并实际改变 Tracer",
                   r_patch.get("contact_patch", {}).get("active") is True
                   and r_patch["contact_patch"]["order"] == 5
                   and r_patch["s_max"] != r_point["s_max"]
                   and vl.validate_moving_load(
                       {"status": "ok", "cases": [r_patch]}) == []))
    from nl_parser import parse_full
    from nl_to_bridge import model_spec_to_bridge
    wb_notes: list[str] = []
    wb_model, _ = model_spec_to_bridge(parse_full(
        "40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载", wb_notes), notes=wb_notes)
    wb_dat = wb_model.to_dat()
    wb_cfg = wc.default_config()
    wb_cfg["moving_load"]["cases"] = [
        c.model_dump(mode="json") for c in batch2]
    wb_rep = wc.apply_config(SimpleNamespace(model=wb_model), wb_cfg)
    checks.append(("Midas→2D 工况经工作台 JSON 往返且不写 .dat",
                   not wb_rep["errors"]
                   and [c.name for c in wb_model.moving_load_cases]
                   == ["C_FWD", "C_BWD"]
                   and wb_model.moving_load_cases[0].contact_length_m == 0.0
                   and wb_model.moving_load_cases[0].lane == 2
                   and wb_model.to_dat() == wb_dat))
    checks.append(("2D 入口拒绝未知/缺失方向、越界车道与零折减",
                   rejects(lambda: mm.build_line_case(
                       veh, mcase, label="E1_M1", direction="SIDE"))
                   and rejects(lambda: mm.build_line_case(
                       veh, mcase, label="E1_M1", direction="BOTH"))
                   and rejects(lambda: mm.build_line_case(
                       veh, mcase, label="E1_M1", direction="FORWARD",
                       lane_index=3))
                   and rejects(lambda: mm.build_line_case(
                       veh, mcase.model_copy(update={"factors": [1.0, 0.0, 0.0]}),
                       label="E1_M1", direction="FORWARD", lane_index=1))
                   and rejects(lambda: mm.build_line_case(
                       veh, mcase, label="E1_M1", direction="FORWARD",
                       lane_index=True))))
    checks.append(("2D 批量入口拒绝空标签/未知车辆/未知标签映射与重名",
                   rejects(lambda: mm.build_line_case(
                       veh, mcase, label=" ", direction="FORWARD"))
                   and rejects(lambda: mm.build_moving_load_line_cases(
                       [veh], [mcase], direction="FORWARD"))
                   and rejects(lambda: mm.build_moving_load_line_cases(
                       [veh], [], label="E1_M1", direction="FORWARD"))
                   and rejects(lambda: mm.build_moving_load_line_cases(
                       [veh, veh], [mcase], label="E1_M1", direction="FORWARD"))
                   and rejects(lambda: mm.build_moving_load_line_cases(
                       [veh], [mcase, mcase2], label="E1_M1", direction="FORWARD",
                       labels_by_case={"NO": "E1_M1"}))
                   and rejects(lambda: mm.build_moving_load_line_cases(
                       [veh], [mcase], direction="FORWARD",
                       labels_by_case={"NO": "E1_M1"}))
                   and rejects(lambda: mm.build_moving_load_line_cases(
                       [veh], [mcase, mcase2], label="E1_M1", direction="BOTH",
                       name="DUP"))
                   and rejects(lambda: mm.build_moving_load_line_cases(
                       [veh], [mcase], label="E1_M1", direction="BOTH",
                       expand_both=False))))
    checks.append(("2D 入口拒绝未知车辆与非有限接触长度",
                   rejects(lambda: mm.build_line_case(
                       veh.model_copy(update={"name": "X"}), mcase,
                       label="E1_M1", direction="FORWARD"))
                   and rejects(lambda: mm.build_line_case(
                       veh, mcase, label="E1_M1", direction="FORWARD",
                       contact_length_m=float("inf")))
                   and rejects(lambda: mm.build_line_case(
                       veh, mcase, label="E1_M1", direction="FORWARD", lane=0))
                   and rejects(lambda: mm.build_line_case(
                       veh, mcase, label="E1_M1", direction="FORWARD", lane=True))))

    # ---- Midas → 2D 多车道车辆分组 -----------------------------------
    grp_sync = mm.build_line_group(
        veh, mcase, label="E1_M1", direction="FORWARD", mode="synchronous",
        lane_ids=[2, 3], lane_indices=[0, 1], step_m=0.25, speed_mps=5.0,
        contact_length_m=0.5, contact_order=4)
    checks.append(("Midas→2D 同步分组：显式内核 lane_ids/ITEMS 下标/轴载折减",
                   grp_sync.__class__.__name__ == "MovingLoadLaneGroup2D"
                   and grp_sync.mode == "synchronous"
                   and grp_sync.label == "E1_M1"
                   and [c.lane for c in grp_sync.lanes] == [2, 3]
                   and [c.name for c in grp_sync.lanes] == ["C_L2", "C_L3"]
                   and [sum(a.load for a in c.axles) for c in grp_sync.lanes]
                   == [200.0, 180.0]
                   and all(abs(c.step_m - 0.25) < 1e-12 for c in grp_sync.lanes)
                   and all(c.contact_order == 4 for c in grp_sync.lanes)))
    grp_both = mm.build_line_groups(
        veh, mcase, label="E1_M1", direction="BOTH", mode="independent",
        lane_ids=[4, 5], lane_indices=[0, 1])
    checks.append(("Midas→2D 分组 BOTH 展开双向且保持独立模式",
                   [g.name for g in grp_both] == ["C_FWD", "C_BWD"]
                   and all(g.mode == "independent" for g in grp_both)
                   and all([c.lane for c in g.lanes] == [4, 5] for g in grp_both)
                   and [g.lanes[0].direction for g in grp_both]
                   == ["FORWARD", "BACKWARD"]))
    grp_batch = mm.build_moving_load_line_groups(
        [veh], [mcase], label="E1_M1", direction="FORWARD",
        mode="independent", lane_ids=[2, 3], lane_indices=[0, 1])
    grp_single = mm.build_line_group(
        veh, mcase, label="E1_M1", direction="FORWARD", mode="independent",
        lane_ids=[2, 3], lane_indices=[0, 1])
    checks.append(("Midas→2D 分组批量入口与单车入口同源",
                   len(grp_batch) == 1
                   and grp_batch[0].model_dump() == grp_single.model_dump()))
    wb_model_g, _ = model_spec_to_bridge(parse_full(
        "40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载", wb_notes), notes=wb_notes)
    wb_dat_g = wb_model_g.to_dat()
    wb_cfg_g = wc.default_config()
    wb_cfg_g["moving_load"]["groups"] = [grp_sync.model_dump(mode="json")]
    wb_rep_g = wc.apply_config(SimpleNamespace(model=wb_model_g), wb_cfg_g)
    checks.append(("Midas→2D 分组经工作台 groups JSON 往返且不写 .dat",
                   not wb_rep_g["errors"]
                   and len(wb_model_g.moving_load_groups) == 1
                   and wb_model_g.moving_load_groups[0].mode == "synchronous"
                   and [c.lane for c in wb_model_g.moving_load_groups[0].lanes]
                   == [2, 3]
                   and wb_model_g.to_dat() == wb_dat_g))
    curve_g = {"kind": "FORCE", "meta": {"elem": "2", "comp": "M", "end": "2"},
               "s": [0.0, 1.0, 2.0, 3.0, 4.0], "eta": [0.0, 1.0, 2.0, 1.0, 0.0],
               "max": 2.0, "min": 0.0, "smax": 2.0, "smin": 0.0}
    grp_run = vl.moving_load_group_response(
        {2: {"E1_M1": curve_g}, 3: {"E1_M1": curve_g}}, grp_sync)
    checks.append(("Midas→2D 分组端到端扫描：同步合计 200+180=380 N",
                   close(grp_run["max_N"], 380.0)
                   and grp_run["simultaneous_positions"] is True
                   and [l["lane"] for l in grp_run["lanes"]] == [2, 3]
                   and close(grp_run["lanes"][1]["max_N"], 180.0)))
    checks.append(("Midas→2D 分组拒绝缺失/重复 lane_ids、长度不符/非法模式",
                   rejects(lambda: mm.build_line_group(
                       veh, mcase, label="E1_M1", direction="FORWARD",
                       mode="synchronous", lane_ids=[2]))
                   and rejects(lambda: mm.build_line_group(
                       veh, mcase, label="E1_M1", direction="FORWARD",
                       lane_ids=[2, 2]))
                   and rejects(lambda: mm.build_line_group(
                       veh, mcase, label="E1_M1", direction="FORWARD",
                       lane_ids=[2, 3], lane_indices=[0]))
                   and rejects(lambda: mm.build_line_group(
                       veh, mcase, label="E1_M1", direction="FORWARD",
                       mode="parallel", lane_ids=[2, 3]))
                   and rejects(lambda: mm.build_line_groups(
                       veh, mcase, label="E1_M1", direction="BOTH",
                       lane_ids=[2, 3], expand_both=False))))

    # ---- 负例 ----
    checks.append(("标准车辆拒绝", rejects(lambda: mm.parse_vehicles({
        "MVHL": {"Assign": {"1": {**vp["MVHL"]["Assign"]["1"],
                                  "VEHICLE_LOAD_NUM": 1}}}}))))
    checks.append(("非 Truck 类型拒绝", rejects(lambda: mm.parse_vehicles({
        "MVHL": {"Assign": {"1": {**vp["MVHL"]["Assign"]["1"],
         "VEH_CN": {"TRUCK_TYPE": 5, "LOAD_ITEMS": []}}}}}))))
    checks.append(("横向优化拒绝", rejects(lambda: mm.parse_surface_lanes({
        "SLAN": {"Assign": {"1": {**lp["SLAN"]["Assign"]["1"],
                                  "bOPTIMIZE": True}}}}))))
    checks.append(("斜交车道拒绝", rejects(lambda: mm.parse_surface_lanes({
        "SLAN": {"Assign": {"1": {**lp["SLAN"]["Assign"]["1"],
                                  "SKEW_END": 2.0}}}}))))
    checks.append(("变偏移车道拒绝", rejects(lambda: mm.parse_surface_lanes({
        "SLAN": {"Assign": {"1": {**lp["SLAN"]["Assign"]["1"], "LANE_ITEMS": [
            {"NODE": 1, "OFFSET": 0.0}, {"NODE": 2, "OFFSET": 1.0}]}}}}))))
    checks.append(("车道系数长度拒绝", rejects(lambda: mm.parse_moving_load_cases({
        "MVLDTR": {"Assign": {"1": {**cp["MVLDTR"]["Assign"]["1"],
                                    "NUM_LANE": 3}}}}))))

    # ---- 影响面插值与 1D 退化 ----
    fx = [0.0, 1.0, 2.0, 1.0, 0.0]
    surf = is2.InfluenceSurface2D(
        x=[0.0, 1.0, 2.0, 3.0, 4.0], y=[-2.0, 0.0, 2.0],
        eta=[[a * b for b in (0.5, 1.0, 0.5)] for a in fx])
    checks.append(("双线性插值", close(surf.eta_at(1.5, 1.0), 1.125)))
    checks.append(("网格外取零", surf.eta_at(-1.0, 0.0) == 0.0
                   and surf.eta_at(3.0, 8.0) == 0.0))
    checks.append(("非递增网格拒绝", rejects(lambda: is2.InfluenceSurface2D(
        x=[0.0, 1.0, 1.0], y=[0.0], eta=[[0.0], [1.0], [2.0]]))))
    curve = {"s": [0.0, 1.0, 2.0, 3.0, 4.0],
             "eta": [0.0, 1.0, 2.0, 1.0, 0.0]}
    line = is2.surface_from_line(curve)
    lc = is2.SurfaceVehicleCase(
        name="D", axles=[is2.SurfaceAxle(load_N=100.0),
                         is2.SurfaceAxle(load_N=100.0, dx_m=1.0)],
        step_x_m=0.5, step_y_m=0.5, scan_y=False)
    rd = is2.scan_surface(line, lc)
    r1 = vl.moving_load_response(curve, vl.MovingLoadCase2D(
        name="D", label="D", step_m=0.5,
        axles=[vl.Axle2D(load=100.0), vl.Axle2D(load=100.0, offset=1.0)]))
    checks.append(("单列退化峰值一致", close(rd["max_N"], r1["max_N"])))
    checks.append(("单列退化 Tracer 逐值一致",
                   len(rd["tracer"]) == len(r1["tracer"])
                   and all(close(a[0], b[0]) and close(a[2], b[2])
                           for a, b in zip(rd["tracer"], r1["tracer"]))))
    checks.append(("结果自检", is2.validate_surface_result(rd) == []))

    # ---- 零污染 ----
    from nl_parser import parse_full
    from nl_to_bridge import model_spec_to_bridge
    notes: list[str] = []
    ms = parse_full("40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载", notes)
    spec, _ = model_spec_to_bridge(ms, notes=notes)
    dat = spec.to_dat()
    _ = mm.build_surface_case(veh, lane, mcase, direction="FORWARD")
    _ = is2.scan_surface(surf, lc)
    checks.append(("解析/扫描不改 .dat", spec.to_dat() == dat))
    checks.append(("默认 .dat 无移动荷载段", "MVLD" not in dat
                   and "INFLUENCE" not in dat))
    checks.append(("真跑脚本存在", LIVE.is_file()))

    # ---- 可选真跑证据 ----
    if EVIDENCE.exists():
        ev = json.loads(EVIDENCE.read_text(encoding="utf-8"))
        s = ev.get("summary", {})
        checks.append(("证据 43/43 全绿", s.get("pass") == 43
                       and s.get("total") == 43 and not s.get("failed")))
        checks.append(("证据误差 ≤1e-9",
                       float(s.get("worst_rel", 1.0)) <= 1e-9))
        th, fem = ev.get("theory", {}), ev.get("fem", {})
        for key in ("single_axle_peak_N", "two_axle_peak_N",
                    "lateral_two_axle_peak_N", "midas_vehicle_peak_N",
                    "lane_factor_peak_N", "split_wheel_peak_N"):
            checks.append((f"证据锚点 {key}", close(fem.get(key), th.get(key))))
        kern = fem.get("kernel_1d_evidence", {})
        checks.append(("内核影响线真跑证据", kern.get("status") == "ok"
                       and close(kern.get("surface_peak_N"),
                                 kern.get("line_peak_N"))
                       and kern.get("points", 0) > 2))
        checks.append(("端点证据齐备", len(ev.get("endpoints_registered", [])) >= 8))
    else:
        checks.append(("移动荷载真跑证据 SKIP（本地文件缺失）", True))

    bad = [name for name, ok in checks if not ok]
    if bad:
        print("FAIL verify_midas_moving_load:", ", ".join(bad))
        return 1
    print(f"PASS verify_midas_moving_load: {len(checks)}/{len(checks)} "
          "端点登记、口径解析、二维扫描、负例与可选真跑证据均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
