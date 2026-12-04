#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""G05 Midas 移动荷载数据口径层 + 2D 影响面守卫（离线）。

检查官方端点登记、显式单位/间距口径、轴列与车面解析、二维插值与退化一致性、
负例拒绝、默认零污染；``out/midas_moving_load_result.json`` 存在时锁定解析
锚点与内核影响线真跑证据。不调用 Midas API，不宣称 FEM≡Midas 移动荷载一致。
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for p in (ROOT, HERE):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import influence_surface_2d as is2  # noqa: E402
import midas_moving_load_transfer as mm  # noqa: E402
import vehicle_load_2d as vl  # noqa: E402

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
