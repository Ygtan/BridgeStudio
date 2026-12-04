#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""G05：Midas 移动荷载数据口径层 + 二维影响面 opt-in 扫描对拍。

不调用 Midas API、不构造 Midas payload、不宣称 FEM≡Midas 移动荷载结果一致。
解析锚点来自可手算的二维可分离影响面；"真跑"证据取自 FEM-Eigen 内核
已写出的单位荷载影响线基线，经单列抬升后由二维层扫描，与 1D 同链逐值对齐。
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent
FEM = ROOT.parent / "FEM-Eigen"
sys.path.insert(0, str(ROOT))

import influence_surface_2d as is2
import midas_moving_load_transfer as mm
import vehicle_load_2d as vl

CHECKS: list[tuple[str, bool, str]] = []
REL: list[float] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def close(a: float, b: float, *, rtol: float = 1e-12,
          atol: float = 1e-9) -> bool:
    ok = math.isclose(float(a), float(b), rel_tol=rtol, abs_tol=atol)
    if ok and abs(b) > 1e-12:
        REL.append(abs(float(a) - float(b)) / abs(float(b)))
    return ok


def raises(fn, exc=Exception) -> bool:
    try:
        fn()
    except exc:
        return True
    return False


def separable_surface() -> is2.InfluenceSurface2D:
    """eta(x,y)=eta_x(x)·eta_y(y)，eta_x=[0,1,2,1,0]，eta_y=[0.5,1,0.5]。"""
    fx = [0.0, 1.0, 2.0, 1.0, 0.0]
    fy = [0.5, 1.0, 0.5]
    return is2.InfluenceSurface2D(
        label="ANALYTIC", x=[0.0, 1.0, 2.0, 3.0, 4.0],
        y=[-2.0, 0.0, 2.0],
        eta=[[a * b for b in fy] for a in fx])


def vehicle_payload(loads: tuple[float, float] = (100.0, 100.0),
                    dists: tuple[float, float] = (2.0, 0.0)) -> dict[str, Any]:
    return {"MVHL": {"Assign": {"1": {
        "MVLD_CODE": 3, "VEHICLE_LOAD_NAME": "V_TEST", "VEHICLE_LOAD_NUM": 2,
        "VEHICLE_TYPE_NAME": "USER_TRUCK", "STANDARD_CODE": "JTGB01-2014",
        "USER_LOAD_TYPE": "Truck/Lane",
        "VEH_CN": {"TRUCK_TYPE": 6, "LOAD_ITEMS": [
            {"POINT_LOAD": loads[0], "POINT_DIST": dists[0]},
            {"POINT_LOAD": loads[1], "POINT_DIST": dists[1]}]}}}}}


def lane_payload(*, wheel_space: float = 0.0,
                 mv_dir: str = "BOTH") -> dict[str, Any]:
    return {"SLAN": {"Assign": {"1": {
        "NAME": "L_TEST", "WIDTH": 3.0, "WHEEL_SPACE": wheel_space,
        "MV_DIR": mv_dir,
        "LANE_ITEMS": [{"NODE": 1, "OFFSET": 0.0, "SPAN_LENGTH": 4.0},
                       {"NODE": 2, "OFFSET": 0.0, "SPAN_LENGTH": 4.0}]}}}}


def case_payload(*, factors: tuple[float, ...] = (1.0, 0.9, 0.8)) -> dict[str, Any]:
    return {"MVLDTR": {"Assign": {"1": {
        "LCNAME": "C_TEST", "MVHL_NAME": "V_TEST", "LLAN_NAME": "L_TEST",
        "SCALEFACTOR": 1.0, "NUM_LANE": len(factors) - 1,
        "ITEMS": list(factors)}}}}


def main() -> int:
    # -------------------------------------------------- 端点与解析口径
    check("官方端点白名单齐备", all(k in mm.MOVING_LOAD_ENDPOINTS for k in (
        "/db/MVHL", "/db/SLAN", "/db/SLANch", "/db/SINF", "/db/MVLDtr",
        "/db/MVCT", "/db/DYLA")), str(mm.endpoint_names()))
    check("旧错名未被登记", "/db/SPECTR" not in mm.MOVING_LOAD_ENDPOINTS)

    veh = mm.parse_vehicles(vehicle_payload(), load_unit="N", spacing_mode="next")[0]
    check("MVHL 双轴解析", [a.offset_m for a in veh.axles] == [0.0, 2.0]
          and [a.load_N for a in veh.axles] == [100.0, 100.0])
    veh_kn = mm.parse_vehicles(vehicle_payload(), load_unit="kN",
                               spacing_mode="next")[0]
    check("kN→N 显式换算", all(close(a.load_N, 100_000.0)
                              for a in veh_kn.axles))
    veh_mm = mm.parse_vehicles(vehicle_payload(), load_unit="N",
                               length_unit="mm", spacing_mode="next")[0]
    check("mm→m 显式换算", close(veh_mm.axles[1].offset_m, 0.002))
    veh_prev = mm.parse_vehicles(vehicle_payload(dists=(0.0, 2.0)),
                                 load_unit="N", spacing_mode="previous")[0]
    check("previous 间距口径", close(veh_prev.axles[1].offset_m, 2.0))
    veh_cum = mm.parse_vehicles(vehicle_payload(dists=(0.0, 3.0)),
                                load_unit="N", spacing_mode="cumulative")[0]
    check("cumulative 间距口径", close(veh_cum.axles[1].offset_m, 3.0))

    lane = mm.parse_surface_lanes(lane_payload())[0]
    check("SLAN 车面解析", close(lane.width_m, 3.0)
          and close(lane.lane_y_m, 0.0) and lane.mv_dir == "BOTH")
    case = mm.parse_moving_load_cases(case_payload())[0]
    check("MVLDtr 车道系数解析", case.factors == [1.0, 0.9, 0.8])

    sinf = mm.parse_influence_surface({"SINF": {"Assign": {"1": {
        "ELEM_LISTS": [438, 439, 444]}}}})
    check("SINF 只登记单元号", sinf.elem_ids == [438, 439, 444])

    # -------------------------------------------------- 影响面插值锚点
    surf = separable_surface()
    check("双线性插值中心值", close(surf.eta_at(1.5, 1.0), 1.5 * 0.75))
    check("峰值点插值", close(surf.eta_at(2.0, 0.0), 2.0))
    check("网格外取零", surf.eta_at(-1.0, 0.0) == 0.0
          and surf.eta_at(2.0, 9.0) == 0.0)

    # -------------------------------------------------- 二维包络解析锚点
    one = is2.SurfaceVehicleCase(
        name="A1", axles=[is2.SurfaceAxle(load_N=100.0)], step_x_m=0.5,
        step_y_m=0.5, y_lo_m=-2.0, y_hi_m=2.0)
    r1 = is2.scan_surface(surf, one)
    check("单轴二维峰值 = P·ηmax", close(r1["max_N"], 200.0),
          f"{r1['max_N']:.6g}")
    check("单轴控制位置", close(r1["x_max"], 2.0) and close(r1["y_max"], 0.0),
          f"({r1['x_max']}, {r1['y_max']})")

    two = is2.SurfaceVehicleCase(
        name="A2", axles=[is2.SurfaceAxle(load_N=100.0),
                          is2.SurfaceAxle(load_N=100.0, dx_m=1.0)],
        step_x_m=0.5, step_y_m=0.5, y_lo_m=-2.0, y_hi_m=2.0)
    r2 = is2.scan_surface(surf, two)
    check("双轴纵向线性叠加", close(r2["max_N"], 300.0),
          f"{r2['max_N']:.6g}")

    two_lat = is2.SurfaceVehicleCase(
        name="A3", axles=[is2.SurfaceAxle(load_N=100.0),
                          is2.SurfaceAxle(load_N=100.0, dx_m=1.0, dy_m=1.0)],
        step_x_m=0.5, step_y_m=0.5, y_lo_m=-2.0, y_hi_m=2.0)
    r3 = is2.scan_surface(surf, two_lat)
    check("双轴横向偏距叠加", close(r3["max_N"], 275.0),
          f"{r3['max_N']:.6g}")
    check("结果自检无问题", is2.validate_surface_result(r3) == [])

    # -------------------------------------------------- 1D 退化逐值一致
    curve = {"s": [0.0, 1.0, 2.0, 3.0, 4.0],
             "eta": [0.0, 1.0, 2.0, 1.0, 0.0]}
    line = is2.surface_from_line(curve, label="LINE")
    lc = is2.SurfaceVehicleCase(
        name="D1", axles=[is2.SurfaceAxle(load_N=100.0),
                          is2.SurfaceAxle(load_N=100.0, dx_m=1.0)],
        step_x_m=0.5, step_y_m=0.5, scan_y=False)
    rd = is2.scan_surface(line, lc)
    one_d = vl.moving_load_response(
        curve, vl.MovingLoadCase2D(
            name="D1", label="LINE", step_m=0.5,
            axles=[vl.Axle2D(load=100.0), vl.Axle2D(load=100.0, offset=1.0)]))
    check("单列影响面峰值=1D", close(rd["max_N"], one_d["max_N"]))
    check("单列影响面 Tracer 逐值一致",
          len(rd["tracer"]) == len(one_d["tracer"])
          and all(close(a[0], b[0]) and close(a[2], b[2]) and close(a[3], b[1])
                  for a, b in zip(rd["tracer"], one_d["tracer"])))

    # -------------------------------------------------- Midas 载荷 → 二维工况
    built = mm.build_surface_case(veh, lane, case, direction="FORWARD",
                                  lane_index=0, step_x_m=0.5, step_y_m=0.5)
    rb = is2.scan_surface(surf, built)
    check("Midas 车队映射到二维工况", len(built.axles) == 2
          and built.direction == "FORWARD" and close(built.y_hi_m, 1.5))
    # 轴距 2 m：x=2 时后轴落在 x=0（eta=0），x=3/4 时前轴衰减、后轴抬起。
    # 三角影响线上 1+1 与 0+2 均为 2，故峰值为 100·2=200 N。
    check("Midas 载荷二维峰值", close(rb["max_N"], 200.0)
          and close(rb["total_load_N"], 200.0), f"{rb['max_N']:.6g}")
    reduced = mm.build_surface_case(veh, lane, case, direction="FORWARD",
                                    lane_index=1, split_wheels=False)
    rr = is2.scan_surface(surf, reduced)
    check("ITEMS 车道折减生效", close(rr["max_N"], 0.9 * 200.0),
          f"{rr['max_N']:.6g}")

    lane_w = mm.parse_surface_lanes(lane_payload(wheel_space=1.8))[0]
    split = mm.build_surface_case(veh, lane_w, case, direction="FORWARD",
                                  step_x_m=0.5, step_y_m=0.1)
    check("轮距拆成左右轮", len(split.axles) == 4
          and close(split.axles[0].dy_m, -0.9)
          and close(split.axles[1].dy_m, 0.9))
    rsplit = is2.scan_surface(surf, split)
    eta_wheel = 1.0 - 0.9 / 4.0  # eta_y(±0.9)，线性段 [0,1]→[1,0.5]
    expect_split = 2.0 * 50.0 * 2.0 * eta_wheel
    check("左右轮扫描峰值", close(rsplit["max_N"], expect_split),
          f"{rsplit['max_N']:.6g} vs {expect_split:.6g}")

    # -------------------------------------------------- 真跑证据（内核影响线）
    baseline = (FEM / "tests" / "regression" / "baselines"
                / "verify_influence_influence_lane1.txt")
    real: dict[str, Any] = {"status": "skipped", "path": str(baseline)}
    if baseline.is_file():
        parsed = vl.parse_influence_file(baseline)
        label = next(iter(parsed))
        real_curve = parsed[label]
        real_surface = is2.surface_from_line(real_curve, label=label)
        real_case = is2.SurfaceVehicleCase(
            name="KERNEL", axles=[is2.SurfaceAxle(load_N=100.0e3),
                                  is2.SurfaceAxle(load_N=100.0e3, dx_m=2.0)],
            step_x_m=1.0, step_y_m=1.0, scan_y=False)
        r_real = is2.scan_surface(real_surface, real_case)
        r_ref = vl.moving_load_response(
            real_curve, vl.MovingLoadCase2D(
                name="KERNEL", label=label, step_m=1.0,
                axles=[vl.Axle2D(load=100.0e3),
                       vl.Axle2D(load=100.0e3, offset=2.0)]))
        check("内核影响线基线解析", len(real_curve["s"]) > 2
              and any(v > 0.0 for v in real_curve["eta"]))
        check("真影响线二维层与 1D 同链逐值一致",
              close(r_real["max_N"], r_ref["max_N"]))
        real = {"status": "ok", "path": str(baseline), "label": label,
                "points": len(real_curve["s"]),
                "max_eta": max(real_curve["eta"]),
                "surface_peak_N": r_real["max_N"],
                "line_peak_N": r_ref["max_N"]}
    else:
        check("内核影响线基线缺席（跳过）", True, str(baseline))

    # -------------------------------------------------- 负例
    bad = [
        ("未知间距口径", lambda: mm.parse_vehicles(
            vehicle_payload(), spacing_mode="guess")),
        ("未知荷载单位", lambda: mm.parse_vehicles(
            vehicle_payload(), load_unit="kg")),
        ("标准车辆拒绝", lambda: mm.parse_vehicles({
            "MVHL": {"Assign": {"1": {**vehicle_payload()["MVHL"]["Assign"]["1"],
                                      "VEHICLE_LOAD_NUM": 1}}}})),
        ("非车辆类型拒绝", lambda: mm.parse_vehicles({
            "MVHL": {"Assign": {"1": {**vehicle_payload()["MVHL"]["Assign"]["1"],
                                      "VEH_CN": {"TRUCK_TYPE": 5,
                                                 "LOAD_ITEMS": []}}}}})),
        ("负轴距拒绝", lambda: mm.parse_vehicles(
            vehicle_payload(dists=(-1.0, 0.0)))),
        ("横向优化拒绝", lambda: mm.parse_surface_lanes({
            "SLAN": {"Assign": {"1": {**lane_payload()["SLAN"]["Assign"]["1"],
                                      "bOPTIMIZE": True}}}})),
        ("斜交车道拒绝", lambda: mm.parse_surface_lanes({
            "SLAN": {"Assign": {"1": {**lane_payload()["SLAN"]["Assign"]["1"],
                                      "SKEW_START": 3.0}}}})),
        ("变偏移车道拒绝", lambda: mm.parse_surface_lanes({
            "SLAN": {"Assign": {"1": {**lane_payload()["SLAN"]["Assign"]["1"],
                                      "LANE_ITEMS": [{"NODE": 1, "OFFSET": 0.0},
                                                     {"NODE": 2, "OFFSET": 1.0}]}}}})),
        ("车道系数长度不符", lambda: mm.parse_moving_load_cases({
            "MVLDTR": {"Assign": {"1": {
                **case_payload()["MVLDTR"]["Assign"]["1"], "NUM_LANE": 3}}}})),
        ("BOTH 未指定方向", lambda: mm.build_surface_case(veh, lane, case)),
        ("车辆名不匹配", lambda: mm.build_surface_case(
            veh, lane, mm.parse_moving_load_cases({
                "MVLDTR": {"Assign": {"1": {
                    **case_payload()["MVLDTR"]["Assign"]["1"],
                    "MVHL_NAME": "NO_SUCH"}}}})[0], direction="FORWARD")),
        ("非递增 x 拒绝", lambda: is2.InfluenceSurface2D(
            x=[0.0, 0.0, 1.0], y=[0.0], eta=[[0.0], [0.0], [1.0]])),
        ("eta 列数不符拒绝", lambda: is2.InfluenceSurface2D(
            x=[0.0, 1.0], y=[0.0, 1.0], eta=[[0.0], [1.0]])),
        ("负步长拒绝", lambda: is2.SurfaceVehicleCase(
            name="bad", axles=[is2.SurfaceAxle(load_N=1.0)],
            step_x_m=-1.0, step_y_m=0.5)),
    ]
    for name, fn in bad:
        check(f"负例：{name}", raises(fn, (ValueError, TypeError)))

    # -------------------------------------------------- 零污染
    from nl_parser import parse_full
    from nl_to_bridge import model_spec_to_bridge
    notes: list[str] = []
    ms = parse_full("40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载", notes)
    spec, _ = model_spec_to_bridge(ms, notes=notes)
    before = spec.to_dat()
    _ = mm.parse_vehicles(vehicle_payload())
    _ = mm.parse_surface_lanes(lane_payload())
    _ = mm.parse_moving_load_cases(case_payload())
    _ = mm.build_surface_case(veh, lane, case, direction="FORWARD")
    _ = is2.scan_surface(surf, one)
    after = spec.to_dat()
    check("解析与扫描不改 .dat", before == after)
    check("默认 .dat 无移动荷载段", "MVLD" not in after
          and "INFLUENCE" not in after and "SK=" not in after)

    theory = {
        "single_axle_peak_N": 200.0, "two_axle_peak_N": 300.0,
        "lateral_two_axle_peak_N": 275.0,
        "midas_vehicle_peak_N": 200.0, "lane_factor_peak_N": 180.0,
        "split_wheel_peak_N": expect_split,
        "wheel_eta": eta_wheel,
    }
    fem = {
        "single_axle_peak_N": r1["max_N"], "two_axle_peak_N": r2["max_N"],
        "lateral_two_axle_peak_N": r3["max_N"],
        "midas_vehicle_peak_N": rb["max_N"],
        "lane_factor_peak_N": rr["max_N"],
        "split_wheel_peak_N": rsplit["max_N"],
        "kernel_1d_evidence": real,
    }
    result = {
        "scope": "G05 Midas 移动荷载数据口径层 + 2D 影响面 opt-in 扫描",
        "endpoints_registered": list(mm.endpoint_names()),
        "theory": theory, "fem": fem,
        "checks": [{"name": n, "ok": ok, "detail": d} for n, ok, d in CHECKS],
        "summary": {"pass": sum(1 for _, ok, _ in CHECKS if ok),
                    "total": len(CHECKS),
                    "worst_rel": max(REL) if REL else 0.0,
                    "failed": [n for n, ok, _ in CHECKS if not ok]},
    }
    out = ROOT / "out" / "midas_moving_load_result.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")

    ok = result["summary"]["pass"]
    for name, passed, detail in CHECKS:
        print(f"{'PASS' if passed else 'FAIL'} {name}" + (f"  {detail}" if detail else ""))
    print(f"PASS midas_compare_moving_load: {ok}/{len(CHECKS)} "
          f"worst_rel={result['summary']['worst_rel']:.3g}")
    return 0 if ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
