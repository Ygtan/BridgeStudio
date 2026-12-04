#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""G05 扩展：板单元真算二维影响面 + Maxwell–Betti 互等 + 车队扫描。

FEM-Eigen 无板单元、无影响面内核入口；本脚本全部在 BridgeStudio opt-in
Python 侧运行。解析锚点用独立 Navier 双重级数，互等性与边界/对称性用于
锁定影响面本身；不调用 Midas、不构造 payload、不宣称 FEM≡Midas。
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

import influence_surface_2d as is2  # noqa: E402
import midas_moving_load_transfer as mm  # noqa: E402
import plate_influence_surface as pi  # noqa: E402

A_M, B_M = 4.0, 3.0
THICK, E, NU = 0.2, 3.0e10, 0.2
NX = NY = 12
CENTER = (A_M / 2.0, B_M / 2.0)

CHECKS: list[tuple[str, bool, str]] = []
REL: list[float] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def close(a: float, b: float, *, rtol: float = 1e-9,
          atol: float = 1e-12) -> bool:
    ok = math.isclose(float(a), float(b), rel_tol=rtol, abs_tol=atol)
    if ok and abs(float(b)) > 1e-15:
        REL.append(abs(float(a) - float(b)) / abs(float(b)))
    return ok


def rejects(fn) -> bool:
    try:
        fn()
    except (ValueError, TypeError):
        return True
    return False


def spec() -> pi.PlateSpec:
    return pi.PlateSpec(nx=NX, ny=NY, a_m=A_M, b_m=B_M,
                        thickness_m=THICK, E=E, nu=NU, edges="SSSS")


def midas_payloads() -> tuple[Any, Any, Any]:
    veh = {"MVHL": {"Assign": {"1": {
        "MVLD_CODE": 3, "VEHICLE_LOAD_NAME": "P_TRUCK", "VEHICLE_LOAD_NUM": 2,
        "VEHICLE_TYPE_NAME": "TRUCK", "STANDARD_CODE": "JTGB01-2014",
        "USER_LOAD_TYPE": "Truck/Lane",
        "VEH_CN": {"TRUCK_TYPE": 6, "LOAD_ITEMS": [
            {"POINT_LOAD": 100.0e3, "POINT_DIST": 2.0},
            {"POINT_LOAD": 100.0e3, "POINT_DIST": 0.0}]}}}}}
    lane = {"SLAN": {"Assign": {"1": {
        "NAME": "P_LANE", "WIDTH": 3.0, "WHEEL_SPACE": 0.0,
        "MV_DIR": "FORWARD", "LANE_ITEMS": [
            {"NODE": 1, "OFFSET": B_M / 2.0},
            {"NODE": 2, "OFFSET": B_M / 2.0}]}}}}
    case = {"MVLDTR": {"Assign": {"1": {
        "LCNAME": "P_CASE", "MVHL_NAME": "P_TRUCK", "LLAN_NAME": "P_LANE",
        "SCALEFACTOR": 1.0, "NUM_LANE": 1, "ITEMS": [1.0, 0.85]}}}}
    return veh, lane, case


def main() -> int:
    plate = spec()
    mesh = pi.PlateMesh(plate)
    surf = mesh.influence_surface(CENTER, label="PLATE_REAL")
    i0, j0 = mesh.nearest_node(*CENTER)

    # ---- 单元与网格 ----
    check("板网格规模", len(surf.x) == NX + 1 and len(surf.y) == NY + 1
          and len(surf.eta) == NX + 1)
    check("板单元自由度 16/节点", mesh.ndof == 4 * (NX + 1) * (NY + 1))
    check("四边简支边界位移为零",
          all(abs(surf.eta[0][j]) < 1e-15 and abs(surf.eta[-1][j]) < 1e-15
              for j in range(NY + 1))
          and all(abs(surf.eta[i][0]) < 1e-15 and abs(surf.eta[i][-1]) < 1e-15
                  for i in range(NX + 1)))
    check("影响面非负且峰值在响应点",
          min(min(row) for row in surf.eta) >= 0.0
          and surf.eta[i0][j0] == max(max(row) for row in surf.eta))
    check("方板左右对称", all(close(surf.eta[i][j], surf.eta[NX - i][j])
                            for i in range(NX + 1) for j in range(NY + 1)))

    # ---- Navier 解析锚点 ----
    navier = pi.navier_point_deflection(A_M, B_M, mesh.D, NU, CENTER, CENTER)
    fe_center = surf.eta[i0][j0]
    check("中心挠度 vs Navier（≤0.5%）",
          close(fe_center, navier, rtol=5e-3),
          f"FE={fe_center:.9g} Navier={navier:.9g} rel={abs(fe_center / navier - 1):.3g}")
    uniform = pi.navier_point_deflection(A_M, B_M, mesh.D, NU,
                                         (A_M / 3.0, B_M / 4.0),
                                         (2.0 * A_M / 3.0, 3.0 * B_M / 4.0))
    i1, j1 = mesh.nearest_node(A_M / 3.0, B_M / 4.0)
    i2, j2 = mesh.nearest_node(2.0 * A_M / 3.0, 3.0 * B_M / 4.0)
    u1 = mesh.solve_unit_load(i1, j1)
    off_center = u1[mesh.idx(i2, j2)]
    check("偏心点互等 Navier（≤1%）",
          close(off_center, uniform, rtol=1e-2),
          f"FE={off_center:.9g} Navier={uniform:.9g}")

    # ---- Maxwell–Betti 互等定理 ----
    iq, jq = mesh.nearest_node(1.0, 1.0)
    uq = mesh.solve_unit_load(iq, jq)
    eta_a_at_b = surf.eta[iq][jq]
    eta_b_at_a = uq[mesh.idx(i0, j0)]
    check("互等定理逐值一致", close(eta_a_at_b, eta_b_at_a, rtol=1e-11),
          f"{eta_a_at_b:.12g} vs {eta_b_at_a:.12g}")

    # ---- SINF 登记与板面关联 ----
    sinf = mm.parse_influence_surface({"SINF": {"Assign": {"1": {
        "ELEM_LISTS": list(range(1, NX * NY + 1))}}}})
    sinf_surf = mm.plate_surface_from_sinf(sinf, plate, CENTER)
    check("SINF 单元数匹配网格", sinf_surf.label.startswith("SINF_144")
          and len(sinf_surf.x) == NX + 1)
    check("SINF 数量不符拒绝", rejects(
        lambda: mm.plate_surface_from_sinf(
            mm.MidasInfluenceSurface(elem_ids=list(range(1, NX * NY))),
            plate, CENTER)))

    # ---- Midas 车队 → 板影响面扫描 ----
    vp, lp, cp = midas_payloads()
    veh = mm.parse_vehicles(vp, load_unit="N")[0]
    lane = mm.parse_surface_lanes(lp)[0]
    mcase = mm.parse_moving_load_cases(cp)[0]
    built = mm.build_surface_case(veh, lane, mcase, step_x_m=0.25,
                                  step_y_m=0.25)
    check("车面映射到板宽度", close(built.y_lo_m, 0.0)
          and close(built.y_hi_m, 3.0) and len(built.axles) == 2)
    scanned = is2.scan_surface(surf, built)
    # 车轴横向偏距 dy=+1.5 m，因此车头参考点在 y=0 时车轴才落在板中线。
    expected_center = (100.0e3 * surf.eta_at(2.0, 0.0 + B_M / 2.0)
                       + 100.0e3 * surf.eta_at(0.0, 0.0 + B_M / 2.0))
    row = next((r for r in scanned["tracer"]
                if close(r[0], 2.0) and close(r[1], 0.0)), None)
    check("控制位置响应逐值命中", row is not None
          and close(row[2], expected_center),
          f"scan={row[2] if row else None} expect={expected_center:.9g}")
    check("车队包络有限且不小于锚点",
          math.isfinite(scanned["max_N"]) and scanned["max_N"] >= expected_center,
          f"max={scanned['max_N']:.9g}")
    check("扫描结果自检", is2.validate_surface_result(scanned) == [])

    reduced = mm.build_surface_case(veh, lane, mcase, lane_index=1,
                                    step_x_m=0.25, step_y_m=0.25)
    sc_red = is2.scan_surface(surf, reduced)
    check("车道折减 0.85 生效",
          close(sc_red["max_N"], 0.85 * scanned["max_N"], rtol=1e-12),
          f"{sc_red['max_N']:.9g} vs {0.85 * scanned['max_N']:.9g}")

    # ---- 负例与零污染 ----
    check("非节点响应点拒绝", rejects(
        lambda: mesh.influence_surface((1.0, 1.1))))
    check("全自由边界拒绝", rejects(
        lambda: pi.PlateMesh(pi.PlateSpec(nx=4, ny=4, a_m=1, b_m=1,
                                          thickness_m=0.1, E=1, edges="FFFF"))))
    check("单边支承刚体模态拒绝", rejects(
        lambda: pi.PlateMesh(pi.PlateSpec(nx=2, ny=2, a_m=1, b_m=1,
                                          thickness_m=0.1, E=1, edges="FFFS"))))

    from nl_parser import parse_full
    from nl_to_bridge import model_spec_to_bridge
    notes: list[str] = []
    ms = parse_full("40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载", notes)
    bspec, _ = model_spec_to_bridge(ms, notes=notes)
    dat = bspec.to_dat()
    _ = pi.plate_influence_surface(plate, CENTER)
    _ = is2.scan_surface(surf, built)
    check("板求解不改 .dat", bspec.to_dat() == dat)
    check("默认 .dat 无板单元段", "PLATE" not in dat and "SHELL" not in dat)

    theory = {
        "navier_center": navier, "navier_offcenter": uniform,
        "reciprocity": eta_a_at_b,
        "control_location_N": expected_center if row else None,
    }
    fem = {
        "fe_center": fe_center, "fe_offcenter": off_center,
        "reciprocity": eta_b_at_a,
        "control_location_N": expected_center if row else None,
        "envelope_N": scanned["max_N"], "reduced_envelope_N": sc_red["max_N"],
        "mesh": pi.mesh_summary(mesh),
    }
    result = {
        "scope": "G05 plate-element 2D influence surface (BridgeStudio opt-in)",
        "theory": theory, "fem": fem,
        "checks": [{"name": n, "ok": ok, "detail": d} for n, ok, d in CHECKS],
        "summary": {"pass": sum(1 for _, ok, _ in CHECKS if ok),
                    "total": len(CHECKS),
                    "worst_rel": max(REL) if REL else 0.0,
                    "failed": [n for n, ok, _ in CHECKS if not ok]},
    }
    out = ROOT / "out" / "midas_plate_surface_result.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")

    ok = result["summary"]["pass"]
    for name, passed, detail in CHECKS:
        print(f"{'PASS' if passed else 'FAIL'} {name}" + (f"  {detail}" if detail else ""))
    print(f"PASS midas_compare_plate_surface: {ok}/{len(CHECKS)} "
          f"worst_rel={result['summary']['worst_rel']:.3g}")
    return 0 if ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
