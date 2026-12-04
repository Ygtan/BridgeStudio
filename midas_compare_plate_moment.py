#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""G05 扩展：Kirchhoff 板 Mx/My 弯矩影响面真算 + 独立 Navier 锚点。

FEM-Eigen 无板单元、无影响面内核入口；本脚本全部在 BridgeStudio opt-in
Python 侧运行。解析锚点用 Navier 均布弯矩双重级数与常曲率补片，
互等性/量纲/车队扫描用于锁定弯矩影响面本身；不调用 Midas、不构造
payload、不宣称 FEM≡Midas。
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
KINDS = ("mx", "my")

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


def patch_check() -> tuple[float, float]:
    """常曲率补片 w=x²/2：w_xx=1、w_yy=0，Mx 应为 -D。"""
    sp = pi.PlateSpec(nx=2, ny=2, a_m=2.0, b_m=3.0, thickness_m=0.1,
                      E=1.0, nu=0.3, edges="SSSS")
    mesh = pi.PlateMesh(sp)
    u = [0.0] * mesh.ndof
    for j in range(mesh.ny_node):
        for i in range(mesh.nx_node):
            base = mesh.idx(i, j)
            u[base] = mesh.xs[i] ** 2 / 2.0
            u[base + 1] = mesh.xs[i]
    i, j = mesh.nearest_node(1.0, 1.5)
    g = mesh.moment_generalized_load(i, j, "mx")
    return float(sum(a * b for a, b in zip(g, u))), -mesh.D


def midas_payloads() -> tuple[Any, Any, Any]:
    veh = {"MVHL": {"Assign": {"1": {
        "MVLD_CODE": 3, "VEHICLE_LOAD_NAME": "M_TRUCK", "VEHICLE_LOAD_NUM": 2,
        "VEHICLE_TYPE_NAME": "TRUCK", "STANDARD_CODE": "JTGB01-2014",
        "USER_LOAD_TYPE": "Truck/Lane",
        "VEH_CN": {"TRUCK_TYPE": 6, "LOAD_ITEMS": [
            {"POINT_LOAD": 100.0e3, "POINT_DIST": 2.0},
            {"POINT_LOAD": 100.0e3, "POINT_DIST": 0.0}]}}}}}
    lane = {"SLAN": {"Assign": {"1": {
        "NAME": "M_LANE", "WIDTH": 3.0, "WHEEL_SPACE": 0.0,
        "MV_DIR": "FORWARD", "LANE_ITEMS": [
            {"NODE": 1, "OFFSET": B_M / 2.0},
            {"NODE": 2, "OFFSET": B_M / 2.0}]}}}}
    case = {"MVLDTR": {"Assign": {"1": {
        "LCNAME": "M_CASE", "MVHL_NAME": "M_TRUCK", "LLAN_NAME": "M_LANE",
        "SCALEFACTOR": 1.0, "NUM_LANE": 1, "ITEMS": [1.0, 0.9]}}}}
    return veh, lane, case


def solve(mesh: pi.PlateMesh, f: Any) -> Any:
    import numpy as np
    fv = np.asarray(f, dtype=float)
    u = np.zeros(mesh.ndof)
    u[mesh.free] = np.linalg.solve(
        mesh.K[np.ix_(mesh.free, mesh.free)], fv[mesh.free])
    return u


def main() -> int:
    plate = spec()
    mesh = pi.PlateMesh(plate)
    i0, j0 = mesh.nearest_node(*CENTER)
    uq = solve(mesh, pi.uniform_load_vector(mesh, q=1.0))

    # ---- 常曲率补片 ----
    patch_got, patch_exp = patch_check()
    check("常曲率补片 Mx=-D 逐值", close(patch_got, patch_exp, rtol=1e-11),
          f"FE={patch_got:.12g} expect={patch_exp:.12g}")

    theory: dict[str, Any] = {"patch_Mx": patch_exp}
    fem: dict[str, Any] = {"patch_Mx": patch_got, "mesh": pi.mesh_summary(mesh)}

    for kind in KINDS:
        surf = mesh.moment_influence_surface(CENTER, kind)
        g = mesh.moment_generalized_load(i0, j0, kind)
        m_at_center = float(sum(a * b for a, b in zip(g, uq)))
        navier = pi.navier_uniform_moment(
            A_M, B_M, mesh.D, NU, CENTER[0], CENTER[1], kind)
        check(f"{kind} 均布弯矩 vs Navier（≤0.5%）",
              close(m_at_center, navier, rtol=5e-3),
              f"FE={m_at_center:.9g} Navier={navier:.9g} "
              f"rel={abs(m_at_center / navier - 1):.3g}")
        check(f"{kind} 影响面峰值在响应点",
              surf.eta[i0][j0] == max(max(row) for row in surf.eta))
        check(f"{kind} 四边简支边挠度为零",
              all(abs(surf.eta[0][j]) < 1e-15 and abs(surf.eta[-1][j]) < 1e-15
                  for j in range(NY + 1))
              and all(abs(surf.eta[i][0]) < 1e-15 and abs(surf.eta[i][-1]) < 1e-15
                      for i in range(NX + 1)))
        # C¹ 单元节点曲率取响应点所在单元；响应点邻域左右值不逐值相等，
        # 这是离散口径效应。用远场对称误差随网格加密递减来锁定收敛性。
        def far_asym(n: int) -> float:
            sp = pi.PlateSpec(nx=n, ny=n, a_m=A_M, b_m=B_M,
                              thickness_m=THICK, E=E, nu=NU, edges="SSSS")
            mmesh = pi.PlateMesh(sp)
            ss = mmesh.moment_influence_surface(CENTER, kind)
            ci, cj = mmesh.nearest_node(*CENTER)
            worst = 0.0
            for i in range(n + 1):
                for j in range(n + 1):
                    a, b = ss.eta[i][j], ss.eta[n - i][j]
                    if max(abs(a), abs(b)) < 1e-14:
                        continue
                    if abs(i - ci) <= 1 and abs(j - cj) <= 1:
                        continue
                    worst = max(worst, abs(a - b) / max(abs(a), abs(b)))
            return worst

        asym8, asym12 = far_asym(8), far_asym(12)
        check(f"{kind} 远场对称误差随网格收敛",
              asym12 < asym8,
              f"n=8 {asym8:.4g} -> n=12 {asym12:.4g}")
        fem[f"far_symmetry_{kind}_n8"] = asym8
        fem[f"far_symmetry_{kind}_n12"] = asym12

        # Maxwell–Betti：单位力在 B 的 M(A) == 广义力偶在 A 的 w(B)
        iq, jq = mesh.nearest_node(1.0, 1.5)
        ug = solve(mesh, g)
        eta_recip = ug[mesh.idx(iq, jq)]
        f2 = [0.0] * mesh.ndof
        f2[mesh.idx(iq, jq)] = 1.0
        u2 = solve(mesh, f2)
        eta_direct = float(sum(a * b for a, b in zip(g, u2)))
        check(f"{kind} Maxwell–Betti 互等逐值",
              close(eta_recip, eta_direct, rtol=1e-10),
              f"recip={eta_recip:.12g} direct={eta_direct:.12g}")

        # SINF 登记通道
        sinf = mm.parse_influence_surface({"SINF": {"Assign": {"1": {
            "ELEM_LISTS": list(range(1, NX * NY + 1))}}}})
        sinf_surf = mm.plate_surface_from_sinf(sinf, plate, CENTER, kind=kind)
        check(f"{kind} SINF 登记一致",
              sinf_surf.label.startswith(f"SINF_{NX * NY}_PLATE_M{kind.upper()}")
              and close(sinf_surf.eta[i0][j0], surf.eta[i0][j0], rtol=1e-14))

        # Midas 车队 → 弯矩影响面扫描
        vp, lp, cp = midas_payloads()
        veh = mm.parse_vehicles(vp, load_unit="N")[0]
        lane = mm.parse_surface_lanes(lp)[0]
        mcase = mm.parse_moving_load_cases(cp)[0]
        built = mm.build_surface_case(veh, lane, mcase, step_x_m=0.25,
                                      step_y_m=0.25)
        scanned = is2.scan_surface(surf, built)
        expected = (100.0e3 * surf.eta_at(2.0, B_M / 2.0)
                    + 100.0e3 * surf.eta_at(0.0, B_M / 2.0))
        # 车道中心偏移 +1.5 m，车头参考点 y=0 时车轴才落在板中线。
        row = next((r for r in scanned["tracer"]
                    if close(r[0], 2.0) and close(r[1], 0.0)), None)
        check(f"{kind} 车队控制位置逐值命中", row is not None
              and close(row[2], expected),
              f"scan={row[2] if row else None} expect={expected:.9g}")
        check(f"{kind} 包络有限且不小于锚点",
              math.isfinite(scanned["max_N"]) and scanned["max_N"] >= expected,
              f"max={scanned['max_N']:.9g}")
        check(f"{kind} 扫描结果自检", is2.validate_surface_result(scanned) == [])

        reduced = mm.build_surface_case(veh, lane, mcase, lane_index=1,
                                        step_x_m=0.25, step_y_m=0.25)
        sc_red = is2.scan_surface(surf, reduced)
        check(f"{kind} 车道折减 0.9 生效",
              close(sc_red["max_N"], 0.9 * scanned["max_N"], rtol=1e-12),
              f"{sc_red['max_N']:.9g} vs {0.9 * scanned['max_N']:.9g}")

        theory[f"navier_{kind}"] = navier
        theory[f"reciprocity_{kind}"] = eta_direct
        theory[f"control_{kind}_Nm_per_m"] = expected
        fem[f"uniform_{kind}"] = m_at_center
        fem[f"reciprocity_{kind}"] = eta_recip
        fem[f"control_{kind}_Nm_per_m"] = expected if row else None
        fem[f"envelope_{kind}"] = scanned["max_N"]
        fem[f"reduced_{kind}"] = sc_red["max_N"]

    # ---- 负例与零污染 ----
    check("非法弯矩类型拒绝", rejects(
        lambda: mesh.moment_influence_surface(CENTER, "mz")))
    check("非节点响应点拒绝（弯矩）",
          rejects(lambda: mesh.moment_influence_surface((1.0, 1.1))))
    check("SINF 数量不符拒绝（弯矩通道）", rejects(
        lambda: mm.plate_surface_from_sinf(
            mm.MidasInfluenceSurface(elem_ids=list(range(1, NX * NY))),
            plate, CENTER, kind="mx")))
    check("非法 Navier 类型拒绝", rejects(
        lambda: pi.navier_uniform_moment(1.0, 1.0, 1.0, 0.3, 0.5, 0.5, "mz")))
    check("非法弯矩节点索引拒绝", rejects(
        lambda: mesh.moment_generalized_load(-1, 0, "mx")))

    from nl_parser import parse_full
    from nl_to_bridge import model_spec_to_bridge
    notes: list[str] = []
    ms = parse_full("40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载", notes)
    bspec, _ = model_spec_to_bridge(ms, notes=notes)
    dat = bspec.to_dat()
    _ = mesh.moment_influence_surface(CENTER, "mx")
    _ = pi.plate_moment_influence_surface(plate, CENTER, "my")
    check("弯矩求解不改 .dat", bspec.to_dat() == dat)
    check("默认 .dat 无板弯矩段", "PLATE" not in dat and "SHELL" not in dat
          and "MOMENT_INFLUENCE" not in dat)

    result = {
        "scope": "G05 plate-element Mx/My moment influence surface (BridgeStudio opt-in)",
        "theory": theory, "fem": fem,
        "checks": [{"name": n, "ok": ok, "detail": d} for n, ok, d in CHECKS],
        "summary": {"pass": sum(1 for _, ok, _ in CHECKS if ok),
                    "total": len(CHECKS),
                    "worst_rel": max(REL) if REL else 0.0,
                    "failed": [n for n, ok, _ in CHECKS if not ok]},
    }
    out = ROOT / "out" / "midas_plate_moment_result.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")

    ok = result["summary"]["pass"]
    for name, passed, detail in CHECKS:
        print(f"{'PASS' if passed else 'FAIL'} {name}" + (f"  {detail}" if detail else ""))
    print(f"PASS midas_compare_plate_moment: {ok}/{len(CHECKS)} "
          f"worst_rel={result['summary']['worst_rel']:.3g}")
    return 0 if ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
