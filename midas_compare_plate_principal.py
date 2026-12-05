#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""G05 扩展：Kirchhoff 板 Mxy 扭矩 + 主弯矩 M1/M2 + 表面应力影响面。

在 §34/§35 的 16 自由度 Hermite 协调板单元上继续补齐：

* Mxy 广义力偶按 Dmat 第三行 ``D(1-ν)/2 · κxy`` 同口径构造；
* 主弯矩是非线性组合，不能对单张影响面用 Maxwell–Betti，必须对
  Mx/My/Mxy 三张影响面逐位置联合扫描再组合；
* 表面应力 ``σ=6M/h²`` 是线性换算，直接缩放影响面。

解析锚点：常曲率补片 Mxy=-D(1-ν) 逐值、Navier 均布弯矩 Mxy 独立级数、
同一弯矩泛函的 Betti 互等、主弯矩三态闭式、应力纤维公式与车队控制位置
手算逐值。不调用 Midas、不构造 payload、不宣称 FEM≡Midas。
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

import midas_moving_load_transfer as mm  # noqa: E402
import plate_influence_surface as pi  # noqa: E402

A_M, B_M = 4.0, 3.0
THICK, E, NU = 0.2, 3.0e10, 0.2
NX = NY = 12
CENTER = (A_M / 2.0, B_M / 2.0)
OFFCENTER = (1.0, 1.0)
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


def solve(mesh: pi.PlateMesh, f: Any) -> Any:
    import numpy as np
    u = np.zeros(mesh.ndof)
    u[mesh.free] = np.linalg.solve(
        mesh.K[np.ix_(mesh.free, mesh.free)], f[mesh.free])
    return u


def spec() -> pi.PlateSpec:
    return pi.PlateSpec(nx=NX, ny=NY, a_m=A_M, b_m=B_M,
                        thickness_m=THICK, E=E, nu=NU, edges="SSSS")


def patch_mxy() -> tuple[list[float], float]:
    """常曲率补片 ``w=x·y``：w_xy=1，Mxy 应为 -D(1-ν)。"""
    sp = pi.PlateSpec(nx=2, ny=2, a_m=2.0, b_m=3.0, thickness_m=0.1,
                      E=1.0, nu=0.3, edges="SSSS")
    mesh = pi.PlateMesh(sp)
    u = [0.0] * mesh.ndof
    for j in range(mesh.ny_node):
        for i in range(mesh.nx_node):
            base = mesh.idx(i, j)
            u[base] = mesh.xs[i] * mesh.ys[j]
            u[base + 1] = mesh.ys[j]
            u[base + 2] = mesh.xs[i]
            u[base + 3] = 1.0
    got = []
    for i, j in ((0, 0), (1, 1), (2, 2)):
        g = mesh.moment_generalized_load(i, j, "mxy")
        got.append(float(sum(a * b for a, b in zip(g, u))))
    return got, -mesh.D * (1.0 - 0.3)


def midas_payloads() -> tuple[Any, Any, Any]:
    veh = {"MVHL": {"Assign": {"1": {
        "MVLD_CODE": 3, "VEHICLE_LOAD_NAME": "M_TRUCK", "VEHICLE_LOAD_NUM": 2,
        "VEHICLE_TYPE_NAME": "TRUCK", "STANDARD_CODE": "JTGB01-2014",
        "USER_LOAD_TYPE": "Truck/Lane",
        "VEH_CN": {"TRUCK_TYPE": 6, "LOAD_ITEMS": [
            {"POINT_LOAD": 100, "POINT_DIST": 2},
            {"POINT_LOAD": 100, "POINT_DIST": 0}]}}}}}
    lane = {"SLAN": {"Assign": {"1": {
        "NAME": "L1", "WIDTH": 3.0, "WHEEL_SPACE": 0.0, "MV_DIR": "FORWARD",
        "LANE_ITEMS": [{"NODE": 1, "OFFSET": 0.0}]}}}}
    case = {"MVLDTR": {"Assign": {"1": {
        "LCNAME": "C1", "MVHL_NAME": "M_TRUCK", "LLAN_NAME": "L1",
        "SCALEFACTOR": 1.0, "NUM_LANE": 2, "ITEMS": [1.0, 0.9, 0.8]}}}}
    return veh, lane, case


def vehicle_case():
    vp, lp, cp = midas_payloads()
    veh = mm.parse_vehicles(vp, load_unit="kN")[0]
    lane = mm.parse_surface_lanes(lp)[0]
    mcase = mm.parse_moving_load_cases(cp)[0]
    return mm.build_surface_case(veh, lane, mcase, direction="FORWARD",
                                 step_x_m=0.25, step_y_m=0.25)


def manual_moments(surfs: dict[str, Any], case: Any,
                   px: float, py: float) -> tuple[float, float, float]:
    vals = [0.0, 0.0, 0.0]
    for axle in case.axles:
        ax = px - axle.dx_m if case.direction == "FORWARD" else px + axle.dx_m
        ay = py + axle.dy_m
        vals[0] += axle.load_N * surfs["mx"].eta_at(ax, ay)
        vals[1] += axle.load_N * surfs["my"].eta_at(ax, ay)
        vals[2] += axle.load_N * surfs["mxy"].eta_at(ax, ay)
    return vals[0], vals[1], vals[2]


def main() -> int:
    plate = spec()
    mesh = pi.PlateMesh(plate)
    theory: dict[str, Any] = {}
    fem: dict[str, Any] = {}

    # ---- 1. Mxy 常曲率补片 ----
    patched, patch_expect = patch_mxy()
    for idx, val in enumerate(patched):
        check(f"Mxy 常曲率补片点{idx}逐值", close(val, patch_expect, rtol=1e-12),
              f"{val:.12g} vs {patch_expect:.12g}")
    theory["mxy_patch"] = patch_expect
    fem["mxy_patch"] = patched

    # ---- 2. Mxy 均布弯矩 Navier 独立锚点 ----
    import numpy as np
    f_uniform = pi.uniform_load_vector(mesh, 1.0)
    u_uniform = solve(mesh, f_uniform)
    for tag, pt in (("center", CENTER), ("off", OFFCENTER)):
        i, j = mesh.nearest_node(*pt)
        g = mesh.moment_generalized_load(i, j, "mxy")
        got = float(g @ u_uniform)
        nav = pi.navier_uniform_moment(A_M, B_M, mesh.D, NU, pt[0], pt[1],
                                       "mxy")
        ok = (abs(got) < 1e-10 and abs(nav) < 1e-10) if tag == "center" \
            else close(got, nav, rtol=1e-2)
        check(f"Mxy 均布 Navier {tag}", ok,
              f"FE={got:.9g} Navier={nav:.9g}")
        theory[f"navier_mxy_{tag}"] = nav
        fem[f"uniform_mxy_{tag}"] = got

    # ---- 3. 同一弯矩泛函 Betti 互等 ----
    i, j = mesh.nearest_node(*OFFCENTER)
    iq, jq = mesh.nearest_node(*CENTER)
    g = mesh.moment_generalized_load(i, j, "mxy")
    ug = solve(mesh, g)
    fq = np.zeros(mesh.ndof)
    fq[mesh.idx(iq, jq)] = 1.0
    uq = solve(mesh, fq)
    eta_recip = float(ug[mesh.idx(iq, jq)])
    eta_direct = float(g @ uq)
    check("Mxy Betti 互等逐值", close(eta_recip, eta_direct, rtol=1e-9),
          f"{eta_recip:.12g} vs {eta_direct:.12g}")
    theory["mxy_reciprocity"] = eta_direct
    fem["mxy_reciprocity"] = eta_recip

    # ---- 4. 主弯矩三态闭式锚点 ----
    cases = (
        ("单轴", 3.0, -1.0, 0.0, (3.0, -1.0)),
        ("纯扭", 0.0, 0.0, 2.0, (2.0, -2.0)),
        ("等双向", 1.0, 1.0, 0.0, (1.0, 1.0)),
    )
    for tag, mx, my, mxy, expect in cases:
        got = pi.principal_moments(mx, my, mxy)
        check(f"主弯矩 {tag}", close(got[0], expect[0], rtol=1e-14)
              and close(got[1], expect[1], rtol=1e-14), str(got))
    theory["principal_uniaxial"] = [3.0, -1.0]
    theory["principal_pure_twist"] = [2.0, -2.0]
    theory["principal_equal_biaxial"] = [1.0, 1.0]
    check("纯扭主方向 π/4",
          close(pi.principal_angle(0.0, 0.0, 2.0), math.pi / 4.0, rtol=1e-14))
    theory["principal_angle_pure_twist_rad"] = math.pi / 4.0
    fem["principal_angle_pure_twist_rad"] = pi.principal_angle(0.0, 0.0, 2.0)

    # ---- 5. 应力纤维公式与影响面缩放 ----
    mxy_surf = mesh.moment_influence_surface(CENTER, "mx")
    stress_surf = pi.stress_influence_surface(mxy_surf, THICK)
    i0, j0 = mesh.nearest_node(*CENTER)
    direct = pi.stress_from_moment(mxy_surf.eta[i0][j0], THICK)
    check("应力 σ=6M/h² 逐值", close(stress_surf.eta[i0][j0], direct, rtol=1e-14),
          f"{stress_surf.eta[i0][j0]:.9g}")
    check("应力影响面保持网格与标签",
          stress_surf.x == mxy_surf.x and stress_surf.y == mxy_surf.y
          and stress_surf.label.startswith("STRESS_"))
    theory["stress_coefficient_6_over_h2"] = 6.0 / THICK ** 2
    fem["stress_at_center_Pa_per_N"] = direct

    # ---- 6. 三张影响面 + 主弯矩包络 ----
    surfs = {k: mesh.moment_influence_surface(CENTER, k)
             for k in ("mx", "my", "mxy")}
    check("中心 Mxy 近零（对称）",
          abs(surfs["mxy"].eta[NX // 2][NY // 2]) < 1e-12)
    case = vehicle_case()
    env = pi.principal_envelope(surfs["mx"], surfs["my"], surfs["mxy"], case)
    mx_c, my_c, mxy_c = manual_moments(surfs, case, env["x_M1"], env["y_M1"])
    p1_c, p2_c = pi.principal_moments(mx_c, my_c, mxy_c)
    check("中心控制位置手算 M1 逐值",
          close(env["max_M1"], p1_c, rtol=1e-11),
          f"{env['max_M1']:.9g} vs {p1_c:.9g}")
    mx_c2, my_c2, mxy_c2 = manual_moments(surfs, case,
                                           env["x_M2"], env["y_M2"])
    check("中心控制位置手算 M2 逐值",
          close(env["min_M2"],
                pi.principal_moments(mx_c2, my_c2, mxy_c2)[1], rtol=1e-11),
          f"{env['min_M2']:.9g}")
    check("中心 Mxy≈0 时主弯矩退化为 max(Mx,My)",
          close(env["max_M1"], max(mx_c, my_c), rtol=1e-8),
          f"{env['max_M1']:.9g} vs {max(mx_c, my_c):.9g}")
    check("中心包络 M1≥M2", env["max_M1"] >= env["min_M2"])

    # 偏心响应点：Mxy 非零，主弯矩为真正非线性组合
    surfs_off = {k: mesh.moment_influence_surface(OFFCENTER, k)
                 for k in ("mx", "my", "mxy")}
    env_off = pi.principal_envelope(
        surfs_off["mx"], surfs_off["my"], surfs_off["mxy"], case)
    mx_o, my_o, mxy_o = manual_moments(
        surfs_off, case, env_off["x_M1"], env_off["y_M1"])
    p1_o, p2_o = pi.principal_moments(mx_o, my_o, mxy_o)
    check("偏心控制位置手算 M1 逐值",
          close(env_off["max_M1"], p1_o, rtol=1e-11),
          f"{env_off['max_M1']:.9g} vs {p1_o:.9g}")
    mx_o2, my_o2, mxy_o2 = manual_moments(
        surfs_off, case, env_off["x_M2"], env_off["y_M2"])
    p2_at_min = pi.principal_moments(mx_o2, my_o2, mxy_o2)[1]
    check("偏心控制位置手算 M2 逐值",
          close(env_off["min_M2"], p2_at_min, rtol=1e-11),
          f"{env_off['min_M2']:.9g} vs {p2_at_min:.9g}")
    check("偏心点 Mxy 非零，主弯矩非线性",
          abs(mxy_o) > 1e-3 and not close(p1_o, max(mx_o, my_o), rtol=1e-8),
          f"Mxy={mxy_o:.6g} M1={p1_o:.6g} max(Mx,My)={max(mx_o, my_o):.6g}")
    check("偏心 M1 > max(Mx,My) 符合正定性",
          p1_o > max(mx_o, my_o))

    theory["control_center_M1"] = p1_c
    theory["control_off_M1"] = p1_o
    theory["control_off_M2_at_M1"] = p2_o
    fem["control_center_M1"] = env["max_M1"]
    fem["control_center_M2"] = env["min_M2"]
    fem["control_off_M1"] = env_off["max_M1"]
    fem["control_off_M2"] = env_off["min_M2"]
    fem["control_off_Mxy"] = mxy_o
    fem["control_off_Mx"] = mx_o
    fem["control_off_My"] = my_o

    # ---- 7. 负例与零污染 ----
    check("非法弯矩类型 mz 拒绝",
          rejects(lambda: mesh.moment_influence_surface(CENTER, "mz")))
    check("非法 Navier 类型拒绝",
          rejects(lambda: pi.navier_uniform_moment(
              A_M, B_M, mesh.D, NU, 1.0, 1.0, "mz")))
    check("零厚度应力拒绝",
          rejects(lambda: pi.stress_from_moment(1.0, 0.0)))
    check("负厚度应力影响面拒绝",
          rejects(lambda: pi.stress_influence_surface(surfs["mx"], -0.1)))
    bad_surf = pi.InfluenceSurface2D(
        label="bad", x=[0.0, 1.0, 2.0], y=surfs["mx"].y,
        eta=[[0.0] * len(surfs["mx"].y) for _ in range(3)])
    check("三张影响面网格不一致拒绝",
          rejects(lambda: pi.principal_envelope(
              bad_surf, surfs["my"], surfs["mxy"], case)))
    check("非法主弯矩输入非有限值拒绝",
          rejects(lambda: pi.principal_moments(math.nan, 0.0, 0.0)))

    from nl_parser import parse_full
    from nl_to_bridge import model_spec_to_bridge
    notes: list[str] = []
    ms = parse_full("40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载", notes)
    bspec, _ = model_spec_to_bridge(ms, notes=notes)
    dat = bspec.to_dat()
    _ = mesh.moment_influence_surface(OFFCENTER, "mxy")
    _ = pi.principal_envelope(surfs_off["mx"], surfs_off["my"],
                              surfs_off["mxy"], case)
    check("主弯矩求解不改 .dat", bspec.to_dat() == dat)
    check("默认 .dat 无主弯矩/应力段",
          "PRINCIPAL" not in dat and "STRESS" not in dat
          and "MXY" not in dat)

    result = {
        "scope": "G05 plate principal moments and stress influence surfaces "
                 "(BridgeStudio opt-in)",
        "theory": theory, "fem": fem,
        "checks": [{"name": n, "ok": ok, "detail": d} for n, ok, d in CHECKS],
        "summary": {"pass": sum(1 for _, ok, _ in CHECKS if ok),
                    "total": len(CHECKS),
                    "worst_rel": max(REL) if REL else 0.0,
                    "failed": [n for n, ok, _ in CHECKS if not ok]},
    }
    out = ROOT / "out" / "midas_plate_principal_result.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")

    ok = result["summary"]["pass"]
    for name, passed, detail in CHECKS:
        print(f"{'PASS' if passed else 'FAIL'} {name}"
              + (f"  {detail}" if detail else ""))
    print(f"PASS midas_compare_plate_principal: {ok}/{len(CHECKS)} "
          f"worst_rel={result['summary']['worst_rel']:.3g}")
    return 0 if ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
