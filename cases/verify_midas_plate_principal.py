#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""板 Mxy 扭矩 + 主弯矩 M1/M2 + 表面应力影响面守卫（离线）。

检查 Mxy 广义力偶与 Dmat 第三行同口径、常曲率补片、Navier 均布弯矩、
同一泛函 Betti 互等、主弯矩三态闭式、σ=6M/h² 换算、三面联合扫描的
手算逐值与非线性退化判据、负例与默认零污染；
``out/midas_plate_principal_result.json`` 存在时锁定 29 项真跑证据。
不调用 Midas API，不宣称 FEM≡Midas 主弯矩结果一致。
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

import midas_moving_load_transfer as mm  # noqa: E402
import plate_influence_surface as pi  # noqa: E402

EVIDENCE = ROOT / "out" / "midas_plate_principal_result.json"
LIVE = ROOT / "midas_compare_plate_principal.py"


def close(a: float, b: float, rtol: float = 1e-9,
          atol: float = 1e-12) -> bool:
    return math.isclose(float(a), float(b), rel_tol=rtol, abs_tol=atol)


def rejects(fn) -> bool:
    try:
        fn()
    except (ValueError, TypeError):
        return True
    return False


def small_mesh() -> pi.PlateMesh:
    return pi.PlateMesh(pi.PlateSpec(nx=6, ny=6, a_m=2.0, b_m=2.0,
                                     thickness_m=0.1, E=1.0, nu=0.3,
                                     edges="SSSS"))


def main() -> int:
    checks: list[tuple[str, bool]] = []
    mesh = small_mesh()
    import numpy as np

    # ---- Mxy 广义力偶与常曲率补片 ----
    u = [0.0] * mesh.ndof
    for i, x in enumerate(mesh.xs):
        for j, y in enumerate(mesh.ys):
            k = mesh.idx(i, j)
            u[k], u[k + 1], u[k + 2], u[k + 3] = x * y, y, x, 1.0
    g = mesh.moment_generalized_load(3, 3, "mxy")
    unit_dofs = {mesh.idx(i, j) + d
                 for i in (3, 4) for j in (3, 4) for d in range(4)}
    checks.append(("Mxy 广义力偶非零限于单元 16 自由度",
                   0 < sum(1 for t in g if abs(t) > 0.0) <= 16
                   and all(abs(t) == 0.0 or k in unit_dofs
                           for k, t in enumerate(g))))
    checks.append(("Mxy 常曲率补片 = -D(1-ν)",
                   close(float(np.dot(g, u)), -mesh.D * 0.7, rtol=1e-10)))
    checks.append(("Mxy 与 Mx 广义力偶不同",
                   not np.allclose(g, mesh.moment_generalized_load(3, 3, "mx"))))
    checks.append(("非法弯矩类型 mxy2 拒绝",
                   rejects(lambda: mesh.moment_generalized_load(3, 3, "mxy2"))))
    checks.append(("非法 Mxy 节点索引拒绝",
                   rejects(lambda: mesh.moment_generalized_load(-1, 0, "mxy"))))

    # ---- Mxy 影响面与 Betti ----
    surf = mesh.moment_influence_surface((1.0, 1.0), "mxy")
    checks.append(("Mxy 影响面网格规模",
                   len(surf.x) == 7 and len(surf.eta) == 7
                   and len(surf.eta[0]) == 7))
    checks.append(("Mxy 简支边挠度零", all(
        abs(surf.eta[0][j]) < 1e-14 and abs(surf.eta[-1][j]) < 1e-14
        for j in range(7))))
    ug = np.zeros(mesh.ndof)
    ug[mesh.free] = np.linalg.solve(
        mesh.K[np.ix_(mesh.free, mesh.free)], g[mesh.free])
    iq, jq = 2, 2
    ub = mesh.solve_unit_load(iq, jq)
    checks.append(("Mxy 同一泛函 Betti 互等",
                   close(float(ug[mesh.idx(iq, jq)]), float(np.dot(g, ub)),
                         rtol=1e-10)))
    nav = pi.navier_uniform_moment(2.0, 2.0, mesh.D, 0.3, 0.4, 0.6, "mxy")
    checks.append(("Mxy Navier 均布锚点为负", nav < 0.0))
    checks.append(("非法 Navier 类型 mz 拒绝",
                   rejects(lambda: pi.navier_uniform_moment(
                       1.0, 1.0, 1.0, 0.3, 0.5, 0.5, "mz"))))

    # ---- 主弯矩闭式与正定 ----
    checks.append(("主弯矩单轴态", pi.principal_moments(3.0, -1.0, 0.0)
                   == (3.0, -1.0)))
    checks.append(("主弯矩纯扭态", pi.principal_moments(0.0, 0.0, 2.0)
                   == (2.0, -2.0)))
    checks.append(("主弯矩等双向态", pi.principal_moments(1.0, 1.0, 0.0)
                   == (1.0, 1.0)))
    m1, m2 = pi.principal_moments(31549.136, 36533.255, -2373.265)
    checks.append(("偏心主弯矩严格大于 max(Mx,My)",
                   m1 > max(31549.136, 36533.255) and m2 < min(31549.136, 36533.255)))
    checks.append(("主弯矩不变量 M1+M2=Mx+My",
                   close(m1 + m2, 31549.136 + 36533.255, rtol=1e-12)))
    checks.append(("纯扭主方向 π/4",
                   close(pi.principal_angle(0.0, 0.0, 2.0), math.pi / 4.0)))
    checks.append(("非有限主弯矩拒绝",
                   rejects(lambda: pi.principal_moments(math.nan, 0.0, 0.0))))

    # ---- 应力换算 ----
    checks.append(("σ=6M/h² 系数", close(
        pi.stress_from_moment(1.0, 0.1), 600.0, rtol=1e-12)))
    stress_surf = pi.stress_influence_surface(surf, 0.1)
    checks.append(("应力影响面线性缩放", close(
        stress_surf.eta[3][3], pi.stress_from_moment(surf.eta[3][3], 0.1),
        rtol=1e-12)))
    checks.append(("应力影响面保持网格",
                   stress_surf.x == surf.x and stress_surf.y == surf.y))
    checks.append(("标签标识应力通道", stress_surf.label.startswith("STRESS_")))
    checks.append(("零厚度应力拒绝",
                   rejects(lambda: pi.stress_from_moment(1.0, 0.0))))
    checks.append(("负厚度应力影响面拒绝",
                   rejects(lambda: pi.stress_influence_surface(surf, -0.1))))

    # ---- 三面联合扫描 ----
    smx = mesh.moment_influence_surface((1.0, 1.0), "mx")
    smy = mesh.moment_influence_surface((1.0, 1.0), "my")
    smxy = mesh.moment_influence_surface((1.0, 1.0), "mxy")
    axles = [mm.MidasAxle(load_N=100.0, offset_m=0.0),
             mm.MidasAxle(load_N=100.0, offset_m=1.0)]
    lane = mm.MidasSurfaceLane(name="L", width_m=2.0, wheel_space_m=0.0,
                               mv_dir="FORWARD", lane_y_m=1.0, node_ids=[1, 2])
    mcase = mm.MidasMovingLoadCase(name="C", vehicle_name="V", lane_name="L",
                                   scale=1.0, factors=[1.0, 0.8])
    veh = mm.MidasVehicle(name="V", code=3, load_num=2, vehicle_type="T",
                          user_load_type="Truck/Lane", truck_type=6, axles=axles)
    case = mm.build_surface_case(veh, lane, mcase,
                                 step_x_m=0.5, step_y_m=0.5)
    env = pi.principal_envelope(smx, smy, smxy, case)
    checks.append(("主弯矩包络有限且 M1≥M2",
                   math.isfinite(env["max_M1"]) and math.isfinite(env["min_M2"])
                   and env["max_M1"] >= env["min_M2"]))
    checks.append(("控制位置在扫描范围内",
                   0.0 <= env["x_M1"] <= 2.0 and 0.0 <= env["y_M1"] <= 2.0))

    px, py = env["x_M1"], env["y_M1"]
    vals = [0.0, 0.0, 0.0]
    for axle in case.axles:
        vals[0] += axle.load_N * smx.eta_at(px - axle.dx_m,
                                            py + axle.dy_m)
        vals[1] += axle.load_N * smy.eta_at(px - axle.dx_m,
                                            py + axle.dy_m)
        vals[2] += axle.load_N * smxy.eta_at(px - axle.dx_m,
                                             py + axle.dy_m)
    checks.append(("联合扫描控制位置手算 M1 逐值",
                   close(env["max_M1"], pi.principal_moments(*vals)[0],
                         rtol=1e-11)))
    bad_surf = pi.InfluenceSurface2D(
        label="bad", x=[0.0, 1.0, 2.0], y=smx.y,
        eta=[[0.0] * len(smx.y) for _ in range(3)])
    checks.append(("三面网格不一致拒绝",
                   rejects(lambda: pi.principal_envelope(
                       bad_surf, smy, smxy, case))))
    checks.append(("include_grid 输出四列",
                   len(pi.principal_envelope(
                       smx, smy, smxy, case, include_grid=True)["grid"][0]) == 4))

    # ---- 零污染与真跑脚本 ----
    from nl_parser import parse_full
    from nl_to_bridge import model_spec_to_bridge
    notes: list[str] = []
    ms = parse_full("40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载", notes)
    bspec, _ = model_spec_to_bridge(ms, notes=notes)
    dat = bspec.to_dat()
    _ = mesh.moment_influence_surface((1.0, 1.0), "mxy")
    _ = pi.principal_envelope(smx, smy, smxy, case)
    checks.append(("主弯矩求解不改 .dat", bspec.to_dat() == dat))
    checks.append(("默认 .dat 无主弯矩/应力段",
                   "PRINCIPAL" not in dat and "STRESS" not in dat
                   and "MXY" not in dat))
    checks.append(("真跑脚本存在", LIVE.is_file()))

    # ---- 可选真跑证据 ----
    if EVIDENCE.exists():
        ev = json.loads(EVIDENCE.read_text(encoding="utf-8"))
        s = ev.get("summary", {})
        checks.append(("证据 29/29 全绿", s.get("pass") == 29
                       and s.get("total") == 29 and not s.get("failed")))
        checks.append(("证据误差 ≤0.1%",
                       float(s.get("worst_rel", 1.0)) <= 1e-3))
        th, fem = ev.get("theory", {}), ev.get("fem", {})
        checks.append(("Mxy 补片证据逐值", close(
            fem.get("mxy_patch", [None])[0], th.get("mxy_patch"), rtol=1e-12)))
        checks.append(("Mxy 偏心 Navier 证据", close(
            fem.get("uniform_mxy_off"), th.get("navier_mxy_off"), rtol=1e-2)))
        checks.append(("Mxy Betti 证据逐值", close(
            fem.get("mxy_reciprocity"), th.get("mxy_reciprocity"), rtol=1e-9)))
        checks.append(("主弯矩三态证据",
                       th.get("principal_uniaxial") == [3.0, -1.0]
                       and th.get("principal_pure_twist") == [2.0, -2.0]
                       and th.get("principal_equal_biaxial") == [1.0, 1.0]))
        checks.append(("应力系数证据",
                       close(th.get("stress_coefficient_6_over_h2"), 150.0)))
        checks.append(("中心控制 M1 逐值", close(
            fem.get("control_center_M1"), th.get("control_center_M1"),
            rtol=1e-11)))
        checks.append(("偏心控制 M1 逐值", close(
            fem.get("control_off_M1"), th.get("control_off_M1"),
            rtol=1e-11)))
        checks.append(("偏心主弯矩两特征值不同",
                       th.get("control_off_M2_at_M1") is not None
                       and not close(th.get("control_off_M2_at_M1"),
                                     th.get("control_off_M1"), rtol=1e-9)))
        checks.append(("偏心 Mxy 非零证据",
                       abs(float(fem.get("control_off_Mxy", 0.0))) > 1e-3))
        checks.append(("偏心 M1 > max(Mx,My) 证据",
                       float(fem.get("control_off_M1", 0.0))
                       > max(float(fem.get("control_off_Mx", 0.0)),
                             float(fem.get("control_off_My", 0.0)))))
    else:
        checks.append(("主弯矩真跑证据 SKIP（本地文件缺失）", True))

    bad = [name for name, ok in checks if not ok]
    if bad:
        print("FAIL verify_midas_plate_principal:", ", ".join(bad))
        return 1
    print(f"PASS verify_midas_plate_principal: {len(checks)}/{len(checks)} "
          "Mxy、主弯矩、应力与联合扫描均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
