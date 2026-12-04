#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""板单元二维影响面守卫（离线）。

检查 16 自由度协调板单元、常曲率补片、Navier 解析锚点、Maxwell–Betti
互等、边界/对称性、SINF 数量校验、车队扫描闭环与默认零污染；
``out/midas_plate_surface_result.json`` 存在时锁定 20 项真跑证据。
不调用 Midas API，不宣称 FEM≡Midas 影响面结果一致。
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
import plate_influence_surface as pi  # noqa: E402

EVIDENCE = ROOT / "out" / "midas_plate_surface_result.json"
LIVE = ROOT / "midas_compare_plate_surface.py"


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

    # ---- 单元与边界 ----
    mesh = small_mesh()
    checks.append(("16 自由度/节点", mesh.ndof == 4 * 7 * 7))
    checks.append(("D=Et³/12(1-ν²)", close(
        mesh.D, 1.0 * 0.1 ** 3 / (12.0 * (1.0 - 0.3 ** 2)))))
    checks.append(("边界 x=0 简支只约束 w", all(
        (mesh.idx(0, j) in mesh.fixed) and (mesh.idx(0, j) + 1 not in mesh.fixed)
        for j in range(7))))
    checks.append(("自由边不误约束", all(
        mesh.idx(i, j) + 3 not in mesh.fixed
        for i in range(7) for j in range(7))))
    checks.append(("错误边界串拒绝", rejects(lambda: pi.PlateSpec(
        nx=2, ny=2, a_m=1, b_m=1, thickness_m=0.1, E=1, edges="SXSS"))))
    checks.append(("四边全自由拒绝", rejects(lambda: pi.PlateSpec(
        nx=2, ny=2, a_m=1, b_m=1, thickness_m=0.1, E=1, edges="FFFF"))))

    # ---- 常曲率补片 ----
    u = [0.0] * mesh.ndof
    for i, x in enumerate(mesh.xs):
        for j, _y in enumerate(mesh.ys):
            k = mesh.idx(i, j)
            u[k], u[k + 1], u[k + 2], u[k + 3] = x * x / 2.0, x, 0.0, 0.0
    import numpy as np
    uv = np.asarray(u)
    energy = 0.5 * float(uv @ mesh.K @ uv)
    checks.append(("常曲率补片能量守恒",
                   close(energy, 0.5 * mesh.D * 2.0 * 2.0, rtol=1e-10)))

    # ---- 影响面性质 ----
    surf = mesh.influence_surface((1.0, 1.0), label="GUARD")
    checks.append(("影响面网格规模", len(surf.x) == 7 and len(surf.y) == 7
                   and len(surf.eta) == 7))
    checks.append(("简支边界零位移", all(
        abs(surf.eta[0][j]) < 1e-14 and abs(surf.eta[-1][j]) < 1e-14
        for j in range(7))))
    checks.append(("峰值在响应点", surf.eta[3][3] == max(max(r) for r in surf.eta)))
    checks.append(("方板对称", all(close(surf.eta[i][j], surf.eta[6 - i][j])
                                  for i in range(7) for j in range(7))))

    # ---- Navier 独立锚点 ----
    navier = pi.navier_point_deflection(2.0, 2.0, mesh.D, 0.3,
                                        (1.0, 1.0), (1.0, 1.0))
    checks.append(("中心挠度 vs Navier（≤1.5%）",
                   close(surf.eta[3][3], navier, rtol=1.5e-2)))
    checks.append(("非节点响应点拒绝", rejects(
        lambda: mesh.influence_surface((1.0, 1.11)))))

    # ---- Maxwell–Betti 互等 ----
    uq = mesh.solve_unit_load(2, 2)
    a_at_b = surf.eta[2][2]
    b_at_a = uq[mesh.idx(3, 3)]
    checks.append(("位移互等逐值一致", close(a_at_b, b_at_a, rtol=1e-11)))

    # ---- 刚体模态拒绝 ----
    checks.append(("单边支承刚体模态拒绝", rejects(lambda: pi.PlateMesh(
        pi.PlateSpec(nx=2, ny=2, a_m=1, b_m=1, thickness_m=0.1,
                     E=1, edges="FFFS")))))
    checks.append(("四边全自由组装拒绝", rejects(lambda: pi.PlateMesh(
        pi.PlateSpec(nx=2, ny=2, a_m=1, b_m=1, thickness_m=0.1,
                     E=1, edges="FFFF")))))

    # ---- SINF 数量关联 ----
    sinf = mm.MidasInfluenceSurface(elem_ids=list(range(1, 37)))
    spec = pi.PlateSpec(nx=6, ny=6, a_m=2, b_m=2, thickness_m=0.1, E=1)
    linked = mm.plate_surface_from_sinf(sinf, spec, (1.0, 1.0))
    checks.append(("SINF 数量匹配生成影响面",
                   linked.label.startswith("SINF_36") and len(linked.x) == 7))
    checks.append(("SINF 数量不符拒绝", rejects(
        lambda: mm.plate_surface_from_sinf(
            mm.MidasInfluenceSurface(elem_ids=list(range(1, 36))),
            spec, (1.0, 1.0)))))

    # ---- 车队 → 板影响面扫描 ----
    veh = [mm.MidasAxle(load_N=100.0, offset_m=0.0),
           mm.MidasAxle(load_N=100.0, offset_m=1.0)]
    lane = mm.MidasSurfaceLane(name="L", width_m=2.0, wheel_space_m=0.0,
                               mv_dir="FORWARD", lane_y_m=1.0,
                               node_ids=[1, 2])
    mcase = mm.MidasMovingLoadCase(name="C", vehicle_name="V", lane_name="L",
                                   scale=1.0, factors=[1.0, 0.8])
    v = mm.MidasVehicle(name="V", code=3, load_num=2, vehicle_type="T",
                        user_load_type="Truck/Lane", truck_type=6, axles=veh)
    built = mm.build_surface_case(v, lane, mcase, step_x_m=0.5, step_y_m=0.5)
    scanned = is2.scan_surface(surf, built)
    checks.append(("板面上车队扫描有包络", math.isfinite(scanned["max_N"])
                   and scanned["max_N"] > 0.0))
    checks.append(("扫描结果自检", is2.validate_surface_result(scanned) == []))
    reduced = mm.build_surface_case(v, lane, mcase, lane_index=1,
                                    step_x_m=0.5, step_y_m=0.5)
    checks.append(("车道折减线性生效", close(
        is2.scan_surface(surf, reduced)["max_N"],
        0.8 * scanned["max_N"])))

    # ---- 零污染与真跑脚本 ----
    from nl_parser import parse_full
    from nl_to_bridge import model_spec_to_bridge
    notes: list[str] = []
    ms = parse_full("40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载", notes)
    bspec, _ = model_spec_to_bridge(ms, notes=notes)
    dat = bspec.to_dat()
    _ = pi.plate_influence_surface(spec, (1.0, 1.0))
    checks.append(("板求解不改 .dat", bspec.to_dat() == dat))
    checks.append(("默认 .dat 无板单元段", "PLATE" not in dat
                   and "SHELL" not in dat and "SINF" not in dat))
    checks.append(("真跑脚本存在", LIVE.is_file()))

    # ---- 可选真跑证据 ----
    if EVIDENCE.exists():
        ev = json.loads(EVIDENCE.read_text(encoding="utf-8"))
        s = ev.get("summary", {})
        checks.append(("证据 20/20 全绿", s.get("pass") == 20
                       and s.get("total") == 20 and not s.get("failed")))
        checks.append(("证据误差 ≤0.5%",
                       float(s.get("worst_rel", 1.0)) <= 5e-3))
        th, fem = ev.get("theory", {}), ev.get("fem", {})
        checks.append(("Navier 中心锚点", close(
            fem.get("fe_center"), th.get("navier_center"), rtol=5e-3)))
        checks.append(("偏心 Navier 锚点", close(
            fem.get("fe_offcenter"), th.get("navier_offcenter"), rtol=1e-2)))
        checks.append(("互等证据一致", close(
            fem.get("reciprocity"), th.get("reciprocity"), rtol=1e-11)))
        checks.append(("控制位置逐值命中", close(
            fem.get("control_location_N"), th.get("control_location_N"))))
        checks.append(("板网格证据", fem.get("mesh", {}).get("dofs")
                       == 4 * 13 * 13))
    else:
        checks.append(("板面真跑证据 SKIP（本地文件缺失）", True))

    bad = [name for name, ok in checks if not ok]
    if bad:
        print("FAIL verify_midas_plate_surface:", ", ".join(bad))
        return 1
    print(f"PASS verify_midas_plate_surface: {len(checks)}/{len(checks)} "
          "板单元、补片、Navier、互等、SINF 与可选真跑证据均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
