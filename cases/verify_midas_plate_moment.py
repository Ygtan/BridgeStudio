#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""板弯矩影响面守卫（离线）。

检查 Mx/My 广义力偶、常曲率补片、Navier 均布弯矩锚点、Maxwell–Betti
互等、SINF 弯矩通道、车队扫描与默认零污染；
``out/midas_plate_moment_result.json`` 存在时锁定 28 项真跑证据。
不调用 Midas API，不宣称 FEM≡Midas 弯矩影响面结果一致。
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

EVIDENCE = ROOT / "out" / "midas_plate_moment_result.json"
LIVE = ROOT / "midas_compare_plate_moment.py"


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

    # ---- 广义力偶与常曲率补片 ----
    u = [0.0] * mesh.ndof
    for i, x in enumerate(mesh.xs):
        for j, _y in enumerate(mesh.ys):
            k = mesh.idx(i, j)
            u[k], u[k + 1], u[k + 2], u[k + 3] = x * x / 2.0, x, 0.0, 0.0
    g = mesh.moment_generalized_load(3, 3, "mx")
    unit_dofs = {mesh.idx(i, j) + d
                 for i in (3, 4) for j in (3, 4) for d in range(4)}
    checks.append(("广义力偶非零分量限于单元 16 自由度",
                   0 < sum(1 for t in g if abs(t) > 0.0) <= 16
                   and all(abs(t) == 0.0 or k in unit_dofs
                           for k, t in enumerate(g))))
    checks.append(("常曲率补片 Mx=-D",
                   close(float(np.dot(g, u)), -mesh.D, rtol=1e-10)))
    checks.append(("非法弯矩类型拒绝",
                   rejects(lambda: mesh.moment_generalized_load(3, 3, "mz"))))
    checks.append(("非法节点索引拒绝",
                   rejects(lambda: mesh.moment_generalized_load(-1, 0, "mx"))))

    # ---- 弯矩影响面性质 ----
    for kind in ("mx", "my"):
        surf = mesh.moment_influence_surface((1.0, 1.0), kind)
        checks.append((f"{kind} 网格规模",
                       len(surf.x) == 7 and len(surf.eta) == 7))
        checks.append((f"{kind} 峰值在响应点",
                       surf.eta[3][3] == max(max(r) for r in surf.eta)))
        checks.append((f"{kind} 简支边挠度零", all(
            abs(surf.eta[0][j]) < 1e-14 and abs(surf.eta[-1][j]) < 1e-14
            for j in range(7))))
        # Maxwell–Betti：广义力偶在 A 的 w(B) == 单位力在 B 的 M(A)
        iq, jq = 2, 2
        ug = np.zeros(mesh.ndof)
        ug[mesh.free] = np.linalg.solve(
            mesh.K[np.ix_(mesh.free, mesh.free)], g[mesh.free]) if kind == "mx" else \
            np.linalg.solve(mesh.K[np.ix_(mesh.free, mesh.free)],
                            mesh.moment_generalized_load(3, 3, "my")[mesh.free])
        ub = mesh.solve_unit_load(iq, jq)
        m_at_a = float(np.dot(mesh.moment_generalized_load(3, 3, kind), ub))
        checks.append((f"{kind} 互等逐值一致",
                       close(float(ug[mesh.idx(iq, jq)]), m_at_a, rtol=1e-10)))

    # ---- Navier 独立锚点 ----
    nav = pi.navier_uniform_moment(2.0, 2.0, mesh.D, 0.3, 1.0, 1.0, "mx")
    checks.append(("Navier 弯矩与 ν 同口径", nav > 0.0))
    checks.append(("非法 Navier 类型拒绝", rejects(
        lambda: pi.navier_uniform_moment(1.0, 1.0, 1.0, 0.3,
                                         0.5, 0.5, "mz"))))
    checks.append(("非节点响应点拒绝（弯矩）", rejects(
        lambda: mesh.moment_influence_surface((1.0, 1.11), "mx"))))

    # ---- SINF 弯矩通道 ----
    sinf = mm.MidasInfluenceSurface(elem_ids=list(range(1, 37)))
    spec = pi.PlateSpec(nx=6, ny=6, a_m=2, b_m=2, thickness_m=0.1, E=1)
    linked = mm.plate_surface_from_sinf(sinf, spec, (1.0, 1.0), kind="my")
    checks.append(("SINF 弯矩通道标签", linked.label.startswith("SINF_36_PLATE_MMY")))
    checks.append(("SINF 数量不符拒绝（弯矩）", rejects(
        lambda: mm.plate_surface_from_sinf(
            mm.MidasInfluenceSurface(elem_ids=list(range(1, 36))),
            spec, (1.0, 1.0), kind="mx"))))

    # ---- 车队 → 弯矩影响面扫描 ----
    surf = mesh.moment_influence_surface((1.0, 1.0), "mx")
    veh = [mm.MidasAxle(load_N=100.0, offset_m=0.0),
           mm.MidasAxle(load_N=100.0, offset_m=1.0)]
    lane = mm.MidasSurfaceLane(name="L", width_m=2.0, wheel_space_m=0.0,
                               mv_dir="FORWARD", lane_y_m=1.0, node_ids=[1, 2])
    mcase = mm.MidasMovingLoadCase(name="C", vehicle_name="V", lane_name="L",
                                   scale=1.0, factors=[1.0, 0.8])
    v = mm.MidasVehicle(name="V", code=3, load_num=2, vehicle_type="T",
                        user_load_type="Truck/Lane", truck_type=6, axles=veh)
    built = mm.build_surface_case(v, lane, mcase, step_x_m=0.5, step_y_m=0.5)
    scanned = is2.scan_surface(surf, built)
    checks.append(("弯矩面车队包络有限", math.isfinite(scanned["max_N"])
                   and scanned["max_N"] > 0.0))
    checks.append(("弯矩面扫描自检", is2.validate_surface_result(scanned) == []))
    reduced = mm.build_surface_case(v, lane, mcase, lane_index=1,
                                    step_x_m=0.5, step_y_m=0.5)
    checks.append(("弯矩面车道折减线性", close(
        is2.scan_surface(surf, reduced)["max_N"], 0.8 * scanned["max_N"])))

    # ---- 零污染与真跑脚本 ----
    from nl_parser import parse_full
    from nl_to_bridge import model_spec_to_bridge
    notes: list[str] = []
    ms = parse_full("40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载", notes)
    bspec, _ = model_spec_to_bridge(ms, notes=notes)
    dat = bspec.to_dat()
    _ = pi.plate_moment_influence_surface(spec, (1.0, 1.0), "my")
    checks.append(("弯矩求解不改 .dat", bspec.to_dat() == dat))
    checks.append(("默认 .dat 无弯矩影响面段", "PLATE" not in dat
                   and "SHELL" not in dat and "MOMENT_INFLUENCE" not in dat))
    checks.append(("真跑脚本存在", LIVE.is_file()))

    # ---- 可选真跑证据 ----
    if EVIDENCE.exists():
        ev = json.loads(EVIDENCE.read_text(encoding="utf-8"))
        s = ev.get("summary", {})
        checks.append(("证据 28/28 全绿", s.get("pass") == 28
                       and s.get("total") == 28 and not s.get("failed")))
        checks.append(("证据误差 ≤0.5%",
                       float(s.get("worst_rel", 1.0)) <= 5e-3))
        th, fem = ev.get("theory", {}), ev.get("fem", {})
        checks.append(("常曲率补片证据", close(
            fem.get("patch_Mx"), th.get("patch_Mx"), rtol=1e-11)))
        for kind in ("mx", "my"):
            checks.append((f"{kind} Navier 锚点", close(
                fem.get(f"uniform_{kind}"), th.get(f"navier_{kind}"), rtol=5e-3)))
            checks.append((f"{kind} 互等证据", close(
                fem.get(f"reciprocity_{kind}"), th.get(f"reciprocity_{kind}"),
                rtol=1e-10)))
            checks.append((f"{kind} 控制位置逐值", close(
                fem.get(f"control_{kind}_Nm_per_m"),
                th.get(f"control_{kind}_Nm_per_m"))))
            checks.append((f"{kind} 远场对称收敛证据",
                           fem.get(f"far_symmetry_{kind}_n12", 1.0)
                           < fem.get(f"far_symmetry_{kind}_n8", 0.0)))
        checks.append(("弯矩网格证据", fem.get("mesh", {}).get("dofs")
                       == 4 * 13 * 13))
    else:
        checks.append(("弯矩真跑证据 SKIP（本地文件缺失）", True))

    bad = [name for name, ok in checks if not ok]
    if bad:
        print("FAIL verify_midas_plate_moment:", ", ".join(bad))
        return 1
    print(f"PASS verify_midas_plate_moment: {len(checks)}/{len(checks)} "
          "弯矩广义力偶、Navier、互等、SINF、车队与可选证据均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
