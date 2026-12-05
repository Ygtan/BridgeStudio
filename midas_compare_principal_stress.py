#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""G05 扩展：板主应力 σ1/σ2 与主方向 θp 包络（§39 真跑锚点）。

核心数学锚点（比「数值不同」更强）：
* σ1,2 = 6·M1,2/h²，迹 σ1+σ2 = 6(Mx+My)/h² 与 Mxy 无关；
  θp 满足特征方程 (Mx−My)sin2θ − 2Mxy·cos2θ = 0，独立核对。
* θp 是**轴方向**（周期 π），直接 min/max 会在 ±90° 边界跳变：
  89°/91°/−89° 的朴素跨度 178°，最小覆盖弧仅 2°。doubling angle
  圆统计是本层存在的理由，不是数值修饰。
* σ1 控制位置的方向 ≠ 方向包络端点：合成例 σ1 max 处 θ=0°，
  而 ±Mxy 状态给出 ±45° 两轴；用单点方向代表全场会漏 45°。

不调用 Midas、不构造 payload、不宣称 FEM≡Midas 主应力方向一致。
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
import moment_combo as mc  # noqa: E402
import plate_influence_surface as pi  # noqa: E402
import principal_stress_envelope as pe  # noqa: E402
from combination import ULTIMATE  # noqa: E402

A_M, B_M = 4.0, 3.0
THICK, E, NU = 0.2, 3.0e10, 0.2
NX = NY = 12
RESPONSE = (1.0, 1.0)
Q_DEAD = 2000.0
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


def deg(rad: float) -> float:
    return math.degrees(rad)


def vehicle_case() -> Any:
    veh = {"MVHL": {"Assign": {"1": {
        "MVLD_CODE": 3, "VEHICLE_LOAD_NAME": "M_TRUCK", "VEHICLE_LOAD_NUM": 2,
        "VEHICLE_TYPE_NAME": "TRUCK", "STANDARD_CODE": "JTGB01-2014",
        "USER_LOAD_TYPE": "Truck/Lane", "VEH_CN": {"TRUCK_TYPE": 6, "LOAD_ITEMS": [
            {"POINT_LOAD": 100, "POINT_DIST": 2},
            {"POINT_LOAD": 100, "POINT_DIST": 0}]}}}}}
    lane = {"SLAN": {"Assign": {"1": {
        "NAME": "L1", "WIDTH": 3.0, "WHEEL_SPACE": 0.0, "MV_DIR": "FORWARD",
        "LANE_ITEMS": [{"NODE": 1, "OFFSET": 0.0}]}}}}
    cp = {"MVLDTR": {"Assign": {"1": {
        "LCNAME": "C1", "MVHL_NAME": "M_TRUCK", "LLAN_NAME": "L1",
        "SCALEFACTOR": 1.0, "NUM_LANE": 2, "ITEMS": [1.0, 0.9, 0.8]}}}}
    vo = mm.parse_vehicles(veh, load_unit="kN")[0]
    lo = mm.parse_surface_lanes(lane)[0]
    mo = mm.parse_moving_load_cases(cp)[0]
    return mm.build_surface_case(vo, lo, mo, direction="FORWARD",
                                 step_x_m=0.25, step_y_m=0.25)


def main() -> int:
    # ---- 1. 闭式：σ1/σ2、迹/差、特征方程 ----
    states = [
        (1000.0, 200.0, 0.0, "pure_bending"),
        (0.0, 0.0, 300.0, "pure_torsion_pos"),
        (0.0, 0.0, -300.0, "pure_torsion_neg"),
        (1200.0, -400.0, 250.0, "mixed"),
        (-800.0, 900.0, -150.0, "negative_mx"),
    ]
    theory: dict[str, Any] = {"h_m": THICK, "states": {}}
    for mx, my, mxy, tag in states:
        s1, s2, th = pe.stresses_from_components(mx, my, mxy, THICK)
        m1, m2 = pi.principal_moments(mx, my, mxy)
        tr, diff = pe.stress_invariants(mx, my, mxy, THICK)
        res = pe.direction_residual(mx, my, mxy, th)
        theory["states"][tag] = {
            "mx": mx, "my": my, "mxy": mxy,
            "sigma1": s1, "sigma2": s2, "theta_deg": deg(th),
            "trace": tr, "diff": diff, "direction_residual": res,
        }
        check(f"{tag} σ1=6M1/h²", close(s1, 6.0 * m1 / THICK ** 2))
        check(f"{tag} σ2=6M2/h²", close(s2, 6.0 * m2 / THICK ** 2))
        check(f"{tag} σ1≥σ2", s1 >= s2)
        check(f"{tag} 迹不变量与 Mxy 无关",
              close(tr, 6.0 * (mx + my) / THICK ** 2))
        check(f"{tag} 差不变量=12R/h²",
              close(diff, 12.0 * math.hypot(0.5 * (mx - my), mxy) / THICK ** 2))
        check(f"{tag} θp 特征方程残差≈0", abs(res) < 1e-9,
              f"{res:.3g}")

    # 纯弯/纯扭闭式具体数值
    pb = theory["states"]["pure_bending"]
    check("纯弯 σ1 闭式", close(pb["sigma1"], 150000.0))
    check("纯弯 σ2 闭式", close(pb["sigma2"], 30000.0))
    check("纯弯 θp=0°", close(pb["theta_deg"], 0.0, atol=1e-12))
    pt = theory["states"]["pure_torsion_pos"]
    check("纯扭 σ1 闭式", close(pt["sigma1"], 45000.0))
    check("纯扭 σ2 闭式", close(pt["sigma2"], -45000.0))
    check("纯扭迹为零", close(pt["trace"], 0.0, atol=1e-9))
    check("纯扭 θp=+45°", close(pt["theta_deg"], 45.0, atol=1e-9))

    # ---- 2. 圆统计：跨 ±90° 边界，朴素 min/max 会错 ----
    raw = [math.radians(89.0), math.radians(91.0), math.radians(-89.0)]
    arc = pe.angle_circular_envelope(raw)
    naive_span = max(deg(a) for a in raw) - min(deg(a) for a in raw)
    theory["circular_boundary"] = {
        "angles_deg": [deg(a) for a in raw],
        "naive_span_deg": naive_span,
        "cover_span_deg": deg(arc["span_rad"]),
        "concentrated": arc["concentrated"],
    }
    check("跨边界最小覆盖弧=2°", close(deg(arc["span_rad"]), 2.0, atol=1e-9),
          f"{deg(arc['span_rad']):.6f}°")
    check("朴素 min/max 错报 180°（真值 2°）",
          close(naive_span, 180.0, atol=1e-9))
    check("跨边界判为集中", arc["concentrated"])
    # 轴方向 90.33° 归一化到 (-90,90] 后是 -89.67°，两者等价
    check("圆均值≈90°（轴等价，不计入 rel）",
          abs(abs(deg(arc["theta_mean_rad"])) - 90.0) < 0.5,
          f"{deg(arc['theta_mean_rad']):.6f}°≡{90.0 - abs(deg(arc['theta_mean_rad'])):+.4f}°")

    # 纯扭 ±Mxy 的两个正交轴（相差 90°，不是同一轴）
    arc_t = pe.angle_circular_envelope(
        [math.radians(45.0), math.radians(-45.0)])
    check("±45° 轴跨度=90°", close(deg(arc_t["span_rad"]), 90.0, atol=1e-9))
    check("±45° 不误判集中", not arc_t["concentrated"])

    # 单点/空序列负例
    check("空角度序列拒绝", rejects(lambda: pe.angle_circular_envelope([])))
    check("非有限角度拒绝",
          rejects(lambda: pe.angle_circular_envelope([0.0, math.nan])))
    check("position 长度不符拒绝",
          rejects(lambda: pe.angle_circular_envelope(
              [0.0, 0.1], positions=[(0.0, 0.0)])))

    # ---- 3. 合成状态包络：σ1 控制方向 ≠ 方向弧端点 ----
    synth = [
        (1000.0, 200.0, 0.0, (0.0, 0.0)),      # σ1=150000, θ=0°
        (0.0, 0.0, 300.0, (1.0, 1.0)),         # σ2=-45000, θ=+45°
        (0.0, 0.0, -300.0, (2.0, 2.0)),        # σ2=-45000, θ=-45°
    ]
    sr = pe.stress_envelope_from_states(synth, THICK, min_sigma_fraction=0.0)
    sa = sr["direction_envelope"]
    theory["synthetic"] = {
        "sigma1_max": sr["sigma1_max"], "sigma2_min": sr["sigma2_min"],
        "theta_at_sigma1_deg": deg(sr["theta_at_sigma1"]),
        "span_deg": deg(sa["span_rad"]),
        "theta_min_deg": deg(sa["theta_min_rad"]),
        "theta_max_deg": deg(sa["theta_max_rad"]),
    }
    check("合成 σ1 max 闭式", close(sr["sigma1_max"], 150000.0))
    check("合成 σ1 控制位置", sr["x_sigma1"] == 0.0 and sr["y_sigma1"] == 0.0)
    check("合成 σ2 min 闭式", close(sr["sigma2_min"], -45000.0))
    check("σ2 控制位置非 σ1 控制位置", sr["x_sigma2"] != sr["x_sigma1"])
    check("σ1 控制方向=0°", close(deg(sr["theta_at_sigma1"]), 0.0, atol=1e-9))
    check("合成方向跨度=90°", close(deg(sa["span_rad"]), 90.0, atol=1e-9))
    check("方向端点含 ±45°",
          any(close(abs(deg(sa[k])), 45.0, atol=1e-9)
              for k in ("theta_min_rad", "theta_max_rad")))
    check("σ1 单点方向漏 45°（不可交换）",
          min(abs(deg(sr["theta_at_sigma1"]) - deg(sa[k]))
              for k in ("theta_min_rad", "theta_max_rad")) > 40.0)

    # 显著性阈值只影响方向统计，不改 σ1/σ2 包络
    sr_thr = pe.stress_envelope_from_states(synth, THICK,
                                            min_sigma_fraction=0.5)
    check("阈值不改 σ1 max", close(sr_thr["sigma1_max"], sr["sigma1_max"]))
    check("阈值不改 σ2 min", close(sr_thr["sigma2_min"], sr["sigma2_min"]))
    check("阈值记录丢弃数",
          sr_thr["direction_envelope"]["n_directions_dropped"] > 0)

    # ---- 4. 真实板影响面真跑 ----
    spec = pi.PlateSpec(nx=NX, ny=NY, a_m=A_M, b_m=B_M,
                        thickness_m=THICK, E=E, nu=NU, edges="SSSS")
    mesh = pi.PlateMesh(spec)
    surfs = {k: mesh.moment_influence_surface(RESPONSE, k)
             for k in ("mx", "my", "mxy")}
    case = vehicle_case()
    f = pi.uniform_load_vector(mesh, Q_DEAD)
    import numpy as np
    u = np.zeros(mesh.ndof)
    u[mesh.free] = np.linalg.solve(mesh.K[np.ix_(mesh.free, mesh.free)],
                                   f[mesh.free])
    i, j = mesh.nearest_node(*RESPONSE)
    dx = float(mesh.moment_generalized_load(i, j, "mx") @ u)
    dy = float(mesh.moment_generalized_load(i, j, "my") @ u)
    dxy = float(mesh.moment_generalized_load(i, j, "mxy") @ u)
    dead = mc.DeadMoment(dx, dy, dxy, label="Q_UNIFORM_2000N/m")

    fem = {
        "plate": pi.mesh_summary(mesh),
        "dead_moment": {"mx": dx, "my": dy, "mxy": dxy},
        "response_xy": RESPONSE,
    }
    check("真实板三面同网格",
          all(surfs[k].x == surfs["mx"].x and surfs[k].y == surfs["mx"].y
              for k in ("my", "mxy")))

    r_live = pe.principal_stress_envelope(
        surfs, case, THICK, include_grid=True)
    live_env = pi.principal_envelope(surfs["mx"], surfs["my"],
                                     surfs["mxy"], case)
    check("活载 σ1 max = 6·M1max/h²",
          close(r_live["sigma1_max"],
                6.0 * live_env["max_M1"] / THICK ** 2, rtol=1e-10))
    check("活载 σ1 控制位置对齐主弯矩",
          close(r_live["x_sigma1"], live_env["x_M1"], atol=1e-9)
          and close(r_live["y_sigma1"], live_env["y_M1"], atol=1e-9))
    check("活载扫描位置数>0", r_live["n_positions"] > 0)
    from influence_surface_2d import _positions
    n_x = len(_positions(surfs["mx"].x[0], surfs["mx"].x[-1],
                         case.step_x_m))
    check("grid 行数=扫描位置数（不含基线）",
          len(r_live["grid"]) == r_live["n_positions"] - 1)
    check("tracer 行数=纵向位置数",
          len(r_live["tracer"]) == n_x, f"{len(r_live['tracer'])} vs {n_x}")
    ar = r_live["direction_envelope"]
    check("方向弧跨度在 [0,π]（轴方向周期 π）",
          0.0 <= ar["span_rad"] <= math.pi + 1e-12)
    check("concentrated 与跨度阈值一致",
          ar["concentrated"] == (ar["span_rad"] < math.pi / 2 - 1e-12))
    check("方向统计有保留样本", ar["n_directions_used"] > 0)
    check("低应力噪声被阈值排除", ar["n_directions_dropped"] > 0)
    fem["live"] = {
        "sigma1_max": r_live["sigma1_max"],
        "sigma2_min": r_live["sigma2_min"],
        "span_deg": deg(ar["span_rad"]),
        "theta_mean_deg": deg(ar["theta_mean_rad"]),
        "concentrated": ar["concentrated"],
        "n_used": ar["n_directions_used"],
        "n_dropped": ar["n_directions_dropped"],
        "n_positions": r_live["n_positions"],
    }

    # 与 moment_combo 的 σ(M1) 严格对齐（同一恒载、同一组合）
    r_combo = pe.principal_stress_envelope(
        surfs, case, THICK, dead=dead, spec=ULTIMATE)
    mc_res = mc.combine_moment_envelope(dead, surfs, case, ULTIMATE,
                                       thickness_m=THICK)
    check("组合 σ1 max 与 moment_combo σ(M1) 对齐",
          close(r_combo["sigma1_max"], mc_res["sigma_m1_max"], rtol=1e-10))
    check("组合 M1 控制位置与 moment_combo 对齐",
          close(r_combo["x_sigma1"], mc_res["x_m1"], atol=1e-9)
          and close(r_combo["y_sigma1"], mc_res["y_m1"], atol=1e-9))
    check("组合 σ2 min 与 moment_combo M2 min 对齐",
          close(r_combo["sigma2_min"],
                6.0 * mc_res["m2_min"] / THICK ** 2, rtol=1e-10))
    fem["combo"] = {
        "gamma_g": ULTIMATE.gamma_g, "gamma_q": ULTIMATE.gamma_q,
        "sigma1_max": r_combo["sigma1_max"],
        "sigma2_min": r_combo["sigma2_min"],
        "span_deg": deg(r_combo["direction_envelope"]["span_rad"]),
    }

    # ---- 5. 负例与零污染 ----
    check("非法厚度拒绝",
          rejects(lambda: pe.stresses_from_components(1.0, 1.0, 1.0, 0.0)))
    check("非法阈值拒绝",
          rejects(lambda: pe.stress_envelope_from_states(
              synth, THICK, min_sigma_fraction=1.5)))
    check("空状态拒绝",
          rejects(lambda: pe.stress_envelope_from_states([], THICK)))
    check("全零应力拒绝",
          rejects(lambda: pe.stress_envelope_from_states(
              [(0.0, 0.0, 0.0)], THICK)))
    check("缺网格分量拒绝",
          rejects(lambda: pe.principal_stress_envelope(
              {k: surfs[k] for k in ("mx", "my")}, case, THICK)))
    check("dead/spec 不对称拒绝",
          rejects(lambda: pe.principal_stress_envelope(
              surfs, case, THICK, dead=dead)))
    bad = pi.InfluenceSurface2D(
        label="bad", x=[0.0, 1.0, 2.0], y=surfs["mx"].y,
        eta=[[0.0] * len(surfs["mx"].y) for _ in range(3)])
    check("网格不一致拒绝",
          rejects(lambda: pe.principal_stress_envelope(
              {**surfs, "mx": bad}, case, THICK)))

    from nl_parser import parse_full
    from nl_to_bridge import model_spec_to_bridge
    notes: list[str] = []
    ms = parse_full("40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载", notes)
    bspec, _ = model_spec_to_bridge(ms, notes=notes)
    dat = bspec.to_dat()
    _ = pe.principal_stress_envelope(surfs, case, THICK)
    check("主应力包络不改 .dat", bspec.to_dat() == dat)
    check("默认 .dat 无主应力段",
          "PRINCIPAL_STRESS" not in dat and "THETA_P" not in dat)

    result = {
        "scope": "G05 principal stress sigma1/sigma2/theta_p envelope (opt-in)",
        "midas_native": "unavailable (§10.3), not claimed",
        "theory": theory, "fem": fem,
        "checks": [{"name": n, "ok": ok, "detail": d} for n, ok, d in CHECKS],
        "summary": {"pass": sum(1 for _, ok, _ in CHECKS if ok),
                    "total": len(CHECKS),
                    "worst_rel": max(REL) if REL else 0.0,
                    "failed": [n for n, ok, _ in CHECKS if not ok]},
    }
    out = ROOT / "out" / "midas_principal_stress_result.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, ensure_ascii=False, indent=2),
                   encoding="utf-8")

    ok = result["summary"]["pass"]
    for name, passed, detail in CHECKS:
        print(f"{'PASS' if passed else 'FAIL'} {name}"
              + (f"  {detail}" if detail else ""))
    print(f"PASS midas_compare_principal_stress: {ok}/{len(CHECKS)} "
          f"worst_rel={result['summary']['worst_rel']:.3g}")
    return 0 if ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
