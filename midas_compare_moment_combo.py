#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""G05 扩展：板弯矩影响面 × JTG D60 组合设计值（§37 真跑锚点）。

在 §34~§36 的 16 自由度 Hermite 协调板弯矩影响面上，按 §36 登记的
「无弯矩组合设计值」边界补齐：组合系数复用 ``combination.ALL``，
主弯矩按每个车队位置先重组三分量再取包络。

核心数学锚点（比「数值不同」更强）：
* M1 是 [[Mx,Mxy],[Mxy,My]] 的最大特征值，1 次齐次且凸 ⇒ 次可加：
      M1(γG·G + γQ·Q) ≤ γG·M1(G) + γQ·M1(Q)
  错误做法（先组合主弯矩）恒为上界，恒载与活载主方向不一致时严格大于。
* 线性分量 Mx/My/Mxy 可交换（先取包络再乘系数 = 先乘系数再取包络）；
  主弯矩不可交换——同一算例两类分量的对比是判别性证据。
* 齐次退化：恒载为零时正确值 = γQ·活载 M1 包络（等号成立）。

不调用 Midas、不构造 payload、不宣称 FEM≡Midas 组合结果一致。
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
import moment_combo as mc  # noqa: E402
from combination import ALL, FREQUENT, QUASI, ULTIMATE  # noqa: E402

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


def manual_components(surfs: dict[str, Any], case: Any,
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
    import numpy as np
    plate = pi.PlateSpec(nx=NX, ny=NY, a_m=A_M, b_m=B_M,
                         thickness_m=THICK, E=E, nu=NU, edges="SSSS")
    mesh = pi.PlateMesh(plate)
    surfs = {k: mesh.moment_influence_surface(RESPONSE, k)
             for k in ("mx", "my", "mxy")}
    case = vehicle_case()

    # 真实均布恒载弯矩（偏心点，Mxy 非零）
    f = pi.uniform_load_vector(mesh, Q_DEAD)
    u = np.zeros(mesh.ndof)
    u[mesh.free] = np.linalg.solve(mesh.K[np.ix_(mesh.free, mesh.free)],
                                   f[mesh.free])
    i, j = mesh.nearest_node(*RESPONSE)

    def uni(kind: str) -> float:
        return float(mesh.moment_generalized_load(i, j, kind) @ u)

    dx, dy, dxy = uni("mx"), uni("my"), uni("mxy")
    dead = mc.DeadMoment(dx, dy, dxy, label="Q_UNIFORM_2000N/m")

    theory: dict[str, Any] = {}
    fem: dict[str, Any] = {}

    # ---- 1. 影响面与恒载 ----
    for k in ("mx", "my", "mxy"):
        check(f"{k} 影响面网格规模",
              len(surfs[k].x) == NX + 1 and len(surfs[k].eta) == NX + 1
              and len(surfs[k].eta[0]) == NY + 1)
    check("偏心恒载 Mxy 非零", abs(dxy) > 1.0,
          f"Mxy={dxy:.6g}")
    check("恒载三分量有限",
          all(math.isfinite(v) for v in (dx, dy, dxy)))

    # ---- 2. combined_components_at 手算逐值 ----
    px, py = 2.0, 1.0
    got = mc.combined_components_at(dead, surfs, case, ULTIMATE, px, py)
    mx, my, mxy = manual_components(surfs, case, px, py)
    check("组合三分量 Mx 手算逐值",
          close(got["mx"], ULTIMATE.gamma_g * dx + ULTIMATE.gamma_q * mx,
                rtol=1e-11))
    check("组合三分量 My 手算逐值",
          close(got["my"], ULTIMATE.gamma_g * dy + ULTIMATE.gamma_q * my,
                rtol=1e-11))
    check("组合三分量 Mxy 手算逐值",
          close(got["mxy"], ULTIMATE.gamma_g * dxy + ULTIMATE.gamma_q * mxy,
                rtol=1e-11))
    check("活载原始三分量与扫描一致",
          close(got["live_mx"], mx, rtol=1e-11)
          and close(got["live_my"], my, rtol=1e-11)
          and close(got["live_mxy"], mxy, rtol=1e-11))
    theory["components_at"] = {
        "px": px, "py": py, "live_mx": mx, "live_my": my, "live_mxy": mxy,
        "combined_mx": ULTIMATE.gamma_g * dx + ULTIMATE.gamma_q * mx,
        "combined_my": ULTIMATE.gamma_g * dy + ULTIMATE.gamma_q * my,
        "combined_mxy": ULTIMATE.gamma_g * dxy + ULTIMATE.gamma_q * mxy,
    }
    fem["components_at"] = {
        "mx": got["mx"], "my": got["my"], "mxy": got["mxy"],
        "live_mx": got["live_mx"], "live_my": got["live_my"],
        "live_mxy": got["live_mxy"],
    }

    # ---- 3. 主弯矩包络与控制位置手算 ----
    res_u = mc.combine_moment_envelope(dead, surfs, case, ULTIMATE,
                                       thickness_m=THICK)
    cpx, cpy = res_u["x_m1"], res_u["y_m1"]
    mx_c, my_c, mxy_c = manual_components(surfs, case, cpx, cpy)
    comb_c = (ULTIMATE.gamma_g * dx + ULTIMATE.gamma_q * mx_c,
              ULTIMATE.gamma_g * dy + ULTIMATE.gamma_q * my_c,
              ULTIMATE.gamma_g * dxy + ULTIMATE.gamma_q * mxy_c)
    p1_c, p2_c = pi.principal_moments(*comb_c)
    check("控制位置 M1 手算逐值",
          close(res_u["m1_max"], p1_c, rtol=1e-11),
          f"{res_u['m1_max']:.9g} vs {p1_c:.9g}")
    check("控制位置 M1 ≥ M2", p1_c >= p2_c)
    check("控制位置在扫描范围内",
          0.0 <= cpx <= A_M and 0.0 <= cpy <= B_M,
          f"({cpx}, {cpy})")
    check("扫描位置数正确", res_u["n_positions"] > 100,
          str(res_u["n_positions"]))
    theory["control"] = {"px": cpx, "py": cpy, "mx": comb_c[0],
                         "my": comb_c[1], "mxy": comb_c[2],
                         "m1": p1_c, "m2": p2_c}
    fem["control"] = {"m1": res_u["m1_max"], "m2": res_u["m2_min"],
                      "px": cpx, "py": cpy}

    # ---- 4. 线性分量可交换（与 scan_surface 对齐）----
    # Mx/Mxy 活载包络用独立 scan_surface，再乘系数 + 恒载
    from influence_surface_2d import scan_surface
    env_mx = scan_surface(surfs["mx"], case, include_grid=True)
    expect_mx_max = ULTIMATE.gamma_g * dx + ULTIMATE.gamma_q * env_mx["max_N"]
    expect_mx_min = ULTIMATE.gamma_g * dx + ULTIMATE.gamma_q * env_mx["min_N"]
    check("线性 Mx max 可交换",
          close(res_u["mx_max"], expect_mx_max, rtol=1e-9),
          f"{res_u['mx_max']:.9g} vs {expect_mx_max:.9g}")
    check("线性 Mx min 可交换",
          close(res_u["mx_min"], expect_mx_min, rtol=1e-9))
    theory["linear_mx_max"] = expect_mx_max
    fem["linear_mx_max"] = res_u["mx_max"]

    # ---- 5. 主弯矩不可交换：次可加性上界 + 严格差异 ----
    live_env = pi.principal_envelope(surfs["mx"], surfs["my"], surfs["mxy"],
                                     case)
    naive = mc.naive_linear_principal(dead, live_env["max_M1"], ULTIMATE)
    check("次可加性 naive ≥ correct（上界）",
          naive >= res_u["m1_max"] - 1e-9,
          f"naive={naive:.6g} correct={res_u['m1_max']:.6g}")
    # Mx 主导恒载：主方向与活载不同 → 严格大于
    dom = mc.DeadMoment(20000.0, 5000.0, 0.0)
    r_dom = mc.combine_moment_envelope(dom, surfs, case, ULTIMATE)
    naive_dom = mc.naive_linear_principal(dom, live_env["max_M1"], ULTIMATE)
    rel_dom = (naive_dom - r_dom["m1_max"]) / abs(r_dom["m1_max"])
    check("主方向不一致时严格不可交换（>5%）", rel_dom > 0.05,
          f"rel={rel_dom:.4%}")
    check("上界对 Mx 主导也成立",
          naive_dom >= r_dom["m1_max"] - 1e-9)
    theory["naive_upper"] = naive
    fem["correct_m1"] = res_u["m1_max"]
    theory["dom_naive"] = naive_dom
    fem["dom_correct_m1"] = r_dom["m1_max"]
    theory["dom_rel_diff"] = rel_dom

    # ---- 6. 齐次退化：恒载零 → γQ·活载 M1 包络 ----
    zero = mc.DeadMoment(0.0, 0.0, 0.0)
    r_zero = mc.combine_moment_envelope(zero, surfs, case, ULTIMATE)
    expect_zero = ULTIMATE.gamma_q * live_env["max_M1"]
    check("恒载零齐次退化逐值",
          close(r_zero["m1_max"], expect_zero, rtol=1e-9),
          f"{r_zero['m1_max']:.9g} vs {expect_zero:.9g}")
    check("恒载零 has_dead=False", not r_zero["has_dead"])
    theory["zero_dead_m1"] = expect_zero
    fem["zero_dead_m1"] = r_zero["m1_max"]

    # ---- 7. 三组合系数与单调 ----
    combos = mc.moment_combinations(dead, surfs, case, ALL, thickness_m=THICK)
    check("三组合齐全且顺序一致",
          len(combos) == 3 and [c["combo"] for c in combos]
          == [ULTIMATE.key, FREQUENT.key, QUASI.key])
    check("ULTIMATE 系数", combos[0]["gamma_g"] == 1.2
          and combos[0]["gamma_q"] == 1.4)
    check("FREQUENT 系数", combos[1]["gamma_g"] == 1.0
          and combos[1]["gamma_q"] == 0.7)
    check("QUASI 系数", combos[2]["gamma_g"] == 1.0
          and combos[2]["gamma_q"] == 0.4)
    check("正弯矩单调 U>F>Q",
          combos[0]["m1_max"] > combos[1]["m1_max"] > combos[2]["m1_max"],
          " > ".join(f"{c['m1_max']:.4g}" for c in combos))

    # ---- 8. 应力换算 ----
    check("σ=6M1/h² 逐值",
          close(res_u["sigma_m1_max"],
                pi.stress_from_moment(res_u["m1_max"], THICK), rtol=1e-14))
    check("应力系数 6/h²=150", close(6.0 / THICK ** 2, 150.0, rtol=1e-14))
    check("无厚度时 σ 为 None",
          mc.combine_moment_envelope(dead, surfs, case, ULTIMATE)["sigma_m1_max"]
          is None)
    theory["stress_coefficient"] = 6.0 / THICK ** 2
    fem["sigma_m1_max"] = res_u["sigma_m1_max"]

    # ---- 9. 输出结构 ----
    rg = mc.combine_moment_envelope(dead, surfs, case, ULTIMATE,
                                    include_grid=True)
    check("include_grid 输出 7 列",
          len(rg["grid"]) > 0 and len(rg["grid"][0]) == 7)
    check("Tracer 纵向位置递增",
          all(rg["tracer"][k + 1][0] > rg["tracer"][k][0]
              for k in range(len(rg["tracer"]) - 1)))
    table = mc.moment_combo_table(combos)
    check("汇总表三行", len(table["rows"]) == 3)
    check("汇总表注明非线性", "不是" in table["note"] and "γ_G" in table["note"])

    # ---- 10. 负例 ----
    check("非有限恒载拒绝",
          rejects(lambda: mc.DeadMoment(math.nan, 0.0, 0.0)))
    check("空标签拒绝", rejects(lambda: mc.DeadMoment(1.0, 1.0, 1.0, "  ")))
    check("缺分量拒绝",
          rejects(lambda: mc.combine_moment_envelope(
              dead, {k: surfs[k] for k in ("mx", "my")}, case, ULTIMATE)))
    bad = pi.InfluenceSurface2D(label="bad", x=[0.0, 1.0, 2.0],
                                y=surfs["mx"].y,
                                eta=[[0.0] * len(surfs["mx"].y) for _ in range(3)])
    check("网格不一致拒绝",
          rejects(lambda: mc.combine_moment_envelope(
              dead, {**surfs, "mx": bad}, case, ULTIMATE)))
    check("非法厚度拒绝",
          rejects(lambda: mc.combine_moment_envelope(
              dead, surfs, case, ULTIMATE, thickness_m=-0.1)))

    # ---- 11. 默认零污染 ----
    from nl_parser import parse_full
    from nl_to_bridge import model_spec_to_bridge
    notes: list[str] = []
    ms = parse_full("40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载", notes)
    bspec, _ = model_spec_to_bridge(ms, notes=notes)
    dat = bspec.to_dat()
    _ = mc.combine_moment_envelope(dead, surfs, case, ULTIMATE)
    check("组合求解不改 .dat", bspec.to_dat() == dat)
    check("默认 .dat 无组合设计值段",
          "MOMENT_COMBO" not in dat and "PRINCIPAL" not in dat)

    result = {
        "scope": "G05 plate moment combination design values (BridgeStudio opt-in)",
        "theory": theory, "fem": fem,
        "checks": [{"name": n, "ok": ok, "detail": d} for n, ok, d in CHECKS],
        "summary": {"pass": sum(1 for _, ok, _ in CHECKS if ok),
                    "total": len(CHECKS),
                    "worst_rel": max(REL) if REL else 0.0,
                    "failed": [n for n, ok, _ in CHECKS if not ok]},
    }
    out = ROOT / "out" / "midas_moment_combo_result.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, ensure_ascii=False, indent=2),
                   encoding="utf-8")

    ok = result["summary"]["pass"]
    for name, passed, detail in CHECKS:
        print(f"{'PASS' if passed else 'FAIL'} {name}"
              + (f"  {detail}" if detail else ""))
    print(f"PASS midas_compare_moment_combo: {ok}/{len(CHECKS)} "
          f"worst_rel={result['summary']['worst_rel']:.3g}")
    return 0 if ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
