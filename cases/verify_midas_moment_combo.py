#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""板弯矩组合设计值守卫（离线，§37）。

检查 JTG D60 组合系数复用、线性分量可交换、主弯矩次可加性上界与严格
不可交换、恒载零齐次退化、三组合单调、σ=6M1/h²、负例与默认零污染；
``out/midas_moment_combo_result.json`` 存在时锁定 39 项真跑证据。
不调用 Midas API，不宣称 FEM≡Midas 组合结果一致。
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

import moment_combo as mc  # noqa: E402
import plate_influence_surface as pi  # noqa: E402
from combination import ALL, FREQUENT, QUASI, ULTIMATE  # noqa: E402
from influence_surface_2d import InfluenceSurface2D, SurfaceAxle, \
    SurfaceVehicleCase  # noqa: E402

EVIDENCE = ROOT / "out" / "midas_moment_combo_result.json"
LIVE = ROOT / "midas_compare_moment_combo.py"


def close(a: float, b: float, rtol: float = 1e-9,
          atol: float = 1e-12) -> bool:
    return math.isclose(float(a), float(b), rel_tol=rtol, abs_tol=atol)


def rejects(fn) -> bool:
    try:
        fn()
    except (ValueError, TypeError):
        return True
    return False


def small_case() -> SurfaceVehicleCase:
    axles = [SurfaceAxle(load_N=100.0, dx_m=0.0, dy_m=0.0),
             SurfaceAxle(load_N=100.0, dx_m=1.0, dy_m=0.0)]
    return SurfaceVehicleCase(name="V", axles=axles, step_x_m=0.5,
                              step_y_m=0.5, scan_y=False, y_fixed_m=0.5,
                              direction="FORWARD")


def small_surfs() -> dict[str, InfluenceSurface2D]:
    """解析影响面（不依赖板求解）：mx=1、my=2、mxy=0.5 常数面。"""
    x = [0.0, 1.0, 2.0]
    y = [0.0, 1.0]
    return {
        "mx": InfluenceSurface2D(label="MX", x=x, y=y,
                                 eta=[[1.0, 1.0], [1.0, 1.0], [1.0, 1.0]]),
        "my": InfluenceSurface2D(label="MY", x=x, y=y,
                                 eta=[[2.0, 2.0], [2.0, 2.0], [2.0, 2.0]]),
        "mxy": InfluenceSurface2D(label="MXY", x=x, y=y,
                                  eta=[[0.5, 0.5], [0.5, 0.5], [0.5, 0.5]]),
    }


def main() -> int:
    checks: list[tuple[str, bool]] = []
    surfs = small_surfs()
    case = small_case()
    dead = mc.DeadMoment(10.0, 5.0, 3.0)

    # ---- 数据与系数 ----
    checks.append(("组合系数复用 ALL 三条",
                   len(ALL) == 3
                   and ULTIMATE.gamma_g == 1.2 and ULTIMATE.gamma_q == 1.4
                   and FREQUENT.gamma_q == 0.7 and QUASI.gamma_q == 0.4))
    checks.append(("DeadMoment is_zero 判据",
                   mc.DeadMoment(0.0, 0.0, 0.0).is_zero and not dead.is_zero))

    # ---- combined_components_at 手算 ----
    px, py = 1.0, 0.5
    got = mc.combined_components_at(dead, surfs, case, ULTIMATE, px, py)
    # 两轴各 100N，mx=1、my=2、mxy=0.5 → 活载 = 200, 400, 100
    checks.append(("组合 Mx 手算逐值",
                   close(got["mx"], 1.2 * 10.0 + 1.4 * 200.0, rtol=1e-12)))
    checks.append(("组合 My 手算逐值",
                   close(got["my"], 1.2 * 5.0 + 1.4 * 400.0, rtol=1e-12)))
    checks.append(("组合 Mxy 手算逐值",
                   close(got["mxy"], 1.2 * 3.0 + 1.4 * 100.0, rtol=1e-12)))
    checks.append(("活载原始量手算逐值",
                   close(got["live_mx"], 200.0) and close(got["live_my"], 400.0)
                   and close(got["live_mxy"], 100.0)))

    # ---- 线性可交换 ----
    res = mc.combine_moment_envelope(dead, surfs, case, ULTIMATE)
    checks.append(("线性 Mx 包络可交换",
                   close(res["mx_max"], 1.2 * 10.0 + 1.4 * 200.0, rtol=1e-12)))
    checks.append(("线性 My 包络可交换",
                   close(res["my_max"], 1.2 * 5.0 + 1.4 * 400.0, rtol=1e-12)))

    # ---- 主弯矩：次可加性 + 严格不可交换 + 齐次退化 ----
    # 常值面上 M1 = (Mx+My)/2 + hypot((Mx-My)/2, Mxy)
    live_m1 = pi.principal_moments(200.0, 400.0, 100.0)[0]
    naive = mc.naive_linear_principal(dead, live_m1, ULTIMATE)
    checks.append(("次可加性上界成立", naive >= res["m1_max"] - 1e-9))
    # 恒载与活载共线（主方向一致）时次可加取等号：退化证据
    collinear = mc.DeadMoment(20.0, 40.0, 10.0)   # = 0.1 × 活载 (200,400,100)
    r_col = mc.combine_moment_envelope(collinear, surfs, case, ULTIMATE)
    naive_col = mc.naive_linear_principal(collinear, live_m1, ULTIMATE)
    checks.append(("主方向一致时取等号",
                   close(naive_col, r_col["m1_max"], rtol=1e-12)))
    # 换用主方向不同的恒载（纯扭）制造严格差异
    dom = mc.DeadMoment(0.0, 0.0, 3000.0)
    r_dom = mc.combine_moment_envelope(dom, surfs, case, ULTIMATE)
    naive_dom = mc.naive_linear_principal(dom, live_m1, ULTIMATE)
    checks.append(("主方向不一致时严格 >（反例）",
                   naive_dom > r_dom["m1_max"] + 1e-6
                   and naive_dom >= r_dom["m1_max"] - 1e-9))
    zero = mc.DeadMoment(0.0, 0.0, 0.0)
    r_zero = mc.combine_moment_envelope(zero, surfs, case, ULTIMATE)
    checks.append(("恒载零齐次退化",
                   close(r_zero["m1_max"], 1.4 * live_m1, rtol=1e-12)
                   and not r_zero["has_dead"]))

    # ---- 组合集合与单调 ----
    combos = mc.moment_combinations(dead, surfs, case, ALL)
    checks.append(("三组合顺序与系数",
                   [c["combo"] for c in combos] == ["ultimate", "frequent", "quasi"]
                   and combos[0]["gamma_g"] == 1.2
                   and combos[2]["gamma_q"] == 0.4))
    checks.append(("正弯矩单调 U>F>Q",
                   combos[0]["m1_max"] > combos[1]["m1_max"] > combos[2]["m1_max"]))

    # ---- 应力与输出 ----
    res_t = mc.combine_moment_envelope(dead, surfs, case, ULTIMATE,
                                       thickness_m=0.2)
    checks.append(("σ=6M1/h² 逐值",
                   close(res_t["sigma_m1_max"],
                         pi.stress_from_moment(res_t["m1_max"], 0.2),
                         rtol=1e-12)))
    checks.append(("无厚度 σ=None",
                   mc.combine_moment_envelope(dead, surfs, case,
                                              ULTIMATE)["sigma_m1_max"] is None))
    grid = mc.combine_moment_envelope(dead, surfs, case, ULTIMATE,
                                      include_grid=True)["grid"]
    checks.append(("include_grid 七列", len(grid[0]) == 7))
    checks.append(("Tracer 纵向递增",
                   all(res["tracer"][k + 1][0] > res["tracer"][k][0]
                       for k in range(len(res["tracer"]) - 1))))
    table = mc.moment_combo_table(combos)
    checks.append(("汇总表三行且注明非线性",
                   len(table["rows"]) == 3 and "非线性" in table["note"]))

    # ---- 负例 ----
    checks.append(("非有限恒载拒绝",
                   rejects(lambda: mc.DeadMoment(math.nan, 0.0, 0.0))))
    checks.append(("空标签拒绝",
                   rejects(lambda: mc.DeadMoment(1.0, 1.0, 1.0, ""))))
    checks.append(("缺分量拒绝",
                   rejects(lambda: mc.combine_moment_envelope(
                       dead, {"mx": surfs["mx"], "my": surfs["my"]},
                       case, ULTIMATE))))
    bad = InfluenceSurface2D(label="bad", x=[0.0, 1.0, 3.0], y=surfs["mx"].y,
                             eta=[[0.0, 0.0] for _ in range(3)])
    checks.append(("网格不一致拒绝",
                   rejects(lambda: mc.combine_moment_envelope(
                       dead, {**surfs, "mx": bad}, case, ULTIMATE))))
    checks.append(("非法厚度拒绝",
                   rejects(lambda: mc.combine_moment_envelope(
                       dead, surfs, case, ULTIMATE, thickness_m=0.0))))
    checks.append(("非有限位置拒绝",
                   rejects(lambda: mc.combined_components_at(
                       dead, surfs, case, ULTIMATE, math.nan, 0.5))))
    bad_spec = ULTIMATE.__class__(key="x", name="x", gamma_g=-1.0,
                                  gamma_q=1.0, expr="x", use="x", basis="x")
    checks.append(("负系数拒绝",
                   rejects(lambda: mc.combine_moment_envelope(
                       dead, surfs, case, bad_spec))))
    checks.append(("非有限活载 M1 反例拒绝",
                   rejects(lambda: mc.naive_linear_principal(
                       dead, math.inf, ULTIMATE))))

    # ---- 零污染 ----
    from nl_parser import parse_full
    from nl_to_bridge import model_spec_to_bridge
    notes: list[str] = []
    ms = parse_full("40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载", notes)
    bspec, _ = model_spec_to_bridge(ms, notes=notes)
    dat = bspec.to_dat()
    _ = mc.combine_moment_envelope(dead, surfs, case, ULTIMATE)
    checks.append(("组合求解不改 .dat", bspec.to_dat() == dat))
    checks.append(("默认 .dat 无组合段",
                   "MOMENT_COMBO" not in dat and "PRINCIPAL" not in dat))
    checks.append(("真跑脚本存在", LIVE.is_file()))

    # ---- 可选真跑证据 ----
    if EVIDENCE.exists():
        ev = json.loads(EVIDENCE.read_text(encoding="utf-8"))
        s = ev.get("summary", {})
        checks.append(("证据 39/39 全绿", s.get("pass") == 39
                       and s.get("total") == 39 and not s.get("failed")))
        checks.append(("证据误差 ≤0.1%",
                       float(s.get("worst_rel", 1.0)) <= 1e-3))
        th, fe = ev.get("theory", {}), ev.get("fem", {})
        checks.append(("控制 M1 证据逐值",
                       close(fe.get("control", {}).get("m1"),
                             th.get("control", {}).get("m1"), rtol=1e-11)))
        checks.append(("次可加性上界证据",
                       float(th.get("naive_upper", 0.0))
                       >= float(fe.get("correct_m1", 0.0)) - 1e-9))
        checks.append(("严格不可交换证据（>5%）",
                       float(th.get("dom_rel_diff", 0.0)) > 0.05))
        checks.append(("齐次退化证据",
                       close(fe.get("zero_dead_m1"),
                             th.get("zero_dead_m1"), rtol=1e-9)))
        checks.append(("线性可交换证据",
                       close(fe.get("linear_mx_max"),
                             th.get("linear_mx_max"), rtol=1e-9)))
        checks.append(("Mxy 主导反例证据",
                       float(th.get("dom_naive", 0.0))
                       > float(fe.get("dom_correct_m1", 0.0))))
    else:
        checks.append(("组合真跑证据 SKIP（本地文件缺失）", True))

    bad = [name for name, ok in checks if not ok]
    if bad:
        print("FAIL verify_midas_moment_combo:", ", ".join(bad))
        return 1
    print(f"PASS verify_midas_moment_combo: {len(checks)}/{len(checks)} "
          "JTG 组合、线性可交换、主弯矩次可加性与零污染均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
