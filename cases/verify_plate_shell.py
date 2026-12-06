#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""板壳单元进桥梁主链守卫：解析锚点 + 平衡 + 零污染 + Midas §45 证据。"""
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

import plate_shell_3d as ps  # noqa: E402
import plate_influence_surface as pi  # noqa: E402
import report_3d  # noqa: E402
from grillage_3d import build_box_grillage_3d  # noqa: E402
from result_3d import SolveResult  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def close(a: float, b: float, *, rtol: float, atol: float = 1e-9) -> bool:
    return math.isclose(float(a), float(b), rel_tol=rtol, abs_tol=atol)


def navier_uniform_w(a: float, b: float, D: float, q: float,
                     x: float, y: float, terms: int = 121) -> float:
    out = 0.0
    for m in range(1, terms + 1, 2):
        for n in range(1, terms + 1, 2):
            out += (math.sin(m * math.pi * x / a) * math.sin(n * math.pi * y / b)
                    / (m * n * ((m / a) ** 2 + (n / b) ** 2) ** 2))
    return 16.0 * q * out / (D * math.pi ** 6)


def main() -> int:
    A, B, T, E, NU = 4.0, 3.0, 0.2, 3.0e10, 0.2
    D = E * T ** 3 / (12.0 * (1.0 - NU ** 2))

    # 1. 均布载四边简支：中心挠度 Navier 锚点
    udl = ps.PlateShellCase(name="UDL", nx=12, ny=12, a_m=A, b_m=B,
                            thickness_m=T, E=E, nu=NU, edges="SSSS",
                            uniform_q_N_m2=-1000.0)
    r = ps.solve_plate_shell(udl)
    wc = r["w_field_m"][6][6]
    nav_w = navier_uniform_w(A, B, D, -1000.0, A / 2, B / 2)
    check("均布中心挠度 vs Navier", close(wc, nav_w, rtol=0.01),
          f"fem={wc:.6e} navier={nav_w:.6e}")

    # 2. 均布中心弯矩 Mx/My vs Navier（2% 量级，12×12）
    mxc = [m for m in r["moments"] if abs(m["x_m"] - A / 2) < B / 12
           and abs(m["y_m"] - B / 2) < B / 12]
    mx_avg = sum(m["Mx_Nm_per_m"] for m in mxc) / len(mxc)
    my_avg = sum(m["My_Nm_per_m"] for m in mxc) / len(mxc)
    nav_mx = pi.navier_uniform_moment(A, B, D, NU, A / 2, B / 2,
                                      "mx", q=-1000.0)
    nav_my = pi.navier_uniform_moment(A, B, D, NU, A / 2, B / 2,
                                      "my", q=-1000.0)
    check("均布中心 Mx vs Navier", close(mx_avg, nav_mx, rtol=0.03),
          f"fem={mx_avg:.4g} navier={nav_mx:.4g}")
    check("均布中心 My vs Navier", close(my_avg, nav_my, rtol=0.03),
          f"fem={my_avg:.4g} navier={nav_my:.4g}")

    # 3. 点载四边简支：中心挠度 Navier 点载锚点
    pt = ps.PlateShellCase(name="PT", nx=12, ny=12, a_m=A, b_m=B,
                           thickness_m=T, E=E, nu=NU, edges="SSSS",
                           point_loads=[ps.PlatePointLoad(
                               x_m=A / 2, y_m=B / 2, value_N=-1000.0)])
    rp = ps.solve_plate_shell(pt)
    wpc = rp["w_field_m"][6][6]
    nav_pt = pi.navier_point_deflection(A, B, D, NU, (A / 2, B / 2),
                                        (A / 2, B / 2), terms=121) * -1000.0
    check("点载中心挠度 vs Navier", close(wpc, nav_pt, rtol=0.01),
          f"fem={wpc:.6e} navier={nav_pt:.6e}")

    # 4. 平衡：均布支反力之和 = -总荷载
    eq = r["equilibrium"]
    check("竖向平衡残差 < 1e-6 N", abs(eq["residual_N"]) < 1e-6,
          f"residual={eq['residual_N']:.3e} N")
    check("总荷载 = q·a·b",
          close(eq["total_load_N"], -1000.0 * A * B, rtol=1e-12),
          f"{eq['total_load_N']:.6g}")

    # 5. 主弯矩公式与主应力：M1≥M2、σ=6M/h²
    m0 = r["moments"][0]
    check("主弯矩 M1 ≥ M2", m0["M1_Nm_per_m"] >= m0["M2_Nm_per_m"])
    check("σ=6M/h² 口径",
          close(m0["sigma1_Pa"], 6.0 * m0["M1_Nm_per_m"] / T ** 2, rtol=1e-12))

    # 6. 负例：全自由边、荷载不在节点、零荷载
    def rejects(label: str, fn) -> None:
        try:
            fn()
            check(f"负例 {label}", False)
        except (ValueError, TypeError):
            check(f"负例 {label}", True)

    rejects("四边全自由", lambda: ps.PlateShellCase(
        a_m=4.0, b_m=3.0, thickness_m=0.2, E=E, edges="FFFF"))
    rejects("点荷载不在节点", lambda: ps.solve_plate_shell(
        ps.PlateShellCase(a_m=4.0, b_m=3.0, thickness_m=0.2, E=E, nx=3, ny=3,
                          point_loads=[ps.PlatePointLoad(x_m=1.3, y_m=1.0,
                                                         value_N=-1000.0)])))
    rejects("零轴载", lambda: ps.PlatePointLoad(x_m=1.0, y_m=1.0, value_N=0.0))

    # 7. 零污染：默认 plate 结果不进表、SCOPE_NOTE 明示不改内核
    check("空 plate 结果不出表", ps.plate_shell_tables({}) == {})
    tabs = ps.plate_shell_tables(r)
    check("plate 结果出两张表",
          "plate_summary_table" in tabs and "plate_moment_table" in tabs)
    check("SCOPE_NOTE 明示零污染",
          "不改 FEM-Eigen 内核" in ps.SCOPE_NOTE and "不写 .dat" in ps.SCOPE_NOTE)

    # 8. 主链接入：opt-in 数据位、.dat 零污染、结果表与报告同源
    def new_plate_case() -> ps.PlateShellCase:
        return ps.PlateShellCase(
            name="DECK", nx=4, ny=4, a_m=4.0, b_m=3.0,
            thickness_m=0.2, E=E, nu=NU, edges="SSSS",
            point_loads=[ps.PlatePointLoad(x_m=2.0, y_m=1.5, value_N=-1000.0)])

    base_model = build_box_grillage_3d()
    plate_model = build_box_grillage_3d()
    plate_model.plate_cases = [new_plate_case()]
    check("ModelSpec3D 接受 plate_cases", len(plate_model.plate_cases) == 1)
    check("plate_cases 不写 .dat", base_model.to_dat() == plate_model.to_dat())

    res_plain = SolveResult(kind="grillage3d", title=base_model.title)
    ps.apply_plate_cases(base_model, res_plain)
    tabs_plain = res_plain.tables(base_model)
    check("无工况 plate 结果为空", res_plain.plate == {})
    check("无工况不出板表", not any(k.startswith("plate_") for k in tabs_plain))

    res_int = SolveResult(kind="grillage3d", title=plate_model.title)
    ps.apply_plate_cases(plate_model, res_int)
    tabs_int = res_int.tables(plate_model)
    check("opt-in 求解挂 res.plate", res_int.plate.get("kind") == "plate_shell")
    check("统一结果表出板表",
          {"plate_summary_table", "plate_moment_table"} <= set(tabs_int))
    rep = report_3d.build_document(
        res_int, plate_model,
        out_dir=str(ROOT / "out" / "verify_plate_shell"))
    check("报告出板壳章",
          "板壳静力（Kirchhoff 薄板，设计辅助）"
          in [b.get("text") for b in rep.blocks])
    check("报告板表与结果同源",
          all(rep.tables.get(k) == tabs_int[k]
              for k in ("plate_summary_table", "plate_moment_table")))

    def rejects_apply(label: str, model) -> None:
        try:
            ps.apply_plate_cases(
                model, SolveResult(kind="grillage3d", title=model.title))
            check(f"负例 {label}", False)
        except (ValueError, TypeError):
            check(f"负例 {label}", True)

    multi = build_box_grillage_3d()
    multi.plate_cases = [new_plate_case(), new_plate_case()]
    wrong = build_box_grillage_3d()
    wrong.plate_cases = [{"a_m": 4.0}]
    rejects_apply("多块板显式拒绝", multi)
    rejects_apply("非 PlateShellCase 拒绝", wrong)

    # 内核可用时追加 3D 主链真跑；缺席只跳过，不把环境缺失冒充逻辑失败。
    from solver_3d import solve as solve3d, solvers  # noqa: E402

    spec = solvers().get("grillage3d")
    if spec is not None and spec.available():
        res_true = solve3d(
            plate_model, kind="grillage3d",
            out_dir=str(ROOT / "out" / "verify_plate_shell" / "solve"),
            dat_name="plate_shell.dat")
        tabs_true = res_true.tables(plate_model)
        check("主链真跑挂板结果", res_true.plate.get("kind") == "plate_shell")
        check("主链真跑出板表",
              {"plate_summary_table", "plate_moment_table"} <= set(tabs_true))
    else:
        check("3D 内核缺席，主链真跑跳过", True)

    # 9. Midas §45 本体收敛证据（LIVE，缺失 SKIP 不虚报）
    ev = ROOT / "out" / "midas_plate_absolute_result.json"
    if ev.is_file():
        d = json.loads(ev.read_text(encoding="utf-8"))
        if d.get("status") == "LIVE":
            check("§45 Midas 本体 LIVE", d["summary"]["failed"] == [],
                  f"{d['summary']['pass']}/{d['summary']['total']}")
            check("§45 细网格 FEM≈Midas < 3%",
                  float(d["fine_diff_frac"]) < 0.03,
                  f"{float(d['fine_diff_frac']):.3%}")
        else:
            check("§45 证据非 LIVE（跳过）", True, str(d.get("status")))
    else:
        check("§45 证据缺席（跳过）", True)

    ok = sum(1 for _, good, _ in CHECKS if good)
    for name, good, detail in CHECKS:
        print(f"{'PASS' if good else 'FAIL'} {name}" + (f"  {detail}" if detail else ""))
    print(f"verify_plate_shell: {ok}/{len(CHECKS)}")
    return 0 if ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
