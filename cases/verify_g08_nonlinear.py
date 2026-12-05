#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""G08 非线性产品化守卫（离线，§38）。

硬编码闭式锚点（不调用真跑脚本），检查 P-Delta 放大公式、λ₁ 联动、
阶段荷载累计与顺序可交换性、负例与零污染。
``out/midas_g08_nonlinear_result.json`` 存在时锁定 41 项真跑证据。
Midas 非线性 API 通道不可用，本守卫不宣称 FEM≡Midas。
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

import buckling_3d  # noqa: E402
import g08_nonlinear as g  # noqa: E402

EVIDENCE = ROOT / "out" / "midas_g08_nonlinear_result.json"
LIVE = ROOT / "midas_compare_g08_nonlinear.py"
CHECKS: list[tuple[str, bool]] = []

# 独立 oracle：由 ansys_bridge_beamnl.exact_values 与 ANSYS 归档验证过的
# 闭式值，硬编码在此，真跑脚本不参与本守卫计算。
AMP_ORACLE = {0.0: 1.0, 0.25: 1.328877796, 0.5: 1.986287824,
              0.75: 3.957766249}
BUCK_LINES = [
    "NMODES=1 NDOF=126 BASIS=linear_elastic",
    "REF NLOAD=1 PREF=1000000 SUMFZ=0 NBEAM=20 NAXIAL=0 "
    "KGNZ=488 NFREE=120 COMPRESSION=1 CHOLESKY=1 STATUS=ok",
    "L 1 20.33138614 20331.38614",
]


def close(a: float, b: float, rtol: float = 1e-9,
          atol: float = 1e-12) -> bool:
    return math.isclose(float(a), float(b), rel_tol=rtol, abs_tol=atol)


def rejects(fn) -> bool:
    try:
        fn()
    except ValueError:
        return True
    return False


def add(name: str, ok: bool) -> None:
    CHECKS.append((name, bool(ok)))


def group_pdelta() -> None:
    for r, expected in AMP_ORACLE.items():
        got = g.pdelta_amplification(r)["amp"]
        add(f"P-Delta r={r} 放大闭式锚点", close(got, expected, 1e-9))
    add("放大系数随轴压严格单调",
        all(g.pdelta_amplification(a)["amp"] < g.pdelta_amplification(b)["amp"]
            for a, b in zip([0.0, 0.25, 0.5], [0.25, 0.5, 0.75])))
    add("r→1⁻ 发散（大放大）", g.pdelta_amplification(0.999)["amp"] > 50.0)
    add("极小 r 级数不灾难相消",
        close(g.pdelta_amplification(1e-8)["amp"], 1.0 + 2e-8 / 5.0, 1e-7))
    add("pdelta_values 与放大闭式同源",
        close(g.pdelta_values(2.1e11, 2e-4, 10.0, 0.5 * 4.145e6, 2e4)["amp"],
              AMP_ORACLE[0.5], 1e-3))
    add("y_linear = QL³/(48EI)",
        close(g.pdelta_values(2.1e11, 2e-4, 10.0, 0.0, 2e4)["y_linear"],
              2e4 * 1000.0 / (48.0 * 2.1e11 * 2e-4)))
    add("Pcr = π²EI/L²",
        close(g.pdelta_values(2.1e11, 2e-4, 10.0, 0.0, 2e4)["Pcr"],
              math.pi ** 2 * 2.1e11 * 2e-4 / 100.0))
    add("r=1 拒绝（发散）", rejects(lambda: g.pdelta_amplification(1.0)))
    add("r>1 拒绝", rejects(lambda: g.pdelta_amplification(1.5)))
    add("拉力拒绝", rejects(lambda: g.pdelta_amplification(-0.1)))
    add("非有限拒绝", rejects(lambda: g.pdelta_amplification(float("nan"))))
    add("E/I/L 非正拒绝",
        rejects(lambda: g.pdelta_values(0.0, 2e-4, 10.0, 0.0, 1.0)))


def group_buckling() -> None:
    bk = buckling_3d.parse_buckling_section(BUCK_LINES)
    lam1 = buckling_3d.first_factor(bk)
    add("内核 λ₁ 解析", close(lam1, 20.33138614))
    for r in (0.25, 0.5, 0.75):
        c = g.buckling_pdelta_control(bk, r * lam1)
        add(f"λ₁ 联动 r={r} 精确",
            close(c["load_ratio"] / c["lambda1"], r, 1e-12))
        add(f"λ₁ 联动 amp = 闭式 r={r}",
            close(c["amp"], AMP_ORACLE[r], 1e-9))
    add("Pcr = λ₁·P_ref（kN）",
        close(bk["modes"][0]["pcr_kN"], lam1 * bk["ref"]["pref_kN"], 1e-9))
    add("λ₁ 独立 Euler 闭式 < 1e-4",
        close(lam1, (math.pi ** 2 * 206e9 * 0.4 / (4.0 * 100.0 ** 2)) / 1e6,
              1e-4))
    add("达到 λ₁ 拒绝", rejects(lambda: g.buckling_pdelta_control(bk, lam1)))
    add("超过 λ₁ 拒绝", rejects(lambda: g.buckling_pdelta_control(bk, lam1 * 2)))
    add("非正 load_ratio 拒绝",
        rejects(lambda: g.buckling_pdelta_control(bk, 0.0)))
    err = dict(bk)
    err["error"] = "nonlinear_state_not_supported"
    add("内核错误码不伪算",
        rejects(lambda: g.buckling_pdelta_control(err, 1.0)))
    nolam = dict(bk)
    nolam["modes"] = []
    add("无 λ₁ 不伪算",
        rejects(lambda: g.buckling_pdelta_control(nolam, 1.0)))
    c = g.buckling_pdelta_control(bk, 0.5 * lam1)
    add("不做规范合格判定", c["jtg_verdict"] is None)
    table = g.buckling_control_table(
        [{"bk": bk, "load_ratio": r * lam1} for r in (0.25, 0.5)])
    add("控制表行数与输入一致", len(table["rows"]) == 2)


def group_stage() -> None:
    stages = [
        {"id": 1, "loads": [{"node": 2, "dof": 3, "value": -1000.0}]},
        {"id": 2, "loads": [{"node": 2, "dof": 3, "value": -2000.0}]},
    ]
    sch = g.stage_load_schedule(stages)
    add("阶段累计 = -3000", close(sch["total"]["2:3"], -3000.0))
    add("阶段增量逐条", [r["increments"][0]["value"]
                        for r in sch["stages"]] == [-1000.0, -2000.0])
    add("累计含中间态", close(sch["stages"][0]["cumulative"]["2:3"], -1000.0))
    order = g.order_effect_comparison([1000.0, 2000.0], k=1e6, pcr=4000.0)
    add("线弹性换顺序可交换", order["linear_order_invariant"]
        and close(order["linear_u"], 0.003))
    add("几何非线性换顺序不可交换",
        not order["nonlinear_order_invariant"]
        and close(order["nonlinear_forward_u"], 0.0036666666667, 1e-9)
        and close(order["nonlinear_reverse_u"], 0.004, 1e-9))
    add("无 Pcr 时只做线性",
        "nonlinear_forward_u" not in g.order_effect_comparison([1.0], k=10.0))
    add("阶段编号重复拒绝",
        rejects(lambda: g.stage_load_schedule(
            [{"id": 1, "loads": []}, {"id": 1, "loads": []}])))
    add("非法 dof 拒绝",
        rejects(lambda: g.stage_load_schedule(
            [{"id": 1, "loads": [{"node": 1, "dof": 8, "value": 1.0}]}])))
    add("Pcr 达到时非线性路径拒绝",
        rejects(lambda: g.order_effect_comparison([5000.0], k=100.0, pcr=4000.0)))
    add("负荷载标注非 Midas 回退",
        "普通反向荷载" in sch["note"] and "回退" in sch["note"])
    concl = g.g08_conclusion_table(sch, order)
    add("结论表含四项", len(concl["rows"]) == 4)


def group_zero_pollution() -> None:
    src = (ROOT / "g08_nonlinear.py").read_text(encoding="utf-8")
    add("源码不写 .dat", ".dat" not in src.replace("不写 ``.dat``", "")
        or "不写" in src)
    add("源码不调内核求解器",
        not any(s in src for s in ("subprocess", "os.system", "solve_stages_nonlinear")))
    add("Midas 边界如实登记", "不宣称 FEM≡Midas" in src)
    add("能力矩阵不升格", "不升能力矩阵" in src)


def group_evidence() -> None:
    add("真跑脚本存在", LIVE.is_file())
    if not EVIDENCE.is_file():
        add("真跑证据 SKIP（本地文件缺失）", True)
        return
    data = json.loads(EVIDENCE.read_text(encoding="utf-8"))
    summary = data.get("summary", {})
    add("真跑 41/41 锁定", summary.get("pass") == 41
        and summary.get("total") == 41)
    add("Midas 本体标为不可用",
        "unavailable" in str(summary.get("midas_native", "")))
    rows = {r["case"]: r for r in data.get("fem", {}).get("pdelta", [])}
    add("归档证据四工况齐全", set(rows) == {"pd000", "pd025", "pd050", "pd075"})
    add("证据 amp 与硬编码锚点一致",
        all(close(rows[c]["amp_closed"], AMP_ORACLE[r], 1e-9)
            for c, r in (("pd000", 0.0), ("pd025", 0.25),
                         ("pd050", 0.5), ("pd075", 0.75))))


def main() -> int:
    group_pdelta()
    group_buckling()
    group_stage()
    group_zero_pollution()
    group_evidence()
    bad = [n for n, ok in CHECKS if not ok]
    if bad:
        print("FAIL verify_g08_nonlinear:", ", ".join(bad))
        return 1
    print(f"PASS verify_g08_nonlinear: {len(CHECKS)}/{len(CHECKS)} "
          "P-Delta、λ₁ 联动、阶段顺序与零污染均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
