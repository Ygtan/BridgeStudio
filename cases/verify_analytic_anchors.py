#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""独立解析锚点守卫：用闭式解校验 ANSYS 导出的反力 / 挠度 / 支座弯矩。

与 run_all.py check 的区别（两者正交，都要跑）::

    run_all.py check             报告判定 + 产物完整性 + 字节指纹
    verify_analytic_anchors.py   闭式解 oracle 直接对拍 ANSYS CSV 数值

阶段 N 新增 NL05（两跨非等跨 15+25 满布）/ NL06（两跨等跨仅首跨 UDL）
的三弯矩闭式解锚点（共 14 项，含 C 支座上拔与次跨上拱）。

本脚本只读 ``*_reac.csv`` / ``*_disp.csv`` / ``*_elem.csv`` / ``*_spring.csv``，
不 import bridge_spec / ansys_bridge / FEM-Eigen，也不调用任何求解器；
因此能发现「.dat 与 .inp 同时写错」这类双求解器互证看不见的共同失效。

用法::

    python cases/verify_analytic_anchors.py
"""
from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

from analytic_anchors import (  # noqa: E402
    simple_span_udl, three_span_udl, two_span_first_span_udl,
    two_span_midpoint_loads, two_span_udl, two_span_unequal_udl,
    two_span_with_spring,
)

RTOL = 1.0e-3
E = 2.06e11
A = 0.72
I2D = 0.0864
I3D = 0.4148
DENS = 7850.0
G = 9.81
EI2 = E * I2D
EI3 = E * I3D
L2 = 20.0        # CB01/03/04/05 单跨
L3 = 30.0        # CB02 单跨


def read_csv3(path: Path) -> dict[int, list[float]]:
    out: dict[int, list[float]] = {}
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        p = line.split()
        if len(p) < 2:
            continue
        try:
            vals = [float(v) for v in p]
        except ValueError:
            continue
        out.setdefault(int(round(vals[0])), vals[1:])
    return out


class Checker:
    def __init__(self):
        self.n = 0
        self.bad = 0

    def check(self, label: str, got: float, ref: float, *, atol: float = 1e-9) -> None:
        self.n += 1
        d = abs(got - ref)
        rel = d / abs(ref) if abs(ref) > atol else d
        ok = d <= atol + RTOL * abs(ref)
        if not ok:
            self.bad += 1
        print("  {:<46s} 实测 {:>16.8g}  解析 {:>16.8g}  相对 {:>9.2e}  {}".format(
            label, got, ref, rel, "PASS" if ok else "FAIL"))


def run() -> int:
    ck = Checker()
    print("=" * 100)
    print("独立解析锚点（闭式解 vs ANSYS CSV；不经过 BridgeSpec / FEM-Eigen）")
    print("=" * 100)

    # ---------- CB01 两跨 UDL ----------
    d = HERE / "CB01_two_span_continuous_beam"
    q = 20000.0
    ref = two_span_udl(q, L2, EI2, x=10.0)
    reac = read_csv3(d / "cb01_2span_reac.csv")
    disp = read_csv3(d / "cb01_2span_disp.csv")
    elem = read_csv3(d / "cb01_2span_elem.csv")
    print("[CB01] 2x20m UDL 20kN/m")
    ck.check("端支座反力 node1 (N)", reac[1][1], ref["R_end"])
    ck.check("中支座反力 node11 (N)", reac[11][1], ref["R_mid"])
    ck.check("端支座反力 node21 (N)", reac[21][1], ref["R_end"])
    ck.check("跨中挠度 node6 (m, 向下为正)", -disp[6][1], ref["v"])
    ck.check("中支座负弯矩 e10 j端 (N*m)", abs(elem[10][5]), abs(ref["M_mid"]))

    # ---------- NL01 自然语言驱动，几何/荷载同 CB01 ----------
    # 独立闭式解直接打 NL01 的 ANSYS CSV，证明自然语言入口建出的模型不仅
    # 「与 CB01 的 .dat 逐位一致」，其求解结果本身也落在解析解上。
    d = HERE / "NL01_nl_driven_two_span"
    if (d / "nl01_2span_reac.csv").exists():
        ref = two_span_udl(20000.0, L2, EI2, x=10.0)
        reac = read_csv3(d / "nl01_2span_reac.csv")
        disp = read_csv3(d / "nl01_2span_disp.csv")
        elem = read_csv3(d / "nl01_2span_elem.csv")
        print("[NL01] 自然语言驱动 2x20m UDL 20kN/m（闭式解直打 ANSYS CSV）")
        ck.check("端支座反力 node1 (N)", reac[1][1], ref["R_end"])
        ck.check("中支座反力 node11 (N)", reac[11][1], ref["R_mid"])
        ck.check("跨中挠度 node6 (m, 向下为正)", -disp[6][1], ref["v"])
        ck.check("中支座负弯矩 e10 j端 (N*m)", abs(elem[10][5]), abs(ref["M_mid"]))

    # ---------- NL03 多集中力：两跨跨中各 100 kN ----------
    # 验证 extract_loads 逐条定位 + 映射层落点：两个力若被解析成同一位置
    # （旧版 bug：全局「跨中」覆盖），反力分布会与闭式解不符。
    d = HERE / "NL03_nl_multi_point_loads"
    if (d / "nl03_multi_point_reac.csv").exists():
        ref = two_span_midpoint_loads(100000.0, L2)   # R_end=5P/16, R_mid=11P/8, M_mid=-3PL/16
        reac = read_csv3(d / "nl03_multi_point_reac.csv")
        disp = read_csv3(d / "nl03_multi_point_disp.csv")
        elem = read_csv3(d / "nl03_multi_point_elem.csv")
        print("[NL03] 多集中力 2x20m 两跨跨中各100kN（闭式解直打 ANSYS CSV）")
        ck.check("端支座反力 node1 (N)", reac[1][1], ref["R_end"])
        ck.check("中支座反力 node11 (N)", reac[11][1], ref["R_mid"])
        ck.check("端支座反力 node21 (N)", reac[21][1], ref["R_end"])
        ck.check("反力合计 (N)", reac[1][1] + reac[11][1] + reac[21][1], ref["total"])
        ck.check("中支座负弯矩 e10 j端 (N*m)", abs(elem[10][5]), abs(ref["M_mid"]))

    # ---------- NL04 混合支座：一端固支一端铰支 ----------
    # 2D 竖向弯曲下内核不约束转角，fixed 端退化为 pinned；
    # 故反力/挠度/跨中弯矩应等于 40m 简支梁 UDL 闭式解。
    d = HERE / "NL04_nl_mixed_supports"
    if (d / "nl04_mixed_support_reac.csv").exists():
        ref = simple_span_udl(20000.0, 40.0, EI2, x=20.0)
        reac = read_csv3(d / "nl04_mixed_support_reac.csv")
        disp = read_csv3(d / "nl04_mixed_support_disp.csv")
        elem = read_csv3(d / "nl04_mixed_support_elem.csv")
        print("[NL04] 混合支座 40m UDL 20kN/m（fixed 退化为 pinned，简支解直打 CSV）")
        ck.check("固定端反力 node1 (N)", reac[1][1], ref["R_end"])
        ck.check("铰支端反力 node11 (N)", reac[11][1], ref["R_end"])
        ck.check("跨中挠度 node6 (m, 向下为正)", -disp[6][1], ref["v"])
        ck.check("跨中弯矩 e5 j端 (N*m)", abs(elem[5][5]), ref["M_mid"])
        ck.check("反力合计 (N)", reac[1][1] + reac[11][1], ref["total"])

    # ---------- NL05 非等跨支座：15m+25m 满布 UDL ----------
    # 三弯矩方程闭式解直打 CSV；若解析器把支座按等跨展开（20/20）或
    # 把 15m 就近落到 16m 节点，反力/挠度/弯矩会显著偏离。
    d = HERE / "NL05_nl_unequal_supports"
    if (d / "nl05_unequal_reac.csv").exists():
        q = 20000.0
        ref = two_span_unequal_udl(q, 15.0, 25.0, EI2, x=10.0)
        ref_b = two_span_unequal_udl(q, 15.0, 25.0, EI2, x=30.0)
        reac = read_csv3(d / "nl05_unequal_reac.csv")
        disp = read_csv3(d / "nl05_unequal_disp.csv")
        elem = read_csv3(d / "nl05_unequal_elem.csv")
        print("[NL05] 非等跨 15m+25m UDL 20kN/m（支座 0/15/40m，三弯矩闭式解直打 CSV）")
        ck.check("左端反力 node1 (N)", reac[1][1], ref["R_left"])
        ck.check("中支座反力 node10 (N)", reac[10][1], ref["R_mid"])
        ck.check("右端反力 node25 (N)", reac[25][1], ref["R_right"])
        ck.check("反力合计 (N)", reac[1][1] + reac[10][1] + reac[25][1], ref["total"])
        ck.check("x=10m 挠度 node7 (m, 向下为正)", -disp[7][1], ref["v"])
        ck.check("x=30m 挠度 node19 (m, 向下为正)", -disp[19][1], ref_b["v"])
        ck.check("中支座负弯矩 e9 j端 (N*m)", abs(elem[9][5]), abs(ref["M_mid"]))

    # ---------- NL06 局部 UDL：仅第一跨 0~20m ----------
    # 若映射层把局部 UDL 合并成全跨，C 支座将由 -25kN 上拔变成 +，且
    # 次跨由 -0.702mm 上拱变成下挠，锚点能直接抓出。
    d = HERE / "NL06_nl_partial_udl"
    if (d / "nl06_partial_udl_reac.csv").exists():
        ref = two_span_first_span_udl(20000.0, L2, EI2)
        reac = read_csv3(d / "nl06_partial_udl_reac.csv")
        disp = read_csv3(d / "nl06_partial_udl_disp.csv")
        elem = read_csv3(d / "nl06_partial_udl_elem.csv")
        print("[NL06] 2x20m 仅首跨 UDL 20kN/m（局部区间落地，三弯矩闭式解直打 CSV）")
        ck.check("左端反力 node1 (N)", reac[1][1], ref["R_left"])
        ck.check("中支座反力 node11 (N)", reac[11][1], ref["R_mid"])
        ck.check("右端反力 node21 (N, 负值上拔)", reac[21][1], ref["R_right"])
        ck.check("反力合计 (N)", reac[1][1] + reac[11][1] + reac[21][1], ref["total"])
        ck.check("首跨跨中挠度 node6 (m)", -disp[6][1], ref["v_left"])
        ck.check("次跨跨中挠度 node16 (m, 负值上拱)", -disp[16][1], ref["v_right"])
        ck.check("中支座负弯矩 e10 j端 (N*m)", abs(elem[10][5]), abs(ref["M_mid"]))

    # ---------- CB02 三跨 UDL ----------
    d = HERE / "CB02_three_span_continuous_beam"
    q = 20000.0
    ref = three_span_udl(q, L3, EI3)
    reac = read_csv3(d / "cb02_3span_reac.csv")
    elem = read_csv3(d / "cb02_3span_elem.csv")
    print("[CB02] 3x30m UDL 20kN/m")
    ck.check("端支座反力 node1 (N)", reac[1][1], ref["R_end"])
    ck.check("中支座反力 node11 (N)", reac[11][1], ref["R_mid"])
    ck.check("中支座反力 node21 (N)", reac[21][1], ref["R_mid"])
    ck.check("端支座反力 node31 (N)", reac[31][1], ref["R_end"])
    ck.check("中支座负弯矩 e10 j端 (N*m)", abs(elem[10][5]), abs(ref["M_mid"]))

    # ---------- CB03 UDL + 自重 ----------
    d = HERE / "CB03_selfweight"
    q_total = 20000.0 + DENS * A * G
    ref = two_span_udl(q_total, L2, EI2, x=10.0)
    reac = read_csv3(d / "cb03_selfweight_reac.csv")
    disp = read_csv3(d / "cb03_selfweight_disp.csv")
    print("[CB03] 2x20m UDL + 自重 (q_total={:.6g} N/m)".format(q_total))
    ck.check("端支座反力 node1 (N)", reac[1][1], ref["R_end"])
    ck.check("中支座反力 node11 (N)", reac[11][1], ref["R_mid"])
    ck.check("跨中挠度 node6 (m, 向下为正)", -disp[6][1], ref["v"])

    # ---------- CB04 双跨中集中力 ----------
    d = HERE / "CB04_point_loads"
    P = 200000.0
    ref = two_span_midpoint_loads(P, L2)
    reac = read_csv3(d / "cb04_point_loads_reac.csv")
    elem = read_csv3(d / "cb04_point_loads_elem.csv")
    print("[CB04] 2x20m, 每跨跨中 200kN 集中力")
    ck.check("端支座反力 node1 (N)", reac[1][1], ref["R_end"])
    ck.check("中支座反力 node11 (N)", reac[11][1], ref["R_mid"])
    ck.check("端支座反力 node21 (N)", reac[21][1], ref["R_end"])
    ck.check("中支座负弯矩 e10 j端 (N*m)", abs(elem[10][5]), abs(ref["M_mid"]))

    # ---------- CB05 弹性中支座 ----------
    d = HERE / "CB05_elastic_support"
    k = 2.0e6
    ref = two_span_with_spring(20000.0, L2, EI2, k)
    reac = read_csv3(d / "cb05_elastic_support_reac.csv")
    disp = read_csv3(d / "cb05_elastic_support_disp.csv")
    spring = read_csv3(d / "cb05_elastic_support_spring.csv")
    print("[CB05] 2x20m, 中支座弹簧 k=2e6 N/m")
    ck.check("端支座反力 node1 (N)", reac[1][1], ref["R_end"])
    ck.check("端支座反力 node21 (N)", reac[21][1], ref["R_end"])
    ck.check("弹簧反力 node11 (N)", abs(spring[11][0]), ref["R_s"])
    ck.check("中支座挠度 node11 (m, 向下为正)", -disp[11][1], ref["v_mid"])
    ck.check("力平衡: 2*R_end+R_s (N)",
             2.0 * reac[1][1] + abs(spring[11][0]), ref["total"])

    print("-" * 100)
    print("汇总: {}/{} 通过  ({})".format(ck.n - ck.bad, ck.n,
                                        "PASS" if ck.bad == 0 else "FAIL"))
    print("=" * 100)
    return 0 if ck.bad == 0 else 1


if __name__ == "__main__":
    raise SystemExit(run())
