#!/usr/bin/env python3
"""离散机构动力求解与结果回读守卫（D3）。

覆盖：
  1. read_csv：S/T/T2/T3 四类行解析（标量元数据 / 位移时程 / CE 内部状态 / rm 序列）。
  2. run_timehistory：写 .dat+.cfg、跑 inerter_td_probe、回读 converged/steps/u_max/频率。
  3. modal_frequency：PORT 惯容与 CE 变速器两种折算，均命中 sqrt(k/(m+b_eff))/(2π) 闭式。
  4. CE 内部状态：u2/u1 = alpha、F2 = m2·a2。
  5. ModelDoc.solve 离散分支端到端（from_text → solve）。
"""
from __future__ import annotations

import math
import tempfile
from pathlib import Path

_BRIDGESTUDIO = Path(__file__).resolve().parent.parent
import sys
if str(_BRIDGESTUDIO) not in sys.path:
    sys.path.insert(0, str(_BRIDGESTUDIO))

from discrete_nl import build_discrete_model, parse_discrete_nl, port_frequency  # noqa: E402
from discrete_solve import (  # noqa: E402
    modal_frequency,
    probe_available,
    ratio_labels,
    read_csv,
    run_timehistory,
)
from model_doc import ModelDoc  # noqa: E402

_PASS = 0
_FAIL = 0


def check(name: str, cond: bool, detail: str = "") -> None:
    global _PASS, _FAIL
    if cond:
        _PASS += 1
        print(f"  PASS  {name}")
    else:
        _FAIL += 1
        print(f"  FAIL  {name}  {detail}")


def test_read_csv() -> None:
    print("== read_csv 解析 ==")
    csv = (
        "S,converged,1\n"
        "S,steps,3\n"
        "S,mass_total,1000\n"
        "S,u_max_abs,0.5\n"
        "S,u_final,0.1\n"
        "T,0,0,1,0,0,10,0,1\n"
        "T,1,0.02,1,0.001,0.1,9.5,0,1\n"
        "T,2,0.04,1,0.004,0.2,9,0,1\n"
        "T2,0,0,0,0,0,0\n"
        "T2,2,0.04,0.012,0.6,6,300\n"
        "T3,0,0,3\n"
        "T3,1,0.02,3.1\n"
        "T3,2,0.04,3.2\n"
    )
    p = Path(tempfile.mkdtemp()) / "m.csv"
    p.write_text(csv, encoding="ascii")
    r = read_csv(p)
    check("标量：converged/steps/mass/u_max/u_final",
          r.converged and r.steps == 3 and r.mass_total == 1000
          and r.u_max == 0.5 and r.u_final == 0.1)
    check("时程：t/u/v/a 各 3 点",
          len(r.t) == 3 and r.u == [0.0, 0.001, 0.004]
          and r.a == [10.0, 9.5, 9.0])
    check("内部状态：u2/F2", len(r.u2) == 2 and r.F2[-1] == 300.0)
    check("rm 序列：3 点", r.ratios == [3.0, 3.1, 3.2])


def test_modal_frequency() -> None:
    print("== modal_frequency 闭式 ==")
    # 无惯容/无变速器：sqrt(k/m)/2π
    model, _, _ = parse_discrete_nl("主质量 1000kg，弹簧刚度 1e5 N/m")
    f = modal_frequency(model)
    expect = math.sqrt(1e5 / 1000) / (2 * math.pi)
    check("接地振子 sqrt(k/m)/2π", abs(f - expect) < 1e-12, f"{f} vs {expect}")

    # PORT 惯容：sqrt(k/(m+b))/2π
    model2, _, _ = parse_discrete_nl(
        "主质量 1000kg，弹簧刚度 1e5 N/m，惯容 300kg")
    f2 = modal_frequency(model2)
    expect2 = port_frequency(1000.0, 1e5, 300.0)
    check("PORT 惯容 sqrt(k/(m+b))/2π", abs(f2 - expect2) < 1e-12, f"{f2}")

    # CE 变速器：b_eff = alpha²·m2
    model3, _, _ = parse_discrete_nl(
        "主质量 1000kg，弹簧刚度 1e5 N/m，变速比 3、辅助质量 50kg")
    f3 = modal_frequency(model3)
    expect3 = port_frequency(1000.0, 1e5, 9.0 * 50.0)
    check("CE 折算 b=alpha²·m2", abs(f3 - expect3) < 1e-12, f"{f3} vs {expect3}")


def test_timehistory() -> None:
    print("== run_timehistory 端到端 ==")
    if not probe_available():
        print("  SKIP  未找到 inerter_td_probe.exe，跳过求解端到端")
        return
    model, params, _ = parse_discrete_nl(
        "主质量 1000kg，弹簧刚度 1e5 N/m，X 向，简谐激励 10000N 频率 2Hz")
    f0 = modal_frequency(model)
    with tempfile.TemporaryDirectory() as td:
        res = run_timehistory(model, dt=params["dt"], tend=params["tend"],
                              cycles=params["cycles"], cnode=1, cdof=params["dof"],
                              freq=params["freq"], frequency=f0, out_dir=td)
        check("converged", res.converged, res.error)
        check("步数 120（tend/dt）", res.steps == 120, str(res.steps))
        check("时程点数 n=121（含 t=0）", res.n == 121, str(res.n))
        check("位移峰值 > 0", res.u_max > 0, str(res.u_max))
        check("频率回填 = 闭式", abs(res.frequency - f0) < 1e-12, str(res.frequency))


def test_ce_internal() -> None:
    print("== CE 内部状态与变速比 ==")
    if not probe_available():
        print("  SKIP  未找到 inerter_td_probe.exe，跳过 CE 内部状态")
        return
    model, params, _ = parse_discrete_nl(
        "主质量 1000kg，弹簧刚度 1e5 N/m，变速比 3、辅助质量 50kg，"
        "位移相关变速比：小于0.05m取3、大于0.2m取5，X 向，简谐激励 10000N 频率 2Hz")
    with tempfile.TemporaryDirectory() as td:
        res = run_timehistory(model, dt=params["dt"], tend=params["tend"],
                              cycles=params["cycles"], cnode=1, cdof=params["dof"],
                              freq=params["freq"], out_dir=td)
        check("rm 序列回读", len(res.ratios) == res.n, str(len(res.ratios)))
        check("rm 首值 = 变速比下限 3", abs(res.ratios[0] - 3.0) < 1e-9,
              str(res.ratios[0]))
        # 末步位移非零时，CE 约束 u2 = alpha·u1 成立（alpha 取末步 rm）。
        if abs(res.u_final) > 1e-9:
            ratio = res.u2[-1] / res.u_final
            check("u2/u1 = 末步 rm（CE 约束）",
                  abs(ratio - res.ratios[-1]) < 1e-6,
                  f"u2/u1={ratio} rm={res.ratios[-1]}")
        # F2 = m2·a2
        if res.n:
            check("F2 = m2·a2（末步）",
                  abs(res.F2[-1] - 50.0 * res.a2[-1]) < 1e-6,
                  f"{res.F2[-1]} vs {50.0 * res.a2[-1]}")


def test_modeldoc_solve() -> None:
    print("== ModelDoc.solve 离散分支 ==")
    if not probe_available():
        print("  SKIP  未找到 inerter_td_probe.exe，跳过 ModelDoc.solve")
        return
    doc, src, _ = ModelDoc.from_text(
        "主质量 1000kg，弹簧刚度 1e5 N/m，X 向，简谐激励 10000N 频率 2Hz")
    check("from_text 路由 discrete", doc.kind == "discrete" and src == "rule(离散机构)")
    with tempfile.TemporaryDirectory() as td:
        res = doc.solve(out_dir=td, dat_name="td")
        check("solve 返回 DiscreteResult", res.converged and res.n > 0)
        check("solve 频率 = 闭式 sqrt(k/m)/2π",
              abs(res.frequency - math.sqrt(1e5 / 1000) / (2 * math.pi)) < 1e-12,
              str(res.frequency))


def test_ratio_labels() -> None:
    """规则索引 → 语义名：三支路 rm/rk/rc；只有部分 CE 时不错位；单 CE 单规则。"""
    from model_doc import DEFAULTS

    p = dict(DEFAULTS["discrete"])
    p.update({
        "m": 1000.0, "k": 1.0e5, "c": 400.0, "alpha": 3.0, "m2": 50.0,
        "k_var": 1.0e3, "c_var": 40.0,
        "var_points": [(0.05, 3.0), (0.2, 5.0)],
        "var_points_k": [(0.05, 2.0), (0.2, 3.0)],
        "var_points_c": [(0.05, 2.5), (0.2, 3.5)],
    })
    m = build_discrete_model(p)
    lab = ratio_labels(m)
    check("三支路标签 rm/rk/rc",
          lab == {1: "rm", 2: "rk", 3: "rc"}, str(lab))

    # 只有变速弹簧（无辅助质量 CE、无变速阻尼）：ruleIdx=1 必须是 rk，不错位成 rm。
    p2 = dict(p)
    p2.update({"alpha": None, "m2": 0.0, "var_points": [],
               "c_var": 0.0, "var_points_c": []})
    lab2 = ratio_labels(build_discrete_model(p2))
    check("仅变速弹簧时 ruleIdx=1 → rk", lab2 == {1: "rk"}, str(lab2))

    # 仅辅助质量变速比：ruleIdx=1 → rm。
    p3 = dict(p)
    p3.update({"k_var": 0.0, "c_var": 0.0,
               "var_points_k": [], "var_points_c": []})
    check("仅辅助质量时 ruleIdx=1 → rm",
          ratio_labels(build_discrete_model(p3)) == {1: "rm"})


if __name__ == "__main__":
    test_ratio_labels()
    test_read_csv()
    test_modal_frequency()
    test_timehistory()
    test_ce_internal()
    test_modeldoc_solve()
    print(f"\n结果：{_PASS} PASS, {_FAIL} FAIL")
    sys.exit(1 if _FAIL else 0)
