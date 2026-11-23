#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Pk 主跨口径 opt-in 守卫（阶段 S，只读，不调用求解器）。

覆盖：
1. ``jtg_d60_pk_kn`` 与内核 ``code_loads.hpp::jtgD60LaneLoadPk`` 同式；
2. ``ModelSpec.main_span_m`` 等跨 / 非等跨支座主跨计算；
3. 默认路径零污染：未提主跨时 ``.dat`` 逐位等于既有归档；
4. opt-in 路径写出显式 Q/P、`code=""`，不写 CODE=JTG_D60；
5. μ 不受影响：opt-in 行不写 IMPACT=，仍由内核按频率自动算；
6. NL07 真跑归档的 Pk 口径与判分一致。

不 import 求解器、不重跑 ANSYS，秒级完成。需 pydantic：
``C:\\Users\\user\\anaconda3\\python.exe cases/verify_pk_span_basis.py``
"""
from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(HERE))

from bridge_spec import JTG_D60_QK_KN_M, jtg_d60_pk_kn  # noqa: E402
from model_spec import ModelSpec, Section  # noqa: E402
from nl_parser import extract_lane_pk_main, parse_full  # noqa: E402
from nl_to_bridge import model_spec_to_bridge  # noqa: E402

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

n = 0
bad = 0


def check(label: str, got, ref) -> None:
    global n, bad
    n += 1
    ok = got == ref
    bad += (not ok)
    print("  {:<54s} 实测 {:<22s} 期望 {:<22s} {}".format(
        label, str(got), str(ref), "PASS" if ok else "FAIL"))


def main() -> int:
    print("=" * 100)
    print("Pk 主跨口径守卫：同式公式 / 主跨计算 / 默认零污染 / opt-in 显式 Q/P")
    print("=" * 100)

    print("[1] jtg_d60_pk_kn 与内核同式")
    for span, want in [(0.0, 270.0), (5.0, 270.0), (20.0, 300.0),
                       (27.5, 315.0), (40.0, 340.0), (50.0, 360.0),
                       (100.0, 360.0)]:
        check("Pk(L={:g}m) kN".format(span), jtg_d60_pk_kn(span), want)
    check("qk 常量 kN/m", JTG_D60_QK_KN_M, 10.5)

    print("[2] 主跨跨径计算")
    ms = ModelSpec(length=40.0, n_spans=2,
                   section=Section(shape="rectangular", h=1.2, b=0.6))
    check("等跨 40m/2 主跨", ms.main_span_m, 20.0)
    ms2 = ModelSpec(length=40.0, n_spans=2,
                    section=Section(shape="rectangular", h=1.2, b=0.6),
                    supports=[__import__('model_spec').Support(position=p, type="pinned")
                              for p in (0.0, 15.0, 40.0)])
    check("非等跨 0/15/40 主跨", ms2.main_span_m, 25.0)

    print("[3] 默认路径零污染")
    base_text = "40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载"
    ms0 = parse_full(base_text)
    check("默认 lane_pk_main", ms0.lane_pk_main, False)
    spec0, _ = model_spec_to_bridge(ms0)
    check("默认 Lane2D.code", spec0.lanes[0].code, "JTG_D60")
    nl02_dat = (HERE / "NL02_jtg_d60_lane" / "nl02_lane.dat").read_text(
        encoding="utf-8")
    check("NL02 .dat 逐位不变", spec0.to_dat() == nl02_dat, True)
    check("默认 .dat 含 CODE=JTG_D60", "CODE=JTG_D60" in spec0.to_dat(), True)

    print("[4] opt-in 显式 Q/P（不重跑求解器）")
    ms1 = ModelSpec(length=40.0, n_spans=2,
                    section=Section(shape="rectangular", h=1.2, b=0.6),
                    lane=True, lane_pk_main=True)
    spec1, notes = model_spec_to_bridge(ms1)
    ln = spec1.lanes[0]
    check("opt-in Lane2D.code", ln.code, "")
    check("opt-in q (N/m)", ln.q, -10500.0)
    check("opt-in p (N, Pk=300kN)", ln.p, -300000.0)
    dat1 = spec1.to_dat()
    check("opt-in .dat 无 CODE=JTG_D60", "CODE=JTG_D60" in dat1, False)
    check("opt-in .dat 含 Q=-10500", "Q=-10500" in dat1, True)
    check("opt-in .dat 含 P=-300000", "P=-300000" in dat1, True)
    check("opt-in .dat 不写 IMPACT=", "IMPACT=" in dat1, False)
    check("opt-in 有口径备注", any("主跨" in s for s in notes), True)

    print("[5] 自然语言识别边界")
    check("纯车道句不误开主跨", extract_lane_pk_main(base_text), False)
    check("「按主跨跨径取 Pk」开启",
          extract_lane_pk_main(base_text + "，按主跨跨径取 Pk"), True)
    check("「Pk 按主跨」开启",
          extract_lane_pk_main(base_text + "，Pk 按主跨"), True)
    ms_nl = parse_full(base_text + "，按主跨跨径取 Pk")
    spec_nl, _ = model_spec_to_bridge(ms_nl)
    check("自然语言 opt-in 落到 P", spec_nl.lanes[0].p, -300000.0)

    print("[6] NL07 真跑归档")
    p = HERE / "NL07_pk_main_span" / "compare_report.txt"
    if not p.exists():
        check("NL07 归档存在", False, True)
    else:
        txt = p.read_text(encoding="utf-8")
        check("NL07 判定 PASS", "总判定: PASS" in txt, True)
        check("NL07 生效口径=主跨", "生效口径 L = 20 m" in txt, True)
        check("NL07 生效 Pk=300kN", "Pk=300 kN" in txt, True)
        check("NL07 仍并列内核车道长口径", "内核车道长口径" in txt, True)

    print("-" * 100)
    print("汇总: {}/{} 通过  ({})".format(n - bad, n, "PASS" if bad == 0 else "FAIL"))
    print("=" * 100)
    return 0 if bad == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
