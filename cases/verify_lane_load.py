#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""车道荷载识别与规范参数守卫（只读，不调用求解器）。

覆盖：
1. nl_parser.extract_lane 的正/否定式识别；
2. ModelSpec.lane 默认 False（既有算例零污染）；
3. 映射层带车道时产出 Lane2D、.dat 含 *LANE_LOAD CODE=JTG_D60；
4. NL02 归档的规范核对（qk/Pk/μ）与组合 has_live 从结构化摘要直读。

不 import 求解器、不重跑 ANSYS，秒级完成，可接入批量复核。

注意：本守卫 import nl_parser/model_spec（依赖 pydantic），请用
``C:\\Users\\user\\anaconda3\\python.exe cases/verify_lane_load.py`` 运行，
与 verify_nl_to_cases.py 的解释器要求一致。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(HERE))

from nl_parser import parse_full, extract_lane  # noqa: E402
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
    print("  {:<52s} 实测 {:<22s} 期望 {:<22s} {}".format(
        label, str(got), str(ref), "PASS" if ok else "FAIL"))


def main() -> int:
    print("=" * 100)
    print("车道荷载守卫：自然语言识别 / 映射 / 规范参数 / 组合消费（只读）")
    print("=" * 100)

    print("[1] extract_lane 正/否定式")
    for text, want in [
        ("40m 梁 车道荷载", True),
        ("40m 梁 汽车荷载 影响线", True),
        ("40m 梁 公路-I级", True),
        ("40m 梁 不计车道活载", False),
        ("40m 梁 不考虑车道荷载", False),
        ("40m 梁 均布荷载 20kN/m", False),
    ]:
        check(text, extract_lane(text), want)

    print("[2] ModelSpec.lane 默认零污染")
    base = "40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 均布荷载 20kN/m"
    check("无车道词的 ModelSpec.lane", parse_full(base).lane, False)
    spec0, _ = model_spec_to_bridge(parse_full(base))
    cb_dat = (HERE / "CB01_two_span_continuous_beam" / "cb01_2span.dat").read_text(
        encoding="utf-8")
    check("CB01 .dat 逐位不变", spec0.to_dat() == cb_dat, True)

    print("[3] 映射层带车道")
    lane_text = "40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载"
    check("车道句 ModelSpec.lane", parse_full(lane_text).lane, True)
    spec1, _ = model_spec_to_bridge(parse_full(lane_text))
    check("BridgeSpec.lanes 条数", len(spec1.lanes), 1)
    check("Lane2D.code", spec1.lanes[0].code, "JTG_D60")
    check("Lane2D 覆盖节点数", len(spec1.lanes[0].nodes), 21)
    check(".dat 含 *LANE_LOAD", "*LANE_LOAD" in spec1.to_dat(), True)
    check(".dat 含 CODE=JTG_D60", "CODE=JTG_D60" in spec1.to_dat(), True)

    print("[4] NL02 归档规范核对（结构化摘要直读）")
    p = HERE / "NL02_jtg_d60_lane" / "nl02_lane_combo_summary.json"
    if not p.exists():
        check("NL02 combo_summary.json 存在", False, True)
    else:
        s = json.loads(p.read_text(encoding="utf-8"))
        check("qk (kN/m)", s["qk_kn_m"], 10.5)
        # Pk(L=40m) = 270 + 2*(40-5) = 340 kN（内核车道长口径）
        check("Pk (kN, L=40m)", s["pk_kn"], 340.0)
        check("has_live（真实 S_Q 参与）", s["has_live"], True)
        check("活载包络条目数", s["n_live_entries"] > 0, True)
        check("三种组合齐备", len(s["combos"]), 3)
        check("各组合 has_live", all(c["has_live"] for c in s["combos"]), True)

    print("-" * 100)
    print("汇总: {}/{} 通过  ({})".format(n - bad, n, "PASS" if bad == 0 else "FAIL"))
    print("=" * 100)
    return 0 if bad == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
