#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""守卫：全面检查 FEM 自身错误（2026-12-07 轮次）。

逐项固化本轮查出的真实缺陷回归，每项带最小复现。纯 Python 侧断言，
不改内核、不写新 .dat 语法；默认零污染。
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for p in (ROOT, HERE):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import bridge_llm  # noqa: E402
import nl_parser  # noqa: E402
import units_guard  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []
OUT = ROOT / "out" / "fem_self_audit"
EVIDENCE: dict[str, Any] = {"section": "§60", "scope": "全面检查 FEM 自身错误"}


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def load_types(text: str, length: float) -> list[tuple[str, float]]:
    return [(x.type, float(x.value)) for x in nl_parser.extract_loads(text, length)]


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)

    # ---- §60.1 中文"千牛/米"不得被 UDL 与集中力双计 ----
    cn = load_types("简支梁 均布荷载 20千牛/米", 40.0)
    en = load_types("简支梁 均布荷载 20kN/m", 40.0)
    check("中文千牛/米只识别为 UDL", cn == [("udl", 20.0)], str(cn))
    check("英文 kN/m 口径一致", en == cn, f"en={en}, cn={cn}")
    # 裸"千牛"仍须识别为集中力（负向断言只挡 /米，不能误伤）
    pt = load_types("简支梁 跨中 100千牛", 40.0)
    check("裸千牛仍识别为集中力", ("point", 100.0) in pt, str(pt))
    # 混排：UDL + 一个裸集中力，各一条不串
    mixed = load_types("简支梁 均布荷载 20kN/m 跨中 50kN", 40.0)
    check("UDL 与集中力混排各一条",
          mixed.count(("udl", 20.0)) == 1
          and ("point", 50.0) in mixed, str(mixed))

    # ---- §60.2 桁架 udl 单位哨兵 ----
    d = {"span": 60.0, "udl": 20000.0}
    notes: list[str] = []
    units_guard.guard_units(d, "truss", notes)
    params = bridge_llm.fill_defaults("truss", dict(d), notes)
    check("桁架 udl 经哨兵换算为 kN/m", abs(d["udl"] - 20.0) < 1e-9,
          f"udl={d['udl']}")
    check("桁架 node_load 派生不放大 1000 倍",
          abs(params.get("node_load", 0.0) - 150.0) < 1e-9,
          f"node_load={params.get('node_load')}")
    # 未越哨的合法值不得被误改
    ok = {"span": 60.0, "udl": 20.0}
    units_guard.guard_units(ok, "truss", [])
    check("桁架合法 udl 不被误改", abs(ok["udl"] - 20.0) < 1e-9,
          f"udl={ok['udl']}")

    # ---- §60.3 DXF 截面 scale≠1 时形心/面积换算 ----
    import dxf_section as dxf
    outer = [(0, 0), (16000, 0), (16000, 2500), (0, 2500)]
    inner = [(1000, 300), (15000, 300), (15000, 2200), (1000, 2200)]
    r_mm = dxf.section_from_rings([outer, inner], scale=1e-3)
    check("DXF mm 形心换算到米", abs(r_mm["CX"] - 8.0) < 1e-9
          and abs(r_mm["CY"] - 1.25) < 1e-9,
          f"CX={r_mm['CX']}, CY={r_mm['CY']}")
    check("DXF mm 外轮廓面积不重复缩放", abs(r_mm["AREA_OUTER"] - 40.0) < 1e-9,
          f"AREA_OUTER={r_mm['AREA_OUTER']}")
    # scale=1 时偏移与面积应与旧版逐位一致（EX/EY 形心相对几何中心）
    r_m = dxf.section_from_rings([outer, inner], scale=1.0)
    check("DXF scale=1 偏心口径不变", abs(r_m["EX"]) < 1e-9
          and abs(r_m["EY"]) < 1e-9, f"EX={r_m['EX']}, EY={r_m['EY']}")

    # ---- §60.4 梯形箱梁 WT/WB 按真实形心取距 ----
    import box_section_skew as skew
    s0 = skew.trapezoid_box_section_properties(
        h=2.5, tf=0.3, tw=0.4, cell_widths=(8.0,), inset=0.0)
    s1 = skew.trapezoid_box_section_properties(
        h=2.5, tf=0.3, tw=0.4, cell_widths=(8.0,), inset=1.0)
    check("skew inset=0 退化回 h/2", abs(s0["WT"] - s0["IY"] / 1.25) < 1e-9,
          f"WT={s0['WT']:.6f}, IY/1.25={s0['IY']/1.25:.6f}")
    check("skew inset=1 截面模量不再用 h/2",
          abs(s1["WT"] - s1["IY"] / 1.25) > 1e-6,
          f"WT={s1['WT']:.6f}, IY/1.25={s1['IY']/1.25:.6f}")

    # ---- §60.5 斜腹板箱梁 AW 不乘 1/cosθ ----
    import box_section_girder as girder
    def girder_aw(skew_deg: float) -> float:
        return girder.girder_box_section_properties(
            h=2.5, tf_top=0.3, tf_bot=0.3, tw=0.4,
            cell_widths=(8.0, 8.0), B_top=22.0, web_skew=skew_deg)["AW"]
    aw0, aw30 = girder_aw(0.0), girder_aw(30.0)
    check("girder AW 与腹板倾角无关（水平厚度口径）",
          abs(aw0 - aw30) < 1e-9,
          f"AW(0)={aw0:.6f}, AW(30)={aw30:.6f}, ratio={aw30/aw0:.4f}")

    # ---- §60.6 时程基底剪力量纲（m_eff·q̈，N） ----
    import dynamic_3d as dyn
    modal = {"modes": [{"order": 1, "f": 1.0, "T": 1.0, "mx": 1.0e6,
                        "mnorm": 1.0, "shape": {1: [0, 1, 0]}}],
             "mass": {"X": 1.0e6}}
    case = dyn.TimeHistoryCase(name="step", direction="X", dt=0.05,
                               accelerations=[0.0] + [1.0] * 200,
                               scale=1.0, damping=0.0, combination="SRSS")
    th = dyn.timehistory_response(modal, case)
    peak = th["peak_base_shear_N"]
    # 单阶 m_eff=1e6、Γ=√m_eff=1000；修复前 ΣΓ·q̈≈730（m/s²），修复后
    # Σm_eff·q̈≈7.3e5 N。检查量级为 N 而非加速度。
    check("时程基底剪力为 N 量级（非 m/s²）",
          1.0e4 < peak < 1.0e8, f"peak_base_shear_N={peak:.4g}")

    # ---- §60.8 挠度指标优先成桥态累加位移 ----
    from result_3d import SolveResult
    sr = SolveResult(kind="stage_nl")
    sr.disp = {(5, 3): (-0.02, 0.01)}          # 阶段增量包络
    sr.final_disp = {(5, 3): -0.055}           # 成桥态累加
    check("成桥态存在时挠度取 final_disp", sr.max_vertical_deflection() == (5, -0.055),
          str(sr.max_vertical_deflection()))
    sr2 = SolveResult(kind="grillage3d")
    sr2.disp = {(5, 3): (-0.02, 0.01)}          # 老结果无 final_disp
    check("无成桥态时回退旧 disp 包络", sr2.max_vertical_deflection() == (5, -0.02),
          str(sr2.max_vertical_deflection()))

    ok_n = sum(1 for _, good, _ in CHECKS if good)
    for name, good, detail in CHECKS:
        print(f"{'PASS' if good else 'FAIL'} {name}" + (f"  {detail}" if detail else ""))
    print(f"verify_fem_self_audit: {ok_n}/{len(CHECKS)}")
    EVIDENCE["checks"] = [{"name": n, "ok": g, "detail": d}
                          for n, g, d in CHECKS]
    EVIDENCE["summary"] = {"passed": ok_n, "total": len(CHECKS)}
    (OUT / "fem_self_audit.json").write_text(
        json.dumps(EVIDENCE, ensure_ascii=False, indent=2), encoding="utf-8")
    return 0 if ok_n == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
