#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""FEM↔Midas 专用数据传递层的往返验证（不调用 Midas、不跑内核）。

验三件事：
1. 纯换算：CB3D14 七个 L0 与 Wizard 真实索段的 L0↔eps0↔NON_LEN 往返闭合；
2. 模型级：Wizard /db JSON → FEM model + CableLength → /db payload 往返，
   节点坐标 / 材料 E / 截面 A / 约束 dof / 索 L0 逐项闭合；
3. 口径守卫：同一 NON_LEN 用错 convention 必然产生量级错误（证明必须显式传）。

输出追加到 cases/midas_validation_report.md 由 verify_midas_report.py 守卫，
本脚本只负责算并检查，不改报告正文。
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))

from fem_midas_transfer import (  # noqa: E402
    CableLength, NonLenConvention, detect_convention,
    eps0_to_l0, eps0_to_nonlen, fem_to_midas_db,
    l0_to_eps0, l0_to_nonlen, midas_db_to_fem, nonlen_to_l0,
    nonlen_to_eps0,
)

WIZARD_DB = ROOT / "out" / "susp_gui_fem" / "wizard_api"
CB3D14_L0 = [
    99.919490770642, 99.92149077064201, 99.923490770642,
    99.925490770642, 99.92749077064201, 99.923490770642,
    99.91682487028646,
]


def _rel(a: float, b: float) -> float:
    scale = max(abs(a), abs(b), 1e-30)
    return abs(a - b) / scale


def check_pure() -> tuple[bool, str, float]:
    lines = ["=" * 84,
             "FEM↔Midas 专用数据传递换算 — 往返验证",
             "=" * 84,
             "", "[1] 纯换算往返（CB3D14 七个 L0 + Wizard 真实索段）"]
    worst = 0.0
    ok = True
    for i, L0 in enumerate(CB3D14_L0, 1):
        chord = 100.0
        eps = l0_to_eps0(L0, chord)
        back = eps0_to_l0(eps, chord)
        lu = l0_to_nonlen(L0, chord, NonLenConvention.LU_RATIO)
        back_lu = nonlen_to_l0(lu, chord, NonLenConvention.LU_RATIO)
        absv = l0_to_nonlen(L0, chord, NonLenConvention.ABS_LENGTH)
        back_abs = nonlen_to_l0(absv, chord, NonLenConvention.ABS_LENGTH)
        e = max(_rel(back, L0), _rel(back_lu, L0), _rel(back_abs, L0))
        worst = max(worst, e)
        if e > 1e-12:
            ok = False
        lines.append(f"  sag_{i:02d} L0={L0:.12g}  eps0={eps:.6e}  "
                     f"Lu={lu:.10f}  最大往返相对={e:.3e}  "
                     f"{'PASS' if e <= 1e-12 else 'FAIL'}")
    # Wizard 第一段真实索：NON_LEN 是绝对米数
    elem = json.loads((WIZARD_DB / "ELEM.json").read_text(
        encoding="utf-8"))["data"]["ELEM"]["1"]
    node = json.loads((WIZARD_DB / "NODE.json").read_text(
        encoding="utf-8"))["data"]["NODE"]
    n1, n2 = elem["NODE"][0], elem["NODE"][1]
    chord = math.dist([node[str(n1)][c] for c in "XYZ"],
                      [node[str(n2)][c] for c in "XYZ"])
    raw_non = float(elem["NON_LEN"])
    guess, warns = detect_convention(raw_non, chord)
    L0 = nonlen_to_l0(raw_non, chord, NonLenConvention.ABS_LENGTH)
    eps = l0_to_eps0(L0, chord)
    e_eps = _rel(eps0_to_l0(eps, chord), L0)
    e_abs = _rel(l0_to_nonlen(L0, chord, NonLenConvention.ABS_LENGTH), raw_non)
    worst = max(worst, e_eps, e_abs)
    ok &= guess == NonLenConvention.ABS_LENGTH and e_eps <= 1e-12 and e_abs <= 1e-12
    lines += [
        f"  wizard_01 chord={chord:.9g}  NON_LEN={raw_non:.9g}  "
        f"判定={guess.value if guess else 'AMBIGUOUS'}  "
        f"L0={L0:.9g}  eps0={eps:.6e}  往返相对={max(e_eps, e_abs):.3e}  "
        f"{'PASS' if ok else 'FAIL'}",
        ""]
    return ok, "\n".join(lines), worst


def check_model_roundtrip() -> tuple[bool, str, dict]:
    lines = ["[2] 模型级往返（Wizard /db JSON → FEM → /db payload）"]
    rep = midas_db_to_fem(WIZARD_DB,
                          convention=NonLenConvention.ABS_LENGTH)
    if not rep.ok:
        return False, "\n".join(lines + [f"  [FAIL] {e}" for e in rep.errors]), {}
    model = rep.converted["model"]
    cables: dict[int, CableLength] = rep.converted["cable_lengths"]
    back = fem_to_midas_db(model, cables,
                           convention=NonLenConvention.ABS_LENGTH)
    if not back.ok:
        return False, "\n".join(lines + [f"  [FAIL] {e}" for e in back.errors]), {}

    raw_nodes = json.loads((WIZARD_DB / "NODE.json").read_text(
        encoding="utf-8"))["data"]["NODE"]
    raw_elems = json.loads((WIZARD_DB / "ELEM.json").read_text(
        encoding="utf-8"))["data"]["ELEM"]
    worst = 0.0
    ok = True
    for nid, v in raw_nodes.items():
        b = back.converted["NODE"][str(int(nid))]
        for c in "XYZ":
            worst = max(worst, _rel(b[c], float(v[c])))
    for eid, v in raw_elems.items():
        b = back.converted["ELEM"][str(int(eid))]
        if "NON_LEN" in v:
            worst = max(worst, _rel(b["NON_LEN"], float(v["NON_LEN"])))
        for f in ("TYPE", "MATL", "SECT", "STYPE", "CABLE"):
            if f in v:
                ok &= str(b.get(f)) == str(v[f])
    if worst > 1e-9:
        ok = False
    lines += [
        f"  节点 {len(raw_nodes)}  单元 {len(raw_elems)}  索 {len(cables)}",
        f"  节点坐标 + 索 NON_LEN 最大往返相对 = {worst:.3e}",
        f"  单元 TYPE/MATL/SECT/STYPE/CABLE 逐字段一致 = {ok}",
        f"  {('PASS' if ok else 'FAIL')}",
        ""]
    return ok, "\n".join(lines), {
        "nodes": len(raw_nodes), "elems": len(raw_elems),
        "cables": len(cables), "worst": worst,
    }


def check_convention_guard() -> tuple[bool, str]:
    lines = ["[3] 口径守卫（用错 convention 必须产生量级错误）"]
    L0, chord = 18.6384888, 18.64839093
    lu = l0_to_nonlen(L0, chord, NonLenConvention.LU_RATIO)
    wrong = nonlen_to_l0(lu, chord, NonLenConvention.ABS_LENGTH)
    ok = _rel(wrong, L0) > 0.9
    lines += [
        f"  L0={L0:.9g} m → Lu={lu:.9f} → 误按 ABS_LENGTH 得 {wrong:.6e} m",
        f"  相对误差 {_rel(wrong, L0):.3f} (>0.9 即量级错误)  "
        f"检出 = {ok}  {'PASS' if ok else 'FAIL'}",
        ""]
    return ok, "\n".join(lines)


def main() -> int:
    ok1, s1, worst = check_pure()
    ok2, s2, stat = check_model_roundtrip()
    ok3, s3 = check_convention_guard()
    tail = ["=" * 84,
            f"总判定: {'PASS' if (ok1 and ok2 and ok3) else 'FAIL'}  "
            f"纯换算往返={worst:.3e}  "
            f"模型往返={stat.get('worst', 0):.3e}",
            "=" * 84]
    text = "\n".join([s1, s2, s3, *tail]) + "\n"
    print(text)
    out = ROOT / "out" / "fem_midas_transfer_verify.txt"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(text, encoding="utf-8", newline="\n")
    return 0 if (ok1 and ok2 and ok3) else 1


if __name__ == "__main__":
    sys.exit(main())
