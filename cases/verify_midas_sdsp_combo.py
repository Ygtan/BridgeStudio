#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""沉降荷载组 / 组合链守卫（离线可读；有证据时锁定真跑值）。

不调用 Midas API：CI 只检查叠加算子的纯函数性质、解析锚点、负例与
「显式调用才 import」零污染；本机 midas_compare_sdsp_combo.py 生成的
out/midas_sdsp_combo_result.json 存在时，额外锁定真跑 23 项全绿。
"""
from __future__ import annotations

import importlib
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for p in (ROOT, HERE):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import settlement_combo as sc  # noqa: E402
from midas_compare_sdsp_combo import (CASE, COMB_AB, COMB_AC, D, L,  # noqa: E402
                                      CASE_DEFS, theory_case)

EVIDENCE = ROOT / "out" / "midas_sdsp_combo_result.json"
LIVE = ROOT / "midas_compare_sdsp_combo.py"


def close(a: float, b: float, rtol: float = 1e-12) -> bool:
    return math.isclose(a, b, rel_tol=rtol, abs_tol=1e-12)


def syn_result(v_mid: float, rot_mid: float, force: float, moment: float) -> dict:
    """合成一个单工况结果结构（用于纯函数测试，不调内核）。"""
    return {
        "disp": {1: {"u": 0.0, "v": 0.0, "rot": 0.0},
                 2: {"u": 0.0, "v": v_mid, "rot": rot_mid},
                 3: {"u": 0.0, "v": 2 * v_mid, "rot": 0.0}},
        "force": {1: {"N1": 0.0, "N2": 0.0, "V1": force, "M1": moment,
                      "V2": force, "M2": 0.0}},
        "reaction": {(1, 2): -force, (1, 3): moment,
                     (3, 2): force, (3, 3): moment},
    }


def main() -> int:
    checks: list[tuple[str, bool]] = []

    # ---- 解析锚点 ----
    th_a = theory_case(D)
    checks.append(("解析 A 跨中位移 Δ/2", close(th_a["v_mid"], 0.005)))
    checks.append(("解析 A 跨中转角 1.5Δ/L", close(th_a["theta_mid"], 0.0015)))
    checks.append(("解析 A 端反力 12EIΔ/L³", close(th_a["force"], 2400.0)))
    checks.append(("解析 A 端反力矩 6EIΔ/L²", close(th_a["moment"], 12000.0)))
    checks.append(("解析 EI 口径", close(th_a["force"],
                                        12.0 * 2e11 * 1e-4 * D / L ** 3)))

    # ---- 工况/组合数据类 ----
    checks.append(("工况定义三个", len(CASE_DEFS) == 3
                   and {c.id for c in CASE_DEFS} == {"A", "B", "C"}))
    checks.append(("COMB_AB 系数", COMB_AB.factors == {"A": 1.0, "B": 1.0}))
    checks.append(("COMB_AC 系数", COMB_AC.factors == {"A": 1.0, "C": 0.5}))
    try:
        sc.SettlementCase("", {1: 0.01})
        bad_id = False
    except sc.CombinationError:
        bad_id = True
    checks.append(("负例 空工况 id 拒绝", bad_id))

    # ---- 叠加算子纯函数性质 ----
    base = syn_result(th_a["v_mid"], th_a["theta_mid"],
                      th_a["force"], th_a["moment"])
    sym = syn_result(-th_a["v_mid"], -th_a["theta_mid"],
                     -th_a["force"], -th_a["moment"])
    cases = {"P": base, "N": sym}
    ab = sc.combine(cases, sc.CombinationFactor("AB", {"P": 1.0, "N": 1.0}))
    checks.append(("叠加 位移逐分量", close(ab["disp"][2]["v"], 0.0)
                   and close(ab["disp"][2]["rot"], 0.0)))
    checks.append(("叠加 反力逐 key", close(ab["reaction"][(1, 2)], 0.0)
                   and close(ab["reaction"][(3, 3)], 0.0)))
    checks.append(("叠加 单元力逐端", close(ab["force"][1]["V1"], 0.0)
                   and close(ab["force"][1]["M1"], 0.0)))
    scaled = sc.combine(cases, sc.CombinationFactor("S", {"P": 2.0}))
    checks.append(("叠加 系数缩放", close(scaled["disp"][2]["v"],
                                         2 * th_a["v_mid"])))
    checks.append(("叠加 标注组合 id", scaled["combination_id"] == "S"
                   and scaled["factors"] == {"P": 2.0}))
    try:
        sc.combine(cases, sc.CombinationFactor("BAD", {"P": 1.0, "X": 1.0}))
        neg_ref = False
    except sc.CombinationError:
        neg_ref = True
    checks.append(("负例 缺工况引用拒绝", neg_ref))
    try:
        sc.assert_linear_regime(cases, nonlinear_flags=["CONTACT"])
        neg_nl = False
    except sc.CombinationError:
        neg_nl = True
    checks.append(("负例 非线性边界拒绝", neg_nl))
    try:
        sc.combine(cases, sc.CombinationFactor("BADCH", {"P": 1.0}),
                   channels=["bogus"])
        neg_ch = False
    except sc.CombinationError:
        neg_ch = True
    checks.append(("负例 未知通道拒绝", neg_ch))

    # ---- 零污染：模块不 import FEM 内核/求解器；显式调用才生效 ----
    src = (ROOT / "settlement_combo.py").read_text(encoding="utf-8")
    checks.append(("叠加模块不 import solve_2d",
                   "from solve_2d import" not in src
                   and "import solve_2d" not in src))
    checks.append(("叠加模块不写 .dat",
                   "to_dat" not in src and "*BOUNDARY" not in src))
    def _unshim(p: Path) -> str:
        # B3c：根目录 shim → bridgestudio/{spec,solve}/ 实现文件（防假绿）
        _t = p.read_text(encoding="utf-8", errors="ignore")
        if _t.startswith('"""兼容 shim：'):
            _tg = _t.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
            _i = ROOT / _tg
            if _i.is_file():
                return _i.read_text(encoding="utf-8", errors="ignore")
        return _t
    checks.append(("默认路径不引用叠加模块", all(
        "settlement_combo" not in _unshim(p)
        for p in (ROOT / "bridge_spec.py", ROOT / "solve_2d.py",
                  ROOT / "app.py"))))
    checks.append(("叠加模块可独立 import", importlib.import_module(
        "settlement_combo").CHANNELS == ("disp", "force", "reaction")))

    checks.append(("对拍脚本存在", LIVE.is_file()))

    # ---- 可选真跑证据 ----
    if EVIDENCE.exists():
        ev = json.loads(EVIDENCE.read_text(encoding="utf-8"))
        checks.append(("证据算例名", ev.get("case") == CASE))
        checks.append(("证据 23 项全绿",
                       ev.get("checks") == 23 and ev.get("bad") == 0
                       and bool(ev.get("ok"))
                       and all(ev.get("detail", {}).values())))
        checks.append(("证据误差 ≤1e-6",
                       float(ev.get("worst_rel", 1.0)) <= 1e-6))
        checks.append(("证据解析锚点",
                       all(close(float(ev["theory"]["A"][k]), v)
                           for k, v in th_a.items())))
        checks.append(("证据组合系数",
                       ev.get("combinations", {}).get("COMB_AB")
                       == {"A": 1.0, "B": 1.0}
                       and ev.get("combinations", {}).get("COMB_AC")
                       == {"A": 1.0, "C": 0.5}))
        fab = ev.get("fem_comb_AB", {})
        fac = ev.get("fem_comb_AC", {})
        checks.append(("证据 COMB_AB 刚体平移",
                       all(close(float(v["v"]), D)
                           for v in fab.get("disp", {}).values())))
        checks.append(("证据 COMB_AC 等效 0.75Δ",
                       close(float(fac["disp"]["2"]["v"]), 0.375 * D)))
        checks.append(("证据映射=叠加原理",
                       ev.get("mapping", {}).get("principle")
                       == "U_comb = sum(c_i * U_i)"))
    else:
        checks.append(("Midas 真跑证据 SKIP（本地文件缺失）", True))

    bad = [name for name, ok in checks if not ok]
    if bad:
        print("FAIL verify_midas_sdsp_combo:", ", ".join(bad))
        return 1
    print(f"PASS verify_midas_sdsp_combo: {len(checks)}/{len(checks)} "
          "叠加算子、解析锚点、负例与可选真跑证据均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
