#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Midas 反应谱 / 时程数据 → FEM 3D 动力工况专项对标。

本脚本验证**数据口径转换层**，不是抗震设计合格判定：

* Midas ``/db/SPFC`` 谱函数点（``g`` / ``mm/s2`` 等显式单位）→ FEM
  m/s² 谱点，单自由度解析锚点 ``Sa=m·?``、``Sd=Sa/ω²``、``V=m·Sa``；
* Midas ``/db/THFC`` 时程函数点 → FEM ``TimeHistoryCase``，单位显式换算；
* 两阶模态 SRSS 组合与手算逐值一致；
* ``apply_transfer`` opt-in 写入模型副本，默认模型与 ``.dat`` 零污染。

真跑对象是 :mod:`dynamic_3d` 的真实后处理函数（模态字典为质量归一的
合成单自由度/两自由度，形状与内核解析结果一致）；Midas 本体动力端点
真跑未取得，不宣称 FEM≡Midas。离线守卫见
``cases/verify_midas_dynamic_transfer.py``。
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CASES = ROOT / "cases"
for _p in (CASES, ROOT):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from dynamic_3d import spectrum_response, timehistory_response  # noqa: E402
from midas_dynamic_transfer import (  # noqa: E402
    SPECTRUM_ENDPOINTS, TIMEHISTORY_ENDPOINTS, apply_transfer,
    parse_midas_spectrum_table, spectrum_case_from_midas,
    timehistory_case_from_midas)
from model_spec_3d import (Boundary3D, Element3D, ElemTypeDef3D,  # noqa: E402
                           Material3D, ModelSpec3D, Node3D, RealConst3D)

ATOL = 1e-9
RTOL = 1e-7
CASE = "MIDAS_DYNAMIC_TRANSFER"
G = 9.80665
MASS = 1.0e5
PERIOD = 1.0
NODE = 7


def close(a: float, b: float) -> bool:
    return abs(a - b) <= ATOL + RTOL * max(abs(a), abs(b))


def sdof(period: float = PERIOD, mass: float = MASS) -> dict:
    w = 2.0 * math.pi / period
    return {
        "nmodes": 1, "ndof": 1, "basis": "xyz",
        "mass": {"X": mass, "Y": 0.0, "Z": 0.0},
        "modes": [{
            "order": 1, "f": 1.0 / period, "T": period,
            "mx": mass, "my": 0.0, "mz": 0.0, "mnorm": 1.0,
            "shape": {NODE: (1.0 / math.sqrt(mass), 0.0, 0.0)},
        }],
        "error": "",
    }


def two_mode() -> dict:
    return {
        "nmodes": 2, "ndof": 2, "basis": "xyz",
        "mass": {"X": 1500.0, "Y": 0.0, "Z": 0.0},
        "modes": [
            {"order": 1, "f": 1.0, "T": 1.0, "mx": 1000.0, "my": 0.0,
             "mz": 0.0, "mnorm": 1.0,
             "shape": {1: (1 / math.sqrt(1000), 0, 0)}},
            {"order": 2, "f": 2.0, "T": 0.5, "mx": 500.0, "my": 0.0,
             "mz": 0.0, "mnorm": 1.0,
             "shape": {1: (1 / math.sqrt(500), 0, 0)}},
        ],
        "error": "",
    }


def bare_model():
    return ModelSpec3D(
        title="dynamic guard",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=1.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=2e11, dens=2500.0)],
        reals=[RealConst3D(id=1, A=0.01, IY=1e-4, IZ=1e-4, J=1e-5, G=8e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
    )


def negative_checks() -> dict[str, bool]:
    out: dict[str, bool] = {}

    def rejects(label: str, fn) -> None:
        try:
            fn()
            out[label] = False
        except ValueError:
            out[label] = True

    rejects("拒绝未知加速度单位", lambda: spectrum_case_from_midas(
        "s", [(1.0, 1.0)], sa_unit="kg"))
    rejects("拒绝空谱表", lambda: spectrum_case_from_midas("s", []))
    rejects("拒绝重复周期", lambda: spectrum_case_from_midas(
        "s", [(1.0, 1.0), (1.0, 2.0)]))
    rejects("拒绝零周期", lambda: spectrum_case_from_midas("s", [(0.0, 1.0)]))
    rejects("拒绝负谱加速度", lambda: spectrum_case_from_midas(
        "s", [(1.0, -1.0)]))
    rejects("拒绝非法谱方向", lambda: spectrum_case_from_midas(
        "s", [(1.0, 1.0)], direction="A"))
    rejects("拒绝非法时程步长", lambda: timehistory_case_from_midas(
        "t", 0.0, [0.0, 1.0]))
    rejects("拒绝非有限加速度", lambda: timehistory_case_from_midas(
        "t", 0.01, [0.0, float("nan")]))
    rejects("拒绝谱表缺列", lambda: parse_midas_spectrum_table("1.0\n"))
    rejects("拒绝覆盖已有工况", lambda: apply_transfer(
        bare_model().model_copy(update={
            "spectrum_cases": [spectrum_case_from_midas("s", [(1.0, 1.0)])]}),
        spectrum_cases=[spectrum_case_from_midas("s2", [(2.0, 1.0)])]))
    return out


def zero_pollution() -> dict[str, bool]:
    m = bare_model()
    dat = m.to_dat()
    return {
        "默认无谱工况": not m.spectrum_cases and not m.time_history_cases,
        "默认 .dat 无反应谱段": "SPECTR" not in dat.upper()
        and "RESPONSE_SPECTRUM" not in dat.upper(),
        "默认 .dat 无时程段": "TIMEHISTORY" not in dat.upper(),
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "out" / "midas_dynamic_transfer_result.json"))
    args = ap.parse_args()

    md = sdof()

    # 1. Midas g 单位谱 → FEM m/s² 谱 → 单自由度锚点
    sc_g = spectrum_case_from_midas(
        "SPFC_G", [(PERIOD, 1.0)], direction="X", sa_unit="g")
    sa_expect = G
    sd_expect = sa_expect / (2.0 * math.pi / PERIOD) ** 2
    shear_expect = MASS * sa_expect
    r_g = spectrum_response(md, sc_g)
    row = r_g["modes"][0]
    # gamma=sqrt(m_eff·mnorm)=sqrt(MASS)、phi=1/sqrt(MASS)，故 Γ·φ=1
    u_expect = sd_expect

    # 2. Midas 谱表文本（mm/s²，T/Sa 列，含注释）→ 线性插值
    table = "# T,Sa (mm/s2)\n0.5,1000\n1.0,2000\n1.5,4000\n"
    rows = parse_midas_spectrum_table(table, sa_unit="mm/s2")
    sc_table = spectrum_case_from_midas("SPFC_TABLE", rows, direction="X")
    r_table = spectrum_response(md, sc_table)

    # 3. Midas 时程函数（g）→ FEM m/s²
    th = timehistory_case_from_midas("THFC_G", 0.01, [0.0, 1.0, 0.0],
                                     direction="X", acc_unit="g")
    tr = timehistory_response(md, th)

    # 4. 两阶 SRSS 手算
    md2 = two_mode()
    sc2 = spectrum_case_from_midas(
        "SPFC_2M", [(1.0, 1.0), (0.5, 2.0)], direction="X")
    r2 = spectrum_response(md2, sc2)
    # 两阶都是质量归一振型，Γ·φ=1，故节点位移就等于该阶 Sd
    u1 = 1.0 / (2.0 * math.pi) ** 2
    u2 = 2.0 / (4.0 * math.pi) ** 2
    srss_expect = math.sqrt(u1 * u1 + u2 * u2)

    # 5. opt-in 写入 + 零污染
    applied = apply_transfer(bare_model(), spectrum_cases=[sc_g],
                             time_history_cases=[th])
    neg, zero = negative_checks(), zero_pollution()

    checks = [
        ("端点名 SPFC/SPLC", SPECTRUM_ENDPOINTS == {
            "function": "/db/SPFC", "case": "/db/SPLC"}),
        ("端点名 THIS/THFC", TIMEHISTORY_ENDPOINTS == {
            "case": "/db/THIS", "function": "/db/THFC"}),
        ("g→m/s² 换算", close(sc_g.points[0].sa, sa_expect)),
        ("单阶 Sa=解析", close(row["sa"], sa_expect)),
        ("单阶 Sd=Sa/ω²", close(row["sd"], sd_expect)),
        ("单阶基底剪力=m·Sa", close(row["base_shear"], shear_expect)),
        ("单阶位移=Γ·Sd·φ", close(row["u"][NODE], u_expect)),
        ("谱表解析与换算", len(rows) == 3
         and close(rows[0][1], 1.0) and close(rows[2][1], 4.0)),
        ("谱表插值=2.0 m/s²@T=1", close(sc_table.sa_at(1.0), 2.0)),
        ("谱表工况 Sd=解析", close(r_table["modes"][0]["sd"],
                                 2.0 / (2.0 * math.pi) ** 2)),
        ("时程 g→m/s² 换算", close(th.accelerations[1], G)),
        ("时程响应真跑", tr["n_steps"] == 3 and tr["name"] == "THFC_G"),
        ("两阶 SRSS 手算", close(r2["peak_disp_m"][1], srss_expect)),
        ("opt-in 写入模型副本", len(applied.spectrum_cases) == 1
         and len(applied.time_history_cases) == 1),
    ]
    checks.extend((f"负例 {name}", ok) for name, ok in neg.items())
    checks.extend((f"零污染 {name}", ok) for name, ok in zero.items())

    pairs = [
        (sc_g.points[0].sa, sa_expect), (row["sd"], sd_expect),
        (row["base_shear"], shear_expect), (r_table["modes"][0]["sd"],
                                            2.0 / (2.0 * math.pi) ** 2),
        (r2["peak_disp_m"][1], srss_expect),
    ]
    worst = max((abs(a - b) / max(abs(a), abs(b), 1.0) for a, b in pairs),
                default=0.0)
    result = {
        "case": CASE,
        "ok": all(ok for _, ok in checks),
        "checks": len(checks),
        "bad": sum(1 for _, ok in checks if not ok),
        "endpoints": {"spectrum": SPECTRUM_ENDPOINTS,
                      "timehistory": TIMEHISTORY_ENDPOINTS},
        "theory": {"g": G, "mass": MASS, "period": PERIOD,
                   "sa": sa_expect, "sd": sd_expect,
                   "base_shear": shear_expect, "srss_disp": srss_expect},
        "fem": {
            "spectrum_g": {"sa": row["sa"], "sd": row["sd"],
                           "base_shear": row["base_shear"],
                           "u": row["u"][NODE]},
            "spectrum_table": {"points": rows,
                               "sa_at_1": sc_table.sa_at(1.0),
                               "sd": r_table["modes"][0]["sd"]},
            "timehistory": {"accelerations": th.accelerations,
                            "steps": tr["n_steps"], "name": tr["name"]},
            "srss": {"u": r2["peak_disp_m"][1]},
        },
        "negative": neg,
        "zero_pollution": zero,
        "midas": {"status": "SKIP",
                  "reason": "Midas 本体动力真跑未取得，不宣称 FEM≡Midas"},
        "worst_rel": worst,
        "detail": {name: ok for name, ok in checks},
    }
    dest = Path(args.out)
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n",
                    encoding="utf-8")
    print(json.dumps({"ok": result["ok"], "checks": result["checks"],
                      "bad": result["bad"], "worst_rel": worst,
                      "fails": [n for n, ok in checks if not ok]},
                     ensure_ascii=False))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
