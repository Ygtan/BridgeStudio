#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Midas 谱/时程数据 → FEM 动力工况对标层守卫（离线）。

检查官方端点登记、单位口径、数据自检、opt-in 写入与默认零污染；
``out/midas_dynamic_transfer_result.json`` 存在时额外锁定 27 项锚点。
不调用 Midas API、不宣称 FEM≡Midas 动力结果一致。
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

from midas_dynamic_transfer import (  # noqa: E402
    SPECTRUM_ENDPOINTS, TIMEHISTORY_ENDPOINTS, accel_unit_scale,
    apply_transfer, parse_midas_spectrum_table, spectrum_case_from_midas,
    timehistory_case_from_midas)
from model_spec_3d import (Boundary3D, Element3D, ElemTypeDef3D,  # noqa: E402
                           Material3D, ModelSpec3D, Node3D, RealConst3D)

EVIDENCE = ROOT / "out" / "midas_dynamic_transfer_result.json"
LIVE = ROOT / "midas_compare_dynamic.py"


def close(a: float, b: float, rtol: float = 1e-7) -> bool:
    return math.isclose(float(a), float(b), rel_tol=rtol, abs_tol=1e-9)


def bare() -> ModelSpec3D:
    return ModelSpec3D(
        title="guard",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=1.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=2e11, dens=2500.0)],
        reals=[RealConst3D(id=1, A=0.01, IY=1e-4, IZ=1e-4, J=1e-5, G=8e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
    )


def main() -> int:
    checks: list[tuple[str, bool]] = []

    # ---- 端点登记（纠正旧 /db/SPECTR） ----
    checks.append(("谱函数端点 SPFC", SPECTRUM_ENDPOINTS["function"] == "/db/SPFC"))
    checks.append(("谱工况端点 SPLC", SPECTRUM_ENDPOINTS["case"] == "/db/SPLC"))
    checks.append(("时程工况端点 THIS", TIMEHISTORY_ENDPOINTS["case"] == "/db/THIS"))
    checks.append(("时程函数端点 THFC", TIMEHISTORY_ENDPOINTS["function"] == "/db/THFC"))
    checks.append(("不再使用 SPECTR", all(
        "SPECTR" not in v.upper() for v in
        list(SPECTRUM_ENDPOINTS.values()) + list(TIMEHISTORY_ENDPOINTS.values()))))

    # ---- 单位口径 ----
    checks.append(("g→m/s²", close(accel_unit_scale("g"), 9.80665)))
    checks.append(("mm/s²→m/s²", close(accel_unit_scale("mm/s2"), 1e-3)))
    checks.append(("m/s² 单位恒等", close(accel_unit_scale("m/s2"), 1.0)))
    sc = spectrum_case_from_midas("S", [(1.0, 2.0), (0.5, 1.0)], sa_unit="g")
    checks.append(("谱点按周期排序", [p.T for p in sc.points] == [0.5, 1.0]))
    checks.append(("谱点显式单位换算", close(sc.points[0].sa, 9.80665)))
    th = timehistory_case_from_midas("T", 0.01, [0.0, 1.0],
                                     acc_unit="mm/s2")
    checks.append(("时程显式单位换算", close(th.accelerations[1], 1e-3)))

    # ---- 谱表解析 ----
    text = "# comment\n0.5,1000\n1.0\t2000\n"
    rows = parse_midas_spectrum_table(text, sa_unit="mm/s2")
    checks.append(("谱表兼容逗号/制表符与注释", len(rows) == 2
                   and close(rows[0][1], 1.0) and close(rows[1][1], 2.0)))
    head = parse_midas_spectrum_table("T,Sa\n0.5,1.0\n", header=True)
    checks.append(("谱表可跳表头", len(head) == 1 and close(head[0][0], 0.5)))

    # ---- 负例 ----
    def rejects(fn) -> bool:
        try:
            fn()
            return False
        except ValueError:
            return True

    checks.append(("拒绝未知单位", rejects(
        lambda: accel_unit_scale("kg"))))
    checks.append(("拒绝空谱点", rejects(
        lambda: spectrum_case_from_midas("S", []))))
    checks.append(("拒绝重复周期", rejects(
        lambda: spectrum_case_from_midas("S", [(1.0, 1.0), (1.0, 2.0)]))))
    checks.append(("拒绝零周期", rejects(
        lambda: spectrum_case_from_midas("S", [(0.0, 1.0)]))))
    checks.append(("拒绝负谱加速度", rejects(
        lambda: spectrum_case_from_midas("S", [(1.0, -1.0)]))))
    checks.append(("拒绝非法方向", rejects(
        lambda: spectrum_case_from_midas("S", [(1.0, 1.0)], direction="A"))))
    checks.append(("拒绝非法时程步长", rejects(
        lambda: timehistory_case_from_midas("T", 0.0, [0.0, 1.0]))))
    checks.append(("拒绝非有限加速度", rejects(
        lambda: timehistory_case_from_midas("T", 0.01, [0.0, float("nan")]))))
    checks.append(("拒绝谱表缺列", rejects(
        lambda: parse_midas_spectrum_table("1.0\n"))))
    checks.append(("拒绝覆盖已有工况", rejects(
        lambda: apply_transfer(bare().model_copy(update={"spectrum_cases": [sc]}),
                               spectrum_cases=[sc]))))

    # ---- opt-in 与零污染 ----
    applied = apply_transfer(bare(), spectrum_cases=[sc], time_history_cases=[th])
    checks.append(("opt-in 写入模型副本", len(applied.spectrum_cases) == 1
                   and len(applied.time_history_cases) == 1))
    m = bare()
    dat = m.to_dat()
    checks.append(("默认无动力工况", not m.spectrum_cases
                   and not m.time_history_cases))
    checks.append(("默认 .dat 无反应谱段", "SPECTR" not in dat.upper()
                   and "RESPONSE_SPECTRUM" not in dat.upper()))
    checks.append(("默认 .dat 无时程段", "TIMEHISTORY" not in dat.upper()))
    checks.append(("真跑脚本存在", LIVE.is_file()))

    # ---- 可选真跑证据 ----
    if EVIDENCE.exists():
        ev = json.loads(EVIDENCE.read_text(encoding="utf-8"))
        checks.append(("证据算例名", ev.get("case") == "MIDAS_DYNAMIC_TRANSFER"))
        checks.append(("证据 27 项全绿",
                       ev.get("checks") == 27 and ev.get("bad") == 0
                       and bool(ev.get("ok"))
                       and all(ev.get("detail", {}).values())))
        checks.append(("证据误差 ≤1e-6",
                       float(ev.get("worst_rel", 1.0)) <= 1e-6))
        th_theory = ev.get("theory", {})
        fem = ev.get("fem", {})
        checks.append(("单阶 Sa 锚点", close(
            fem.get("spectrum_g", {}).get("sa"), th_theory.get("sa"))))
        checks.append(("单阶 Sd=Sa/ω²", close(
            fem.get("spectrum_g", {}).get("sd"), th_theory.get("sd"))))
        checks.append(("单阶基底剪力=m·Sa", close(
            fem.get("spectrum_g", {}).get("base_shear"),
            th_theory.get("base_shear"))))
        checks.append(("两阶 SRSS 手算", close(
            fem.get("srss", {}).get("u"), th_theory.get("srss_disp"))))
        checks.append(("负例与零污染全绿",
                       all(ev.get("negative", {}).values())
                       and all(ev.get("zero_pollution", {}).values())))
        checks.append(("Midas 未验证不虚报",
                       ev.get("midas", {}).get("status") == "SKIP"))
    else:
        checks.append(("动力对标真跑证据 SKIP（本地文件缺失）", True))

    bad = [name for name, ok in checks if not ok]
    if bad:
        print("FAIL verify_midas_dynamic_transfer:", ", ".join(bad))
        return 1
    print(f"PASS verify_midas_dynamic_transfer: {len(checks)}/{len(checks)} "
          "端点登记、单位口径、数据自检、opt-in 与可选真跑证据均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
