#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""3D 温度荷载 FEM↔解析守卫（离线可读；有证据时锁定真跑值）。

CI 不调用 Midas / 不重跑内核：检查解析锚点、ModelSpec3D 温度段导出、
默认零污染、负例拒绝与对拍脚本存在性。本机 midas_compare_temp_3d.py 生成的
out/midas_temp_3d_result.json 存在时，额外锁定 8 项检查全绿与解析偏差。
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

from midas_compare_temp_3d import (  # noqa: E402
    AL, A, CASE, DT, E, H, IY, L, fixed_boundaries, make_model,
)
from model_spec_3d import (Boundary3D, Element3D, ElementTemp3D,  # noqa: E402
                           ElemTypeDef3D, Material3D, ModelSpec3D,
                           Node3D, RealConst3D)

EVIDENCE = ROOT / "out" / "midas_temp_3d_result.json"
LIVE = ROOT / "midas_compare_temp_3d.py"


def close(a: float, b: float, rtol: float = 1e-9) -> bool:
    return math.isclose(float(a), float(b), rel_tol=rtol, abs_tol=1e-9)


def main() -> int:
    checks: list[tuple[str, bool]] = []

    # 解析锚点
    free_n = AL * DT * L
    fixed_n = -E * A * AL * DT
    grad_m = -E * IY * AL * DT / H
    checks.append(("解析自由伸长 αΔTL", close(free_n, 0.0024)))
    checks.append(("解析固结轴力 −EAαΔT", close(fixed_n, -480000.0)))
    checks.append(("解析固结端矩 −EIαΔT/h", close(grad_m, -4800.0)))

    # 导出结构
    uniform_dat = make_model(fixed_boundaries(), uniform=DT).to_dat()
    checks.append(("全局温度写段", "*TEMPERATURE" in uniform_dat
                   and "\n20\n" in uniform_dat))
    grad_dat = make_model(fixed_boundaries(), elem_temps=[
        ElementTemp3D(elements="1-2", kind="GRADIENT", dT=DT)]).to_dat()
    checks.append(("单元温度写段", "*ELEMENT_TEMPERATURE" in grad_dat
                   and "1-2 GRADIENT 20" in grad_dat))
    checks.append(("R 段带 ALPHA/H", "ALPHA=" in uniform_dat and "H=" in uniform_dat))

    # 默认零污染：不设温度段时也一个温度段都不写（内核据此整段早退）
    plain = make_model(fixed_boundaries()).to_dat()
    checks.append(("默认无 TEMPERATURE 段", "*TEMPERATURE" not in plain))
    checks.append(("默认无 ELEMENT_TEMPERATURE 段",
                   "*ELEMENT_TEMPERATURE" not in plain))
    # 裸模型（未设 ALPHA/H）的 *R 行也不应出现温度材料键。
    bare = ModelSpec3D(
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=L, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=E)],
        reals=[RealConst3D(id=1, A=A, IY=IY, IZ=IY, J=1e-4, G=E / 2.6)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
    ).to_dat()
    r_line = next((ln for ln in bare.splitlines() if ln.startswith("1 A=")), "")
    checks.append(("裸模型 R 无 ALPHA/H",
                   "ALPHA=" not in r_line and " H=" not in r_line))

    # 负例：ALL 选择器与非法 kind 显式拒绝
    try:
        make_model(fixed_boundaries(), elem_temps=[
            ElementTemp3D(elements="ALL", kind="UNIFORM", dT=DT)]).to_dat()
        all_ok = False
    except ValueError:
        all_ok = True
    checks.append(("3D 温度拒绝 ALL", all_ok))
    try:
        make_model(fixed_boundaries(), elem_temps=[
            ElementTemp3D(elements="1-2", kind="WARP", dT=DT)]).to_dat()
        kind_ok = False
    except ValueError:
        kind_ok = True
    checks.append(("3D 温度拒绝非法 kind", kind_ok))
    checks.append(("对拍脚本存在", LIVE.is_file()))

    if EVIDENCE.exists():
        ev = json.loads(EVIDENCE.read_text(encoding="utf-8"))
        checks.append(("证据算例名", ev.get("case") == CASE))
        checks.append(("证据 8 项全绿",
                       ev.get("checks") == 8 and ev.get("bad") == 0
                       and bool(ev.get("ok"))
                       and all(ev.get("detail", {}).values())))
        checks.append(("证据误差 ≤1e-6",
                       float(ev.get("worst_rel", 1.0)) <= 1e-6))
        th = ev.get("theory", {})
        checks.append(("证据解析值一致",
                       close(th.get("free_axial_N", 0), free_n)
                       and close(th.get("fixed_axial_N", 0), fixed_n)
                       and close(th.get("fixed_grad_My", 0), grad_m)))
        fem = ev.get("fem", {})
        checks.append(("证据 FEM 轴力=解析",
                       close(fem.get("fixed_uniform", {}).get("N_i", 0), fixed_n)
                       and close(fem.get("simple_uniform", {}).get("ux_free", 0), free_n)))
        checks.append(("证据 FEM 端矩=解析",
                       close(fem.get("fixed_grad", {}).get("My_i", 0), grad_m)))
        checks.append(("Midas 真跑边界如实标注",
                       ev.get("midas", {}).get("status") == "SKIP"))
    else:
        checks.append(("Midas 真跑证据 SKIP（本地文件缺失）", True))

    bad = [name for name, ok in checks if not ok]
    for name, ok in checks:
        print(("PASS" if ok else "FAIL"), name)
    print(f"Result: {len(checks) - len(bad)}/{len(checks)} passed")
    return 0 if not bad else 1


if __name__ == "__main__":
    raise SystemExit(main())
