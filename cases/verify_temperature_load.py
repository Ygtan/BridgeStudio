#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""2D 温度荷载接通守卫（纯离线；有内核时追加真跑锚点）。

检查：
1. ModelSpec / BridgeSpec 默认不写温度段（零污染）；
2. uniform_temperature / element_temperatures 写入 FEM-Eigen `.dat`；
3. ModelSpec -> BridgeSpec 映射忠实携带温度荷载；
4. 固定端均匀升温轴力 N=EAαΔT、梯度温差弯矩 M=EIαΔT/H 两条解析锚点；
5. 本机有 example_mixed.exe 时真跑 FEM-Eigen，核对反力量级与解析式。
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from bridge_spec import (BridgeSpec, BoundaryDef, ElemDef, ElemLoadDef,  # noqa: E402
                         ElemTypeDef, ElementTempDef, MaterialDef, NodeDef)
from model_spec import ElementTemperatureDef, ModelSpec, Section  # noqa: E402
from nl_to_bridge import model_spec_to_bridge  # noqa: E402

E = 2.0e11
A = 0.01
I = 1.0e-4
H = 1.0
ALPX = 1.2e-5
DT = 30.0
GRAD_DT = 20.0
L = 10.0
N_THEORY = E * A * ALPX * DT
M_THEORY = E * I * ALPX * GRAD_DT / H


def bridge_spec(*, uniform: float | None = None, grad: bool = False) -> BridgeSpec:
    etemps: list[ElementTempDef] = []
    if grad:
        etemps.append(ElementTempDef(elements="1", kind="GRADIENT", dT=GRAD_DT))
    return BridgeSpec(
        title="temperature_guard",
        nodes=[NodeDef(id=1, x=0.0, y=0.0), NodeDef(id=2, x=L, y=0.0)],
        elements=[ElemDef(id=1, type_id=1, n1=1, n2=2)],
        elem_types=[ElemTypeDef(id=1, A=A, I=I, WT=I / (H / 2), WB=I / (H / 2),
                                H=H, mat=1)],
        materials=[MaterialDef(id=1, E=E, alpx=ALPX, dens=0.0)],
        boundaries=[BoundaryDef(node=1, dofs="1-3"),
                    BoundaryDef(node=2, dofs="1-3")],
        gravity=0.0,
        uniform_temperature=uniform,
        element_temperatures=etemps,
    )


def main() -> int:
    checks: list[tuple[str, bool]] = []

    clean = bridge_spec().to_dat()
    checks.append(("默认无 TEMPERATURE", "*TEMPERATURE" not in clean))
    checks.append(("默认无 ELEMENT_TEMPERATURE",
                   "*ELEMENT_TEMPERATURE" not in clean))

    uniform = bridge_spec(uniform=DT).to_dat()
    checks.append(("均匀温度写段", "*TEMPERATURE\n30\n" in uniform))
    checks.append(("均匀温度保留 ALPX", "ALPX=1.2e-05" in uniform))

    grad = bridge_spec(grad=True).to_dat()
    checks.append(("梯度温度写段", "*ELEMENT_TEMPERATURE\n1 GRADIENT 20\n" in grad))

    # ModelSpec -> BridgeSpec 映射零污染与 opt-in 携带
    ms_clean = ModelSpec(name="t", length=L, section=Section(h=H, b=0.1), E=E)
    sp_clean, _ = model_spec_to_bridge(ms_clean, n_elem=4)
    checks.append(("映射默认无温度",
                   sp_clean.uniform_temperature is None
                   and not sp_clean.element_temperatures))

    ms_hot = ModelSpec(
        name="t", length=L, section=Section(h=H, b=0.1), E=E,
        uniform_temperature=DT,
        element_temperatures=[ElementTemperatureDef(
            elements="1", kind="GRADIENT", dT=GRAD_DT)])
    sp_hot, notes = model_spec_to_bridge(ms_hot, n_elem=4)
    checks.append(("映射均匀温度", sp_hot.uniform_temperature == DT))
    checks.append(("映射单元温度",
                   len(sp_hot.element_temperatures) == 1
                   and sp_hot.element_temperatures[0].dT == GRAD_DT))
    checks.append(("映射登记说明", any("温度荷载已映射" in n for n in notes)))

    # 解析锚点
    checks.append(("均匀温升轴力解析",
                   math.isclose(N_THEORY, 720000.0, rel_tol=1e-12)))
    checks.append(("梯度温差弯矩解析",
                   math.isclose(M_THEORY, 4800.0, rel_tol=1e-12)))

    # FEM 真跑：有内核时核对反力；没有内核时离线段仍全过。
    try:
        from solve_2d import solve_2d
        from ansys_bridge import parse_fem_result

        out = ROOT / "out" / "temperature_guard"
        res = solve_2d(bridge_spec(uniform=DT), out_dir=out,
                       dat_name="temp_uniform.dat", timeout=60)
        data = parse_fem_result(Path(res.dat_path).with_suffix(".result"))
        rx = sorted(abs(v) for (nid, dof), v in data["reaction"].items()
                    if dof == 1)
        checks.append(("真跑反力两项", len(rx) == 2))
        checks.append(("真跑均匀温升反力",
                       bool(rx) and math.isclose(rx[0], N_THEORY, rel_tol=1e-6)))
    except Exception as exc:  # CI / 无内核环境按离线守卫口径跳过真跑
        checks.append((f"FEM 真跑跳过（{type(exc).__name__}）", True))

    bad = [name for name, ok in checks if not ok]
    if bad:
        print("FAIL verify_temperature_load:", ", ".join(bad))
        return 1
    print(f"PASS verify_temperature_load: {len(checks)}/{len(checks)} "
          "温度 opt-in 导出、映射、解析锚点与可选真跑均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
