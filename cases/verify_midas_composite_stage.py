"""守卫：Midas CSCS 组合截面分阶段激活转换（离线，无 Midas 也可跑）。

用法::

    python cases/verify_midas_composite_stage.py
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from fem_eigen_3d import fem_eigen_3d_available, solve_3d  # noqa: E402
from midas_composite_stage import (  # noqa: E402
    SCOPE_NOTE, build_composite_stage_model, convert_midas_composite_stage,
    parse_cscs_payload,
)
from model_spec_3d import (  # noqa: E402
    Boundary3D, ElemTypeDef3D, Element3D, Material3D, ModelSpec3D,
    NodalLoad3D, Node3D, RealConst3D,
)

E_STEEL, E_CONC = 2.0e11, 3.0e10
L1, L2, P = 5.0, 5.0, -1000.0
CHECKS: list[tuple[str, bool, str]] = []
OUT = ROOT / "out" / "composite_stage_guard"


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def close(a: float, b: float, rel: float = 1e-9, abs_: float = 1e-12) -> bool:
    return math.isclose(float(a), float(b), rel_tol=rel, abs_tol=abs_)


def stiff1() -> dict[str, float]:
    return {
        "AREA": 0.02, "ASY": 0.01, "ASZ": 0.01, "IXX": 0.003,
        "IYY": 0.001, "IZZ": 0.002, "CYP": 0.0, "CYM": 0.0,
        "CZP": 0.7, "CZM": 0.0, "QYB": 0.0, "QZB": 0.0,
        "X1": 0.0, "X2": 0.0, "X3": 0.0, "X4": 0.0,
        "Y1": 0.0, "Y2": 0.0, "Y3": 0.0, "Y4": 0.0, "IW": 0.0,
    }


def cscs(*, typ: str = "USER", tapered: bool = False,
         drop_area: bool = False, part2_stage: str = "CS2",
         mtype2: str = "MATL") -> dict[str, Any]:
    s2 = dict(stiff1(), AREA=0.33, IYY=0.002, CZP=-0.1)
    if drop_area:
        s2 = dict(s2)
        s2.pop("AREA", None)
    return {"CSCS": {"1": {
        "SEC": 1, "ASTAGE": "CS1", "TYPE": typ, "bTAP": tapered,
        "vPARTINFO": [
            {"PART": 1, "MTYPE": "ELEM", "MAT": "", "CSTAGE": "", "AGE": 0,
             "AREA": 1, "ASY": 1, "ASZ": 1, "IXX": 1, "IYY": 1, "IZZ": 1,
             "WAREA": 1, "IW": 1, "STIFF_USER": stiff1()},
            {"PART": 2, "MTYPE": mtype2, "MAT": "2", "CSTAGE": part2_stage,
             "AGE": 3, "AREA": 1, "ASY": 1, "ASZ": 1, "IXX": 1, "IYY": 1,
             "IZZ": 1, "WAREA": 1, "IW": 1, "STIFF_USER": s2},
        ],
    }}}


def stag() -> dict[str, Any]:
    return {"STAG": {
        "1": {"NAME": "CS1", "DURATION": 1.0},
        "2": {"NAME": "CS2", "DURATION": 1.0},
    }}


def base_model() -> ModelSpec3D:
    return ModelSpec3D(
        title="组合截面阶段守卫",
        nodes=[Node3D(id=1, x=0, y=0, z=0),
               Node3D(id=2, x=L1, y=0, z=0),
               Node3D(id=3, x=L1 + L2, y=0, z=0)],
        materials=[Material3D(id=1, E=E_STEEL)],
        reals=[RealConst3D(id=1, A=0.02, IY=0.001, IZ=0.002, J=0.003,
                           G=E_STEEL / 2.6)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=1, n1=2, n2=3)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
    )


def expected_states() -> tuple[float, float, float]:
    n = E_CONC / E_STEEL
    z1, z2 = 0.35, -0.05
    A = 0.02 + n * 0.33
    zbar = (0.02 * z1 + n * 0.33 * z2) / A
    IY = (0.001 + 0.02 * (z1 - zbar) ** 2
          + n * (0.002 + 0.33 * (z2 - zbar) ** 2))
    return A, IY, zbar


def rejected(name: str, payload: dict[str, Any], stage_payload: Any = None,
             material_E: dict[int, float] | None = None) -> None:
    try:
        convert_midas_composite_stage(
            payload, stage_payload or stag(),
            element_E=E_STEEL,
            material_E=({2: E_CONC} if material_E is None else material_E))
    except Exception as exc:  # noqa: BLE001 - 守卫只需确认显式拒绝
        check(name, True, type(exc).__name__)
        return
    check(name, False, "未拒绝")


def main() -> int:
    conv = convert_midas_composite_stage(
        cscs(), stag(), element_E=E_STEEL, material_E={2: E_CONC})
    check("解析出两个施工阶段", conv.stage_names == ["CS1", "CS2"])
    check("解析出两个部件", len(conv.sections[0].parts) == 2)
    check("阶段状态共两条", len(conv.states) == 2)
    s1, s2 = conv.states
    A2, IY2, zbar = expected_states()
    check("CS1 激活部件=[1]", s1.active_parts == [1])
    check("CS2 激活部件=[1,2]", s2.active_parts == [1, 2])
    check("CS1 A=钢梁面积", close(s1.A, 0.02))
    check("CS1 Iy=钢梁惯性矩", close(s1.IY, 0.001))
    check("CS1 形心 z=(CZP-CZM)/2", close(s1.z_bar, 0.35))
    check("CS2 E 加权面积", close(s2.A, A2), f"{s2.A:.9g} vs {A2:.9g}")
    check("CS2 平行轴换算 Iy", close(s2.IY, IY2), f"{s2.IY:.9g} vs {IY2:.9g}")
    check("CS2 换算形心", close(s2.z_bar, zbar), f"{s2.z_bar:.9g} vs {zbar:.9g}")
    check("G/E 不参与换算", s1.E_ref == E_STEEL)

    tabs = conv.tables()
    check("部件表行数", len(tabs["composite_part_table"]["rows"]) == 2)
    check("阶段表行数", len(tabs["composite_stage_table"]["rows"]) == 2)
    check("阶段表与 states 同源",
          close(float(tabs["composite_stage_table"]["rows"][1][5]), s2.A))

    base = base_model()
    base_dat = base.to_dat()
    model = build_composite_stage_model(
        base, conv, element_map={1: [1, 2]},
        loads_by_stage=[[], [NodalLoad3D(node=3, dof=3, value=P)]],
        title="CSCS guard")
    check("base 模型未被污染", base.to_dat() == base_dat)
    check("原单元被替换为阶段互斥单元", len(model.elements) == 4,
          str([e.id for e in model.elements]))
    check("阶段1 激活新单元", model.stages[0].activate == [3, 4])
    check("阶段2 钝化第一阶段单元", model.stages[1].deactivate == [3, 4])
    check("阶段2 激活第二阶段单元", model.stages[1].activate == [5, 6])
    dat = model.to_dat()
    check("DAT 写出阶段切换", "*STAGE" in dat and "ACTIVE=3,4" in dat
          and "ACTIVE=5,6" in dat)
    check("DAT 不发明阶段 MAT/SECT",
          all("MAT=" not in line and "SECT=" not in line
              for line in dat.splitlines() if line.startswith("*STAGE")))

    if fem_eigen_3d_available():
        OUT.mkdir(exist_ok=True)
        r = solve_3d(model, out_dir=str(OUT), dat_name="composite_stage.dat")
        expected = P * (L1 + L2) ** 3 / (3.0 * E_STEEL * IY2)
        dz = float(r["final_disp"][(3, 3)])
        check("阶段末位移=换算截面悬臂解析",
              close(dz, expected, rel=1e-6), f"{dz:.9g} vs {expected:.9g}")
    else:
        print("SKIP 阶段末位移真跑：example_3d_grillage.exe 未编译")

    # 负例：不是 TYPE=USER / 缺 E / 缺刚度 / 阶段引用错误 / 变截面都显式拒绝。
    rejected("拒绝 TYPE=GENERAL", cscs(typ="GENERAL"))
    rejected("拒绝 tapered", cscs(tapered=True))
    rejected("拒绝缺 STIFF_USER.AREA", cscs(drop_area=True))
    rejected("拒绝未定义部件阶段", cscs(part2_stage="CS9"))
    rejected("拒绝未知 MTYPE", cscs(mtype2="BOGUS"))
    rejected("拒绝缺材料 E", cscs(), material_E={})

    try:
        build_composite_stage_model(base, conv, element_map={})
    except ValueError:
        check("拒绝空 element_map", True)
    else:
        check("拒绝空 element_map", False)

    # §48 LIVE 证据：换机无 Midas 时 SKIP，不虚报。
    ev = ROOT / "out" / "midas_composite_stage_result.json"
    if ev.is_file():
        try:
            data = json.loads(ev.read_text(encoding="utf-8"))
            states = data.get("states", [])
            check("§48 LIVE 证据存在两阶段状态", len(states) == 2)
            check("§48 LIVE 证据 A 同源",
                  len(states) == 2 and close(float(states[1]["A"]), A2))
            check("§48 明示不宣称数值等价",
                  "not_claiming" in data and "FEM" in str(data["not_claiming"]))
        except Exception as exc:  # noqa: BLE001
            check("§48 LIVE 证据可解析", False, repr(exc))
    else:
        print("SKIP §48 LIVE 证据缺失：离线守卫仍覆盖转换逻辑与 FEM 真跑")

    check("边界说明显式登记",
          "separate-element" in SCOPE_NOTE and "不宣称 FEM≡Midas" in SCOPE_NOTE)

    passed = sum(1 for _, ok, _ in CHECKS if ok)
    for name, ok, detail in CHECKS:
        print(("PASS " if ok else "FAIL ") + name + (f" — {detail}" if detail else ""))
    print(f"verify_midas_composite_stage: {passed}/{len(CHECKS)}")
    return 0 if passed == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
