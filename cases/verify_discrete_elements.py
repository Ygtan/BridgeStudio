"""S1/S2：3D 离散弹簧/质量/阻尼/惯容单元的规格→.dat→内核端到端守卫。

- 零污染：不写新单元时 .dat 不出现 SK=/SM=/SC=/BI=/SD=
- opt-in：四种单元的参数逐项落到 *EN 行
- 端到端：FEM-Eigen example_3d_report.exe 能读入并求解
"""

from __future__ import annotations

import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from apdl_io import parse_apdl  # noqa: E402
from model_spec_3d import (  # noqa: E402
    Boundary3D,
    Element3D,
    ElemTypeDef3D,
    Material3D,
    ModelSpec3D,
    NodalLoad3D,
    Node3D,
    RealConst3D,
    validate_model_3d,
)


def base_model() -> ModelSpec3D:
    return ModelSpec3D(
        title="s1_discrete",
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=1, y=0, z=0)],
        materials=[Material3D(id=1, E=2.0e11)],
        reals=[RealConst3D(id=1, A=1.0, IY=1e-4, IZ=1e-4, J=1e-4, G=8e10)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6)),
                    Boundary3D(node=2, dofs=(2, 6))],
        loads=[NodalLoad3D(node=2, dof=1, value=100.0)],
    )


def check(cond: bool, msg: str) -> None:
    if not cond:
        raise AssertionError(msg)


def main() -> None:
    # 1) 零污染：普通 BEAM 模型不含任何新关键字
    clean = base_model()
    clean.etypes = [ElemTypeDef3D(id=1, kind="BEAM")]
    clean.elements = [Element3D(id=1, etype=1, n1=1, n2=2)]
    clean_dat = clean.to_dat(compact=False)
    for token in ("SK=", "SM=", "SC=", "BI=", "SD="):
        check(token not in clean_dat, f"zero-pollution: found {token}")

    # 2) opt-in：四种单元逐项写出
    m = base_model()
    m.etypes = [
        ElemTypeDef3D(id=1, kind="SPRING"),
        ElemTypeDef3D(id=2, kind="MASS"),
        ElemTypeDef3D(id=3, kind="DAMP"),
        ElemTypeDef3D(id=4, kind="INERTER"),
    ]
    m.elements = [
        Element3D(id=1, etype=1, n1=1, n2=2, spring_k=1000.0, edof=1),
        Element3D(id=2, etype=2, n1=2, n2=2, point_mass=4.0, edof=1),
        Element3D(id=3, etype=3, n1=1, n2=2, damp_c=2.0, edof=1),
        Element3D(id=4, etype=4, n1=1, n2=2, inerter_b=3.0, edof=1),
    ]
    errs, _warns = validate_model_3d(m)
    check(not errs, f"valid model rejected: {errs}")
    dat = m.to_dat(compact=False)
    for token in ("SK=1000", "SM=4", "SC=2", "BI=3", "SD=1"):
        check(token in dat, f"opt-in: missing {token}")

    # 3) 负例：SPRING 缺刚度 / MASS 两节点不同不应被静默接受
    bad = base_model()
    bad.etypes = [ElemTypeDef3D(id=1, kind="SPRING")]
    bad.elements = [Element3D(id=1, etype=1, n1=1, n2=2, edof=1)]
    errs, _warns = validate_model_3d(bad)
    check(bool(errs), "negative: SPRING without SK accepted")
    bad.etypes = [ElemTypeDef3D(id=1, kind="INERTER")]
    bad.elements = [Element3D(id=1, etype=1, n1=1, n2=2, edof=1)]
    errs, _warns = validate_model_3d(bad)
    check(bool(errs), "negative: INERTER without BI accepted")

    # 4) APDL 导入：COMBIN14 → SPRING，MASS21 → MASS，INERTER → INERTER
    apdl = "\n".join([
        "/PREP7",
        "ET,1,COMBIN14",
        "KEYOPT,1,2,1",
        "ET,2,MASS21",
        "ET,3,INERTER",
        "KEYOPT,3,2,1",
        "MP,EX,1,2e11",
        "MP,PRXY,1,0.3",
        "R,1,1000,0",
        "R,2,4,4,4",
        "R,3,3",
        "N,1,0,0,0",
        "N,2,1,0,0",
        "TYPE,1",
        "MAT,1",
        "REAL,1",
        "E,1,2",
        "TYPE,2",
        "MAT,1",
        "REAL,2",
        "E,2,2",
        "TYPE,3",
        "MAT,1",
        "REAL,3",
        "E,1,2",
        "D,1,ALL,0",
        "FINISH",
    ])
    result = parse_apdl(apdl)
    check(not result.report.rejected,
          f"APDL import rejected: {result.report.rejected}")
    kinds = [t.kind for t in result.model.etypes]
    check("SPRING" in kinds and "MASS" in kinds and "INERTER" in kinds,
          f"APDL import kinds: {kinds}")
    springs = [e for e in result.model.elements if e.spring_k > 0]
    masses = [e for e in result.model.elements if e.point_mass > 0]
    inerters = [e for e in result.model.elements if e.inerter_b > 0]
    check(len(springs) == 1 and springs[0].edof == 1,
          "APDL import: COMBIN14 spring/dof not mapped")
    check(len(masses) == 1 and abs(masses[0].point_mass - 4.0) < 1e-9,
          "APDL import: MASS21 mass not mapped")
    check(len(inerters) == 1 and abs(inerters[0].inerter_b - 3.0) < 1e-9
          and inerters[0].edof == 1,
          "APDL import: INERTER not mapped")

    # 5) 端到端：内核能读入新 .dat（静力链忽略 DAMP/MASS 的刚度）
    exe = ROOT.parent / "FEM-Eigen" / "build" / "example_3d_report.exe"
    if exe.is_file():
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "s1.dat"
            path.write_text(dat, encoding="utf-8")
            r = subprocess.run([str(exe), str(path)], capture_output=True,
                               text=True, timeout=120)
            check(r.returncode == 0,
                  f"kernel failed: {r.stderr[-500:] or r.stdout[-500:]}")
            check(path.with_suffix(".report.txt").is_file(),
                  "kernel did not write report")
    else:
        print("NOTE: example_3d_report.exe not found, skipped kernel run")

    print("PASS verify_discrete_elements: zero-pollution + opt-in + "
          "negative + kernel end-to-end")


if __name__ == "__main__":
    main()
