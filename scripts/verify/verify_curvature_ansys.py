"""verify_curvature_ansys.py — B5 无应力曲率 ANSYS 对拍口径守卫（纯离线）。

锁四件事：
1. **等效力矩同式**：K0Z -> MZ(i)=−EIz·κ0z / MZ(j)=+EIz·κ0z，节点累加；
2. **ANSYS 标签正确**：用 MZ/MY/MX，不用 ROTZ（后者被 ANSYS F 忽略）；
3. **零污染**：默认 Element3D(k0y=k0z=0) 的 .dat 不含 K0Y=/K0Z=；
4. **归档证据**：CB3D24 compare_report.txt 12 逐值 PASS + 解析锚点 +
   0 error/0 warning + B5 仍 P 声明。
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(HERE))

from console_utf8 import setup_console  # noqa: E402
setup_console()

from model_spec_3d import (  # noqa: E402
    ModelSpec3D, Node3D, ElemTypeDef3D, Material3D, RealConst3D,
    Element3D, Boundary3D,
)
from ansys_bridge_curvature import (  # noqa: E402
    curvature_equivalent_loads, spec_curvature_to_apdl,
)

R: list[tuple[bool, str]] = []


def check(label: str, ok: bool) -> None:
    R.append((bool(ok), label))


def _model(k0z: float = 0.001) -> ModelSpec3D:
    return ModelSpec3D(
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=10, y=0, z=0)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        materials=[Material3D(id=1, E=3.45e10)],
        reals=[RealConst3D(id=1, A=1.0, IY=1.0, IZ=1.0, J=1.0, G=1e10)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2, k0z=k0z)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
    )


def main() -> int:
    m = _model()
    eq = curvature_equivalent_loads(m)
    check("等效力矩落在节点 1/2", set(eq) == {1, 2})
    check("MZ(i) = -EIz·κ0z", abs(eq[1][6] + 3.45e7) < 1e-3)
    check("MZ(j) = +EIz·κ0z", abs(eq[2][6] - 3.45e7) < 1e-3)
    check("K0Z 不写进 MY", 5 not in eq[1] and 5 not in eq[2])

    apdl, info = spec_curvature_to_apdl(m, jobname="uc")
    check("APDL 写 F,1,MZ 与 F,2,MZ",
          "F,1,MZ," in apdl and "F,2,MZ," in apdl)
    check("APDL 不写 ROTZ 载荷（会被引擎忽略）", "F,1,ROTZ" not in apdl)
    check("n_eq=2", info["n_eq"] == 2)
    check("BEAM4 单元保留", "ET,1,BEAM4" in apdl)
    check("APDL 纯 ASCII", all(ord(c) < 128 for c in apdl))

    m0 = _model(0.0)
    check("κ0=0 无等效力矩", curvature_equivalent_loads(m0) == {})
    check("κ0=0 的 .dat 无 K0Z=", "K0Z" not in m0.to_dat(compact=False))
    check("κ0≠0 的 .dat 含 K0Z=", "K0Z=0.001" in m.to_dat(compact=False))

    p = HERE / "cases" / "CB3D24_unstressed_curvature" / "compare_report.txt"
    if p.exists():
        t = p.read_text(encoding="utf-8")
        check("CB3D24 判定 PASS", "总判定: PASS" in t)
        check("14 项逐值/锚点全 PASS", t.count("PASS") >= 14 and "FAIL" not in t)
        check("0 error / 0 warning", "errors=0 warnings=0" in t)
        check("曲率明细状态 ok", "已读出无应力曲率明细" in t)
        check("声明 B5 仍 P", "B5 仍 P" in t)
    else:
        check("CB3D24 归档存在", False)

    ok = sum(1 for a, _ in R if a)
    for passed, name in R:
        if not passed:
            print("  FAIL  " + name)
    print("\n" + "=" * 62)
    print(f"  {ok}/{len(R)} 通过")
    return 0 if ok == len(R) else 1


if __name__ == "__main__":
    raise SystemExit(main())
