# -*- coding: utf-8 -*-
"""仲裁：梯形荷载的等效节点力公式对不对？用「细分网格 + 分段均布」作为独立参照。

单单元 + 一致节点荷载本来应当给出**精确**的端部位移（因为单位端荷载的位移场
是三次，正好落在 Hermite 形函数空间里，Betti 定理给出 δ=∫q·w_unit dx）。
若细分网格收敛到另一个值，说明单单元的梯形公式有错——而不是"网格不够细"。
"""

from __future__ import annotations

import sys
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from mct_load_transfer import beam_load_nodal_forces, merge_nodal_loads
from model_spec_3d import (Boundary3D, ElemLoad3D, Element3D, ElemTypeDef3D,
                           Material3D, ModelSpec3D, NodalLoad3D, Node3D,
                           RealConst3D, Stage3D)
from solver_3d import solve

E = 3.25e10
A_SEC, IY, IZ, J = 0.24, 0.0072, 0.0032, 1e-3
L, Q1, Q2 = 4.0, -1.0e4, -2.0e4
N = 16


def build(n: int, loads_of) -> ModelSpec3D:
    xs = [L * i / n for i in range(n + 1)]
    return ModelSpec3D(
        nodes=[Node3D(id=i + 1, x=xs[i], y=0.0, z=0.0) for i in range(n + 1)],
        materials=[Material3D(id=1, E=E, dens=0.0)],
        reals=[RealConst3D(id=1, A=A_SEC, IY=IY, IZ=IZ, J=J, G=E / 2.6)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=i + 1, etype=1, n1=i + 1, n2=i + 2)
                  for i in range(n)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
        elem_loads=loads_of(xs),
    )


def tip(model: ModelSpec3D, n: int, dof: int) -> float:
    loads, _w, losses = beam_load_nodal_forces(model)
    m = model.model_copy(deep=True)
    m.elem_loads = []
    m.gravity = (0.0, 0.0, 0.0)
    m.stages = [Stage3D(id=1, activate=[e.id for e in m.elements],
                        loads=merge_nodal_loads(loads))]
    res = solve(m, kind="grillage3d")
    if not res.ok:
        print("   solve 失败：", losses[:2])
        return float("nan")
    return res.disp.get((n + 1, dof), (float("nan"),))[0]


def lin(x: float) -> float:
    return Q1 + (Q2 - Q1) * x / L


def exact(dof: int) -> float:
    ei = E * (IY if dof == 3 else IZ)
    return (Q1 * L ** 4 / 8 + (Q2 - Q1) * L ** 4 / 30) / ei


print(__doc__)
print(f"闭式（精确）：GZ 向 δ={exact(3):.6e}   GY 向 δ={exact(2):.6e}   "
      f"(EIY={E*IY:.4g}, EIZ={E*IZ:.4g})\n")

for dof, tag in ((3, "GZ（局部 y 弯曲，用 IY）"), (2, "GY（局部 z 弯曲，用 IZ）")):
    print(f"== {tag} ==")
    d = "GZ" if dof == 3 else "GY"
    one = build(1, lambda xs: [ElemLoad3D(e_from=1, dir=d, q1=Q1, q2=Q2)])
    print(f"  单单元梯形      : {tip(one, 1, dof):+.6e}")
    for n in (2, 4, 8, 16, 32):
        def piece(xs, n=n, d=d):
            return [ElemLoad3D(e_from=i + 1, dir=d,
                               q1=lin((xs[i] + xs[i + 1]) / 2),
                               q2=lin((xs[i] + xs[i + 1]) / 2)) for i in range(n)]
        m = build(n, piece)
        print(f"  {n:2d} 段均布(中点) : {tip(m, n, dof):+.6e}")
    print()
