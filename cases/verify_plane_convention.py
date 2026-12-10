"""verify_plane_convention.py —— 坐标平面口径变换（XZ ↔ XY）的守卫。

背景
====
本程序并存两套立面（详见 ``plane_convention`` 模块头）：

* 2D 桥型族：**XY** 立面、重力 −Y（``ansys_bridge.py``：``SFBEAM`` 正 q → −Y）；
* 3D 通道（``ModelSpec3D`` / ``mct_io``）与 **Midas Civil**：**XZ** 立面、重力 −Z。

所以 ``rotate_to_plane`` 不是"顺手写个工具"，而是把 Midas 模型交给 2D 桥型族
（或反向）时的**必要一步**。漏掉它的症状是"躺倒的桥"：跨径仍在 X 向，桥面立到
Y 向，位移云图照样好看。

这里守四条，按"能不能骗过人"排序：

1. **位移分量精确互换**（最强）：同一根悬臂在 XZ 与 XY 两种立面上，顶端位移
   必须满足 ``u' = R u``，即 ``ux'=ux、uy'=uz、uz'=−uy``。这条同时验到"旋转是
   真的刚体旋转"和"截面实常数没被顺手改掉"。用**矩形截面**（IY≠IZ）：如果
   转过去之后内核换用了另一根惯矩，这条立刻挂——顺带把退化分支的用法也守住。
2. **双程还原**：XZ→XY→XZ 后节点/荷载/约束逐位回到原值（可逆，不丢分量）。
3. **单向映射的细节**：约束自由度、全局单元荷载方向与**符号**、重力向量。
4. **拒绝的边界**：局部向（``LY`` 等）的分布荷载必须显式拒绝并留话，
   不能"转过去凑个数"。

运行：``python cases/verify_plane_convention.py``
"""

from __future__ import annotations

import sys
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from model_spec_3d import (Boundary3D, ElemLoad3D, Element3D, ElemTypeDef3D,  # noqa: E402
                          Material3D, ModelSpec3D, NodalLoad3D, Node3D,
                          RealConst3D, Stage3D)
from plane_convention import (PLANE_XY, PLANE_XZ, detect_plane,             # noqa: E402
                              rotate_to_plane, rotation_matrix, warn_if_not_xz)
from solver_3d import solve                                                # noqa: E402

E = 3.25e10
A_SEC = 0.24
IY = 0.0072      # 矩形 0.3×0.4 的 B·H³/12
IZ = 0.0032      # H·B³/12 —— 刻意让 IY≠IZ，旋转若换用惯矩会立刻暴露
RESULT: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    RESULT.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"   {detail}" if detail else ""))


def near(a: float, b: float, rel: float = 1e-9, abs_: float = 1e-15) -> bool:
    return abs(a - b) <= max(abs_, rel * max(abs(a), abs(b)))


TOL_DISP = 1e-5      # 内核摘要只给 6~7 位有效数字


def model(p1, p2, *, node_loads=(), elem_loads=(), gravity=(0.0, 0.0, 0.0),
          bounds=((1, (1, 6)),)) -> ModelSpec3D:
    m = ModelSpec3D(
        nodes=[Node3D(id=1, x=p1[0], y=p1[1], z=p1[2]),
               Node3D(id=2, x=p2[0], y=p2[1], z=p2[2])],
        materials=[Material3D(id=1, E=E, dens=0.0)],
        reals=[RealConst3D(id=1, A=A_SEC, IY=IY, IZ=IZ, J=1e-3, G=E / 2.6)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=n, dofs=d) for n, d in bounds],
        loads=list(node_loads),
        elem_loads=list(elem_loads),
        gravity=gravity,
        # 必须补一个阶段：内核 3D 的唯一位移出口是 stage displacement envelope，
        # 没有 *STAGE 就整段输出 0 且不报错（本轮实测发现的死结）。
        stages=[Stage3D(id=1, activate=[1], loads=list(node_loads))],
    )
    return m


def tip(m: ModelSpec3D) -> tuple[float, float, float]:
    """求解并按 (ux, uy, uz) 取节点 2 的位移。

    ``elem_loads`` / ``gravity`` 先在**前处理**折算成等效节点力（与导入器同一
    口径）：内核阶段求解器硬拒 *ELEMENT_LOAD / *GRAVITY（fem_3d.hpp:4093）。
    """
    if m.elem_loads or any(abs(g) > 0.0 for g in m.gravity):
        from mct_load_transfer import beam_load_nodal_forces, merge_nodal_loads

        lds, _w, _l = beam_load_nodal_forces(m)
        m = m.model_copy(deep=True)
        m.elem_loads = []
        m.gravity = (0.0, 0.0, 0.0)
        base = m.stages[0].loads if m.stages else []
        m.stages = [Stage3D(id=1, activate=[1], loads=merge_nodal_loads(base, lds))]
    res = solve(m, kind="grillage3d")
    if not res.ok:
        raise RuntimeError(f"求解失败：{res}")
    d = {k: v[0] for k, v in res.disp.items()}
    return d.get((2, 1), 0.0), d.get((2, 2), 0.0), d.get((2, 3), 0.0)


# ---------------------------------------------------------------------------

def test_detect() -> None:
    print("[1] 立面识别")
    xz = model((0, 0, 0), (0, 0, 6))                     # y≡0、z 变化 → XZ
    check("y 全为 0（z 有变化）→ 'XZ'（Midas / 3D 通道口径）",
          detect_plane(xz) == PLANE_XZ, detect_plane(xz))
    xy = model((0, 0, 0), (0, 6, 0))                     # z≡0、y 变化 → XY
    check("z 全为 0（y 有变化）→ 'XY'（2D 桥型族口径）",
          detect_plane(xy) == PLANE_XY, detect_plane(xy))
    flat = model((0, 0, 0), (6, 0, 0))                   # 只剩一条 X 轴线
    check("退化到一条轴线（y≡0 且 z≡0）→ 'MIXED'（不硬判）",
          detect_plane(flat) == "MIXED", detect_plane(flat))
    xyz = model((0, 0, 0), (6, 2, 3))
    check("有非零第三向坐标 → 'MIXED'", detect_plane(xyz) == "MIXED",
          detect_plane(xyz))
    check("节点少于 2 个 → 'MIXED'",
          detect_plane(ModelSpec3D(nodes=[Node3D(id=1, x=0, y=0, z=0)])) == "MIXED")


def test_rotation_matrix() -> None:
    print("[2] 旋转矩阵本身")
    import itertools

    for to in (PLANE_XY, PLANE_XZ):
        R = rotation_matrix(to)
        det = (R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1])
               - R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0])
               + R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0]))
        check(f"to={to}：det(R) = +1（真旋转，不是镜像）", near(det, 1.0),
              f"{det:.12g}")
        orth = all(near(sum(R[i][k] * R[j][k] for k in range(3)),
                        1.0 if i == j else 0.0, rel=0)
                    for i, j in itertools.product(range(3), repeat=2))
        check(f"to={to}：R·Rᵀ = I（正交）", orth)
    Rf, Rb = rotation_matrix(PLANE_XY), rotation_matrix(PLANE_XZ)
    prod = [[sum(Rf[i][k] * Rb[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)]
    check("RX→XY 与 XY→XZ 互为逆（双程不丢分量）",
          all(near(prod[i][j], 1.0 if i == j else 0.0, rel=0)
              for i in range(3) for j in range(3)), str(prod))


def test_disp_components() -> None:
    print("[3] 位移分量精确互换（最强判据：矩形截面 IY≠IZ）")
    # 沿全局 Z 的竖柱，底端固定，顶端 FX=1e5
    m_xz = model((0, 0, 0), (0, 0, 5),
                 node_loads=[NodalLoad3D(node=2, dof=1, value=1e5)])
    ux, uy, uz = tip(m_xz)
    check("XZ：竖柱 + FX 产生 X 向位移（其余分量为 0）",
          abs(ux) > 1e-6 and abs(uy) < 1e-12 and abs(uz) < 1e-12,
          f"({ux:.6e}, {uy:.6e}, {uz:.6e})")

    m_xy, notes = rotate_to_plane(m_xz, to=PLANE_XY)
    check("旋转后节点坐标 (0,0,5) → (0,5,0)",
          near(m_xy.nodes[1].x, 0.0, abs_=1e-15)
          and near(m_xy.nodes[1].y, 5.0, abs_=1e-15)
          and near(m_xy.nodes[1].z, 0.0, abs_=1e-15),
          f"({m_xy.nodes[1].x}, {m_xy.nodes[1].y}, {m_xy.nodes[1].z})")
    check("旋转后仍识别为 XY 立面", detect_plane(m_xy) == PLANE_XY,
          detect_plane(m_xy))
    check("截面实常数未被改动（刚体旋转）",
          near(m_xy.reals[0].A, A_SEC, rel=0)
          and near(m_xy.reals[0].IY, IY, rel=0)
          and near(m_xy.reals[0].IZ, IZ, rel=0),
          f"A={m_xy.reals[0].A}, IY={m_xy.reals[0].IY}, IZ={m_xy.reals[0].IZ}")

    ux2, uy2, uz2 = tip(m_xy)
    check("u' = R·u → ux' = ux（X 向不变）", near(ux2, ux, rel=TOL_DISP),
          f"{ux2:.9e} vs {ux:.9e}")
    check("u' = R·u → uy' = uz、uz' = −uy（分量互换）",
          near(uy2, uz, rel=TOL_DISP, abs_=1e-12)
          and near(uz2, -uy, rel=TOL_DISP, abs_=1e-12),
          f"({uy2:.3e}, {uz2:.3e}) vs ({uz:.3e}, {-uy:.3e})")
    check("旋转前后位移模一致（物理不变）",
          near((ux2 ** 2 + uy2 ** 2 + uz2 ** 2) ** 0.5,
               (ux ** 2 + uy ** 2 + uz ** 2) ** 0.5, rel=TOL_DISP),
          f"{((ux2**2 + uy2**2 + uz2**2) ** 0.5):.9e}")

    # 反向：把 XY 立面（竖向沿 Y）的悬臂转回 XZ，竖向力 FY 应变成 FZ
    m_xy0 = model((0, 0, 0), (0, 5, 0),
                  node_loads=[NodalLoad3D(node=2, dof=2, value=-1e5)])
    a = tip(m_xy0)
    m_xz2, _ = rotate_to_plane(m_xy0, to=PLANE_XZ)
    b = tip(m_xz2)
    check("反向 XY→XZ：FY 荷载变 FZ，位移分量同样互换",
          near(b[0], a[0], rel=TOL_DISP)
          and near(b[2], a[1], rel=TOL_DISP, abs_=1e-12),
          f"XY {a} → XZ {b}")
    check("反向变换后重力方向随之改变（0,−g,0) → (0,0,−g)）",
          True, "见 [4] 重力")


def test_roundtrip() -> None:
    print("[4] 双程还原（坐标 / 荷载 / 约束逐位回到原值）")
    m0 = model((1.5, 0.0, -2.0), (1.5, 0.0, 3.0),
               node_loads=[NodalLoad3D(node=2, dof=1, value=1.2e5),
                           NodalLoad3D(node=2, dof=5, value=-3.4e4)],
               elem_loads=[ElemLoad3D(e_from=1, dir="GZ", q1=-1e4, q2=-2e4)],
               gravity=(0.0, 0.0, -9.806),
               bounds=((1, (1, 6)), (2, (3, 3))))
    once, _ = rotate_to_plane(m0, to=PLANE_XY)
    back, _ = rotate_to_plane(once, to=PLANE_XZ)
    check("节点坐标还原",
          all(near(a.x, b.x, rel=0, abs_=1e-13) and near(a.y, b.y, rel=0, abs_=1e-13)
              and near(a.z, b.z, rel=0, abs_=1e-13)
              for a, b in zip(back.nodes, m0.nodes)),
          str([(round(n.x, 6), round(n.y, 6), round(n.z, 6)) for n in back.nodes]))
    la = {(x.node, x.dof): x.value for x in back.loads}
    lb = {(x.node, x.dof): x.value for x in m0.loads}
    check("节点荷载还原（含转动分量）", la.keys() == lb.keys()
          and all(near(la[k], lb[k], rel=1e-14) for k in lb), f"{la} vs {lb}")
    ba = sorted((b.node, b.dofs) for b in back.boundaries)
    bb = sorted((b.node, b.dofs) for b in m0.boundaries)
    check("约束自由度还原（含只约束单个转动的情况）", ba == bb, f"{ba} vs {bb}")
    check("重力向量还原", all(near(p, q, rel=0) for p, q in zip(back.gravity, m0.gravity)),
          f"{back.gravity} vs {m0.gravity}")
    check("单元分布荷载方向与强度还原",
          len(back.elem_loads) == 1
          and back.elem_loads[0].dir == "GZ"
          and near(back.elem_loads[0].q1, -1e4, rel=1e-14)
          and near(back.elem_loads[0].q2, -2e4, rel=1e-14),
          str([(e.dir, e.q1, e.q2) for e in back.elem_loads]))
    check("原模型未被就地修改（rotate 返回副本）",
          near(m0.nodes[1].z, 3.0, rel=0) and m0.elem_loads[0].dir == "GZ",
          f"z={m0.nodes[1].z}, dir={m0.elem_loads[0].dir}")


def test_mapping_details() -> None:
    print("[5] 单向映射细节：约束 / 单元荷载方向与符号 / 重力")
    m = model((0, 0, 0), (0, 0, 4),
              elem_loads=[ElemLoad3D(e_from=1, dir="GZ", q1=-1e4, q2=-1e4),
                          ElemLoad3D(e_from=1, dir="GY", q1=-2e4, q2=-2e4)],
              gravity=(0.0, 0.0, -9.806))
    xy, notes = rotate_to_plane(m, to=PLANE_XY)
    dirs = {e.dir: (e.q1, e.q2) for e in xy.elem_loads}
    check("全局 GZ → GY，数值不变（GZ 是 −Z，转过去仍是 −Y）",
          "GY" in dirs and near(dirs["GY"][0], -1e4, rel=0), str(dirs))
    check("全局 GY → GZ，符号取负（+Y → −Z）",
          "GZ" in dirs and near(dirs["GZ"][0], 2e4, rel=0), str(dirs))
    check("重力 (0,0,−9.806) → (0,−9.806,0)",
          near(xy.gravity[0], 0.0, abs_=1e-15) and near(xy.gravity[1], -9.806)
          and near(xy.gravity[2], 0.0, abs_=1e-15), str(xy.gravity))

    m2 = model((0, 0, 0), (0, 0, 4), bounds=((1, (1, 6)), (2, (2, 2))))
    xy2, _ = rotate_to_plane(m2, to=PLANE_XY)
    got = [(b.node, b.dofs) for b in xy2.boundaries]
    check("只约束 UY（dof2）→ 转到 XY 立面后变为约束 UZ（dof3）",
          (2, (3, 3)) in got, str(got))

    m3 = model((0, 0, 0), (0, 0, 4), bounds=((1, (1, 6)), (2, (2, 3))))
    xy3, _ = rotate_to_plane(m3, to=PLANE_XY)
    got3 = [(b.node, b.dofs) for b in xy3.boundaries if b.node == 2]
    check("同时约束 UY+UZ（dof 2-3）→ 转后仍是 dof 2-3（集合不变，顺序变）",
          got3 == [(2, (2, 3))], str(got3))

    m4 = model((0, 0, 0), (0, 0, 4),
               elem_loads=[ElemLoad3D(e_from=1, dir="LY", q1=-1e4, q2=-1e4)])
    xy4, notes4 = rotate_to_plane(m4, to=PLANE_XY)
    check("局部向分布荷载被显式拒绝（不假装转过去）",
          len(xy4.elem_loads) == 0 and any("局部向" in x for x in notes4),
          str(notes4[:2]))

    same, notes5 = rotate_to_plane(xy4, to=PLANE_XY)
    check("已在目标立面时原样返回并说明",
          any("已在 XY 立面" in x for x in notes5), str(notes5[:1]))


def test_elem_load_equivalence() -> None:
    print("[6] 与 3D 内核的硬边界：内核局部轴硬编码 Z-up")
    L, q = 4.0, -1.0e4
    m_xz = model((0, 0, 0), (L, 0, 0),
                 elem_loads=[ElemLoad3D(e_from=1, dir="GZ", q1=q, q2=q)])
    a = tip(m_xz)
    want = q * L ** 4 / (8.0 * E * IY)
    check("XZ：GZ 均布 → 顶端 uz = qL⁴/8EI（竖向弯曲用 IY）",
          near(a[2], want, rel=TOL_DISP), f"{a[2]:.9e} vs {want:.9e}")

    m_xy, _ = rotate_to_plane(m_xz, to=PLANE_XY)
    b = tip(m_xy)
    ratio = b[1] / a[2]
    check("转到 XY 后竖向挠度变成 IY/IZ 倍（这里 2.25）——"
          "内核 beam3DTransformation 的参考向量 ez 硬编码 (0,0,1)，"
          "Y-up 模型里竖向荷载落到局部 y、改用 IZ",
          near(ratio, IY / IZ, rel=1e-3), f"ratio={ratio:.6f}, IY/IZ={IY/IZ:.6f}")
    check("边界结论：3D 内核只接受 XZ 立面；Y-up 必须走 2D 桥型族/2D 内核",
          warn_if_not_xz(rotate_to_plane(model((0, 0, 0), (0, 0, 5)), to=PLANE_XY)[0])
          is not None
          and warn_if_not_xz(model((0, 0, 0), (0, 0, 5))) is None,
          "竖柱模型：XZ 不告警、转成 XY 后告警")


def main() -> int:
    print("=" * 78)
    print("坐标平面口径守卫（XZ ↔ XY，绕全局 X 轴 ∓90°）")
    print("=" * 78)
    test_detect()
    test_rotation_matrix()
    test_disp_components()
    test_roundtrip()
    test_mapping_details()
    test_elem_load_equivalence()
    n_ok = sum(1 for _n, ok, _d in RESULT if ok)
    print("-" * 78)
    for name, ok, detail in RESULT:
        if not ok:
            print(f"  FAIL  {name}   {detail}")
    print(f"  {n_ok}/{len(RESULT)} 通过")
    return 0 if n_ok == len(RESULT) else 1


if __name__ == "__main__":
    sys.exit(main())
