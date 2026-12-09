"""verify_mct_load_transfer.py —— 分布荷载折算层的闭式解守卫。

为什么单独立一个守卫
--------------------
``mct_io`` 导入 Midas 文件时，``*BEAMLOAD`` / ``*SELFWEIGHT`` 必须先在**前处理**
折算成等效节点力（内核的双重死结见 ``mct_load_transfer`` 模块说明）。这一步一旦
写错，症状是"能算、数不对"，而且错得很有迷惑性：

* 少掉**固端弯矩**（只把 ``qL/2`` 摊到两端）→ 跨中挠度偏小、支座反力偏大；
* 把 12 个分量按 ``k % 3 + 1`` 映射 → 端弯矩灌进平动自由度，竖向合力凭空多出
  ``qL²/12``（这个 bug 真发生过，是"合力比理论多 2%"时才发现）；
* 局部轴自己另立一套 → 弯矩落错平面，位移差得不多但内力方向全错。

所以这里用**三条互不依赖**的判据一起守：

1. **静力平衡**（合力、对固定端的合力矩）：不依赖任何位移，最能抓映射错位；
2. **闭式挠度**：把折算结果喂给真求解器，比闭式解（推导见下）；这条同时验到
   刚度装配，也能抓"弯矩落错平面"（用错 IY/IZ 会差 2.25 倍）；
3. **局部轴同源**：逐位对照内核 ``beam3DTransformation`` 的四个分支。

局部轴约定（与内核同源，不是"更自然"的那一套）
---------------------------------------------
``ex=(p2−p1)/L``；``ez=(0,0,1)``，若 ``|ex·ez|>0.999`` 改取 ``(0,1,0)``；
``ey=ez×ex``；``ez=ex×ey``。沿 X 的梁得 ``ey=+Y, ez=+Z``；沿 Y 得 ``ey=−X``；
沿 Z 得 ``ey=+X, ez=+Y``。

闭式解（**臂长从固定端算起**，这一点写错过一次）
-----------------------------------------------
固定端在 ξ=0、自由端 ξ=L。距固定端 a 处的集中力 P 使自由端位移
``Pa²(3L−a)/(6EI)``，于是分布荷载：

    δ_tip = ∫₀ᴸ q(ξ)·ξ²(3L−ξ)/(6EI) dξ

一次性积出来 ``∫₀ᴸ ξ²(3L−ξ)dξ = 3L⁴/4``、``∫₀ᴸ (ξ³/L)(3L−ξ)dξ = 11L⁴/20``，
对 ``q(ξ)=q₁+(q₂−q₁)ξ/L`` 得

    δ_tip = q₁L⁴/(8EI) + 11(q₂−q₁)L⁴/(120EI)

> 踩过的坑：把臂长写成 ``(L−ξ)²(2L+ξ)``（等价于从自由端算臂长）时，均布荷载
> 恰好仍得 ``qL⁴/8EI``——因为两个积分式对常数 q 同值——所以**均布能过、梯形
> 差 37%**。当时以为是折算层写错了，最后用"16 段分段均布网格"仲裁才定案：
> 细分收敛值与单单元梯形完全一致（−2.370370e-03），错的是闭式解。

内核力矩符号
------------
内核 ``fl[4]``（θy1）与 z 向弯矩块**反号**，因此节点力系"对固定端的合力矩"
按 ``ΣM − F₂·L`` 算出来是物理弯矩的**相反数**。这条不是笔误：判据写成
``near(mz, −want_m)``，并在这里写清，否则下一个人会以为符号错了。

数值容差
--------
内核摘要按 6~7 位有效数字输出（``res.disp`` 的原始值就这样），所以位移比较
取 ``rel=1e-5``——比这更紧的容差测的是输出位数，不是物理。

运行：``python cases/verify_mct_load_transfer.py``
"""

from __future__ import annotations

import math
import sys
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from mct_load_transfer import (beam_load_nodal_forces, merge_nodal_loads,   # noqa: E402
                               _local_axes)
from model_spec_3d import (Boundary3D, ElemLoad3D, Element3D,                # noqa: E402
                           ElemTypeDef3D, Material3D, ModelSpec3D, Node3D,
                           RealConst3D, Stage3D)
from solver_3d import solve                                                  # noqa: E402

E = 3.25e10
A_SEC = 0.24
IY = 0.0072          # = B·H³/12，抗局部 z 向位移（竖向弯曲）
IZ = 0.0032          # = H·B³/12，抗局部 y 向位移
RESULT: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    RESULT.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"   {detail}" if detail else ""))


def near(a: float, b: float, rel: float = 1e-9, abs_: float = 1e-15) -> bool:
    return abs(a - b) <= max(abs_, rel * max(abs(a), abs(b)))


#: 位移容差。内核摘要只给 6~7 位有效数字，再紧就是在测输出位数了。
TOL_DISP = 1e-5


def cantilever(p1, p2, elem_loads, gravity=(0.0, 0.0, 0.0),
               dens: float = 0.0) -> ModelSpec3D:
    return ModelSpec3D(
        nodes=[Node3D(id=1, x=p1[0], y=p1[1], z=p1[2]),
               Node3D(id=2, x=p2[0], y=p2[1], z=p2[2])],
        materials=[Material3D(id=1, E=E, dens=dens)],
        reals=[RealConst3D(id=1, A=A_SEC, IY=IY, IZ=IZ, J=1e-3, G=E / 2.6)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
        elem_loads=elem_loads,
        gravity=gravity,
    )


def summed(loads, node: int, dof: int) -> float:
    return sum(x.value for x in loads if x.node == node and x.dof == dof)


def fem_tip(model: ModelSpec3D) -> tuple[float, float, float]:
    """折算 → 单阶段 → 求解，返回自由端 (DX, DY, DZ)。"""
    loads, _w, _l = beam_load_nodal_forces(model)
    m = model.model_copy(deep=True)
    m.elem_loads = []
    m.gravity = (0.0, 0.0, 0.0)
    m.stages = [Stage3D(id=1, activate=[1], loads=merge_nodal_loads(loads))]
    res = solve(m, kind="grillage3d")
    if not res.ok:
        return (float("nan"),) * 3
    return tuple(res.disp.get((2, d), (float("nan"),))[0] for d in (1, 2, 3))


# ---------------------------------------------------------------- 1 局部轴同源
def test_local_axes() -> None:
    print("[1] 局部轴逐位复现 beam3DTransformation")
    cases = [
        ("沿 +X", (0, 0, 0), (4, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)),
        ("沿 +Y", (0, 0, 0), (0, 4, 0), (0, 1, 0), (-1, 0, 0), (0, 0, 1)),
        ("沿 +Z", (0, 0, 0), (0, 0, 4), (0, 0, 1), (1, 0, 0), (0, 1, 0)),
    ]
    for tag, p1, p2, ex, ey, ez in cases:
        got = _local_axes(p1, p2)
        ok = all(near(g, w, 1e-12) for g, w in zip(got[0], ex)) \
            and all(near(g, w, 1e-12) for g, w in zip(got[1], ey)) \
            and all(near(g, w, 1e-12) for g, w in zip(got[2], ez))
        check(f"局部轴 {tag} → ey={_fmt(ey)} ez={_fmt(ez)}", ok,
              "" if ok else f"实得 ey={_fmt(got[1])} ez={_fmt(got[2])}")


def _fmt(v) -> str:
    return "(" + ",".join(f"{x:g}" for x in v) + ")"


# ---------------------------------------------------------------- 2 静力平衡
def test_equilibrium() -> None:
    print("[2] 静力平衡（均布 / 梯形 / 轴向）—— 不依赖位移，最抓映射错位")
    L, q = 4.0, -1.0e4
    for tag, q1, q2 in (("均布 q1=q2=−1e4", q, q), ("梯形 q1=−1e4,q2=−2e4", q, 2 * q)):
        m = cantilever((0, 0, 0), (L, 0, 0),
                       [ElemLoad3D(e_from=1, dir="GZ", q1=q1, q2=q2)])
        loads, _w, losses = beam_load_nodal_forces(m)
        fy = summed(loads, 1, 3) + summed(loads, 2, 3)
        want = (q1 + q2) / 2.0 * L
        check(f"{tag}：竖向合力 = L(q₁+q₂)/2", near(fy, want, 1e-12) and not losses,
              f"实得 {fy:.10g}，应为 {want:.10g}")
        # 对固定端（node1）的合力矩：内核 θy 与物理弯矩**反号**，所以判据取负号。
        mz = summed(loads, 1, 5) + summed(loads, 2, 5) - summed(loads, 2, 3) * L
        # 荷载对 node1 的矩：∫q(ξ)ξdξ = L²(q₁+2q₂)/6
        want_m = L * L * (q1 + 2.0 * q2) / 6.0
        check(f"{tag}：对固定端的合力矩 = L²(q₁+2q₂)/6（内核 θy 与物理弯矩反号）",
              near(mz, -want_m, 1e-12), f"实得 {mz:.10g}，应为 {-want_m:.10g}")
        # 固端弯矩必须存在（少掉它合力仍对，这就是那个 bug 的伪装）
        check(f"{tag}：含固端弯矩 qL²/12 量级",
              abs(summed(loads, 1, 5)) > 0.05 * abs(q1) * L * L,
              f"θz@1 = {summed(loads, 1, 5):.6g}")

    # 轴向梯形：L/6(2q₁+q₂) 与 L/6(q₁+2q₂)
    m = cantilever((0, 0, 0), (L, 0, 0),
                   [ElemLoad3D(e_from=1, dir="LX", q1=-2e4, q2=-6e4)])
    loads, _w, _l = beam_load_nodal_forces(m)
    fx = summed(loads, 1, 1) + summed(loads, 2, 1)
    check("轴向梯形：合力 = L(q₁+q₂)/2", near(fx, L * (-2e4 - 6e4) / 2, 1e-12),
          f"实得 {fx:.10g}")
    check("轴向梯形：i 端 = L/6(2q₁+q₂)",
          near(summed(loads, 1, 1), L / 6 * (2 * -2e4 + -6e4), 1e-12),
          f"实得 {summed(loads, 1, 1):.10g}")
    check("轴向梯形：j 端 = L/6(q₁+2q₂)",
          near(summed(loads, 2, 1), L / 6 * (-2e4 + 2 * -6e4), 1e-12),
          f"实得 {summed(loads, 2, 1):.10g}")
    check("轴向荷载不产生弯矩（θy/θz 全 0）",
          all(abs(summed(loads, n, d)) < 1e-9 for n in (1, 2) for d in (4, 5, 6)))


# ---------------------------------------------------------------- 3 闭式挠度
def test_deflection() -> None:
    print("[3] 闭式挠度（折算结果喂给真求解器）")
    L, q = 4.0, -1.0e4
    want = q * L ** 4 / (8.0 * E * IY)
    m = cantilever((0, 0, 0), (L, 0, 0),
                   [ElemLoad3D(e_from=1, dir="GZ", q1=q, q2=q)])
    dz = fem_tip(m)[2]
    check("悬臂均布：δ = qL⁴/8EI（EI=E·IY，沿 X 梁的竖向弯曲）",
          near(dz, want, TOL_DISP), f"FEM {dz:.9e}，闭式 {want:.9e}")

    q2 = 2 * q
    want2 = (q * L ** 4 / 8.0 + 11.0 * (q2 - q) * L ** 4 / 120.0) / (E * IY)
    m2 = cantilever((0, 0, 0), (L, 0, 0),
                    [ElemLoad3D(e_from=1, dir="GZ", q1=q, q2=q2)])
    dz2 = fem_tip(m2)[2]
    check("悬臂梯形：δ = q₁L⁴/8EI + 11(q₂−q₁)L⁴/120EI",
          near(dz2, want2, TOL_DISP), f"FEM {dz2:.9e}，闭式 {want2:.9e}")

    # 轴向：δ = ∫N/EA，均布 → qL²/(2EA)
    m3 = cantilever((0, 0, 0), (L, 0, 0),
                    [ElemLoad3D(e_from=1, dir="LX", q1=-1e4, q2=-1e4)])
    dx3 = fem_tip(m3)[0]
    check("悬臂轴向均布：δ = qL²/2EA",
          near(dx3, -1e4 * L ** 2 / (2 * E * A_SEC), TOL_DISP), f"FEM {dx3:.9e}")

    # 侧向（沿全局 Y）用 IZ：验证另一根惯矩也走对了
    m4 = cantilever((0, 0, 0), (L, 0, 0),
                    [ElemLoad3D(e_from=1, dir="GY", q1=-1e4, q2=-1e4)])
    want4 = -1e4 * L ** 4 / (8.0 * E * IZ)
    dy4 = fem_tip(m4)[1]
    check("悬臂侧向均布：δ = qL⁴/8EI（EI=E·IZ）", near(dy4, want4, TOL_DISP),
          f"FEM {dy4:.9e}，闭式 {want4:.9e}")


# ---------------------------------------------------------------- 4 自重
def test_selfweight() -> None:
    print("[4] 自重折算（ρ·A·g，不是「半重摊两端」）")
    L, dens = 4.0, 2500.0
    g = (0.0, 0.0, -9.806)
    m = cantilever((0, 0, 0), (L, 0, 0), [], gravity=g, dens=dens)
    loads, warns, _l = beam_load_nodal_forces(m)
    total = summed(loads, 1, 3) + summed(loads, 2, 3)
    want = -dens * A_SEC * L * 9.806
    check("自重：竖向合力 = ρ·A·L·g", near(total, want, 1e-12),
          f"实得 {total:.10g}，应为 {want:.10g}")
    check("自重：告警说明含固端弯矩", any("固端弯矩" in w for w in warns))
    want_dz = (-dens * A_SEC * 9.806) * L ** 4 / (8.0 * E * IY)
    dz = fem_tip(m)[2]
    check("自重：悬臂端挠度 = qL⁴/8EI", near(dz, want_dz, TOL_DISP),
          f"FEM {dz:.9e}，闭式 {want_dz:.9e}")


# ---------------------------------------------------------------- 5 合并与边界
def test_merge_and_bounds() -> None:
    print("[5] 合并语义与显式拒绝")
    from model_spec_3d import NodalLoad3D
    a = [NodalLoad3D(node=1, dof=3, value=-1.0), NodalLoad3D(node=1, dof=5, value=2.0)]
    b = [NodalLoad3D(node=1, dof=3, value=-4.0), NodalLoad3D(node=2, dof=1, value=7.0)]
    mg = merge_nodal_loads(a, b)
    check("merge：同 (node,dof) 累加、顺序按首次出现",
          [(x.node, x.dof, x.value) for x in mg]
          == [(1, 3, -5.0), (1, 5, 2.0), (2, 1, 7.0)],
          str([(x.node, x.dof, x.value) for x in mg]))

    m = cantilever((0, 0, 0), (4, 0, 0),
                   [ElemLoad3D(e_from=99, dir="GZ", q1=-1e4, q2=-1e4)])
    _lds, _w, losses = beam_load_nodal_forces(m)
    check("引用不存在的单元 → 进 losses，不静默", any("99" in x for x in losses),
          str(losses[:1]))

    m2 = cantilever((0, 0, 0), (4, 0, 0),
                    [ElemLoad3D(e_from=1, dir="ZZ", q1=-1e4, q2=-1e4)])
    _lds2, _w2, losses2 = beam_load_nodal_forces(m2)
    check("无法解析的方向 → 进 losses，不静默", any("ZZ" in x for x in losses2),
          str(losses2[:1]))


def main() -> int:
    print("=" * 78)
    print("分布荷载折算层守卫（闭式解 + 静力平衡 + 局部轴同源）")
    print("=" * 78)
    test_local_axes()
    test_equilibrium()
    test_deflection()
    test_selfweight()
    test_merge_and_bounds()
    n_ok = sum(1 for _n, ok, _d in RESULT if ok)
    print("-" * 78)
    for name, ok, detail in RESULT:
        if not ok:
            print(f"  FAIL  {name}   {detail}")
    print(f"  {n_ok}/{len(RESULT)} 通过")
    return 0 if n_ok == len(RESULT) else 1


if __name__ == "__main__":
    sys.exit(main())
