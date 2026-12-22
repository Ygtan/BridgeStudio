"""mct_load_transfer.py —— 把「单元分布荷载」折算成阶段节点力（纯前处理）。

为什么需要这一层
----------------
Midas 把梁上均布荷载（``*BEAMLOAD``）和自重（``*SELFWEIGHT``）当**单元对象**，
任何分析里都生效。FEM-Eigen 3D 内核（``fem_3d.hpp``）的通道边界是：

* 非阶段静力装配由 ``elementEquivalentLoad3D()`` 消费顶层 ``*ELEMENT_LOAD`` +
  ``*GRAVITY`` + ``*SELF_WEIGHT`` 的一致节点荷载。第 96 批起
  ``example_3d_grillage`` 在无 ``*STAGE`` 时自动回退调用 ``solveModel3D()``
  并写成单阶段摘要，因此这条非阶段主链已经能直接输出成桥位移、杆端力与包络。
* 含 ``*STAGE`` 的阶段求解器仍在 ``readModel3D`` 显式拒绝顶层
  ``*ELEMENT_LOAD`` / ``*GRAVITY`` / ``*SELF_WEIGHT``，只认逐阶段
  ``*STAGE_ELEMENT_LOAD`` / ``*STAGE_GRAVITY`` / ``*STAGE_SELF_WEIGHT`` 或阶段节点力
  ``*STAGE_LOAD``。

第 106 批起，``mct_io.read_mct_text()`` 默认把无阶段 MCT 的 ``*BEAMLOAD`` /
``*SELFWEIGHT`` 保留为 ``StageElemLoad3D`` / ``StageGravity3D`` 原生上下文，
不再自动调用本模块折算成等效节点力：节点力只有位移正确，若求解器不知道它来自
分布荷载，杆端内力会把 ``K·u`` 当成实际内力、少扣固端力。因此本模块保留为
**独立纯 Python 折算工具**，供需要等效节点荷载、历史兼容或显式检查节点力
等效性的调用方使用。公式与内核 ``distributedLoadEquivalent3D`` 逐行同式（见
``_equivalent_global``），局部轴也与 ``beam3DTransformation`` 同源（见
``_local_axes``）。无阶段模型也可直接导出顶层 ``*ELEMENT_LOAD`` / ``*GRAVITY``。

口径对照
--------
* 等效节点力含**固端弯矩**（``±qL²/60`` 组），不是只把 qL/2 摊到两端；
  少掉弯矩会让跨中挠度偏小、支座反力偏大。
* 轴向分量走 ``L/6(2qi+qj)`` 的线性形函数，梯形荷载也对。
* 换算到全局后用 FEM 的 6 自由度（1..3 平动、4..6 转动）写节点力。

边界：只处理 BEAM（12 自由度）与轴向单元（TRUSS/CABLE，6 平动）；
BEAM7 的 14 自由度暂不折算（显式拒绝，不静默少一项）；不带 BEAM 端部释放
凝聚，带释放梁的分布荷载应使用内核原生 ``*ELEMENT_LOAD`` / ``*STAGE_ELEMENT_LOAD``。
"""

from __future__ import annotations

import math
from typing import Iterable, Sequence

from model_spec_3d import ElemLoad3D, ModelSpec3D, NodalLoad3D

Vec3 = tuple[float, float, float]


def _sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _cross(a: Vec3, b: Vec3) -> Vec3:
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def _norm(a: Vec3) -> float:
    return math.sqrt(a[0] ** 2 + a[1] ** 2 + a[2] ** 2)


def _unit(a: Vec3) -> Vec3:
    n = _norm(a)
    if n <= 1e-15:
        return (0.0, 0.0, 0.0)
    return (a[0] / n, a[1] / n, a[2] / n)


def _dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _matvec(R: tuple[Vec3, Vec3, Vec3], v: Vec3) -> Vec3:
    """R·v，R 的三列是 ex/ey/ez（与内核 ``R.col(i)`` 同构）。"""
    return tuple(R[0][i] * v[0] + R[1][i] * v[1] + R[2][i] * v[2]
                 for i in range(3))  # type: ignore[return-value]


def _rt_matvec(R: tuple[Vec3, Vec3, Vec3], v: Vec3) -> Vec3:
    """Rᵀ·v（= lambda·v，全局 → 局部）。"""
    return (_dot(R[0], v), _dot(R[1], v), _dot(R[2], v))


def _local_axes(p1: Vec3, p2: Vec3) -> tuple[Vec3, Vec3, Vec3]:
    """梁局部轴，逐位复现 ``fem_3d.hpp::beam3DTransformation``。

    内核：``ex = (p2−p1)/L``；``ez = (0,0,1)``，若 ``|ex·ez|>0.999`` 改取
    ``(0,1,0)``；``ey = ez×ex``；``ez = ex×ey``。**必须同源**：换一套"更自然"的
    局部轴会让弯矩落到另一个平面，位移差得不多、内力方向全错。
    """
    d = _sub(p2, p1)
    L = max(_norm(d), 1e-12)
    ex = (d[0] / L, d[1] / L, d[2] / L)
    ez = (0.0, 0.0, 1.0)
    if abs(_dot(ex, ez)) > 0.999:
        ez = (0.0, 1.0, 0.0)
    ey = _unit(_cross(ez, ex))
    ez = _unit(_cross(ex, ey))
    return ex, ey, ez


def _resolve_dir(raw: str, R: tuple[Vec3, Vec3, Vec3]) -> Vec3 | None:
    """``*ELEMENT_LOAD`` / ``*BEAMLOAD`` 的方向 → 全局单位向量。"""
    d = (raw or "").strip().upper()
    if d == "GX":
        return (1.0, 0.0, 0.0)
    if d == "GY":
        return (0.0, 1.0, 0.0)
    if d == "GZ":
        return (0.0, 0.0, 1.0)
    if d in ("LX", "LY", "LZ"):
        return R[{"LX": 0, "LY": 1, "LZ": 2}[d]]
    return None


def _equivalent_global(R: tuple[Vec3, Vec3, Vec3], L: float,
                       gdir: Vec3, q1: float, q2: float,
                       axial_only: bool) -> list[float]:
    """``distributedLoadEquivalent3D`` 的逐行复现，返回**全局** 12（或 6）个分量。

    轴向单元（TRUSS/CABLE）只有 6 个平动自由度，用线性形函数
    ``wi=L(2qi+qj)/6``、``wj=L(qi+2qj)/6``。
    """
    if axial_only:
        wi = L / 6.0 * (2.0 * q1 + q2)
        wj = L / 6.0 * (q1 + 2.0 * q2)
        fe = [0.0] * 6
        for k in range(3):
            fe[k] = wi * gdir[k]
            fe[3 + k] = wj * gdir[k]
        return fe

    gi = _rt_matvec(R, tuple(q1 * gdir[i] for i in range(3)))   # type: ignore[arg-type]
    gj = _rt_matvec(R, tuple(q2 * gdir[i] for i in range(3)))   # type: ignore[arg-type]
    L2 = L * L
    fl = [0.0] * 12
    fl[0] = L / 6.0 * (2.0 * gi[0] + gj[0])          # 轴向 i
    fl[6] = L / 6.0 * (gi[0] + 2.0 * gj[0])          # 轴向 j
    fl[1] = L / 20.0 * (7.0 * gi[1] + 3.0 * gj[1])   # v1（局部 y 弯曲，Iz）
    fl[5] = L2 / 60.0 * (3.0 * gi[1] + 2.0 * gj[1])  # θz1
    fl[7] = L / 20.0 * (3.0 * gi[1] + 7.0 * gj[1])   # v2
    fl[11] = -L2 / 60.0 * (2.0 * gi[1] + 3.0 * gj[1])  # θz2
    fl[2] = L / 20.0 * (7.0 * gi[2] + 3.0 * gj[2])   # w1（局部 z 弯曲，Iy）
    fl[4] = -L2 / 60.0 * (3.0 * gi[2] + 2.0 * gj[2])  # θy1（符号与上面相反）
    fl[8] = L / 20.0 * (3.0 * gi[2] + 7.0 * gj[2])   # w2
    fl[10] = L2 / 60.0 * (2.0 * gi[2] + 3.0 * gj[2])  # θy2
    # 内核注释：fl(3)/fl(9) 为分布扭矩，暂不开放（保持 0）

    out: list[float] = []
    for b in range(4):                                # T^T = blockdiag(R)
        blk = fl[3 * b:3 * b + 3]
        out.extend(_matvec(R, (blk[0], blk[1], blk[2])))
    return out


def beam_load_nodal_forces(model: ModelSpec3D
                           ) -> tuple[list[NodalLoad3D], list[str], list[str]]:
    """``model.elem_loads`` + ``model.gravity`` → 等效节点力。

    返回 ``(节点力, 告警, 丢项)``。节点力按 ``(node, dof)`` 逐条给出；
    同一自由度上的多条贡献由调用方相加（这里**不**合并，便于追溯来源）。
    """
    out: list[NodalLoad3D] = []
    warns: list[str] = []
    losses: list[str] = []
    nodes = {n.id: (n.x, n.y, n.z) for n in model.nodes}
    elems = {e.id: e for e in model.elements}
    kind_of = {t.id: t.kind for t in model.etypes}
    # 截面/材料挂在**单元类型**上（Element3D 只有 etype），不是挂在单元上
    real_of = {r.id: r for r in model.reals}
    dens_of = {m.id: m.dens for m in model.materials}

    def _sec_mat(e) -> tuple[object | None, float]:
        et = next((t for t in model.etypes if t.id == e.etype), None)
        if et is None:
            return None, 0.0
        return real_of.get(et.real), dens_of.get(et.mat, 0.0)

    # ---- 1) *ELEMENT_LOAD（Midas 的 *BEAMLOAD 落到这里）
    for el in model.elem_loads:
        e = elems.get(el.e_from)
        if e is None:
            losses.append(f"*ELEMENT_LOAD 引用了不存在的单元 {el.e_from}")
            continue
        p1, p2 = nodes.get(e.n1), nodes.get(e.n2)
        if p1 is None or p2 is None:
            losses.append(f"单元 {e.id} 的节点缺坐标，分布荷载未折算")
            continue
        kind = kind_of.get(e.etype, "BEAM")
        if kind == "BEAM7":
            losses.append(f"单元 {e.id} 是 BEAM7（14 自由度），本折算只覆盖 BEAM，"
                          f"该单元的分布荷载未折算")
            continue
        R = _local_axes(p1, p2)
        gdir = _resolve_dir(el.dir, R)
        if gdir is None:
            losses.append(f"方向 {el.dir} 无法解析（单元 {e.id}）")
            continue
        L = max(_norm(_sub(p2, p1)), 1e-12)
        fe = _equivalent_global(R, L, gdir, el.q1, el.q2,
                                axial_only=(kind != "BEAM"))
        # 12 分量顺序是 [u,v,w,θx,θy,θz] × 2 → dof 4/5/6 是转动。
        # 早先这里写成 ``k % 3 + 1``，把端弯矩（θy）灌进了平动 FY，
        # 竖向合力凭空多出 qL²/12 那一份——合力对不上时才发现。
        for node_id, base in ((e.n1, 0), (e.n2, 6)):
            for k in range(6):
                if base + k >= len(fe):
                    break
                v = fe[base + k]
                if abs(v) > 0.0:
                    out.append(NodalLoad3D(node=node_id, dof=k + 1, value=v))

    # ---- 2) 自重：ρ·A·|g| 沿重力方向
    g = model.gravity
    gmag = math.sqrt(g[0] ** 2 + g[1] ** 2 + g[2] ** 2)
    if gmag > 1e-12:
        gdir = (g[0] / gmag, g[1] / gmag, g[2] / gmag)
        n_sw = 0
        for e in model.elements:
            kind = kind_of.get(e.etype, "BEAM")
            if kind in ("SPRING", "MASS", "DAMP"):
                continue
            r, dens = _sec_mat(e)
            if r is None or dens <= 0:
                continue
            p1, p2 = nodes.get(e.n1), nodes.get(e.n2)
            if p1 is None or p2 is None:
                continue
            L = max(_norm(_sub(p2, p1)), 1e-12)
            q = dens * r.A * gmag                    # N/m
            R = _local_axes(p1, p2)
            fe = _equivalent_global(R, L, gdir, q, q,
                                    axial_only=(kind != "BEAM"))
            for node_id, base in ((e.n1, 0), (e.n2, 6)):
                for k in range(6):
                    if base + k >= len(fe):
                        break
                    v = fe[base + k]
                    if abs(v) > 0.0:
                        out.append(NodalLoad3D(node=node_id, dof=k + 1, value=v))
            n_sw += 1
        if n_sw:
            warns.append(f"自重已按 ρ·A·|g| 折算到 {n_sw} 个单元的等效节点力"
                         f"（含固端弯矩），不是简单半重摊到两端")
    return out, warns, losses


def merge_nodal_loads(*groups: Iterable[NodalLoad3D]) -> list[NodalLoad3D]:
    """按 ``(node, dof)`` 合并（累加），保持首次出现的顺序。"""
    total: dict[tuple[int, int], float] = {}
    order: list[tuple[int, int]] = []
    for grp in groups:
        for ld in grp:
            key = (ld.node, ld.dof)
            if key not in total:
                total[key] = 0.0
                order.append(key)
            total[key] += ld.value
    return [NodalLoad3D(node=n, dof=d, value=total[(n, d)]) for n, d in order]
