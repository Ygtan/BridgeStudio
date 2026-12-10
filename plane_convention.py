# -*- coding: utf-8 -*-
"""坐标平面口径：本程序 2D 桥型族（XY 立面）↔ Midas / 3D 通道（XZ 立面）。

为什么需要这个模块
==================

本程序**并存两套立面**，而且它们不是笔误，是各自沿用既有内核的约定：

===============  ==========  ======  ======================  ================
通道              立面        竖轴    重力                    依据
===============  ==========  ======  ======================  ================
2D 桥型族         **XY**      **Y**   **−Y**                  ``ansys_bridge.py``
（``BridgeSpec``                                           模块头：「``SFBEAM``
→ APDL / FEM-Eigen 2D）                                     正 q 产生全局 −Y」
3D 通道           XZ          Z       −Z                      ``model_spec_3d.py``
（``ModelSpec3D`` /                                        ：17：「z：竖向
``mct_io``）                                               （向上为正）」
Midas Civil       XZ          Z       −Z                      ——
===============  ==========  ======  ======================  ================

也就是说 **2D 桥型族与 Midas 差一个绕全局 X 轴的 −90° 旋转**：

    (x, y, z) → (x, z, −y)      即 x'=x、y'=z、z'=−y

同一座桥，2D 通道里「桥面高 8 m」是 ``y=8``；Midas 里是 ``z=8``。直接互换
不做变换，得到的是一张**躺倒的桥**：跨径仍在 X 向，但桥面立到了 Y 向、
竖向荷载变成了横向荷载。这种错误在位移云图上看不出来（都是一个"东西"
变形），只能靠对照才暴露。

变换的正确性边界
================

* 这是**刚体旋转**（``det R = +1``），所以**截面实常数一律不动**：
  ``A / Iyy / Izz / J`` 是在随体坐标系里定义的，整体旋转不改变它们。
  不要在这里"顺手把 IY/IZ 互换"——那是另一件事（退化情形下两程序对
  局部轴的取法不同，见 ``mct_io._axis_convention_warning``），两者会互相
  污染，务必分开。
* 节点荷载 / 约束 / 重力 / **全局向**的单元分布荷载按 ``R`` 变换分量。
* **局部向**（``LX/LY/LZ``）的单元分布荷载显式拒绝：内核梁局部轴由
  ``beam3DTransformation`` 用全局 z 作参考投影决定（沿 Z 时退化成
  ``(0,1,0)`` 作参考），旋转后"局部 LY"对应的物理方向会变，不能装没变。
* 约束的自由度按 ``R`` 的 ±1 模式映射：被约束的方向跟着轴走，
  例如 XY 立面里"约束 UY"转到 XZ 立面就是"约束 UZ"。

**硬边界：3D 内核（``solver_3d`` / ``fem_3d.hpp``）只接受 XZ 立面。**
内核 ``beam3DTransformation`` 的参考向量硬编码 ``ez=(0,0,1)``（沿 Z 时退化成
``(0,1,0)``），所以"局部 z"永远贴着全局 Z。在 Y-up 模型里，竖向荷载落到
**局部 y** 上、改用 ``IZ`` 抗弯 —— 矩形截面会让竖向挠度整体差 ``IY/IZ`` 倍
（守卫里 `0.3×0.4` 截面实测 2.25 倍，静默无报错）。因此：

* ``rotate_to_plane(..., to='XY')`` 的产物是**给 2D 桥型族 / 2D 内核**用的，
  或者是拿去与 2D 结果对照；**不要**转完再喂 ``solver_3d``。需要提醒的地方
  调 ``warn_if_not_xz``。

用法::

    from plane_convention import detect_plane, rotate_to_plane
    print(detect_plane(model))                  # 'XZ' / 'XY' / 'MIXED'
    m2, notes = rotate_to_plane(model, to="XY")

运行守卫：``python cases/verify_plane_convention.py``
"""

from __future__ import annotations

from typing import Any, Iterable, Sequence

from model_spec_3d import (
    Boundary3D, ElemLoad3D, ModelSpec3D, NodalLoad3D, Node3D, Stage3D,
)

__all__ = ["PLANE_XY", "PLANE_XZ", "detect_plane", "rotate_to_plane",
           "rotation_matrix", "warn_if_not_xz"]

PLANE_XY = "XY"      # 2D 桥型族：x 纵桥向、y 竖向、重力 −Y
PLANE_XZ = "XZ"      # Midas / 3D 通道：x 纵桥向、z 竖向、重力 −Z

#: ``(x, y, z) → (x, z, −y)``：Z-up 转到 Y-up。
_R_FWD: tuple[tuple[float, ...], ...] = ((1.0, 0.0, 0.0),
                                         (0.0, 0.0, 1.0),
                                         (0.0, -1.0, 0.0))
#: 逆变换 ``(x, y, z) → (x, −z, y)``：Y-up 转回 Z-up（= 转置）。
_R_BACK: tuple[tuple[float, ...], ...] = ((1.0, 0.0, 0.0),
                                          (0.0, 0.0, -1.0),
                                          (0.0, 1.0, 0.0))

_GLOBAL_DIRS = ("GX", "GY", "GZ")


def rotation_matrix(to: str) -> tuple[tuple[float, ...], ...]:
    """从当前（``XZ``）转到 ``to`` 指定的立面所需的 3×3 旋转矩阵。"""
    key = to.upper()
    if key == PLANE_XY:
        return _R_FWD
    if key == PLANE_XZ:
        return _R_BACK
    raise ValueError(f"未知立面 {to!r}：只支持 'XY' / 'XZ'")


# ---------------------------------------------------------------------------
# 立面识别
# ---------------------------------------------------------------------------

def detect_plane(model: ModelSpec3D, tol: float = 1e-9) -> str:
    """判断模型躺在哪个立面上。

    判据：**所有节点**的某一横向坐标都是 0。

    * 全部 ``y == 0`` → 模型在 XZ 平面内 → ``'XZ'``（Midas / 3D 通道口径）；
    * 全部 ``z == 0`` → 模型在 XY 平面内 → ``'XY'``（2D 桥型族口径）；
    * 都不是 → ``'MIXED'``（真三维，或已含横坡/偏心，不能一刀切）。

    节点少于 2 个时无法判断，返回 ``'MIXED'``。坐标量级用模型跨度归一化，
    避免大跨桥梁把 1e-9 的舍入当成"不为 0"。
    """
    if len(model.nodes) < 2:
        return "MIXED"
    xs = [n.x for n in model.nodes]
    ys = [n.y for n in model.nodes]
    zs = [n.z for n in model.nodes]
    span = max(max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs), 1.0)
    lim = tol * span
    flat_y = all(abs(v) <= lim for v in ys)
    flat_z = all(abs(v) <= lim for v in zs)
    if flat_y and not flat_z:
        return PLANE_XZ
    if flat_z and not flat_y:
        return PLANE_XY
    return "MIXED"


# ---------------------------------------------------------------------------
# 分量变换
# ---------------------------------------------------------------------------

def _apply(R: Sequence[Sequence[float]], v: Sequence[float]) -> list[float]:
    return [sum(R[i][j] * v[j] for j in range(3)) for i in range(3)]


def _dof_groups(R: Sequence[Sequence[float]]) -> dict[int, list[tuple[int, float]]]:
    """``R`` 是排列矩阵（每行每列一个 ±1）→ 旧 dof → [(新 dof, 系数)]。

    平动 dof 1/2/3 用 ``R`` 的第 0/1/2 行；转动 dof 4/5/6 同样用 ``R``
    （旋转对力与力矩的作用相同）。系数只会是 ±1 或 0。
    """
    out: dict[int, list[tuple[int, float]]] = {d: [] for d in range(1, 7)}
    for old in range(1, 4):
        for new in range(1, 4):
            c = R[new - 1][old - 1]
            if abs(c) > 1e-12:
                out[old].append((new, c))
                out[old + 3].append((new + 3, c))
    return out


def _rotate_loads(loads: Iterable[NodalLoad3D], R, notes: list[str]
                  ) -> list[NodalLoad3D]:
    """节点荷载：同一节点的 3 个平动 / 3 个转动分量**成组**乘 ``R``。

    必须成组：单独一个自由度变换后的值依赖同组的另外两个分量。
    同一 (node, dof) 上若本来就有多个条目（多工况叠加），先求和再输出，
    合并语义与 ``mct_load_transfer.merge_nodal_loads`` 一致。
    """
    acc: dict[tuple[int, int], float] = {}
    for ld in loads:
        acc[(ld.node, ld.dof)] = acc.get((ld.node, ld.dof), 0.0) + ld.value

    per_node: dict[int, dict[int, float]] = {}
    for (nid, dof), v in acc.items():
        per_node.setdefault(nid, {})[dof] = v

    out: list[NodalLoad3D] = []
    for nid, by_dof in per_node.items():
        for base in (0, 3):                    # 平动块、转动块
            vec = [by_dof.get(base + k, 0.0) for k in (1, 2, 3)]
            if not any(abs(v) > 0.0 for v in vec):
                continue
            nv = _apply(R, vec)
            for k in range(3):
                if abs(nv[k]) > 0.0:
                    out.append(NodalLoad3D(node=nid, dof=base + k + 1,
                                           value=nv[k]))
    if len(out) != len(loads):
        notes.append(f"节点荷载 {len(loads)} 条 → {len(out)} 条"
                     f"（同节点同自由度已合并，旋转后分量为 0 的已略去）")
    return out


def _rotate_boundaries(bounds: Iterable[Boundary3D], R, notes: list[str]
                       ) -> list[Boundary3D]:
    """约束：自由度按 ``R`` 的模式跟随（约束的是"方向"，不是数值）。

    ``dofs`` 是闭区间，旋转后可能不再连续（如 XY 里约束 1-3、转到 XZ 后
    被约束的是 1,2,3 仍是 1-3；但只约束 {2} 时会变成 {3}）。统一展开成
    集合、映射、再压回连续区间，必要时拆成多条 ``Boundary3D``。
    """
    perm: dict[int, int] = {}
    for old in range(1, 4):
        for new in range(1, 4):
            if abs(R[new - 1][old - 1]) > 1e-12:
                perm[old] = new
                perm[old + 3] = new + 3

    out: list[Boundary3D] = []
    split = 0
    for b in bounds:
        dofs = set()
        for d in range(b.dofs[0], b.dofs[1] + 1):
            if 1 <= d <= 6:
                dofs.add(perm.get(d, d))
            elif d == 7:                    # BEAM7 翘曲自由度：绕杆轴，不变
                dofs.add(7)
        if not dofs:
            continue
        runs: list[tuple[int, int]] = []
        for d in sorted(dofs):
            if runs and d == runs[-1][1] + 1:
                runs[-1] = (runs[-1][0], d)
            else:
                runs.append((d, d))
        if len(runs) > 1:
            split += 1
        for a, c in runs:
            out.append(Boundary3D(node=b.node, dofs=(a, c),
                                  value=b.value, k=b.k))
    if split:
        notes.append(f"{split} 条约束旋转后自由度不再连续，已拆成多条"
                     f"（同一节点，等价）")
    return out


def _rotate_elem_loads(els: Iterable[ElemLoad3D], R, notes: list[str],
                       rejected: list[str]) -> list[ElemLoad3D]:
    """单元分布荷载：只转**全局向**；局部向显式拒绝。"""
    perm: dict[int, int] = {}
    for old in range(3):
        for new in range(3):
            if abs(R[new][old]) > 1e-12:
                perm[old] = new

    out: list[ElemLoad3D] = []
    for e in els:
        d = e.dir.upper()
        if d not in _GLOBAL_DIRS:
            rejected.append(
                f"单元 {e.e_from} 的分布荷载方向 {e.dir} 是局部向：旋转后"
                f"对应的物理方向会变（局部轴由全局 z 投影决定），未变换，"
                f"请自行核对")
            continue
        axis = _GLOBAL_DIRS.index(d)
        new_axis = perm[axis]
        coef = R[new_axis][axis]                 # ±1
        out.append(ElemLoad3D(e_from=e.e_from, e_to=e.e_to,
                              dir=_GLOBAL_DIRS[new_axis],
                              q1=e.q1 * coef, q2=e.q2 * coef))
    if rejected:
        notes.extend(rejected)
    return out


# ---------------------------------------------------------------------------
# 主入口
# ---------------------------------------------------------------------------

def rotate_to_plane(model: ModelSpec3D, *, to: str
                    ) -> tuple[ModelSpec3D, list[str]]:
    """把模型旋转到 ``to`` 指定的立面（``'XY'`` 或 ``'XZ'``）。

    * ``to='XY'``：Z-up → Y-up，用于把 Midas / 3D 通道的模型交给 2D 桥型族核对；
    * ``to='XZ'``：Y-up → Z-up，用于把 2D 桥型族的模型送去 Midas。

    ``detect_plane`` 已在该立面时**原样返回**（深拷贝，不改入参），并记一条说明。
    返回 ``(新模型, 说明清单)``；说明里会写清哪些东西被变换、哪些被拒绝。
    """
    R = rotation_matrix(to)
    cur = detect_plane(model)
    notes: list[str] = []
    if cur == to:
        notes.append(f"模型已在 {to} 立面，未做旋转（原样返回）")
        return model.model_copy(deep=True), notes
    if cur == "MIXED":
        notes.append("模型不是平面模型（有非零的第三向坐标）：仍按整体旋转处理，"
                     "但横坡/偏心的方向也会一起转，请核对")

    m = model.model_copy(deep=True)

    # 1) 节点坐标
    for n in m.nodes:
        nx, ny, nz = _apply(R, (n.x, n.y, n.z))
        n.x, n.y, n.z = nx, ny, nz

    # 2) 节点荷载
    m.loads = _rotate_loads(m.loads, R, notes)

    # 3) 约束
    m.boundaries = _rotate_boundaries(m.boundaries, R, notes)

    # 4) 单元分布荷载（只全局向）
    m.elem_loads = _rotate_elem_loads(m.elem_loads, R, notes, [])

    # 5) 重力加速度
    gx, gy, gz = m.gravity
    if abs(gx) + abs(gy) + abs(gz) > 0.0:
        m.gravity = tuple(_apply(R, (gx, gy, gz)))     # type: ignore[assignment]

    # 6) 阶段荷载（Stage3D.loads 与 m.loads 同构）
    for st in m.stages:
        st.loads = _rotate_loads(st.loads, R, notes)

    notes.insert(0, f"{cur} → {to}：绕全局 X 轴旋转 "
                    f"{'−90°（y→z, z→−y 的逆）' if to == PLANE_XZ else '−90°'}"
                    f"；截面实常数不动（刚体旋转）；"
                    f"约束/荷载/重力的分量按同一 R 跟随")
    return m, notes


def warn_if_not_xz(model: ModelSpec3D) -> str | None:
    """模型不在 XZ 立面时给一句告警；在 XZ 立面返回 ``None``。

    给"要把模型送去 ``solver_3d``"的调用方用。内核的局部轴参考向量硬编码
    ``ez=(0,0,1)``，Y-up 模型会被静默算错（竖向弯曲改用 ``IZ``，矩形截面差
    ``IY/IZ`` 倍）。这不是可以"忍一下"的容差问题，所以必须显式提醒。

    真三维（``MIXED``）不做判断：每根梁的朝向要靠局部轴逐根核，不能一刀切。
    """
    plane = detect_plane(model)
    if plane == PLANE_XZ or plane == "MIXED":
        return None
    return ("模型位于 XY 立面（y 竖向）：3D 内核的梁局部轴参考向量硬编码 "
            "ez=(0,0,1)，会把竖向弯曲落到 IZ 上（矩形截面差 IY/IZ 倍，"
            "静默无报错）。请改用 2D 桥型族/2D 内核，或先 rotate_to_plane(…,"
            " to='XZ') 并确认荷载/约束方向也跟着换。")
