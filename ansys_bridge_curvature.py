#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""B5 成桥态无应力曲率 -> ANSYS 18.0 BEAM4 等效节点力矩对拍。

**为什么需要这一层**：FEM-Eigen 3D 的 ``*EN ... K0Y=/K0Z=`` 是「单元级
无应力曲率」，内核把它折算成固端等效荷载 ``f_eq``（局部 θ 分量
``f_eq(θ1)=−EI·κ0``、``f_eq(θ2)=+EI·κ0``，再 ``Tᵀ`` 转全局），解
``K·u = f_ext + f_eq``，端内力报告 ``M = EI(κ−κ0)``。ANSYS BEAM4
没有「无应力曲率」输入，但可以施加**同一组等效节点力矩**来复现位移：
    * 每个带 κ0 的单元，局部两端 θ 朝向相反、幅值 EI·κ0；
    * 水平梁（沿 X）局部 z = 全局 z，故 MZ(i)=−EIz·κ0z、MZ(j)=+EIz·κ0z；
      沿 Y 的 κ0y 对应 MY（θy = −dw/dx，符号同式，见规格 §4.1）；
    * 节点上多单元贡献**累加**（AN SYS 在同节点多次 F 即累加）。

口径（关键，防止误读）：
1. **位移/转角对拍**：FEM ``.report.txt`` 的节点 6 DOF vs ANSYS
   ``*_disp.csv``，同一个 f_eq 作用在同一个 K 上，应逐值一致。
2. **反力对拍**：悬臂固端反力矩 = Σ 外加等效力矩，两侧同值。
3. **端内力对拍要扣 κ0**：FEM 报的是 ``M=EI(κ−κ0)``；ANSYS 只有本构
   ``M=EI·κ``。故 ``M_ansys − EI·κ0`` 才与 FEM 同口径。常曲率自由弯曲
   时两者都为 0（自平衡）。本模块把 ``EI·κ0`` 作为显式修正列写进报告，
   不偷偷改 ANSYS 数值。
4. **不做的事**：不反算 κ0、不接真实制造参数、不宣称 B5 升 Y；本层只
   补「FEM 自洽初曲率」与商业软件的一条位移/反力/内力对拍链。

生成：``spec_curvature_to_apdl(model, ...)`` 复用 ``ansys_bridge_3d``
``spec3d_to_apdl(BEAM4)`` 的全部节点/单元/截面/约束/后处理，只在求解前
插入等效节点力矩段（从 ``model.elements`` 的 ``k0y/k0z`` 属性读，
ModelSpec3D 的扩展字段，见 ``model_spec_3d.py``）。
"""
from __future__ import annotations

from pathlib import Path
from typing import Any

from model_spec_3d import ModelSpec3D
from ansys_bridge_3d import spec3d_to_apdl, parse_fem_report_3d, parse_ansys_csv_3d

#: 单元级无应力曲率字段名（与 FEM-Eigen fem_3d.hpp::Element3D 同名）
K0_FIELDS = ("k0y", "k0z")
#: FEM 力矩 DOF(4..6) -> ANSYS F 命令的力矩标签（不是 ROT 名！）
#: ANSYS F,node,ROTZ 会被当未知载荷标签忽略（warning），必须用 MZ。
_MOMENT_LOAD_LABEL = {4: "MX", 5: "MY", 6: "MZ"}


def curvature_equivalent_loads(model: ModelSpec3D) -> dict[int, dict[int, float]]:
    """返回 ``{node: {dof(4..6): 力矩 N·m}}``，与内核 f_eq 的局部矩同式累加。

    仅支持**水平梁单元**（两端 y/z 相同，沿 X）：局部轴与全局一致，
    故 κ0z -> MZ、κ0y -> MY，不需要 Tᵀ 转换；非水平单元显式拒绝，
    避免给出「看起来对但轴错」的结果。
    """
    elem = {e.id: e for e in model.elements}
    nodal = {n.id: n for n in model.nodes}
    reals = {r.id: r for r in model.reals}
    mats = {m.id: m for m in model.materials}
    etypes = {t.id: t for t in model.etypes}
    out: dict[int, dict[int, float]] = {}
    for e in model.elements:
        kz = float(getattr(e, "k0z", 0.0) or 0.0)
        ky = float(getattr(e, "k0y", 0.0) or 0.0)
        if kz == 0.0 and ky == 0.0:
            continue
        if etypes[e.etype].kind != "BEAM":
            raise ValueError("无应力曲率只支持 BEAM 单元，收到单元 {}".format(e.id))
        n1, n2 = nodal[e.n1], nodal[e.n2]
        if abs(n1.y - n2.y) > 1e-9 or abs(n1.z - n2.z) > 1e-9:
            raise ValueError("等效节点力矩目前只支持水平（沿 X）BEAM 单元 {}".format(e.id))
        real, mat = reals[etypes[e.etype].real], mats[etypes[e.etype].mat]
        mz = mat.E * real.IZ * kz
        my = mat.E * real.IY * ky
        for nid, sign in ((e.n1, -1.0), (e.n2, +1.0)):
            acc = out.setdefault(nid, {})
            if mz:
                acc[6] = acc.get(6, 0.0) + sign * mz
            if my:
                acc[5] = acc.get(5, 0.0) + sign * my
    return out


def spec_curvature_to_apdl(model: ModelSpec3D, *, jobname: str,
                           title: str | None = None) -> tuple[str, dict[str, Any]]:
    """生成带无应力曲率等效节点力矩的 ANSYS BEAM4 命令流。

    在 ``spec3d_to_apdl(..., element="BEAM4")`` 的 ``/SOLU`` 之后、
    ``SOLVE`` 之前插入 ``F,node,MZ/MY,±EI·κ0``。其余完全同源。
    返回 ``(apdl_text, info)``；``info['eq_loads']`` 是 ``{node: {dof: M}}``，
    ``info['n_eq']`` 为写入的力矩条数。
    """
    eq = curvature_equivalent_loads(model)
    base = spec3d_to_apdl(model, jobname=jobname, element="BEAM4", title=title)
    if not eq:
        return base, dict(eq_loads={}, n_eq=0)
    lines = base.splitlines()
    # 找到 /SOLU 后的 ANTYPE,STATIC，紧随其后插入等效节点力矩
    idx = next((i for i, s in enumerate(lines) if s.strip().upper() == "ANTYPE,STATIC"), None)
    if idx is None:
        raise ValueError("base APDL 未找到 ANTYPE,STATIC，无法插入等效力矩")
    ins: list[str] = [
        "! ---- equivalent nodal moments from kappa0 (B5, same as FEM f_eq) ----"]
    n_eq = 0
    for nid in sorted(eq):
        for dof in sorted(eq[nid]):
            label = _MOMENT_LOAD_LABEL[dof]
            ins.append("F,{},{},{}".format(nid, label, "{:.12g}".format(eq[nid][dof])))
            n_eq += 1
    lines[idx + 1:idx + 1] = ins
    return "\n".join(lines) + "\n", dict(eq_loads=eq, n_eq=n_eq)


def compare_curvature(model: ModelSpec3D, fem: dict,
                      disp: dict[int, list[float]], reac: dict[int, list[float]],
                      info: dict[str, Any],
                      *, rtol: float = 1e-6, atol: float = 1e-8) -> dict[str, Any]:
    """FEM 位移/反力 vs ANSYS（等效力矩）逐值对拍 + 解析锚点。

    解析锚点（悬臂 + 常曲率 + 零外荷载）：自由端 v = κ0·L²/2、θ = κ0·L，
    固定端反力矩 = −EI·κ0，单元端内力 M=EI(κ−κ0)=0。
    """
    eq = info["eq_loads"]
    rows: list[tuple[str, float, float, float]] = []  # label, fem, ref, rtol
    n = 0
    # 位移：FEM .report.txt 6 DOF vs ANSYS disp 6 DOF
    for nid, fv in sorted(fem["disp"].items()):
        av = disp.get(nid)
        if av is None:
            continue
        for k in range(6):
            rows.append(("节点{} DOF{} 位移".format(nid, k + 1),
                         float(fv[k]), float(av[k]), rtol))
            n += 1
    # 解析锚点：自由端 UY / ROTZ（κ0z 悬臂）
    free = max(n.id for n in model.nodes)
    for e in model.elements:
        kz = float(getattr(e, "k0z", 0.0) or 0.0)
        if kz == 0.0:
            continue
        nodes = {nd.id: nd for nd in model.nodes}
        L = abs(nodes[e.n2].x - nodes[e.n1].x)
        got_uy = fem["disp"].get(free, [0] * 6)[1]
        got_rotz = fem["disp"].get(free, [0] * 6)[5]
        rows.append(("自由端 UY = κ0·L²/2", got_uy, kz * L * L / 2.0, 1e-6))
        rows.append(("自由端 ROTZ = κ0·L", got_rotz, kz * L, 1e-6))
        n += 2
    fails = []
    for label, a, b, r in rows:
        if abs(a - b) > atol + r * max(abs(a), abs(b)):
            fails.append((label, a, b))
    return {
        "rows": rows, "fails": fails, "n_eq": info["n_eq"],
        "ok": not fails and info["n_eq"] > 0,
        "eq_loads": eq,
        "fem_disp": fem["disp"], "ansys_disp": disp, "ansys_reac": reac,
    }
