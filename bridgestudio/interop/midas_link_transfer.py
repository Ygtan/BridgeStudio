#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Midas ELNK/RIGD/OFFS → FEM-Eigen 3D 的连接转换层（opt-in）。

Midas 的弹性连接 / 刚性连接 / 梁端刚域在 FEM-Eigen 2D 没有对等输入，
但 3D 内核已有两种现成能力：

* ``SPRING`` 离散单元（``*EN,id,n1,n2 SK=<k> SD=<dof>``）；
* 约束方程（``*CE``，罚函数实现 ``Σ coef·u = constant``）。主从刚性连接在
  同时约束平动与转动时按 Midas 刚体关系加入 ``θ×r`` 转角力臂项，而不是把
  相距较远的主从节点错误地当成简单等自由度。

本模块只做**字段与口径转换**，不宣称 FEM 与 Midas 的解逐值相同；
是否一致由专项对拍脚本用解析锚点 / 等效建模交叉验证。

铁律
----
1. **opt-in**：默认不 import、不改 ``ModelSpec3D.to_dat()`` 任何默认输出；
   只有显式调用 :func:`apply_transfer` 才把转换结果写进模型副本。
2. **单位以 FEM 为权威**：平动 N/m、转动 N·m/rad。Midas 常用 tonf/m，
   调用方必须显式传 ``unit_scale``，不做隐式猜测。
3. **不静默兜底**：只受拉/受压连接、非零连接角、刚度与刚性同开、
   非法自由度编码一律显式拒绝；自由度既无刚度又不刚性时记录到
   ``skipped``，由调用方决定是否接受。
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_BS_ROOT = _Path(__file__).resolve().parents[2]
if str(_BS_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_BS_ROOT))
del _sys, _Path, _BS_ROOT
from dataclasses import dataclass
from math import isfinite
from typing import Any, Iterable, Mapping, Sequence

DOF_NAMES = ("DX", "DY", "DZ", "RX", "RY", "RZ")
"""FEM 3D 自由度序（与 Midas RIGD 六位编码位序一致）。"""

_NDOF = 6


@dataclass(frozen=True)
class FEMSpring:
    """一个 FEM 3D 弹簧单元（单自由度，两端节点）。"""

    id: int
    n1: int
    n2: int
    edof: int                       # 1..6
    k: float                        # N/m 或 N·m/rad
    source: dict[str, Any] | None = None  # 来源元数据（如 MCT *ELASTICLINK），不写文件

    def __post_init__(self) -> None:
        if not 1 <= self.edof <= _NDOF:
            raise ValueError(f"弹簧自由度 {self.edof} 越界，应为 1..6")
        if not isfinite(self.k) or self.k <= 0.0:
            raise ValueError(f"弹簧刚度 {self.k} 必须是正的有限数")
        if self.n1 == self.n2:
            raise ValueError("弹簧两端节点不能相同")


@dataclass(frozen=True)
class FEMConstraint:
    """一条 FEM 3D 约束方程。"""

    id: int
    constant: float
    terms: tuple[tuple[int, int, float], ...]   # (node, dof1..6, coef)
    source: dict[str, Any] | None = None        # 来源元数据（如 MCT *RIGIDLINK），不写文件

    def __post_init__(self) -> None:
        if not self.terms:
            raise ValueError("约束方程至少需要一个自由度项")
        for node, dof, coef in self.terms:
            if not 1 <= dof <= _NDOF:
                raise ValueError(f"约束方程自由度 {dof} 越界，应为 1..6")
            if not isfinite(coef):
                raise ValueError("约束方程系数必须是有限数")


@dataclass(frozen=True)
class LinkTransfer:
    """转换结果。``springs`` / ``constraints`` 可直接映射到 FEM 模型。"""

    springs: tuple[FEMSpring, ...] = ()
    constraints: tuple[FEMConstraint, ...] = ()
    skipped: tuple[str, ...] = ()

    def apply(self, model, *, spring_etype: int = 91):
        """把转换结果写入 ``model`` 的**副本**，返回新模型。

        ``spring_etype`` 必须是一个 ``kind == "SPRING"`` 的单元类型；
        缺省 91 只是常用编号，调用方需在模型里显式定义它。
        """
        from model_spec_3d import (ConstraintEquation3D,
                                   ConstraintEquationTerm3D, Element3D,
                                   ElemTypeDef3D)

        if self.springs:
            etypes = {t.id: t for t in model.etypes}
            if spring_etype not in etypes:
                raise ValueError(f"模型未定义弹簧单元类型 {spring_etype}")
            if str(etypes[spring_etype].kind).upper() != "SPRING":
                raise ValueError(f"单元类型 {spring_etype} 不是 SPRING")

        elements = list(model.elements)
        used = {e.id for e in elements}
        for sp in self.springs:
            if sp.id in used:
                raise ValueError(f"弹簧单元号 {sp.id} 与既有单元冲突")
        used_ce = {c.id for c in model.ces}
        for ce in self.constraints:
            if ce.id in used_ce:
                raise ValueError(f"约束方程号 {ce.id} 与既有 CE 冲突")

        elements.extend(
            Element3D(id=sp.id, etype=spring_etype, n1=sp.n1, n2=sp.n2,
                      edof=sp.edof, spring_k=sp.k,
                      source=dict(sp.source) if sp.source else None)
            for sp in self.springs
        )
        # 内核 buildDofMap3D 只给「梁单元端点」或「edof>3 的离散单元端点」
        # 分配转动自由度。刚臂节点只有 CE 引用，必须补一个 MASS 占位单元
        # 才能承载转动自由度；MASS 不进静力 K，不改变静力解。
        # role=dof_placeholder 让导出器跳过该占位，不把它当真实节点质量。
        need6 = {n for ce in self.constraints
                 for n, d, _ in ce.terms if d > 3}
        covered: set[int] = set()
        etype_map = {t.id: t for t in model.etypes}
        for e in elements:
            t = etype_map.get(e.etype)
            kind = str(t.kind).upper() if t is not None else ""
            if kind in ("BEAM", "BEAM7") or (e.edof > 3):
                covered.add(e.n1)
                covered.add(e.n2)
        missing = sorted(need6 - covered)
        etypes = list(model.etypes)
        if missing:
            mass_id = next((t.id for t in etypes
                            if str(t.kind).upper() == "MASS"), None)
            if mass_id is None:
                mass_id = max((t.id for t in etypes), default=0) + 1
                mat_id = min((m.id for m in model.materials), default=1)
                real_id = min((r.id for r in model.reals), default=1)
                etypes.append(ElemTypeDef3D(id=mass_id, kind="MASS",
                                            mat=mat_id, real=real_id))
            next_eid = max(used, default=0) + 1
            for node in missing:
                if node not in {n.id for n in model.nodes}:
                    raise ValueError(f"CE 引用的节点 {node} 不在模型中")
                elements.append(Element3D(id=next_eid, etype=mass_id,
                                          n1=node, n2=node, edof=4,
                                          point_mass=1.0,
                                          role="dof_placeholder"))
                next_eid += 1

        ces = list(model.ces)
        ces.extend(
            ConstraintEquation3D(
                id=ce.id,
                constant=ce.constant,
                terms=[ConstraintEquationTerm3D(node=n, dof=d, coef=c)
                       for n, d, c in ce.terms],
                source=dict(ce.source) if ce.source else None,
            )
            for ce in self.constraints
        )
        return model.model_copy(update={"elements": elements, "ces": ces,
                                        "etypes": etypes})


def combine(*parts: LinkTransfer) -> LinkTransfer:
    """合并多个转换结果，并校验单元号 / 方程号唯一。"""
    return _merge(*parts)


def _merge(*parts: LinkTransfer) -> LinkTransfer:
    springs: list[FEMSpring] = []
    constraints: list[FEMConstraint] = []
    skipped: list[str] = []
    ids: set[int] = set()
    ce_ids: set[int] = set()
    for part in parts:
        for sp in part.springs:
            if sp.id in ids:
                raise ValueError(f"转换结果中弹簧单元号 {sp.id} 重复")
            ids.add(sp.id)
            springs.append(sp)
        for ce in part.constraints:
            if ce.id in ce_ids:
                raise ValueError(f"转换结果中约束方程号 {ce.id} 重复")
            ce_ids.add(ce.id)
            constraints.append(ce)
        skipped.extend(part.skipped)
    return LinkTransfer(tuple(springs), tuple(constraints), tuple(skipped))


def _check_lengths(values: Sequence, name: str, count: int = _NDOF) -> None:
    if len(values) != count:
        raise ValueError(f"{name} 必须恰好 {count} 个值，实际 {len(values)}")


def rigid_dof_flags(code: int | str) -> tuple[bool, ...]:
    """解析 Midas RIGD 的六位自由度编码（位序 DX DY DZ RX RY RZ）。

    支持 ``111111`` / ``"100001"`` 这类写法；每一位只能是 0 或 1。
    """
    text = str(int(code)).zfill(6)
    if len(text) != 6:
        raise ValueError(f"RIGD 自由度编码 {code!r} 不能写成 6 位")
    if any(ch not in "01" for ch in text):
        raise ValueError(f"RIGD 自由度编码 {code!r} 只能包含 0/1")
    return tuple(ch == "1" for ch in text)


def elastic_link_to_fem(links: Iterable, *, next_elem_id: int = 1,
                        next_ce_id: int = 1, unit_scale: float = 1.0,
                        rot_unit_scale: float | None = None,
                        source: Mapping[str, Any] | None = None) -> LinkTransfer:
    """把 Midas ``/db/ELNK`` 定义转成 3D SPRING + 主从 CE。

    ``stiffness`` 按 [SDx,SDy,SDz,SRx,SRy,SRz] 顺序；``unit_scale`` 是平动
    刚度换算系数，``rot_unit_scale`` 是转动刚度换算系数（缺省沿用
    ``unit_scale`` 以兼容旧调用）。MCT 导入时平动乘 ``force/length``、转动乘
    ``force×length``，不能共用一个系数。

    * ``kind="GEN"``：刚度>0 的自由度生成 SPRING，``rigid=True`` 的自由度
      生成 ``u_i − u_j = 0`` 的 CE；
    * ``kind="RIGID"``：六自由度全部生成 ``u_i − u_j = 0`` 的 CE（不得同时
      给非零刚度）；
    * ``kind="TENS"/"COMP"``：只受拉/只受压是几何非线性，线性 SPRING
      无法等价表达 → 显式拒绝，不静默按 GEN 处理；
    * ``angle != 0``：FEM SPRING 只作用于全局自由度，非零连接角需坐标
      转换 → 显式拒绝，不静默忽略。
    """
    unit_scale = float(unit_scale)
    rot_scale = unit_scale if rot_unit_scale is None else float(rot_unit_scale)
    if not isfinite(unit_scale) or unit_scale <= 0.0:
        raise ValueError("unit_scale 必须是正的有限数")
    if not isfinite(rot_scale) or rot_scale <= 0.0:
        raise ValueError("rot_unit_scale 必须是正的有限数")
    springs: list[FEMSpring] = []
    ces: list[FEMConstraint] = []
    skipped: list[str] = []
    eid, cid = int(next_elem_id), int(next_ce_id)
    meta = dict(source) if source is not None else None
    for idx, ln in enumerate(links, start=1):
        kind = str(getattr(ln, "link", "GEN")).upper()
        if kind in ("TENS", "COMP"):
            raise ValueError(
                f"ELNK #{idx} 的 link={kind} 是只受拉/受压非线性连接，"
                "线性 SPRING 不能等价表达，拒绝静默转换")
        if kind not in ("GEN", "RIGID"):
            raise ValueError(f"ELNK #{idx} 的 link={kind} 不受支持（仅 GEN/RIGID）")
        angle = float(getattr(ln, "angle", 0.0))
        if abs(angle) > 1e-12:
            raise ValueError(
                f"ELNK #{idx} 的 angle={angle} 非零，FEM SPRING 只支持全局自由度")
        stiffness = list(getattr(
            ln, "stiffness", [0.0] * _NDOF if kind == "RIGID" else []))
        _check_lengths(stiffness, "ELNK stiffness")
        if kind == "RIGID":
            if any(abs(float(k)) > 1e-12 for k in stiffness):
                raise ValueError(f"ELNK #{idx} link=RIGID 不能同时给非零刚度")
            rigid = [True] * _NDOF
        else:
            rigid = list(getattr(ln, "rigid", []))
            _check_lengths(rigid, "ELNK rigid")
        ni, nj = int(ln.node_i), int(ln.node_j)
        if ni == nj:
            raise ValueError(f"ELNK #{idx} 两端节点不能相同")
        for dof0 in range(_NDOF):
            scale = unit_scale if dof0 < 3 else rot_scale
            k = float(stiffness[dof0]) * scale
            is_rigid = bool(rigid[dof0])
            if not isfinite(k) or k < 0.0:
                raise ValueError(
                    f"ELNK #{idx} {DOF_NAMES[dof0]} 刚度 {k} 非法")
            if is_rigid and abs(k) > 1e-12:
                raise ValueError(
                    f"ELNK #{idx} {DOF_NAMES[dof0]} 同时设了刚性与非零刚度")
            if k > 0.0:
                springs.append(FEMSpring(id=eid, n1=ni, n2=nj,
                                         edof=dof0 + 1, k=k,
                                         source=dict(meta) if meta is not None else None))
                eid += 1
            elif is_rigid:
                ces.append(FEMConstraint(id=cid, constant=0.0,
                                         terms=((ni, dof0 + 1, 1.0),
                                                (nj, dof0 + 1, -1.0)),
                                         source=dict(meta) if meta is not None else None))
                cid += 1
            else:
                skipped.append(f"ELNK #{idx} {DOF_NAMES[dof0]}: 自由")
    return LinkTransfer(tuple(springs), tuple(ces), tuple(skipped))


def _node_xyz(
    node: int,
    node_coords: Mapping[int, tuple[float, float, float]] | None,
    label: str,
) -> tuple[float, float, float] | None:
    if node_coords is None:
        return None
    if node not in node_coords:
        raise ValueError(f"{label} 引用了节点表中不存在的节点 {node}")
    try:
        xyz = tuple(float(v) for v in node_coords[node])
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{label} 节点 {node} 坐标必须是 3 个有限数") from exc
    if len(xyz) != 3 or not all(isfinite(v) for v in xyz):
        raise ValueError(f"{label} 节点 {node} 坐标必须是 3 个有限数")
    return xyz  # type: ignore[return-value]


def rigid_link_equations(
    master: int,
    slaves: Sequence[int],
    dof: int | str,
    *,
    node_coords: Mapping[int, tuple[float, float, float]] | None = None,
    next_ce_id: int = 1,
    label: str = "RIGIDLINK",
    source: Mapping[str, Any] | None = None,
) -> tuple[FEMConstraint, ...]:
    """Midas 刚性主从约束 → FEM 3D 罚函数 CE。

    Midas Rigid Link 的 DOF 六位编码依次为 ``DX DY DZ RX RY RZ``。被选中的
    平动自由度按小位移刚体关系从主节点传递::

        u_s = u_m + θ_m × r,   r = (Xs-Xm, Ys-Ym, Zs-Zm)
        θ_s = θ_m（仅对选中的转动分量）

    展开后（仅取编码选中的主节点转角项）::

        u_sx − u_mx = θy·rz − θz·ry
        u_sy − u_my = θz·rx − θx·rz
        u_sz − u_mz = θx·ry − θy·rx

    同时选平动与转动时必须给 ``node_coords``（米制坐标）；仅有平动或仅有
    转动时无需坐标，退化为对应自由度的等式约束。
    """
    try:
        flags = rigid_dof_flags(dof)
    except ValueError as exc:
        raise ValueError(f"{label} {exc}") from None
    if not any(flags):
        raise ValueError(f"{label} 自由度编码不能全为 0")
    m = int(master)
    ss = [int(s) for s in slaves]
    if not ss:
        raise ValueError(f"{label} 没有从节点")
    if len(set(ss)) != len(ss):
        raise ValueError(f"{label} 从节点列表存在重复")
    if m in ss:
        raise ValueError(f"{label} 主从节点相同 ({m})")
    need_coords = any(flags[:3]) and any(flags[3:])
    if need_coords and node_coords is None:
        raise ValueError(
            f"{label} 同时约束平动与转动，必须提供主从节点坐标以计算刚体力臂")

    xyz_m = _node_xyz(m, node_coords, label)
    ces: list[FEMConstraint] = []
    cid = int(next_ce_id)
    meta = dict(source) if source is not None else None
    for slave in ss:
        xyz_s = _node_xyz(slave, node_coords, label)
        if xyz_m is not None and xyz_s is not None:
            rx, ry, rz = (xyz_s[i] - xyz_m[i] for i in range(3))
        else:
            rx = ry = rz = 0.0
        for dof0, active in enumerate(flags):
            if not active:
                continue
            if dof0 == 0:       # DX
                terms = [(slave, 1, 1.0), (m, 1, -1.0)]
                if flags[4] and abs(rz) > 0.0:
                    terms.append((m, 5, -rz))
                if flags[5] and abs(ry) > 0.0:
                    terms.append((m, 6, ry))
            elif dof0 == 1:     # DY
                terms = [(slave, 2, 1.0), (m, 2, -1.0)]
                if flags[5] and abs(rx) > 0.0:
                    terms.append((m, 6, -rx))
                if flags[3] and abs(rz) > 0.0:
                    terms.append((m, 4, rz))
            elif dof0 == 2:     # DZ
                terms = [(slave, 3, 1.0), (m, 3, -1.0)]
                if flags[3] and abs(ry) > 0.0:
                    terms.append((m, 4, -ry))
                if flags[4] and abs(rx) > 0.0:
                    terms.append((m, 5, rx))
            else:               # RX / RY / RZ
                terms = [(slave, dof0 + 1, 1.0), (m, dof0 + 1, -1.0)]
            ces.append(FEMConstraint(
                id=cid, constant=0.0, terms=tuple(terms),
                source=dict(meta) if meta is not None else None))
            cid += 1
    return tuple(ces)


def rigid_link_to_fem(
    links: Iterable,
    *,
    next_ce_id: int = 1,
    node_coords: Mapping[int, tuple[float, float, float]] | None = None,
) -> LinkTransfer:
    """把一批 Midas ``/db/RIGD`` 转成刚体/等自由度 CE。

    ``node_coords`` 为米制 ``{node: (x, y, z)}``。仅约束平动（如 ``DOF=1000``
    只约束 DZ）或仅约束转动时可不传；同时选择平动与转动时必须提供，否则
    计算不出主节点转角对从节点的刚体力臂。
    """
    ces: list[FEMConstraint] = []
    cid = int(next_ce_id)
    for idx, ln in enumerate(links, start=1):
        rows = rigid_link_equations(
            int(ln.master), [int(n) for n in ln.slaves], ln.dof,
            node_coords=node_coords, next_ce_id=cid, label=f"RIGD #{idx}")
        ces.extend(rows)
        cid += len(rows)
    return LinkTransfer((), tuple(ces), ())


def beam_offset_to_fem(offsets: Iterable, *,
                       node_map: dict[int, tuple[tuple[int, int], tuple[int, int]]],
                       next_ce_id: int = 1) -> LinkTransfer:
    """把 Midas ``/db/OFFS`` 梁端刚域转成刚体 CE（6 条/端）。

    ``node_map`` 必须给出 ``{单元号: ((i 端主节点, i 端刚臂节点),
    (j 端主节点, j 端刚臂节点))}``；刚臂节点由调用方在模型中显式建立，
    其坐标应与 ``i`` / ``j`` 偏移向量一致。
    转换采用小位移刚体关系（对平移含转动耦合项）::

        u_sx − u_mx − ( θy·rz − θz·ry ) = 0
        u_sy − u_my − ( θz·rx − θx·rz ) = 0
        u_sz − u_mz − ( θx·ry − θy·rx ) = 0
        θ_s  − θ_m = 0

    这是 Midas 刚域的几何效果表达，不是 payload 逐字段对应；大转动、
    随动刚臂不在本层范围。
    """
    ces: list[FEMConstraint] = []
    skipped: list[str] = []
    cid = int(next_ce_id)
    for idx, off in enumerate(offsets, start=1):
        eid = int(off.elem)
        if eid not in node_map:
            raise ValueError(f"OFFS #{idx} 单元 {eid} 缺少 node_map 映射")
        pair = node_map[eid]
        if len(pair) != 2:
            raise ValueError(f"OFFS #{idx} 的 node_map 必须给出 i/j 两端主从节点")
        ends = (("i", list(off.i), pair[0]), ("j", list(off.j), pair[1]))
        meta = getattr(off, "source", None)
        src = dict(meta) if isinstance(meta, Mapping) else None
        for end_name, offset, pair in ends:
            _check_lengths(offset, f"OFFS #{idx} {end_name} 偏移", 3)
            rx, ry, rz = (float(v) for v in offset)
            if not all(isfinite(v) for v in (rx, ry, rz)):
                raise ValueError(f"OFFS #{idx} {end_name} 偏移必须是有限数")
            if abs(rx) + abs(ry) + abs(rz) <= 1e-12:
                skipped.append(f"OFFS #{idx} {end_name}: 零偏移，无需刚臂")
                continue
            master, slave = pair
            if slave is None:
                raise ValueError(
                    f"OFFS #{idx} {end_name} 偏移非零，必须给出刚臂节点号")
            if master == slave:
                raise ValueError(f"OFFS #{idx} {end_name} 主从节点不能相同")
            rows = (
                ((slave, 1, 1.0), (master, 1, -1.0),
                 (master, 5, -rz), (master, 6, ry)),
                ((slave, 2, 1.0), (master, 2, -1.0),
                 (master, 6, -rx), (master, 4, rz)),
                ((slave, 3, 1.0), (master, 3, -1.0),
                 (master, 4, -ry), (master, 5, rx)),
                ((slave, 4, 1.0), (master, 4, -1.0)),
                ((slave, 5, 1.0), (master, 5, -1.0)),
                ((slave, 6, 1.0), (master, 6, -1.0)),
            )
            for terms in rows:
                ces.append(FEMConstraint(
                    id=cid, constant=0.0, terms=tuple(terms),
                    source=dict(src) if src is not None else None))
                cid += 1
    return LinkTransfer((), tuple(ces), tuple(skipped))


def apply_transfer(model, transfer: LinkTransfer, *, spring_etype: int = 91):
    """:func:`LinkTransfer.apply` 的模块级别名。"""
    return transfer.apply(model, spring_etype=spring_etype)
