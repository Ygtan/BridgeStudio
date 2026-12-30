#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""A-4 变形不变性参数化守卫（评审建议：单位制/平移旋转/重编号/叠加/平衡/网格加密）。

评审指出验证不能只依赖项目自己生成的同类公式或冻结报告；本守卫用**独立
实现的 3D Euler–Bernoulli 梁直接刚度求解器 + 悬臂梁闭式解**作为第二依据，
统一参数化检验下述变换下模型与荷载通道是否自洽：

  1. 单位制缩放：长度/力独立换基，位移 ×sL、转角不变、反力 ×sF、力矩 ×sF·sL；
  2. 整体平移：节点坐标平移不产生附加内力，位移与反力严格不变；
  3. 整体旋转（含任意角）：几何与水平荷载向量同步旋转，位移/反力向量随之旋转；
  4. 重编号（节点与单元）：物理响应逐项不变，只跟随编号映射；
  5. 线性叠加：A+B 的位移与反力 = A + B，负荷载反号；
  6. 整体平衡：反力合力/合力矩 + 外荷载合力/合力矩 = 0；
  7. 网格加密（每单元一分为 k）：悬臂梁均布荷载下节点位移保持闭式解精确值。

离线部分在云端 CI 全跑（纯标准库，无内核依赖）；本机检出 FEM-Eigen 3D 内核
时再逐变换真跑 `solver_3d.solve()` 与独立求解器对拍。另附负向突变，确认守卫
确实能抓出「漏缩放 E / 漏旋转水平荷载 / 漏改约束节点编号」三类错误。
"""

from __future__ import annotations

import math
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import fem_eigen_3d as F  # noqa: E402
from model_spec_3d import (Boundary3D, ElemLoad3D, ElemTypeDef3D, Element3D,  # noqa: E402
                           Material3D, ModelSpec3D, Node3D, RealConst3D)

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def close(a: float, b: float, *, rtol: float = 1e-8, atol: float = 1e-9) -> bool:
    return math.isfinite(a) and math.isfinite(b) and abs(a - b) <= atol + rtol * max(abs(a), abs(b))


def vec_close(a: list[float], b: list[float], **kw) -> bool:
    return len(a) == len(b) and all(close(x, y, **kw) for x, y in zip(a, b))


# ---------------------------------------------------------------- 参数化基准模型
def cantilever(n: int = 4, L: float = 12.0, E: float = 2.06e11,
               A: float = 0.02, IY: float = 8e-4, IZ: float = 4e-4,
               J: float = 1e-3, G: float = 7.9e10,
               qx: float = 0.0, qz: float = -2.0e4) -> ModelSpec3D:
    """悬臂梁：节点 1 固结，全跨均布荷载；有独立闭式解。"""
    return ModelSpec3D(
        title="deformation_probe",
        nodes=[Node3D(id=i + 1, x=L * i / n, y=0.0, z=0.0) for i in range(n + 1)],
        materials=[Material3D(id=1, E=E, dens=0.0)],
        reals=[RealConst3D(id=1, A=A, IY=IY, IZ=IZ, J=J, G=G)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=i + 1, etype=1, n1=i + 1, n2=i + 2)
                  for i in range(n)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
        elem_loads=[ElemLoad3D(e_from=e + 1, dir="GZ", q1=qz, q2=qz)
                    for e in range(n) if qz]
                   + [ElemLoad3D(e_from=e + 1, dir="GX", q1=qx, q2=qx)
                      for e in range(n) if qx],
    )


def expand_elem_loads(model: ModelSpec3D) -> list[ElemLoad3D]:
    """把区间 `*ELEMENT_LOAD` 展开为逐单元荷载，便于单元重编号。"""
    out: list[ElemLoad3D] = []
    for el in model.elem_loads:
        lo = int(el.e_from)
        hi = int(el.e_to) if el.e_to is not None else lo
        # 逐单元荷载由 cantilever() 直接给出 e_from=e, e_to=None；兼容区间写法
        for eid in range(lo, hi + 1):
            out.append(ElemLoad3D(e_from=eid, dir=el.dir, q1=el.q1, q2=el.q2))
    return out


def transform_units(model: ModelSpec3D, s_l: float, s_f: float) -> ModelSpec3D:
    m = model.model_copy(deep=True)
    for nd in m.nodes:
        nd.x *= s_l
        nd.y *= s_l
        nd.z *= s_l
    for mat in m.materials:
        mat.E *= s_f / s_l ** 2
        mat.dens *= s_f / s_l ** 4
    for r in m.reals:
        for k in ("A", "ASY", "ASZ", "AW"):
            setattr(r, k, getattr(r, k) * s_l ** 2)
        for k in ("IY", "IZ", "J", "ADDMASS"):
            if k == "ADDMASS":
                setattr(r, k, getattr(r, k) * s_l)
            else:
                setattr(r, k, getattr(r, k) * s_l ** 4)
        for k in ("WT", "WB", "WY", "WTORS"):
            setattr(r, k, getattr(r, k) * s_l ** 3)
        r.IW *= s_l ** 6
        r.W *= s_f / s_l
        r.L0 *= s_l
        r.HTH *= s_l
        r.H *= s_l
        r.ALPHA /= s_l
    for b in m.boundaries:
        b.value *= s_l
        b.k *= s_f / s_l
    for nl in m.loads:
        nl.value *= s_f
    for el in m.elem_loads:
        el.q1 *= s_f / s_l
        el.q2 *= s_f / s_l
    return m


def transform_translate(model: ModelSpec3D, shift: tuple[float, float, float]) -> ModelSpec3D:
    m = model.model_copy(deep=True)
    for nd in m.nodes:
        nd.x += shift[0]
        nd.y += shift[1]
        nd.z += shift[2]
    return m


def _rot2(x: float, y: float, c: float, s: float) -> tuple[float, float]:
    return c * x - s * y, s * x + c * y


def transform_rotate(model: ModelSpec3D, deg: float, *, rotate_loads: bool = True) -> ModelSpec3D:
    """绕全局 z 轴旋转几何与水平荷载向量（竖向荷载在 z 旋转下不变）。"""
    m = model.model_copy(deep=True)
    th = math.radians(deg)
    c, s = math.cos(th), math.sin(th)
    for nd in m.nodes:
        nd.x, nd.y = _rot2(nd.x, nd.y, c, s)
    if rotate_loads:
        for el in m.elem_loads:
            vec = {"GX": (el.q1, 0.0), "GY": (0.0, el.q1)}.get(el.dir)
            if vec is not None:
                qx, qy = _rot2(vec[0], vec[1], c, s)
                el.dir = "GX" if abs(qx) >= abs(qy) else "GY"
                el.q1 = el.q2 = qx if el.dir == "GX" else qy
        for nl in m.loads:
            if nl.dof in (1, 2):
                vec = (nl.value, 0.0) if nl.dof == 1 else (0.0, nl.value)
                rx, ry = _rot2(vec[0], vec[1], c, s)
                nl.dof = 1 if abs(rx) >= abs(ry) else 2
                nl.value = rx if nl.dof == 1 else ry
    return m


def transform_renumber(model: ModelSpec3D, *, drop_boundary_update: bool = False) -> tuple[ModelSpec3D, dict[int, int]]:
    """节点与单元 ID 反序重编号；返回 (新模型, 旧节点→新节点映射)。"""
    m = model.model_copy(deep=True)
    old_nodes = sorted(nd.id for nd in m.nodes)
    nmap = {old: len(old_nodes) - i for i, old in enumerate(old_nodes)}
    old_elems = sorted(e.id for e in m.elements)
    emap = {old: len(old_elems) - i for i, old in enumerate(old_elems)}
    for nd in m.nodes:
        nd.id = nmap[nd.id]
    for e in m.elements:
        e.id = emap[e.id]
        e.n1 = nmap[e.n1]
        e.n2 = nmap[e.n2]
    if not drop_boundary_update:
        for b in m.boundaries:
            b.node = nmap[b.node]
    for nl in m.loads:
        nl.node = nmap[nl.node]
    m.elem_loads = [
        ElemLoad3D(e_from=emap[int(el.e_from)], dir=el.dir, q1=el.q1, q2=el.q2)
        for el in expand_elem_loads(m)
    ]
    return m, nmap


def transform_refine(model: ModelSpec3D, k: int) -> ModelSpec3D:
    """把每根梁沿自身轴线一分为 k，原节点与荷载总量不变（结构不变）。"""
    m = model.model_copy(deep=True)
    node_by_id = {nd.id: nd for nd in m.nodes}
    new_nodes = list(m.nodes)
    new_elems = []
    new_loads = []
    next_nid = max(node_by_id) + 1
    next_eid = max(e.id for e in m.elements) + 1
    by_id = {int(el.e_from): el for el in expand_elem_loads(m)}
    for e in m.elements:
        a, b = node_by_id[e.n1], node_by_id[e.n2]
        chain = [e.n1]
        for j in range(1, k):
            t = j / k
            nid = next_nid
            next_nid += 1
            new_nodes.append(Node3D(
                id=nid,
                x=a.x + (b.x - a.x) * t,
                y=a.y + (b.y - a.y) * t,
                z=a.z + (b.z - a.z) * t))
            chain.append(nid)
        chain.append(e.n2)
        for j in range(k):
            eid = next_eid
            next_eid += 1
            new_elems.append(Element3D(id=eid, etype=e.etype, n1=chain[j], n2=chain[j + 1]))
            src = by_id.get(int(e.id))
            if src is not None:
                new_loads.append(ElemLoad3D(e_from=eid, dir=src.dir, q1=src.q1, q2=src.q2))
    m.nodes = new_nodes
    m.elements = new_elems
    m.elem_loads = new_loads
    return m


# ---------------------------------------------------------------- 独立梁单元求解器
def _parse_kv(text: str) -> dict[str, float]:
    out: dict[str, float] = {}
    for part in str(text).split():
        if "=" in part:
            k, v = part.split("=", 1)
            try:
                out[k] = float(v)
            except ValueError:
                pass
    return out


def _parse_dat(dat: str) -> dict:
    nodes: dict[int, tuple[float, float, float]] = {}
    mats: dict[int, float] = {}
    reals: dict[int, dict[str, float]] = {}
    elems: dict[int, tuple[int, int, int, int, int]] = {}  # eid -> (n1,n2,mat,real,etype)
    bounds: list[tuple[int, int, float]] = []
    loads: dict[int, list[tuple[str, float, float]]] = {}
    section = ""
    cur_mat = cur_real = cur_etype = 0
    for raw in dat.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("*"):
            section = line.split(",")[0].upper()
            head = line.upper()
            if head.startswith("*TYPE,"):
                cur_etype = int(line.split(",")[1])
            elif head.startswith("*MAT,"):
                cur_mat = int(line.split(",")[1])
            elif head.startswith("*REAL,"):
                cur_real = int(line.split(",")[1])
            elif head.startswith("*EN,"):
                p = [x.strip() for x in line.split(",")]
                elems[int(p[1])] = (int(p[2]), int(p[3]), cur_mat, cur_real, cur_etype)
            continue
        if section == "*NODE":
            p = line.split()
            nodes[int(p[0])] = (float(p[1]), float(p[2]), float(p[3]))
        elif section == "*MP":
            p = line.split()
            mats[int(p[0])] = _parse_kv(" ".join(p[1:])).get("E", 0.0)
        elif section == "*R":
            p = line.split()
            reals[int(p[0])] = _parse_kv(" ".join(p[1:]))
        elif section == "*BOUNDARY":
            p = line.split()
            nid = int(p[0])
            spec = p[1]
            if "-" in spec:
                a, b = (int(x) for x in spec.split("-", 1))
                dofs = range(a, b + 1)
            else:
                dofs = [int(spec)]
            for dof in dofs:
                bounds.append((nid, dof, 0.0))
        elif section == "*ELEMENT_LOAD":
            p = line.split()
            rng, direction, q1, q2 = p[0], p[1].upper(), float(p[2]), float(p[3])
            lo, hi = (int(x) for x in rng.split("-", 1)) if "-" in rng else (int(rng), int(rng))
            for eid in range(lo, hi + 1):
                loads.setdefault(eid, []).append((direction, q1, q2))
        elif section == "*END":
            break
    return {"nodes": nodes, "mats": mats, "reals": reals, "elems": elems,
            "bounds": bounds, "loads": loads}


def _local_k(L: float, E: float, G: float, A: float, IY: float, IZ: float, J: float) -> list[list[float]]:
    """12×12 局部坐标梁刚度（DOF: u,v,w,rx,ry,rz × i/j）。"""
    k = [[0.0] * 12 for _ in range(12)]
    ea = E * A / L
    gj = G * J / L
    k[0][0] = k[6][6] = ea
    k[0][6] = k[6][0] = -ea
    k[3][3] = k[9][9] = gj
    k[3][9] = k[9][3] = -gj
    # 竖向弯曲（绕 y，ry=-dw/dx）
    ky = E * IY / L ** 3
    iy = [(2, 4, 8, 10)]
    blocks_y = [
        (12.0, -6 * L, -12.0, -6 * L),
        (-6 * L, 4 * L ** 2, 6 * L, 2 * L ** 2),
        (-12.0, 6 * L, 12.0, 6 * L),
        (-6 * L, 2 * L ** 2, 6 * L, 4 * L ** 2),
    ]
    for i, di in enumerate(iy[0]):
        for j, dj in enumerate(iy[0]):
            k[di][dj] += ky * blocks_y[i][j]
    # 横向弯曲（绕 z，rz=dv/dx）
    kz = E * IZ / L ** 3
    iz = (1, 5, 7, 11)
    blocks_z = [
        (12.0, 6 * L, -12.0, 6 * L),
        (6 * L, 4 * L ** 2, -6 * L, 2 * L ** 2),
        (-12.0, -6 * L, 12.0, -6 * L),
        (6 * L, 2 * L ** 2, -6 * L, 4 * L ** 2),
    ]
    for i, di in enumerate(iz):
        for j, dj in enumerate(iz):
            k[di][dj] += kz * blocks_z[i][j]
    return k


def _local_loads(L: float, q_local: tuple[float, float, float]) -> list[float]:
    """均布荷载一致节点荷载向量（局部坐标：q 为 N/m，向 +x/+y/+z）。"""
    qx, qy, qz = q_local
    f = [0.0] * 12
    f[0] = qx * L / 2
    f[6] = qx * L / 2
    f[1] = qy * L / 2
    f[5] = qy * L ** 2 / 12
    f[7] = qy * L / 2
    f[11] = -qy * L ** 2 / 12
    f[2] = qz * L / 2
    f[4] = -qz * L ** 2 / 12
    f[8] = qz * L / 2
    f[10] = qz * L ** 2 / 12
    return f


def _solve_linear(a: list[list[float]], b: list[float]) -> list[float]:
    n = len(b)
    aug = [list(row) + [b[i]] for i, row in enumerate(a)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(aug[r][col]))
        if abs(aug[piv][col]) < 1e-30:
            raise ValueError("独立刚度矩阵奇异")
        aug[col], aug[piv] = aug[piv], aug[col]
        d = aug[col][col]
        for j in range(col, n + 1):
            aug[col][j] /= d
        for r in range(n):
            if r == col:
                continue
            fac = aug[r][col]
            if fac:
                for j in range(col, n + 1):
                    aug[r][j] -= fac * aug[col][j]
    return [aug[i][n] for i in range(n)]


def solve_frame(model: ModelSpec3D) -> dict:
    """独立 3D 梁直接刚度求解器（只读 ModelSpec3D.to_dat() 文本）。"""
    f = _parse_dat(model.to_dat(compact=False))
    nodes, mats, reals, elems = f["nodes"], f["mats"], f["reals"], f["elems"]
    nids = sorted(nodes)
    idx = {(nid, dof): 6 * i + dof - 1 for i, nid in enumerate(nids) for dof in range(1, 7)}
    ndof = 6 * len(nids)
    # 力矩平衡统一以约束节点几何中心为原点：与节点编号无关
    fixed_nodes = sorted({nid for nid, _, _ in f["bounds"]})
    if not fixed_nodes:
        raise ValueError("独立刚度模型缺少边界约束")
    origin = tuple(sum(nodes[nid][k] for nid in fixed_nodes) / len(fixed_nodes)
                   for k in range(3))
    K = [[0.0] * ndof for _ in range(ndof)]
    F = [0.0] * ndof
    applied_force = [0.0, 0.0, 0.0]
    applied_moment = [0.0, 0.0, 0.0]
    for eid, (n1, n2, mid, rid, _) in elems.items():
        x1, y1, z1 = nodes[n1]
        x2, y2, z2 = nodes[n2]
        dx, dy, dz = x2 - x1, y2 - y1, z2 - z1
        L = math.sqrt(dx * dx + dy * dy + dz * dz)
        c, s = dx / L, dy / L
        E, r = mats[mid], reals[rid]
        kl = _local_k(L, E, r.get("G", 0.0), r["A"], r["IY"], r["IZ"], r.get("J", 0.0))
        T = [[0.0] * 12 for _ in range(12)]
        for blk in (0, 6):
            T[blk + 0][blk + 0] = c
            T[blk + 0][blk + 1] = s
            T[blk + 1][blk + 0] = -s
            T[blk + 1][blk + 1] = c
            T[blk + 2][blk + 2] = 1.0
            T[blk + 3][blk + 3] = c
            T[blk + 3][blk + 4] = s
            T[blk + 4][blk + 3] = -s
            T[blk + 4][blk + 4] = c
            T[blk + 5][blk + 5] = 1.0
        kg = [[sum(T[p][i] * kl[p][q] * T[q][o] for p in range(12) for q in range(12))
               for o in range(12)] for i in range(12)]
        dofs = [idx[(n1, d)] for d in range(1, 7)] + [idx[(n2, d)] for d in range(1, 7)]
        for i in range(12):
            for j in range(12):
                K[dofs[i]][dofs[j]] += kg[i][j]
        # 单元荷载：全局 GX/GY/GZ → 局部方向
        for direction, q1, q2 in f["loads"].get(eid, []):
            if direction not in ("GX", "GY", "GZ"):
                raise ValueError(f"独立守卫仅支持全局均布荷载：{direction}")
            qm = (q1 + q2) / 2.0
            basis = {"GX": (1, 0, 0), "GY": (0, 1, 0), "GZ": (0, 0, 1)}[direction]
            q = (qm * basis[0], qm * basis[1], qm * basis[2])
            ql = (c * q[0] + s * q[1], -s * q[0] + c * q[1], q[2])
            fl = _local_loads(L, ql)
            fg = [sum(T[p][i] * fl[p] for p in range(12)) for i in range(12)]
            for i in range(12):
                F[dofs[i]] += fg[i]
            applied_force = [applied_force[k] + q[k] * L for k in range(3)]
            mx = ((x1 + x2) / 2 - origin[0], (y1 + y2) / 2 - origin[1], (z1 + z2) / 2 - origin[2])
            qL = (q[0] * L, q[1] * L, q[2] * L)
            cross = (mx[1] * qL[2] - mx[2] * qL[1],
                     mx[2] * qL[0] - mx[0] * qL[2],
                     mx[0] * qL[1] - mx[1] * qL[0])
            applied_moment = [applied_moment[k] + cross[k] for k in range(3)]
    fixed = sorted({idx[(nid, dof)] for nid, dof, _ in f["bounds"]})
    free = [i for i in range(ndof) if i not in set(fixed)]
    d = [0.0] * ndof
    sub = [[K[i][j] for j in free] for i in free]
    sol = _solve_linear(sub, [F[i] for i in free])
    for i, v in zip(free, sol):
        d[i] = v
    R = [sum(K[i][j] * d[j] for j in range(ndof)) - F[i] for i in range(ndof)]
    react_force = [0.0, 0.0, 0.0]
    react_moment = [0.0, 0.0, 0.0]
    for nid, dof, _ in f["bounds"]:
        g = idx[(nid, dof)]
        if dof <= 3:
            react_force[dof - 1] += R[g]
        else:
            react_moment[dof - 4] += R[g]
        if dof <= 3:
            rvec = (nodes[nid][0] - origin[0], nodes[nid][1] - origin[1],
                    nodes[nid][2] - origin[2])
            fv = [0.0, 0.0, 0.0]
            fv[dof - 1] = R[g]
            react_moment[0] += rvec[1] * fv[2] - rvec[2] * fv[1]
            react_moment[1] += rvec[2] * fv[0] - rvec[0] * fv[2]
            react_moment[2] += rvec[0] * fv[1] - rvec[1] * fv[0]
    return {
        "idx": idx, "nodes": nodes, "nids": nids, "d": d, "R": R,
        "react_force": react_force, "react_moment": react_moment,
        "applied_force": applied_force, "applied_moment": applied_moment,
    }


def dof_val(sol: dict, nid: int, dof: int) -> float:
    return sol["d"][sol["idx"][(nid, dof)]]


def reac_val(sol: dict, nid: int, dof: int) -> float:
    return sol["R"][sol["idx"][(nid, dof)]]


def equilibrium_ok(sol: dict) -> bool:
    return (vec_close([sol["react_force"][i] + sol["applied_force"][i] for i in range(3)],
                      [0.0, 0.0, 0.0], atol=1e-6)
            and vec_close([sol["react_moment"][i] + sol["applied_moment"][i] for i in range(3)],
                          [0.0, 0.0, 0.0], atol=1e-4))


# ---------------------------------------------------------------- 变换守卫
def unit_guards(base: ModelSpec3D, ref: dict) -> None:
    print("\n[1] 单位制缩放（长度/力独立换基）")
    s_l, s_f = 12.5, 3.7
    scaled = transform_units(base, s_l, s_f)
    sol = solve_frame(scaled)
    tip = max(scaled.nodes, key=lambda nd: nd.x).id
    root = min(scaled.nodes, key=lambda nd: nd.x).id
    check("闭式解锚点：基准悬臂端挠度与理论解一致",
          close(dof_val(ref, max(ref["nodes"], key=lambda i: ref["nodes"][i][0]), 3),
                -2.0e4 * 12.0 ** 4 / (8 * 2.06e11 * 8e-4), rtol=1e-9))
    check("位移 ×sL、转角不变",
          close(dof_val(sol, tip, 3), dof_val(ref, max(ref["nodes"], key=lambda i: ref["nodes"][i][0]), 3) * s_l)
          and close(dof_val(sol, tip, 5), dof_val(ref, max(ref["nodes"], key=lambda i: ref["nodes"][i][0]), 5)))
    check("反力合力 ×sF、反力矩 ×sF·sL",
          vec_close(sol["react_force"], [v * s_f for v in ref["react_force"]])
          and vec_close(sol["react_moment"], [v * s_f * s_l for v in ref["react_moment"]]))
    check("缩放后整体平衡仍成立", equilibrium_ok(sol))
    # 负向突变：漏缩放 E 必须被检出
    broken = transform_units(base, s_l, s_f)
    broken.materials[0].E = base.materials[0].E
    bad = solve_frame(broken)
    check("负向突变：漏缩放弹性模量 E 会被检出",
          not close(dof_val(bad, tip, 3), dof_val(sol, tip, 3), rtol=1e-6))
    check("负向突变中根节点映射一致", root == min(bad["nodes"]))


def translation_guards(base: ModelSpec3D, ref: dict) -> None:
    print("\n[2] 整体平移")
    shift = (37.5, -12.25, 8.75)
    moved = transform_translate(base, shift)
    sol = solve_frame(moved)
    tip = max(moved.nodes, key=lambda nd: nd.x).id
    root = min(moved.nodes, key=lambda nd: nd.x).id
    ref_tip = max(ref["nodes"], key=lambda i: ref["nodes"][i][0])
    check("平移不产生附加位移/转角/反力",
          vec_close([dof_val(sol, tip, d) for d in range(1, 7)],
                    [dof_val(ref, ref_tip, d) for d in range(1, 7)])
          and vec_close(sol["react_force"], ref["react_force"])
          and vec_close(sol["react_moment"], ref["react_moment"]))
    check("平移后节点绝对坐标正确且平衡成立",
          close(sol["nodes"][tip][2], ref["nodes"][ref_tip][2] + shift[2])
          and close(sol["nodes"][root][0], shift[0]) and equilibrium_ok(sol))


def rotation_guards(base: ModelSpec3D, ref: dict) -> None:
    print("\n[3] 整体旋转（几何与水平荷载同步旋转）")
    for deg in (90.0, 37.0):
        th = math.radians(deg)
        c, s = math.cos(th), math.sin(th)
        rot = transform_rotate(base, deg)
        sol = solve_frame(rot)
        tip = max(rot.nodes, key=lambda nd: nd.x * c + nd.y * s).id
        ref_tip = max(ref["nodes"], key=lambda i: ref["nodes"][i][0])
        u, v, w = (dof_val(ref, ref_tip, d) for d in (1, 2, 3))
        want_disp = [c * u - s * v, s * u + c * v, w]
        rx, ry, rz = (dof_val(ref, ref_tip, d) for d in (4, 5, 6))
        want_rot = [c * rx - s * ry, s * rx + c * ry, rz]
        check(f"旋转 {deg:g}°：端部位移与转角向量同步旋转",
              vec_close([dof_val(sol, tip, d) for d in (1, 2, 3)], want_disp)
              and vec_close([dof_val(sol, tip, d) for d in (4, 5, 6)], want_rot))
        rf, rm = ref["react_force"], ref["react_moment"]
        check(f"旋转 {deg:g}°：反力与反力矩同步旋转且平衡成立",
              vec_close(sol["react_force"], [c * rf[0] - s * rf[1], s * rf[0] + c * rf[1], rf[2]])
              and vec_close(sol["react_moment"], [c * rm[0] - s * rm[1], s * rm[0] + c * rm[1], rm[2]])
              and equilibrium_ok(sol))
    # 带水平荷载的旋转：只转几何不转荷载必须被抓出
    mixed = cantilever(qx=5.0e3, qz=-2.0e4)
    ref_m = solve_frame(mixed)
    rot_ok = transform_rotate(mixed, 90.0)
    sol_ok = solve_frame(rot_ok)
    rot_bad = transform_rotate(mixed, 90.0, rotate_loads=False)
    sol_bad = solve_frame(rot_bad)
    tip_ok = max(rot_ok.nodes, key=lambda nd: nd.y).id
    tip_bad = max(rot_bad.nodes, key=lambda nd: nd.y).id
    ref_tip = max(ref_m["nodes"], key=lambda i: ref_m["nodes"][i][0])
    check("水平+竖向组合荷载下旋转 90° 后竖向响应不变",
          close(dof_val(sol_ok, tip_ok, 3), dof_val(ref_m, ref_tip, 3)))
    check("负向突变：漏旋转水平荷载向量会被检出",
          not close(dof_val(sol_bad, tip_bad, 1), dof_val(sol_ok, tip_ok, 1), rtol=1e-6))


def renumber_guards(base: ModelSpec3D, ref: dict) -> None:
    print("\n[4] 节点与单元重编号")
    renum, nmap = transform_renumber(base)
    sol = solve_frame(renum)
    old_tip = max(ref["nodes"], key=lambda i: ref["nodes"][i][0])
    new_tip = nmap[old_tip]
    check("重编号后端点位移/转角逐位不变",
          vec_close([dof_val(sol, new_tip, d) for d in range(1, 7)],
                    [dof_val(ref, old_tip, d) for d in range(1, 7)]))
    check("重编号后反力、平衡与总荷载不变",
          vec_close(sol["react_force"], ref["react_force"])
          and vec_close(sol["react_moment"], ref["react_moment"])
          and vec_close(sol["applied_force"], ref["applied_force"])
          and equilibrium_ok(sol))
    broken, _ = transform_renumber(base, drop_boundary_update=True)
    try:
        bad = solve_frame(broken)
        detected = (not vec_close(bad["react_force"], ref["react_force"], rtol=1e-6)
                    or not close(dof_val(bad, new_tip, 3), dof_val(ref, old_tip, 3), rtol=1e-6))
    except ValueError:
        detected = True  # 约束丢失导致奇异，同样被守卫拒绝
    check("负向突变：漏改约束节点编号会被检出", detected)


def superposition_guards() -> None:
    print("\n[5] 线性叠加与荷载反号")
    a = cantilever(qx=0.0, qz=-1.2e4)
    b = cantilever(qx=6.0e3, qz=-0.8e4)
    ab = cantilever(qx=6.0e3, qz=-2.0e4)
    sa, sb, sab = solve_frame(a), solve_frame(b), solve_frame(ab)
    tip = max(sa["nodes"], key=lambda i: sa["nodes"][i][0])
    check("A+B 位移 = A + B（三向平移与转角）",
          vec_close([dof_val(sab, tip, d) for d in range(1, 7)],
                    [dof_val(sa, tip, d) + dof_val(sb, tip, d) for d in range(1, 7)]))
    check("A+B 反力 = A + B 且整体平衡",
          vec_close(sab["react_force"], [sa["react_force"][i] + sb["react_force"][i] for i in range(3)])
          and vec_close(sab["react_moment"], [sa["react_moment"][i] + sb["react_moment"][i] for i in range(3)])
          and equilibrium_ok(sab))
    neg = cantilever(qx=0.0, qz=+1.2e4)
    sneg = solve_frame(neg)
    check("荷载反号 → 位移与反力反号",
          vec_close([dof_val(sneg, tip, d) for d in range(1, 7)],
                    [-dof_val(sa, tip, d) for d in range(1, 7)]))


def refinement_guards(base: ModelSpec3D, ref: dict) -> None:
    print("\n[6] 网格加密（每单元一分为 k，结构不变）")
    L, E, IY, qz = 12.0, 2.06e11, 8e-4, -2.0e4
    exact_tip = qz * L ** 4 / (8 * E * IY)
    exact_root_m = qz * L ** 2 / 2
    ref_tip = max(ref["nodes"], key=lambda i: ref["nodes"][i][0])
    for k in (2, 3):
        fine = transform_refine(base, k)
        sol = solve_frame(fine)
        tip = max(fine.nodes, key=lambda nd: nd.x).id
        check(f"加密 ×{k}：单元数 ×{k}、荷载总量与闭式解不变",
              len(fine.elements) == len(base.elements) * k
              and close(dof_val(sol, tip, 3), exact_tip, rtol=1e-9)
              and close(dof_val(sol, tip, 3), dof_val(ref, ref_tip, 3), rtol=1e-9)
              and close(sol["react_moment"][1], exact_root_m, rtol=1e-9)
              and vec_close(sol["applied_force"], ref["applied_force"])
              and equilibrium_ok(sol))


def kernel_guards(transforms: list[tuple[str, ModelSpec3D]]) -> None:
    print("\n[7] 真内核逐变换对拍（无内核时 SKIP）")
    if not F.fem_eigen_3d_available():
        print("  SKIP  未检出 FEM-Eigen 3D 内核（离线独立求解器校验已全跑）")
        return
    from bridgestudio.solve.solver_3d import solve as solve_3d
    with tempfile.TemporaryDirectory(prefix="bs_deform_") as td:
        td = Path(td)
        outs: dict[str, dict] = {}
        for label, model in transforms:
            res = solve_3d(model, out_dir=td / label, dat_name=f"{label}.dat")
            tip_node = max(model.nodes, key=lambda nd: nd.x).id
            w = res.final_disp.get((tip_node, 3))
            ok = res.ok and w is not None and math.isfinite(w)
            check(f"真内核 {label} 求解成功并给出端挠度", ok, str(w))
            if ok:
                outs[label] = {"w": float(w)}
        base = outs.get("base")
        if base is None:
            return
        for label, expected_factor in (("unit_scale", 12.5), ("translate", 1.0),
                                       ("rotate90", 1.0), ("renumber", 1.0),
                                       ("refine", 1.0)):
            got = outs.get(label)
            if got is None:
                continue
            check(f"真内核 {label} 端挠度缩放 ×{expected_factor:g}",
                  close(got["w"], base["w"] * expected_factor, rtol=2e-5))


def main() -> int:
    base = cantilever()
    ref = solve_frame(base)
    check("基准模型独立求解器整体平衡", equilibrium_ok(ref))
    unit_guards(base, ref)
    translation_guards(base, ref)
    rotation_guards(base, ref)
    renumber_guards(base, ref)
    superposition_guards()
    refinement_guards(base, ref)
    transforms = [
        ("base", base),
        ("unit_scale", transform_units(base, 12.5, 3.7)),
        ("translate", transform_translate(base, (37.5, -12.25, 8.75))),
        ("rotate90", transform_rotate(base, 90.0)),
        ("renumber", transform_renumber(base)[0]),
        ("refine", transform_refine(base, 2)),
    ]
    kernel_guards(transforms)
    n_pass = sum(ok for _, ok, _ in CHECKS)
    print(f"\n汇总: {n_pass}/{len(CHECKS)} PASS")
    return 0 if n_pass == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
