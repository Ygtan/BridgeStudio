#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Midas /db 快照 → cable_solver.exe 的 L0 落位适配器。

为什么需要这一层
----------------
``fem_midas_transfer.py`` 把 Midas ``NON_LEN`` 还原成 FEM 绝对无应力长 L0，
但放在独立的 ``CableLength`` 字典里；``ModelSpec3D.to_dat()`` 的单元行
``extra`` 只支持 K0Y/K0Z/SK/SM 等，不写 L0/W。而内核 ``cable_solver.exe``
在 ``MODE=STATIC`` 下从**单元级覆盖** ``*EN,id,n1,n2 W=<N/m> L0=<m>`` 读
每根索的无应力长与自重（见 fem_3d.hpp 的 ``e.L0`` / ``e.w`` 解析），
截面级 ``*R L0=`` 是全截面共用、不具备逐索分辨力。

本模块只做**落位**：把转换层还原的逐索 L0 与由 Midas 材料容重算出的逐索 W
写进 cable_solver 能直接读的 .dat。不侵入内核、不改转换层既有 API、
不宣称 FEM↔Midas 位移 PASS。

口径
----
* ``convention`` 必须显式传。Wizard 回读是 ``ABS_LENGTH``（绝对米），
  官方 API 写入是 ``LU_RATIO``（0.5~1.5），两者差一个 chord 因子。
* 索自重 ``W = DEN × 9806.65 × A``（N/m）：Midas ``DEN`` 在 tonf-m 制下
  是 tonf/m³，乘 TONF_TO_N 得 N/m³，再乘截面面积 A（m²）。
* ``MODE=STATIC`` 不写 ``*SUSP_BRIDGE``：一旦写了悬索段，内核会走
  ``formFindSuspension`` 找形（L0 是输出而非输入），且明确拒绝 STATIC。
  这里要的是"给定 L0 求几何非线性平衡"，所以走普通索结构静态分支。

用法::

    from midas_cable_solver_adapter import wizard_db_to_cable_dat
    info = wizard_db_to_cable_dat(
        "out/susp_gui_fem/wizard_api", "out/susp_gui_fem/wizard_static.dat",
        convention=NonLenConvention.ABS_LENGTH)
    # 然后用 fem_eigen_cable.solve_cable_bridge 或直接跑 cable_solver.exe
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_BS_ROOT = _Path(__file__).resolve().parents[2]
if str(_BS_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_BS_ROOT))
del _sys, _Path, _BS_ROOT
import json
import math
import sys
from pathlib import Path
from typing import Any

from fem_midas_transfer import (
    NonLenConvention, TONF_TO_N, midas_db_to_fem,
)

__all__ = ["wizard_db_to_cable_dat", "AdapterReport"]


class AdapterReport(dict):
    """返回字典的轻量包装，``ok`` 与统计信息便于脚本判读。"""

    @property
    def ok(self) -> bool:
        return bool(self.get("ok"))


def _fmt(v: float) -> str:
    x = float(v)
    if not math.isfinite(x):
        raise ValueError(f"非有限数 {v!r}")
    return f"{x:.12g}"


def wizard_db_to_cable_dat(db_dir: str | Path, out_dat: str | Path, *,
                           convention: NonLenConvention = NonLenConvention.ABS_LENGTH,
                           material_unit: str = "TONF_M2",
                           selfweight: bool = True,
                           nlsteps: int = 20,
                           newton: int = 30,
                           maxiter: int = 40,
                           tol: float = 1e-6,
                           deckload_n: float = 0.0,
                           deckload_dofs: tuple[int, ...] = (3,)) -> AdapterReport:
    """Midas ``/db`` JSON 目录 → ``cable_solver.exe`` 可直接跑的 .dat。

    ``deckload_n`` 可选：把桥梁恒载合计（N）平均分到非索支承节点外的
    全部节点指定自由度上，模拟 Wizard"自重"工况里梁/塔的自重 contribution。
    默认 0——因为 /db 快照不含梁塔单元，也不含 CNLD，不能凭空造荷载；
    真要显式加载须由调用方给出总量，本模块不猜。

    返回 ``AdapterReport``：``ok``、``dat``、``n_nodes/n_elems/n_cables``、
    ``W_range``、``L0_range``、``warnings``。
    """
    db = Path(db_dir)
    out = Path(out_dat)
    out.parent.mkdir(parents=True, exist_ok=True)

    rep = midas_db_to_fem(db, convention=convention, material_unit=material_unit)
    if not rep.ok:
        return AdapterReport(ok=False, errors=list(rep.errors),
                             warnings=list(rep.warnings))
    model = rep.converted["model"]
    cables = rep.converted["cable_lengths"]
    warnings = list(rep.warnings)

    # 材料容重（tonf/m³ → N/m³），用于算索自重 W
    dens: dict[int, float] = {}
    matl_path = db / "MATL.json"
    if matl_path.is_file() and selfweight:
        raw = json.loads(matl_path.read_text(encoding="utf-8"))
        for k, v in raw.get("data", raw).get("MATL", {}).items():
            try:
                d = float(v["PARAM"][0].get("DEN", 0.0) or 0.0)
            except (KeyError, IndexError, TypeError, ValueError):
                d = 0.0
            dens[int(k)] = d
        if not any(d > 0 for d in dens.values()):
            warnings.append("MATL 无有效 DEN，索自重 W 全为 0")
    elif selfweight:
        warnings.append("缺 MATL.json，无法算索自重 W")

    etypes = {int(t.id): t for t in model.etypes}
    nodes = {int(n.id): n for n in model.nodes}
    reals = {int(r.id): r for r in model.reals}

    lines: list[str] = []
    lines.append("# Midas /db -> cable_solver STATIC：逐索 L0/W 落位（数据传递，不侵入内核）")
    lines.append("*CABLE_BRIDGE")
    lines.append("MODE=STATIC")
    lines.append(f"NLSTEPS={max(1, int(nlsteps))}")
    lines.append(f"NEWTON={max(1, int(newton))}")
    lines.append(f"MAXITER={max(1, int(maxiter))}")
    lines.append(f"TOL={_fmt(tol)}")
    lines.append("METHOD=MINENERGY")

    lines.append("*NODE")
    for i in sorted(nodes):
        n = nodes[i]
        lines.append(f"{i} {_fmt(n.x)} {_fmt(n.y)} {_fmt(n.z)}")

    lines.append("*ET")
    for tid in sorted(etypes):
        lines.append(f"{tid} CABLE")

    e_scale = TONF_TO_N if material_unit == "TONF_M2" else 1.0
    lines.append("*MP")
    for m in sorted(model.materials, key=lambda x: int(x.id)):
        lines.append(f"{m.id} E={_fmt(m.E)} DENS=7850")

    lines.append("*R")
    for rid in sorted(reals):
        r = reals[rid]
        lines.append(f"{rid} A={_fmt(r.A)} IY={_fmt(r.IY)} IZ={_fmt(r.IZ)} J={_fmt(r.J)}")

    # 单元：按 (etype, mat, real) 分组，每组写 *TYPE/*MAT/*REAL 三元组。
    # 每根索的 L0/W 逐单元覆盖（截面级 *R 无逐索分辨力）。
    w_vals: list[float] = []
    l0_vals: list[float] = []
    n_cable = 0
    groups: dict[tuple[int, int, int], list[Any]] = {}
    for e in sorted(model.elements, key=lambda x: int(x.id)):
        et = etypes[int(e.etype)]
        groups.setdefault((int(et.id), int(et.mat), int(et.real)), []).append(e)
    for (tid, mat, real), elems in sorted(groups.items()):
        lines.append(f"*TYPE,{tid}")
        lines.append(f"*MAT,{mat}")
        lines.append(f"*REAL,{real}")
        for e in elems:
            cl = cables.get(int(e.id))
            if cl is None:
                return AdapterReport(ok=False, errors=[
                    f"索单元 {e.id} 缺 CableLength"], warnings=warnings)
            extra = f" L0={_fmt(cl.L0)}"
            if selfweight:
                A = reals[real].A
                w = dens.get(mat, 0.0) * e_scale * A
                extra += f" W={_fmt(w)}"
                w_vals.append(w)
            l0_vals.append(cl.L0)
            lines.append(f"*EN,{e.id},{e.n1},{e.n2}{extra}")
            n_cable += 1

    if model.boundaries:
        lines.append("*BOUNDARY")
        for b in model.boundaries:
            a, c = b.dofs
            ds = f"{a}-{c}" if a != c else f"{a}"
            lines.append(f"{b.node} {ds}")

    # 可选：把桥梁恒载平均摊到全部节点的指定自由度（不猜，必须由调用方给）
    if deckload_n and nodes:
        per = deckload_n / len(nodes)
        lines.append("*CLOAD")
        for i in sorted(nodes):
            for d in deckload_dofs:
                lines.append(f"{i} {d} {_fmt(per)}")

    lines.append("*END")
    out.write_text("\n".join(lines) + "\n", encoding="utf-8")

    return AdapterReport(
        ok=True, dat=str(out),
        n_nodes=len(nodes), n_elems=len(model.elements), n_cables=n_cable,
        n_bounds=len(model.boundaries),
        L0_min=min(l0_vals) if l0_vals else 0.0,
        L0_max=max(l0_vals) if l0_vals else 0.0,
        W_min=min(w_vals) if w_vals else 0.0,
        W_max=max(w_vals) if w_vals else 0.0,
        convention=convention.value,
        warnings=warnings,
    )


if __name__ == "__main__":
    root = Path(__file__).resolve().parents[2]
    src = root / "out" / "susp_gui_fem" / "wizard_api"
    dst = root / "out" / "susp_gui_fem" / "wizard_static.dat"
    r = wizard_db_to_cable_dat(
        src, dst, convention=NonLenConvention.ABS_LENGTH)
    print("adapter:", "PASS" if r.ok else "FAIL")
    for k in ("dat", "n_nodes", "n_elems", "n_cables", "n_bounds",
              "L0_min", "L0_max", "W_min", "W_max", "convention"):
        if k in r:
            print(f"  {k}: {r[k]}")
    for w in r.get("warnings", []):
        print(f"  [WARN] {w}")
    for e in r.get("errors", []):
        print(f"  [ERROR] {e}")
    sys.exit(0 if r.ok else 1)
