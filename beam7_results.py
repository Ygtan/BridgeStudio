#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""BEAM7 七自由度梁结果闭环（BridgeStudio 侧，不改 FEM-Eigen 内核）。

FEM-Eigen 的 ``example_3d_report.exe`` 已经能输出：
- 每个 BEAM7 节点的 7 个自由度（第 7 个是翘曲率 φ=dθx/dx）；
- 每个 BEAM7 单元 i 端的 ``N/Vy/Vz/T/My/Mz/B``，其中 B 是双力矩。

但主线 ``example_3d_grillage.exe`` 的 summary 不含 B，BridgeStudio 的结果层
此前也只保留前 6 个自由度。本模块把**内核已有的**结果接成结构化表、CSV
与 Markdown；不伪造内核尚不存在的翘曲正应力/剪应力、也不拆分约束扭矩。

对标边界：Midas 的普通 BEAM 是 6DOF，BridgeStudio 的 MCT 导出也把 BEAM7
有损映射为 BEAM 并告警丢失 IW。因此 Midas 只比 6DOF 共有子集；φ 与 B 是
FEM-only 结果，不能写成已在 Midas 对拍通过。
"""
from __future__ import annotations

import csv
import math
import subprocess
from pathlib import Path
from typing import Any

from fem_eigen_export import FEM_EIGEN_DIR
from model_spec_3d import (Boundary3D, Element3D, ElemTypeDef3D, Material3D,
                           ModelSpec3D, NodalLoad3D, Node3D, RealConst3D,
                           Stage3D)

# FEM-Eigen 冻结回归算例 verify_3d_beam7 的参数与闭式口径
E_TORSION = 2.06e11
G_TORSION = 7.9e10
L_TORSION = 5.0
A_TORSION = 0.18
IY_TORSION = 0.4
IZ_TORSION = 0.6
J_TORSION = 0.3
IW_TORSION = 0.05
T_TORSION = 1.0e5

REPORT_EXE_CANDIDATES = [
    (FEM_EIGEN_DIR / "build" / "example_3d_report.exe") if FEM_EIGEN_DIR else None,
]

BOUNDARY_NOTE = (
    "仅闭合 FEM-Eigen 已输出的第 7 自由度 φ 与双力矩 B；"
    "内核不输出翘曲正应力/剪应力，也不把约束扭矩拆成 T_sv/T_w。"
    "Midas 普通 BEAM 为 6DOF，只比 6DOF 共有子集，φ/B 不是 Midas 已对拍项。"
)


def report_exe() -> Path:
    for p in REPORT_EXE_CANDIDATES:
        if p is not None and p.is_file():
            return p
    raise FileNotFoundError(
        "未找到 FEM-Eigen 报告器 example_3d_report.exe，"
        f"期望目录: {FEM_EIGEN_DIR}（可用环境变量 FEM_EIGEN_DIR 指定）")


def available() -> bool:
    return any(p is not None and p.is_file() for p in REPORT_EXE_CANDIDATES)


def _build_beam7(
    *, n_elem: int, load_dof: int, load_value: float,
    title: str,
) -> ModelSpec3D:
    if n_elem < 1:
        raise ValueError("n_elem 必须 >= 1")
    dx = L_TORSION / n_elem
    nodes = [Node3D(id=i + 1, x=dx * i, y=0.0, z=0.0)
             for i in range(n_elem + 1)]
    # 两段荷载都要有：example_3d_report 只读顶层 *CLOAD，
    # example_3d_grillage 只读 *STAGE_LOAD。with_top_loads_from_stages()
    # 对单阶段一次成桥模型双写同一组荷载，两个入口各读各的、不重复计入。
    base = ModelSpec3D(
        title=title,
        nodes=nodes,
        materials=[Material3D(id=1, E=E_TORSION, dens=0.0)],
        reals=[RealConst3D(id=1, A=A_TORSION, IY=IY_TORSION, IZ=IZ_TORSION,
                           J=J_TORSION, G=G_TORSION, IW=IW_TORSION)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM7", mat=1, real=1)],
        elements=[Element3D(id=i + 1, etype=1, n1=i + 1, n2=i + 2)
                  for i in range(n_elem)],
        boundaries=[Boundary3D(node=1, dofs=(1, 7), value=0.0)],
        stages=[Stage3D(id=1, loads=[
            NodalLoad3D(node=n_elem + 1, dof=load_dof, value=load_value)])],
    )
    return base.with_top_loads_from_stages()


def build_beam7_torsion(n_elem: int = 50) -> ModelSpec3D:
    """根部固定（含 φ）、自由端施加 T=100 kN·m 的约束扭转算例。"""
    return _build_beam7(n_elem=n_elem, load_dof=4, load_value=T_TORSION,
                        title="BEAM7 约束扭转（φ/B 结果闭环）")


def build_beam7_bending(n_elem: int = 10) -> ModelSpec3D:
    """同截面竖向悬臂梁：BEAM7 在纯弯曲下退化为 6DOF，可用于 Midas 子集对拍。"""
    return _build_beam7(n_elem=n_elem, load_dof=3, load_value=-1.0e4,
                        title="BEAM7 竖向弯曲（Midas 6DOF 可比子集）")


def parse_report(path: str | Path) -> dict[str, Any]:
    """解析 ``example_3d_report.exe`` 的 ``*.report.txt``。

    返回 ``{"node_dof": {node: [d1..d7]}, "element": {elem: {...}},
    "n_dof": 7, "has_bimoment": bool}``。BEAM7 单元必须写出 B；
    缺 B 时 ``has_bimoment=False``，绝不补零冒充已输出。
    """
    text = Path(path).read_text(encoding="utf-8", errors="replace")
    node_dof: dict[int, list[float]] = {}
    element: dict[int, dict[str, Any]] = {}
    section = ""
    import re
    re_kv = re.compile(r"([A-Za-z][A-Za-z0-9_]*)=(\S+)")

    for raw in text.splitlines():
        line = raw.strip()
        if not line:
            continue
        if line.startswith("节点位移"):
            section = "disp"
            continue
        if line.startswith("单元内力"):
            section = "elem"
            continue
        if line.startswith("#"):
            continue
        if section == "disp":
            parts = line.split()
            if len(parts) < 2:
                continue
            try:
                node_dof[int(parts[0])] = [float(x) for x in parts[1:]]
            except ValueError:
                continue
        elif section == "elem":
            parts = line.split(None, 2)
            if len(parts) < 3 or parts[1] != "BEAM7":
                continue
            vals: dict[str, Any] = {"type": "BEAM7"}
            for key, value in re_kv.findall(parts[2]):
                try:
                    vals[key] = float(value)
                except ValueError:
                    continue
            if vals:
                element[int(parts[0])] = vals

    has_b = bool(element) and all("B" in v for v in element.values())
    n_dof = max((len(v) for v in node_dof.values()), default=0)
    return {
        "node_dof": node_dof,
        "element": element,
        "n_dof": n_dof,
        "has_bimoment": has_b,
    }


def solve_beam7(model: ModelSpec3D, out_dir: str | Path,
                dat_name: str = "beam7.dat") -> dict[str, Any]:
    """导出 .dat → 调 example_3d_report.exe → 解析 7DOF/B 结果。"""
    exe = report_exe()
    out = Path(out_dir).resolve()
    out.mkdir(parents=True, exist_ok=True)
    dat = (out / dat_name).resolve()
    dat.write_text(model.to_dat(), encoding="utf-8")
    proc = subprocess.run([str(exe), str(dat)], capture_output=True, text=True,
                          encoding="utf-8", errors="replace",
                          cwd=str(out), timeout=120)
    if proc.returncode != 0:
        raise RuntimeError(
            f"FEM-Eigen BEAM7 报告器求解失败 (code={proc.returncode}):\n"
            f"{proc.stdout}\n{proc.stderr}")
    report = dat.with_suffix(".report.txt")
    if not report.is_file():
        raise RuntimeError(f"求解器未产出 report: {report}")
    parsed = parse_report(report)
    parsed["dat"] = dat
    parsed["report"] = report
    return parsed


def constrained_twist_exact(
    g: float, j: float, iw: float, length: float, torque: float,
    e: float = E_TORSION,
) -> float:
    """约束扭转闭式：θ(L)=TL/(GJ)·[1−tanh(λL)/(λL)]，λ=√(GJ/(EIw))。"""
    if not (e > 0 and g > 0 and j > 0 and iw > 0 and length > 0):
        raise ValueError("闭式锚点要求 E/G/J/Iw/L 均为正")
    lam = math.sqrt(g * j / (e * iw))
    lam_l = lam * length
    return torque * length / (g * j) * (1.0 - math.tanh(lam_l) / lam_l)


def warping_dof_rows(parsed: dict[str, Any]) -> list[list[Any]]:
    return [[node, vals[6] if len(vals) > 6 else "—"]
            for node, vals in sorted(parsed.get("node_dof", {}).items())]


def bimoment_rows(parsed: dict[str, Any]) -> list[list[Any]]:
    rows: list[list[Any]] = []
    for elem, vals in sorted(parsed.get("element", {}).items()):
        if "B" not in vals:
            continue
        rows.append([elem, vals.get("T", 0.0), vals["B"]])
    return rows


def tables(parsed: dict[str, Any]) -> dict[str, dict[str, Any]]:
    """与 SolveResult.tables() 同形状的两张 BEAM7 明细表。"""
    out: dict[str, dict[str, Any]] = {}
    wrows = warping_dof_rows(parsed)
    if wrows:
        out["beam7_warping_dof"] = {
            "title": "BEAM7 翘曲自由度 φ（第 7 DOF）",
            "note": ("φ=dθx/dx，单位 rad/m；只有 BEAM7 节点有第 7 自由度。"
                     + BOUNDARY_NOTE),
            "headers": ["节点", "φ (rad/m)"],
            "rows": wrows,
        }
    brows = bimoment_rows(parsed)
    if brows:
        out["beam7_bimoment"] = {
            "title": "BEAM7 双力矩 B（单元 i 端）",
            "note": ("B 单位 N·m；T 为内核输出的总扭矩，不是翘曲分项 T_w。"
                     + BOUNDARY_NOTE),
            "headers": ["单元", "T (N·m)", "B (N·m)"],
            "rows": brows,
        }
    return out


def result_markdown(parsed: dict[str, Any]) -> str:
    lines = ["# BEAM7 七自由度梁结果", "", BOUNDARY_NOTE, ""]
    for key, tb in tables(parsed).items():
        lines += [f"## {tb['title']}", "",
                  "| " + " | ".join(tb["headers"]) + " |",
                  "| " + " | ".join("---" for _ in tb["headers"]) + " |"]
        for row in tb["rows"]:
            lines.append("| " + " | ".join(_fmt_cell(x) for x in row) + " |")
        lines += ["", tb["note"], ""]
    return "\n".join(lines)


def _fmt_cell(value: Any) -> str:
    if isinstance(value, float):
        return f"{value:.10g}"
    return str(value)


def write_files(parsed: dict[str, Any], out_dir: str | Path) -> dict[str, Path]:
    out = Path(out_dir).resolve()
    out.mkdir(parents=True, exist_ok=True)
    paths: dict[str, Path] = {}
    tb = tables(parsed)

    if "beam7_warping_dof" in tb:
        p = out / "beam7_nodal_dof.csv"
        with p.open("w", newline="", encoding="utf-8-sig") as fh:
            w = csv.writer(fh)
            w.writerow(tb["beam7_warping_dof"]["headers"])
            w.writerows(tb["beam7_warping_dof"]["rows"])
        paths["warping_dof"] = p
    if "beam7_bimoment" in tb:
        p = out / "beam7_element_force.csv"
        with p.open("w", newline="", encoding="utf-8-sig") as fh:
            w = csv.writer(fh)
            w.writerow(tb["beam7_bimoment"]["headers"])
            w.writerows(tb["beam7_bimoment"]["rows"])
        paths["bimoment"] = p
    p = out / "beam7_report.md"
    p.write_text(result_markdown(parsed), encoding="utf-8")
    paths["markdown"] = p
    return paths


if __name__ == "__main__":
    model = build_beam7_torsion()
    print("BEAM7 结果链自检:", model.stats())
    if not available():
        print("未找到 example_3d_report.exe，跳过真跑")
        raise SystemExit(0)
    res = solve_beam7(model, out_dir="out/beam7_selfcheck")
    exact = constrained_twist_exact(
        g=G_TORSION, j=J_TORSION, iw=IW_TORSION,
        length=L_TORSION, torque=T_TORSION)
    last = max(res["node_dof"])
    theta = res["node_dof"][last][3]
    print(f"节点数={len(res['node_dof'])}, 单元数={len(res['element'])}, "
          f"DOF={res['n_dof']}, B={res['has_bimoment']}")
    print(f"θ(L)={theta:.10g}, 闭式={exact:.10g}, "
          f"相对误差={abs(theta - exact) / abs(exact):.3e}")
    for key, path in write_files(res, "out/beam7_selfcheck").items():
        print(f"{key}: {path}")
