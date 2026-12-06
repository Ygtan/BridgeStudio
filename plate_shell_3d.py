#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""板壳单元进桥梁主链：opt-in 通用板静力求解（不改内核、不写 .dat）。

FEM-Eigen 内核只有梁/杆/索/弹簧/质量，没有板壳单元。本模块复用
:mod:`plate_influence_surface` 已有的 16 自由度矩形 Kirchhoff 协调板网格
（Hermite 张量积，每节点 w/w_x/w_y/w_xy），提供**通用板静力**入口：
点荷载、均布荷载 → 挠度场 / Mx/My/Mxy / 主弯矩 / 主应力 / 支反力。

与 §34~§40 的影响面专项不同，这里是"板壳作为结构单元"的静力结果，
可挂在 ``SolveResult.plate`` 上进统一结果表与报告，供桥面板、横隔梁
局部分析使用。默认空配置不参与求解、不改既有算例、不进能力矩阵 Y/P/N。

正确性锚点：
* 四边简支均布载 Navier 解析 ``w=q·a⁴·f(ξ,η)/D``；
* 四边简支点载 Navier 双重级数（``plate_influence_surface.navier_point_deflection``）；
* 主弯矩/主应力公式复用 §39/§40 已锁的 ``principal_moments`` /
  ``stress_from_moment``。

与 Midas 本体对拍见 §45 ``midas_compare_plate_absolute.py``：FEM 与 Midas
薄板共同收敛到 Navier 解析（细网格 FEM≈Midas≈解析），**不作粗网格逐值
相等宣称**。

诚实边界：小挠度 Kirchhoff 薄板、均质各向同性、线弹性；无 Mindlin 剪切、
无板-梁耦合、无大挠度、无材料非线性；稠密刚度矩阵适合中小网格。
"""
from __future__ import annotations

from typing import Any

import numpy as np
from pydantic import BaseModel, Field, field_validator

import plate_influence_surface as pi

SCOPE_NOTE = (
    "板壳单元为 BridgeStudio 侧 opt-in 16 DOF Kirchhoff 薄板静力求解，"
    "不改 FEM-Eigen 内核、不写 .dat；与 Midas 本体以网格收敛到 Navier "
    "解析对拍，不作粗网格逐值相等宣称。"
)


class PlatePointLoad(BaseModel):
    """竖向点荷载：位置 (x,y)∈[0,a]×[0,b]，需落在网格节点上；value N，向下为负。"""

    x_m: float
    y_m: float
    value_N: float

    @field_validator("value_N")
    @classmethod
    def _nonzero(cls, v: float) -> float:
        if float(v) == 0.0:
            raise ValueError("点荷载不能为 0")
        return float(v)


class PlateShellCase(BaseModel):
    """一块规则矩形板的静力工况。

    ``edges`` 四位依次 x=0、x=a、y=0、y=b：S 简支 / C 固支 / F 自由。
    ``uniform_q_N_m2`` 为均布竖荷载（N/m²，向下为负），与点荷载可叠加。
    """

    name: str = "PLATE"
    nx: int = Field(default=8, ge=2, le=41)
    ny: int = Field(default=8, ge=2, le=41)
    a_m: float = Field(gt=0.0)
    b_m: float = Field(gt=0.0)
    thickness_m: float = Field(gt=0.0)
    E: float = Field(gt=0.0)
    nu: float = Field(default=0.3, ge=-0.49, le=0.49)
    edges: str = "SSSS"
    uniform_q_N_m2: float = 0.0
    point_loads: list[PlatePointLoad] = Field(default_factory=list)

    @field_validator("edges")
    @classmethod
    def _edges(cls, v: str) -> str:
        s = str(v).strip().upper()
        if len(s) != 4 or any(c not in "SCF" for c in s):
            raise ValueError("edges 必须是 4 位，字符仅允许 S/C/F")
        if all(c == "F" for c in s):
            raise ValueError("四边全自由存在刚体模态")
        return s

    @property
    def spec(self) -> pi.PlateSpec:
        return pi.PlateSpec(nx=self.nx, ny=self.ny, a_m=self.a_m, b_m=self.b_m,
                            thickness_m=self.thickness_m, E=self.E,
                            nu=self.nu, edges=self.edges)


def _curvatures(mesh: pi.PlateMesh, u: np.ndarray, ei: int, ej: int,
                sx: float, sy: float) -> tuple[float, float, float]:
    """单元 (ei,ej) 内 (sx,sy)∈[0,1]² 处的 κx/κy/κxy（与 B 矩阵同口径）。"""
    a = mesh.xs[ei + 1] - mesh.xs[ei]
    b = mesh.ys[ej + 1] - mesh.ys[ej]
    kxx = kyy = kxy = 0.0
    for ci, cj in ((0, 0), (1, 0), (1, 1), (0, 1)):
        vx, vx1, vx2, dx, dx1, dx2 = pi._hermite(ci, sx, a)
        vy, vy1, vy2, dy, dy1, dy2 = pi._hermite(cj, sy, b)
        base = mesh.idx(ei + ci, ej + cj)
        x2 = (vx2 / (a * a), dx2 / (a * a), vx2 / (a * a), dx2 / (a * a))
        y2 = (vy2 / (b * b), vy2 / (b * b), dy2 / (b * b), dy2 / (b * b))
        x1 = (vx1 / a, dx1 / a, vx1 / a, dx1 / a)
        y1 = (vy1 / b, vy1 / b, dy1 / b, dy1 / b)
        x0 = (vx, dx, vx, dx)
        y0 = (vy, vy, dy, dy)
        for d in range(4):
            ud = float(u[base + d])
            kxx += x2[d] * y0[d] * ud
            kyy += x0[d] * y2[d] * ud
            kxy += 2.0 * x1[d] * y1[d] * ud
    return kxx, kyy, kxy


def solve_plate_shell(case: PlateShellCase) -> dict[str, Any]:
    """求解一块板静力工况，返回结果字典（不写文件、不改内核）。"""
    mesh = pi.PlateMesh(case.spec)
    f = np.zeros(mesh.ndof)
    if case.uniform_q_N_m2:
        f += pi.uniform_load_vector(mesh, case.uniform_q_N_m2)
    for load in case.point_loads:
        i = int(round(load.x_m / case.a_m * case.nx))
        j = int(round(load.y_m / case.b_m * case.ny))
        tol = max(case.a_m, case.b_m) * 1e-9 + 1e-9
        if not (0 <= i <= case.nx and 0 <= j <= case.ny):
            raise ValueError(f"点荷载 ({load.x_m}, {load.y_m}) 超出板范围")
        if abs(mesh.xs[i] - load.x_m) > tol or abs(mesh.ys[j] - load.y_m) > tol:
            raise ValueError(f"点荷载 ({load.x_m}, {load.y_m}) 不在网格节点上；"
                             f"最近节点 ({mesh.xs[i]:g}, {mesh.ys[j]:g})")
        f[mesh.idx(i, j)] += load.value_N
    u = np.zeros(mesh.ndof)
    u[mesh.free] = np.linalg.solve(mesh.K[np.ix_(mesh.free, mesh.free)], f[mesh.free])

    # 节点挠度场 [i][j]
    w = [[float(u[mesh.idx(i, j)]) for j in range(mesh.ny_node)]
         for i in range(mesh.nx_node)]

    # 单元中心弯矩场（每单元 4 高斯点平均口径：直接取中心 κ）
    moments: list[dict[str, Any]] = []
    D = mesh.D
    nu = case.nu
    for ej in range(case.ny):
        for ei in range(case.nx):
            kxx, kyy, kxy = _curvatures(mesh, u, ei, ej, 0.5, 0.5)
            mx = -D * (kxx + nu * kyy)
            my = -D * (kyy + nu * kxx)
            mxy = -D * (1.0 - nu) * kxy
            m1, m2 = pi.principal_moments(mx, my, mxy)
            th = pi.principal_angle(mx, my, mxy)
            sig1 = pi.stress_from_moment(m1, case.thickness_m)
            sig2 = pi.stress_from_moment(m2, case.thickness_m)
            moments.append({
                "elem": ej * case.nx + ei + 1,
                "x_m": 0.5 * (mesh.xs[ei] + mesh.xs[ei + 1]),
                "y_m": 0.5 * (mesh.ys[ej] + mesh.ys[ej + 1]),
                "Mx_Nm_per_m": mx, "My_Nm_per_m": my, "Mxy_Nm_per_m": mxy,
                "M1_Nm_per_m": m1, "M2_Nm_per_m": m2,
                "theta_p_deg": float(np.degrees(th)),
                "sigma1_Pa": sig1, "sigma2_Pa": sig2,
            })

    # 支反力 R = K u - f（约束自由度）
    reaction = np.asarray(mesh.K @ u - f).ravel()
    reac: dict[str, float] = {}
    for dof in mesh.fixed:
        node = dof // 4
        comp = dof % 4
        key = f"{node + 1}:{('w', 'wx', 'wy', 'wxy')[comp]}"
        reac[key] = float(reaction[dof])

    total_load = case.uniform_q_N_m2 * case.a_m * case.b_m
    total_load += sum(load.value_N for load in case.point_loads)
    sum_reac_w = sum(float(reaction[dof]) for dof in mesh.fixed if dof % 4 == 0)

    return {
        "kind": "plate_shell",
        "name": case.name,
        "scope_note": SCOPE_NOTE,
        "grid": {"nx": case.nx, "ny": case.ny, "ndof": mesh.ndof,
                 "free_dof": len(mesh.free)},
        "geometry": {"a_m": case.a_m, "b_m": case.b_m,
                     "thickness_m": case.thickness_m, "edges": case.edges},
        "material": {"E": case.E, "nu": case.nu, "D_Nm": D},
        "loading": {"uniform_q_N_m2": case.uniform_q_N_m2,
                    "point_loads": [p.model_dump() for p in case.point_loads],
                    "total_vertical_N": total_load},
        "w_field_m": w,
        "w_max_m": max(max(row) for row in w),
        "w_min_m": min(min(row) for row in w),
        "moments": moments,
        "reaction": reac,
        "equilibrium": {
            "sum_reaction_w_N": sum_reac_w,
            "total_load_N": total_load,
            "residual_N": sum_reac_w + total_load,
        },
    }


def apply_plate_cases(model: Any, res: Any) -> None:
    """opt-in 编排：把 ``model.plate_cases`` 求解后挂到 ``res.plate``。

    无板工况时立即返回，既不写 .dat 也不改静力/模态/动力结果；
    多块板工况时只存第一块（桥梁主链一期只支持单板局部分析，多板显式拒绝）。
    """
    cases = list(getattr(model, "plate_cases", []) or [])
    if not cases:
        return
    if len(cases) > 1:
        raise ValueError("plate_cases 目前只支持一块板；多板局部分析需分批建模")
    case = cases[0]
    if not isinstance(case, PlateShellCase):
        raise TypeError("plate_cases 元素必须是 plate_shell_3d.PlateShellCase")
    res.plate = solve_plate_shell(case)


def plate_shell_tables(result: dict[str, Any]) -> dict[str, list[dict[str, Any]]]:
    """把板静力结果整理成统一结果表（opt-in：无 plate 结果时返回空）。"""
    if not result or result.get("kind") != "plate_shell":
        return {}
    mom = result["moments"]
    return {
        "plate_summary_table": [{
            "name": result["name"],
            "grid": f"{result['grid']['nx']}x{result['grid']['ny']}",
            "w_min_m": result["w_min_m"],
            "w_max_m": result["w_max_m"],
            "total_load_N": result["loading"]["total_vertical_N"],
            "residual_N": result["equilibrium"]["residual_N"],
        }],
        "plate_moment_table": mom,
    }
