"""plate_influence_surface.py —— opt-in 薄板单元 + 二维影响面真算。

为什么在 Python 侧
------------------
FEM-Eigen 内核只有梁/杆/索/弹簧/质量单元，**没有板壳单元，也没有影响面
内核入口**。本模块不改内核，用 16 自由度矩形 Kirchhoff 薄板单元
（Hermite 张量积协调单元，每节点 w/w_x/w_y/w_xy）在 BridgeStudio 侧
真算线弹性挠度场；
影响面由 Maxwell–Betti 位移互等定理得到：

    eta(x,y) = w(响应点 | 单位荷载在 (x,y))
             = w((x,y) | 单位荷载在响应点)

因此只需一次线性求解即可得到整张挠度影响面。网格节点即影响面采样点；
节点之间的荷载位置由 ``influence_surface_2d`` 双线性插值近似。

诚实边界
--------
1. 小挠度 Kirchhoff 薄板、均质各向同性、线弹性；不含剪切变形（Mindlin）、
   大挠度、板–梁耦合与车桥耦合。
2. 协调板单元仍有离散误差：结果必须记录网格与收敛趋势。
3. 影响面只针对**竖向挠度响应**，不是弯矩/应力影响面，也不是 Midas
   `/db/SINF` 的真实板单元结果；Midas 本体影响面真跑仍未取得。
4. 默认 `.dat` 不写板单元段，不改内核，不进能力矩阵 Y/P/N。
"""

from __future__ import annotations

import math
from typing import Any

import numpy as np
from pydantic import BaseModel, Field, field_validator

from influence_surface_2d import InfluenceSurface2D

_EDGE_NAMES = ("x=0", "x=a", "y=0", "y=b")
_GP = (-1.0 / math.sqrt(3.0), 1.0 / math.sqrt(3.0))


class PlateSpec(BaseModel):
    """规则矩形薄板网格。``edges`` 四位依次是 x=0, x=a, y=0, y=b。

    ``S`` = 简支（只约束挠度 w），``C`` = 固支（约束 w 与两个转角），
    ``F`` = 自由。至少一条边必须有支承，且不能出现刚体模态。
    """

    nx: int = Field(default=8, ge=2, le=41)
    ny: int = Field(default=8, ge=2, le=41)
    a_m: float = Field(gt=0.0)
    b_m: float = Field(gt=0.0)
    thickness_m: float = Field(gt=0.0)
    E: float = Field(gt=0.0)
    nu: float = Field(default=0.3, ge=-0.49, le=0.49)
    edges: str = "SSSS"

    @field_validator("edges")
    @classmethod
    def _edges(cls, v: str) -> str:
        s = str(v).strip().upper()
        if len(s) != 4 or any(c not in "SCF" for c in s):
            raise ValueError("edges 必须是 4 位，字符仅允许 S/C/F")
        if all(c == "F" for c in s):
            raise ValueError("四边全自由存在刚体模态")
        return s


def _hermite(node_side: int, s: float, dim: float) -> tuple[float, ...]:
    """返回 (V, dV/ds, d²V/ds², D, dD/ds, d²D/ds²)。

    ``V`` 是不带量纲的位移型函数；``D`` 是带长度量纲的转角型函数，
    使 ``dD/dx`` 在该节点为 1、在另一端点为 0。
    """
    s2, s3 = s * s, s * s * s
    if node_side == 0:
        v, v1, v2 = 1.0 - 3.0 * s2 + 2.0 * s3, -6.0 * s + 6.0 * s2, -6.0 + 12.0 * s
        d, d1, d2 = dim * (s - 2.0 * s2 + s3), dim * (1.0 - 4.0 * s + 3.0 * s2), dim * (-4.0 + 6.0 * s)
    else:
        v, v1, v2 = 3.0 * s2 - 2.0 * s3, 6.0 * s - 6.0 * s2, 6.0 - 12.0 * s
        d, d1, d2 = dim * (-s2 + s3), dim * (-2.0 * s + 3.0 * s2), dim * (-2.0 + 6.0 * s)
    return v, v1, v2, d, d1, d2


class PlateMesh:
    """组装完成的矩形板有限元网格（稠密刚度矩阵，适合中小网格）。

    每节点 4 个自由度 ``(w, w_x, w_y, w_xy)``；Hermite 张量积形函数
    C¹ 协调，退化为 12 自由度 ACM 元时会损失精度，这里保留扭率自由度。
    """

    def __init__(self, spec: PlateSpec):
        self.spec = spec
        self.xs = np.linspace(0.0, spec.a_m, spec.nx + 1)
        self.ys = np.linspace(0.0, spec.b_m, spec.ny + 1)
        self.nx_node, self.ny_node = len(self.xs), len(self.ys)
        self.ndof = 4 * self.nx_node * self.ny_node
        self.D = spec.E * spec.thickness_m ** 3 / (12.0 * (1.0 - spec.nu ** 2))
        self.Dmat = self.D * np.array(
            [[1.0, spec.nu, 0.0],
             [spec.nu, 1.0, 0.0],
             [0.0, 0.0, (1.0 - spec.nu) / 2.0]])
        self.K = np.zeros((self.ndof, self.ndof))
        self._assemble()
        self.fixed = self._boundary_dofs()
        self.free = np.array(sorted(set(range(self.ndof)) - set(self.fixed)), dtype=int)
        if len(self.free) < 3:
            raise ValueError("自由度过少，边界约束过度")
        try:
            np.linalg.cholesky(self.K[np.ix_(self.free, self.free)])
        except np.linalg.LinAlgError as exc:
            raise ValueError("边界不足，刚度矩阵存在刚体模态或零能模态") from exc

    def idx(self, i: int, j: int) -> int:
        """网格点 (i,j) 的首个自由度（w）。每节点 4 自由度。"""
        return 4 * (j * self.nx_node + i)

    def _assemble(self) -> None:
        corners = ((0, 0), (1, 0), (1, 1), (0, 1))
        for j in range(self.spec.ny):
            b = self.ys[j + 1] - self.ys[j]
            for i in range(self.spec.nx):
                a = self.xs[i + 1] - self.xs[i]
                Ke = np.zeros((16, 16))
                for gx in _GP:
                    sx = 0.5 * (1.0 + gx)
                    for gy in _GP:
                        sy = 0.5 * (1.0 + gy)
                        B = np.zeros((3, 16))
                        for k, (ci, cj) in enumerate(corners):
                            vx, vx1, vx2, dx, dx1, dx2 = _hermite(ci, sx, a)
                            vy, vy1, vy2, dy, dy1, dy2 = _hermite(cj, sy, b)
                            # 自由度顺序：w, w_x, w_y, w_xy（Hermite 张量积）
                            shapes = (
                                (vx, vx1, vx2, vy, vy1, vy2),
                                (dx, dx1, dx2, vy, vy1, vy2),
                                (vx, vx1, vx2, dy, dy1, dy2),
                                (dx, dx1, dx2, dy, dy1, dy2),
                            )
                            for d, (s, s1, s2, t, t1, t2) in enumerate(shapes):
                                col = 4 * k + d
                                B[0, col] = s2 * t / (a * a)
                                B[1, col] = s * t2 / (b * b)
                                B[2, col] = 2.0 * s1 * t1 / (a * b)
                        Ke += 0.25 * a * b * (B.T @ self.Dmat @ B)
                dofs = []
                for ci, cj in corners:
                    base = self.idx(i + ci, j + cj)
                    dofs.extend((base, base + 1, base + 2, base + 3))
                self.K[np.ix_(dofs, dofs)] += Ke

    def _boundary_dofs(self) -> list[int]:
        out: set[int] = set()
        edges = self.spec.edges
        for j in range(self.ny_node):
            for i in range(self.nx_node):
                base = self.idx(i, j)
                hit = []
                if i == 0:
                    hit.append(edges[0])
                if i == self.nx_node - 1:
                    hit.append(edges[1])
                if j == 0:
                    hit.append(edges[2])
                if j == self.ny_node - 1:
                    hit.append(edges[3])
                for c in hit:
                    if c == "S":
                        out.add(base)
                    elif c == "C":
                        out.update((base, base + 1, base + 2))
        return sorted(out)

    def nearest_node(self, x: float, y: float) -> tuple[int, int]:
        tol = max(self.spec.a_m, self.spec.b_m) * 1e-9 + 1e-9
        i = int(round(x / self.spec.a_m * self.spec.nx))
        j = int(round(y / self.spec.b_m * self.spec.ny))
        if not (0 <= i < self.nx_node and 0 <= j < self.ny_node):
            raise ValueError(f"响应点 ({x}, {y}) 超出板范围")
        if abs(self.xs[i] - x) > tol or abs(self.ys[j] - y) > tol:
            raise ValueError(f"响应点 ({x}, {y}) 不在网格节点上；最近节点 "
                             f"({self.xs[i]:g}, {self.ys[j]:g})")
        return i, j

    def solve_unit_load(self, i: int, j: int) -> np.ndarray:
        """在节点 (i,j) 施加竖向单位荷载，返回完整位移向量。"""
        f = np.zeros(self.ndof)
        f[self.idx(i, j)] = 1.0
        u = np.zeros(self.ndof)
        u[self.free] = np.linalg.solve(self.K[np.ix_(self.free, self.free)],
                                       f[self.free])
        return u

    def w_field(self, u: np.ndarray) -> list[list[float]]:
        """把位移向量的节点挠度整理为 ``eta[i][j]``（i↔x，j↔y）。"""
        return [[float(u[self.idx(i, j)]) for j in range(self.ny_node)]
                for i in range(self.nx_node)]

    def influence_surface(self, response_xy: tuple[float, float],
                          label: str | None = None) -> InfluenceSurface2D:
        """响应点竖向挠度的整张影响面（一次求解 + 互等定理）。"""
        i, j = self.nearest_node(*response_xy)
        u = self.solve_unit_load(i, j)
        return InfluenceSurface2D(
            label=label or f"PLATE_{self.spec.nx}x{self.spec.ny}",
            x=[float(t) for t in self.xs], y=[float(t) for t in self.ys],
            eta=self.w_field(u))


def plate_influence_surface(spec: PlateSpec, response_xy: tuple[float, float],
                            label: str | None = None) -> InfluenceSurface2D:
    """便捷入口：建板网格并计算竖向挠度影响面。"""
    return PlateMesh(spec).influence_surface(response_xy, label=label)


def navier_point_deflection(a: float, b: float, D: float, nu: float,
                            load_xy: tuple[float, float],
                            response_xy: tuple[float, float],
                            *, terms: int = 81) -> float:
    """四边简支矩形薄板点荷载挠度 Navier 双重级数（独立解析锚点）。

    ``nu`` 只通过 ``D`` 进入；这里保留参数用于显式声明口径。
    """
    if terms < 1:
        raise ValueError("terms 必须为正整数")
    xi, yi = load_xy
    x, y = response_xy
    out = 0.0
    for m in range(1, terms + 1):
        sm = math.sin(m * math.pi * xi / a) * math.sin(m * math.pi * x / a)
        if sm == 0.0:
            continue
        for n in range(1, terms + 1):
            sn = math.sin(n * math.pi * yi / b) * math.sin(n * math.pi * y / b)
            if sn == 0.0:
                continue
            denom = ((m / a) ** 2 + (n / b) ** 2) ** 2
            out += sm * sn / denom
    return 4.0 * out / (a * b * D * math.pi ** 4)


def mesh_summary(mesh: PlateMesh) -> dict[str, Any]:
    return {
        "nodes": mesh.nx_node * mesh.ny_node,
        "elements": mesh.spec.nx * mesh.spec.ny,
        "dofs": mesh.ndof, "free_dofs": len(mesh.free),
        "D_Nm": mesh.D, "edges": mesh.spec.edges,
        "nx": mesh.spec.nx, "ny": mesh.spec.ny,
    }
