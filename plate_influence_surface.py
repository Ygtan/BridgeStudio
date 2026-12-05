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
3. 影响面支持**竖向挠度**与 **Mx/My/Mxy 弯矩**（按 Kirchhoff 板弯矩正号
   `Mx=-D(w_xx+ν·w_yy)`、`My=-D(w_yy+ν·w_xx)`、`Mxy=-D(1-ν)·w_xy`，
   取响应节点所在单元的曲率值）；另支持主弯矩 M1/M2 与表面应力
   `σ=6M/h²` 的**后处理包络**。主弯矩非线性组合不能对单张影响面用
   互等定理，必须对 Mx/My/Mxy 三张影响面逐位置联合扫描。均不是
   Midas `/db/SINF` 的真实板单元结果；Midas 本体影响面真跑仍未取得。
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

    def moment_generalized_load(self, i: int, j: int,
                                kind: str = "mx") -> np.ndarray:
        """在响应节点 (i,j) 的 Mx/My/Mxy 广义力偶向量 f，使 ``f·u = M``。

        对单元角点的 Hermite 型函数 ``Ni``，与 ``_assemble`` 的 B 矩阵
        同口径取 ``κx = ∂²Ni/∂x²``、``κy = ∂²Ni/∂y²``、``κxy = 2·∂²Ni/∂x∂y``，
        则（与 Dmat 第三行 ``D(1-ν)/2`` 同口径，并沿用弯矩的负号约定）

            Mx  = -D(κx + ν·κy)
            My  = -D(κy + ν·κx)
            Mxy = -D(1-ν)/2 · κxy = -D(1-ν) · ∂²Ni/∂x∂y

        ``f`` 只在响应节点所在单元（右/上优先，边界自动取侧单元）的
        16 个自由度上非零。曲率是单元内插值，边界节点与相邻单元不
        保证逐值相同——这是 C¹ 协调元的正常离散性质，需记录口径。
        """
        if kind not in ("mx", "my", "mxy"):
            raise ValueError("kind 必须是 'mx' / 'my' / 'mxy'")
        if not (0 <= i < self.nx_node and 0 <= j < self.ny_node):
            raise ValueError("响应节点索引越界")
        ei = min(i, self.spec.nx - 1)
        ej = min(j, self.spec.ny - 1)
        a = self.xs[ei + 1] - self.xs[ei]
        b = self.ys[ej + 1] - self.ys[ej]
        sx, sy = float(i - ei), float(j - ej)
        g = np.zeros(self.ndof)
        for ci, cj in ((0, 0), (1, 0), (1, 1), (0, 1)):
            vx, vx1, vx2, dx, dx1, dx2 = _hermite(ci, sx, a)
            vy, vy1, vy2, dy, dy1, dy2 = _hermite(cj, sy, b)
            x0 = (vx, dx, vx, dx)
            x2 = (vx2 / (a * a), dx2 / (a * a),
                  vx2 / (a * a), dx2 / (a * a))
            y0 = (vy, vy, dy, dy)
            y2 = (vy2 / (b * b), vy2 / (b * b),
                  dy2 / (b * b), dy2 / (b * b))
            x1 = (vx1, dx1, vx1, dx1)
            y1 = (vy1, vy1, dy1, dy1)
            base = self.idx(ei + ci, ej + cj)
            for d in range(4):
                kx, ky = x2[d] * y0[d], x0[d] * y2[d]
                if kind == "mx":
                    g[base + d] = -self.D * (kx + self.spec.nu * ky)
                elif kind == "my":
                    g[base + d] = -self.D * (ky + self.spec.nu * kx)
                else:
                    g[base + d] = (-self.D * (1.0 - self.spec.nu)
                                   * x1[d] * y1[d] / (a * b))
        return g

    def moment_influence_surface(
        self, response_xy: tuple[float, float], kind: str = "mx",
        label: str | None = None,
    ) -> InfluenceSurface2D:
        """响应点 Mx/My/Mxy 弯矩的整张影响面（一次求解 + Maxwell–Betti）。

        ``eta_M(x,y) = M(响应点 | 单位竖向荷载在 (x,y))
                     = w((x,y) | 在响应点施加 M 的广义力偶)``

            单位：弯矩影响面为 N·m/m（每单位力），乘车队轴力 N 得 N·m/m。
        """
        i, j = self.nearest_node(*response_xy)
        g = self.moment_generalized_load(i, j, kind)
        u = np.zeros(self.ndof)
        u[self.free] = np.linalg.solve(
            self.K[np.ix_(self.free, self.free)], g[self.free])
        return InfluenceSurface2D(
            label=label or f"PLATE_M{kind.upper()}_{self.spec.nx}x{self.spec.ny}",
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


def navier_uniform_moment(a: float, b: float, D: float, nu: float,
                          x: float, y: float, kind: str, *,
                          q: float = 1.0, terms: int = 121) -> float:
    """四边简支矩形板均布荷载弯矩 Navier 双重级数（独立解析锚点）。

    返回 ``Mx=-D(w_xx+ν·w_yy)`` / ``My=-D(w_yy+ν·w_xx)`` /
    ``Mxy=-D(1-ν)·w_xy``，与板单元 ``moment_generalized_load`` 的正号
    一致。``D`` 保留在签名里用于显式声明口径（弯矩本身与 D 无关）。

    Mxy 由 ``w_xy`` 的级数导出：因 ``(mπ/a)(nπ/b)/(mn) = π²/(ab)``，

        Mxy = -16q(1-ν)/(ab·π⁴) · Σ₍m,n odd₎ cos(mπx/a)cos(nπy/b)
                                    / [((m/a)²+(n/b)²)²]
    """
    if kind not in ("mx", "my", "mxy"):
        raise ValueError("kind 必须是 'mx' / 'my' / 'mxy'")
    if terms < 1:
        raise ValueError("terms 必须为正整数")
    out = 0.0
    if kind == "mxy":
        for m in range(1, terms + 1, 2):
            cm = math.cos(m * math.pi * x / a)
            for n in range(1, terms + 1, 2):
                cn = math.cos(n * math.pi * y / b)
                den = ((m / a) ** 2 + (n / b) ** 2) ** 2
                out += cm * cn / den
        return -16.0 * q * (1.0 - nu) * out / (a * b * math.pi ** 4)
    for m in range(1, terms + 1, 2):
        sm = math.sin(m * math.pi * x / a)
        for n in range(1, terms + 1, 2):
            sn = math.sin(n * math.pi * y / b)
            den = m * n * ((m / a) ** 2 + (n / b) ** 2) ** 2
            fac = ((m / a) ** 2 + nu * (n / b) ** 2) if kind == "mx" else \
                  ((n / b) ** 2 + nu * (m / a) ** 2)
            out += fac * sm * sn / den
    return 16.0 * q * out / math.pi ** 4


def plate_moment_influence_surface(
    spec: PlateSpec, response_xy: tuple[float, float], kind: str = "mx",
    label: str | None = None,
) -> InfluenceSurface2D:
    """便捷入口：建板网格并计算 Mx/My/Mxy 弯矩影响面。"""
    return PlateMesh(spec).moment_influence_surface(response_xy, kind, label)


def principal_moments(mx: float, my: float, mxy: float) -> tuple[float, float]:
    """由板弯矩三分量求主弯矩 ``(M1, M2)``，``M1 ≥ M2``。

        M1,2 = (Mx+My)/2 ± sqrt(((Mx-My)/2)² + Mxy²)

    这是**非线性组合**，不能对单张影响面用 Maxwell–Betti；必须对
    Mx/My/Mxy 三张线性影响面逐位置扫描后再组合（见
    ``principal_envelope``）。单位与输入一致（N·m/m）。
    """
    mx, my, mxy = float(mx), float(my), float(mxy)
    if not all(math.isfinite(v) for v in (mx, my, mxy)):
        raise ValueError("主弯矩输入必须为有限值")
    avg = 0.5 * (mx + my)
    rad = math.hypot(0.5 * (mx - my), mxy)
    return avg + rad, avg - rad


def principal_angle(mx: float, my: float, mxy: float) -> float:
    """M1 相对 x 轴的方向角（弧度，``[-π/2, π/2]``）。"""
    if mx == my and mxy == 0.0:
        return 0.0
    return 0.5 * math.atan2(2.0 * float(mxy), float(mx) - float(my))


def stress_from_moment(moment: float, thickness_m: float) -> float:
    """单位宽度板的上下表面纤维应力 ``σ = 6M/h²``（Pa，每单位力）。

    ``moment`` 取 N·m/m（即每米板宽的 N·m），除以板宽后即 N·m，
    表面应力 ``σ = M·(h/2)/(h³/12) = 6M/h²``。正号对应下表面拉应力。
    """
    if thickness_m <= 0.0:
        raise ValueError("thickness_m 必须为正")
    return 6.0 * float(moment) / (float(thickness_m) ** 2)


def stress_influence_surface(surface: InfluenceSurface2D,
                             thickness_m: float,
                             label: str | None = None) -> InfluenceSurface2D:
    """把弯矩影响面线性换算为上下表面应力影响面（Pa/单位力）。"""
    if thickness_m <= 0.0:
        raise ValueError("thickness_m 必须为正")
    return InfluenceSurface2D(
        label=label or f"STRESS_{surface.label}",
        x=list(surface.x), y=list(surface.y),
        eta=[[stress_from_moment(v, thickness_m) for v in row]
             for row in surface.eta])


def principal_envelope(
    surf_mx: InfluenceSurface2D, surf_my: InfluenceSurface2D,
    surf_mxy: InfluenceSurface2D, case: Any, *,
    include_grid: bool = False,
) -> dict[str, Any]:
    """车队逐位置扫描三张弯矩影响面，组合主弯矩取包络。

    与 ``influence_surface_2d.scan_surface`` 同一位置/轴列/方向口径；
    差别在于每个位置先得到 ``(Mx,My,Mxy)`` 再按
    ``principal_moments`` 组合，因此这是**非线性后处理包络**，
    不是任何单张影响面的线性扫描结果。

    返回 ``max_M1`` / ``min_M2``（含控制位置）与每个纵向位置的
    ``tracer``（该横向位置下 M1 最大的横向坐标与数值）。
    """
    from influence_surface_2d import _positions

    for s in (surf_mx, surf_my, surf_mxy):
        if s.x != surf_mx.x or s.y != surf_mx.y:
            raise ValueError("三张弯矩影响面的网格必须完全一致")
    xs = _positions(surf_mx.x[0], surf_mx.x[-1], case.step_x_m)
    ys = (_positions(case.y_lo_m, case.y_hi_m, case.step_y_m)
          if case.scan_y else [case.y_fixed_m])
    axles = [(float(a.load_N), float(a.dx_m), float(a.dy_m))
             for a in case.axles]
    max_m1 = (-math.inf, xs[0], ys[0])
    min_m2 = (math.inf, xs[0], ys[0])
    tracer: list[list[float]] = []
    grid: list[list[float]] = []
    for px in xs:
        row_best = (-math.inf, ys[0])
        for py in ys:
            vals = [0.0, 0.0, 0.0]
            for load, dx, dy in axles:
                ax = px - dx if case.direction == "FORWARD" else px + dx
                ay = py + dy
                vals[0] += load * surf_mx.eta_at(ax, ay)
                vals[1] += load * surf_my.eta_at(ax, ay)
                vals[2] += load * surf_mxy.eta_at(ax, ay)
            m1, m2 = principal_moments(*vals)
            if m1 > row_best[0]:
                row_best = (m1, py)
            if m1 > max_m1[0]:
                max_m1 = (m1, px, py)
            if m2 < min_m2[0]:
                min_m2 = (m2, px, py)
            if include_grid:
                grid.append([px, py, m1, m2])
        t = px / case.speed_mps if case.speed_mps > 0.0 else 0.0
        tracer.append([px, row_best[1], row_best[0], t])
    if not math.isfinite(max_m1[0]):
        raise ValueError("车队为空或扫描范围为空，无法得到主弯矩包络")
    return {
        "name": case.name, "label": surf_mx.label,
        "direction": case.direction, "axles": len(axles),
        "step_x_m": case.step_x_m,
        "step_y_m": case.step_y_m if case.scan_y else 0.0,
        "max_M1": max_m1[0], "x_M1": max_m1[1], "y_M1": max_m1[2],
        "min_M2": min_m2[0], "x_M2": min_m2[1], "y_M2": min_m2[2],
        "tracer": tracer, "grid": grid,
    }


def uniform_load_vector(mesh: PlateMesh, q: float = 1.0) -> np.ndarray:
    """均布横向荷载的一致节点荷载向量（Navier 锚点真跑用）。"""
    f = np.zeros(mesh.ndof)
    for j in range(mesh.spec.ny):
        b = mesh.ys[j + 1] - mesh.ys[j]
        for i in range(mesh.spec.nx):
            a = mesh.xs[i + 1] - mesh.xs[i]
            fe = np.zeros(16)
            for gx in _GP:
                sx = 0.5 * (1.0 + gx)
                for gy in _GP:
                    sy = 0.5 * (1.0 + gy)
                    for k, (ci, cj) in enumerate(((0, 0), (1, 0),
                                                  (1, 1), (0, 1))):
                        vx, _vx1, _vx2, dx, _dx1, _dx2 = _hermite(ci, sx, a)
                        vy, _vy1, _vy2, dy, _dy1, _dy2 = _hermite(cj, sy, b)
                        for d, (sv, tv) in enumerate(((vx, vy), (dx, vy),
                                                      (vx, dy), (dx, dy))):
                            fe[4 * k + d] += 0.25 * a * b * sv * tv * q
            dofs: list[int] = []
            for ci, cj in ((0, 0), (1, 0), (1, 1), (0, 1)):
                base = mesh.idx(i + ci, j + cj)
                dofs.extend((base, base + 1, base + 2, base + 3))
            f[dofs] += fe
    return f


def mesh_summary(mesh: PlateMesh) -> dict[str, Any]:
    return {
        "nodes": mesh.nx_node * mesh.ny_node,
        "elements": mesh.spec.nx * mesh.spec.ny,
        "dofs": mesh.ndof, "free_dofs": len(mesh.free),
        "D_Nm": mesh.D, "edges": mesh.spec.edges,
        "nx": mesh.spec.nx, "ny": mesh.spec.ny,
    }
