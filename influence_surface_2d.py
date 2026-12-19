"""influence_surface_2d.py —— opt-in 二维影响面扫描（不写 .dat，不冒充 Midas）。

定位
----
Midas 的二维影响面是内核分析结果；本模块**不计算影响面**，只接收已经给定的
``(x, y, eta)`` 网格，按车轴纵向间距与横向偏距逐位置线性叠加，给出
二维包络与 Tracer。网格可以来自解析锚点、用户数据或外部求解器；来源由调用方
声明，本模块不据此宣称与 Midas 影响面对拍。

单列网格（``y`` 只有一个值）表示横向不变的一维影响线抬升：此时 ``eta_at``
忽略 ``y``，因此同一工况可与 ``vehicle_load_2d.moving_load_response`` 逐值对齐。

诚实边界
--------
1. 双线性插值、网格外取零；不做外推，不补边界斜率。
2. 逐轴线性叠加，不含车桥耦合、动力冲击、轴重随位置变化。
3. 峰值取决于 ``step_x`` / ``step_y``，结果必须记录步长。
4. 不调用 Midas API、不构造 Midas payload、不改默认 `.dat`。
"""

from __future__ import annotations

import math
from typing import Any

from pydantic import BaseModel, Field, field_validator, model_validator

SCOPE_NOTE = (
    "二维影响面扫描为 opt-in 后处理：eta 网格须由调用方提供，本模块只做"
    "双线性插值与车轴叠加；峰值取决于纵/横向扫描步长。不含车桥耦合与冲击，"
    "不调用 Midas、不构造 Midas payload，不能写成已与 Midas 影响面对拍。"
)


class InfluenceSurface2D(BaseModel):
    """规则矩形网格上的单位荷载影响面。``eta[i][j]`` 对应 ``x[i], y[j]``。"""

    label: str = "S1"
    x: list[float] = Field(min_length=2)
    y: list[float] = Field(min_length=1)
    eta: list[list[float]]

    @field_validator("x", "y")
    @classmethod
    def _finite(cls, v: list[float]) -> list[float]:
        out = [float(t) for t in v]
        if any(not math.isfinite(t) for t in out):
            raise ValueError("影响面网格坐标必须有限")
        return out

    @model_validator(mode="after")
    def _check(self) -> "InfluenceSurface2D":
        x, y = self.x, self.y
        if any(b <= a for a, b in zip(x, x[1:])):
            raise ValueError("影响面 x 网格必须严格递增")
        if len(y) > 1 and any(b <= a for a, b in zip(y, y[1:])):
            raise ValueError("影响面 y 网格必须严格递增")
        if len(self.eta) != len(x):
            raise ValueError(f"eta 行数 {len(self.eta)} 与 x 点数 {len(x)} 不一致")
        for i, row in enumerate(self.eta):
            if len(row) != len(y):
                raise ValueError(f"eta 第 {i} 行列数 {len(row)} 与 y 点数 {len(y)} 不一致")
            if any(not math.isfinite(t) for t in row):
                raise ValueError(f"eta 第 {i} 行含非有限值")
        return self

    def eta_at(self, x: float, y: float) -> float:
        """双线性插值；网格外返回 0。单列网格按横向不变的一维影响线处理。"""
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError("eta_at 坐标必须有限")
        if x < self.x[0] or x > self.x[-1]:
            return 0.0
        i = 0
        while i < len(self.x) - 2 and self.x[i + 1] < x:
            i += 1
        if len(self.y) == 1:
            x0, x1 = self.x[i], self.x[i + 1]
            if x1 <= x0:
                return self.eta[i][0]
            r = (x - x0) / (x1 - x0)
            return self.eta[i][0] + r * (self.eta[i + 1][0] - self.eta[i][0])
        if y < self.y[0] or y > self.y[-1]:
            return 0.0
        j = 0
        while j < len(self.y) - 2 and self.y[j + 1] < y:
            j += 1
        x0, x1 = self.x[i], self.x[i + 1]
        y0, y1 = self.y[j], self.y[j + 1]
        if x1 <= x0 or y1 <= y0:
            raise ValueError("影响面网格严格递增校验失效")
        rx, ry = (x - x0) / (x1 - x0), (y - y0) / (y1 - y0)
        return (
            (1.0 - rx) * (1.0 - ry) * self.eta[i][j]
            + rx * (1.0 - ry) * self.eta[i + 1][j]
            + (1.0 - rx) * ry * self.eta[i][j + 1]
            + rx * ry * self.eta[i + 1][j + 1]
        )


class SurfaceAxle(BaseModel):
    """一根轴。``dx`` 为相对车头纵向后方距离，``dy`` 为横向偏距（m）。"""

    load_N: float = Field(gt=0.0)
    dx_m: float = Field(default=0.0, ge=0.0)
    dy_m: float = 0.0

    @field_validator("dy_m")
    @classmethod
    def _dy(cls, v: float) -> float:
        if not math.isfinite(v):
            raise ValueError("横向偏距必须有限")
        return float(v)


class SurfaceVehicleCase(BaseModel):
    """二维扫描工况。``scan_y`` 为真时同时扫描横向位置，否则固定 ``y_fixed``。

    ``contact_length_m`` / ``contact_width_m`` 为 0 时保持点轮位双线性扫描；
    两者都 >0 时由 ``surface_load_3d.vehicle_effects`` 做有限轮迹面 Gauss-
    Legendre 积分（``scan_surface`` 会显式拒绝，避免静默忽略接触面）。
    """

    name: str
    axles: list[SurfaceAxle] = Field(min_length=1)
    step_x_m: float = Field(gt=0.0)
    step_y_m: float = Field(gt=0.0)
    y_lo_m: float = 0.0
    y_hi_m: float = 0.0
    scan_y: bool = True
    y_fixed_m: float = 0.0
    speed_mps: float = Field(default=0.0, ge=0.0)
    direction: str = "FORWARD"
    contact_length_m: float = Field(default=0.0, ge=0.0)
    contact_width_m: float = Field(default=0.0, ge=0.0)
    contact_order: int = Field(default=3, ge=1, le=5)

    @field_validator("direction")
    @classmethod
    def _dir(cls, v: str) -> str:
        d = str(v).strip().upper()
        if d not in ("FORWARD", "BACKWARD"):
            raise ValueError(f"移动方向必须是 FORWARD/BACKWARD，收到 {v!r}")
        return d

    @model_validator(mode="after")
    def _check(self) -> "SurfaceVehicleCase":
        vals = (self.y_lo_m, self.y_hi_m, self.y_fixed_m)
        if any(not math.isfinite(t) for t in vals):
            raise ValueError("横向扫描边界必须为有限值")
        if self.scan_y and self.y_hi_m < self.y_lo_m:
            raise ValueError("y_hi_m 不能小于 y_lo_m")
        cvals = (self.contact_length_m, self.contact_width_m)
        if any(not math.isfinite(t) for t in cvals):
            raise ValueError("接触面尺寸必须为有限数")
        if (self.contact_length_m > 0.0) != (self.contact_width_m > 0.0):
            raise ValueError(
                "接触面 contact_length_m 与 contact_width_m 必须同时 >0，"
                "或同时为 0（点轮位）")
        return self


def _positions(lo: float, hi: float, step: float) -> list[float]:
    n = int(math.floor((hi - lo) / step)) + 1
    out = [lo + i * step for i in range(n)]
    if not out or out[-1] < hi - 1e-12:
        out.append(hi)
    return out


_GL_RULES: dict[int, tuple[tuple[float, ...], tuple[float, ...]]] = {
    1: ((0.0,), (2.0,)),
    2: ((-0.5773502691896257, 0.5773502691896257), (1.0, 1.0)),
    3: ((-0.7745966692414834, 0.0, 0.7745966692414834),
        (5.0 / 9.0, 8.0 / 9.0, 5.0 / 9.0)),
    4: ((-0.8611363115940526, -0.3399810435848563,
         0.3399810435848563, 0.8611363115940526),
        (0.3478548451374538, 0.6521451548625461,
         0.6521451548625461, 0.3478548451374538)),
    5: ((-0.9061798459386640, -0.5384693101056831, 0.0,
         0.5384693101056831, 0.9061798459386640),
        (0.2369268850561891, 0.4786286704993665, 0.5688888888888889,
         0.4786286704993665, 0.2369268850561891)),
}


def gauss_legendre_rule(order: int) -> tuple[tuple[float, ...], tuple[float, ...]]:
    """返回 1~5 阶标准区间 [-1,1] 的 Gauss-Legendre 节点与权重。"""
    if isinstance(order, bool) or not isinstance(order, int) or order not in _GL_RULES:
        raise ValueError("接触面积分阶数 contact_order 必须为 1~5 的整数")
    return _GL_RULES[order]


_GL_RULES: dict[int, tuple[tuple[float, ...], tuple[float, ...]]] = {
    1: ((0.0,), (2.0,)),
    2: ((-0.5773502691896257, 0.5773502691896257), (1.0, 1.0)),
    3: ((-0.7745966692414834, 0.0, 0.7745966692414834),
        (5.0 / 9.0, 8.0 / 9.0, 5.0 / 9.0)),
    4: ((-0.8611363115940526, -0.3399810435848563,
         0.3399810435848563, 0.8611363115940526),
        (0.3478548451374538, 0.6521451548625461,
         0.6521451548625461, 0.3478548451374538)),
    5: ((-0.9061798459386640, -0.5384693101056831, 0.0,
         0.5384693101056831, 0.9061798459386640),
        (0.2369268850561891, 0.4786286704993665, 0.5688888888888889,
         0.4786286704993665, 0.2369268850561891)),
}


def gauss_legendre_rule(order: int) -> tuple[tuple[float, ...], tuple[float, ...]]:
    """返回 1~5 阶标准区间 [-1,1] 的 Gauss-Legendre 节点与权重。"""
    if isinstance(order, bool) or not isinstance(order, int) or order not in _GL_RULES:
        raise ValueError("接触面积分阶数 contact_order 必须为 1~5 的整数")
    return _GL_RULES[order]


def scan_surface(surface: InfluenceSurface2D, case: SurfaceVehicleCase,
                 *, include_grid: bool = False) -> dict[str, Any]:
    """逐位置扫描车队，返回二维包络、控制位置与 Tracer。"""
    if case.contact_length_m > 0.0 or case.contact_width_m > 0.0:
        raise ValueError(
            "SurfaceVehicleCase 设置了有限接触面；请使用 "
            "surface_load_3d.vehicle_effects（本函数仅支持点轮位扫描）")
    xs = _positions(surface.x[0], surface.x[-1], case.step_x_m)
    ys = (_positions(case.y_lo_m, case.y_hi_m, case.step_y_m)
          if case.scan_y else [case.y_fixed_m])
    axles = [(float(a.load_N), float(a.dx_m), float(a.dy_m)) for a in case.axles]
    best = (0.0, xs[0], ys[0])
    worst = (0.0, xs[0], ys[0])
    tracer: list[list[float]] = []
    grid: list[list[float]] = []
    for px in xs:
        # 固定横向时唯一 y 的值就是 Tracer 值；横向扫描时是逐 x 最大值。
        # 负值影响面不能夹到 0，否则 Tracer 会把真实负响应画成 0。
        row_best = (-math.inf, ys[0])
        for py in ys:
            total = 0.0
            for load, dx, dy in axles:
                ax = px - dx if case.direction == "FORWARD" else px + dx
                total += load * surface.eta_at(ax, py + dy)
            if total > row_best[0]:
                row_best = (total, py)
            if total > best[0]:
                best = (total, px, py)
            if total < worst[0]:
                worst = (total, px, py)
            if include_grid:
                grid.append([px, py, total])
        t = px / case.speed_mps if case.speed_mps > 0.0 else 0.0
        tracer.append([px, row_best[1], row_best[0], t])
    return {
        "name": case.name, "label": surface.label, "direction": case.direction,
        "axles": len(axles), "total_load_N": sum(p for p, _, _ in axles),
        "step_x_m": case.step_x_m,
        "step_y_m": case.step_y_m if case.scan_y else 0.0,
        "scan_y": case.scan_y, "speed_mps": case.speed_mps,
        "x_lo": surface.x[0], "x_hi": surface.x[-1],
        "y_lo": ys[0], "y_hi": ys[-1],
        "max_N": best[0], "x_max": best[1], "y_max": best[2],
        "min_N": worst[0], "x_min": worst[1], "y_min": worst[2],
        "tracer": tracer, "grid": grid,
        "note": (f"扫描 {len(xs)}×{len(ys)} 个位置，纵向步长 "
                 f"{case.step_x_m:g} m；"
                 + (f"横向步长 {case.step_y_m:g} m。"
                    if case.scan_y else "横向位置固定，未做横向扫描。")),
    }


def validate_surface_result(res: dict[str, Any]) -> list[str]:
    """结果自检；空列表 = 数据自洽，不是结构安全判定。"""
    out: list[str] = []
    for key in ("max_N", "min_N"):
        if not math.isfinite(float(res.get(key) or 0.0)):
            out.append(f"{key} 非有限值")
    tr = res.get("tracer") or []
    if len(tr) < 2:
        out.append("Tracer 点数不足 2")
        return out
    if any(tr[i + 1][0] <= tr[i][0] for i in range(len(tr) - 1)):
        out.append("Tracer 纵向位置非递增")
    if res.get("scan_y") and res.get("step_y_m", 0.0) <= 0.0:
        out.append("横向扫描已开启但步长非正")
    return out


def surface_from_line(curve: dict[str, Any], *, y: float = 0.0,
                      label: str | None = None) -> InfluenceSurface2D:
    """把一维影响线抬升为单列二维影响面（横向不变），供退化一致性验证。"""
    return InfluenceSurface2D(
        label=label or str(curve.get("label") or curve.get("name") or "LINE"),
        x=[float(t) for t in curve["s"]],
        y=[float(y)],
        eta=[[float(t)] for t in curve["eta"]],
    )
