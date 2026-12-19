"""车行道面影响面 → 车道荷载效应（影响线加载，BridgeStudio 侧后处理）。

为什么需要这一层
----------------
内核 `example_3d_influence_surface` 只给**单位荷载**在每个网格交点引起的
响应增量 η（柔度量纲，1 N 的响应）。把它直接写进报告，读者会当成"设计荷载
效应包络"——差了一个"乘车道荷载"的步骤，量级差 5~6 个数量级。

本模块按**影响线加载**的标准做法换算：

* 均布荷载 q（N/m）沿纵向满布**正影响区**求最大值、满布**负影响区**求最小值
  （正负分开，这是影响线加载的基本口径，不是"整条线乘 q"）；
* 集中荷载 P（N）放在 η 的最大/最小处（单车道一辆车的最不利位置）；
* 横向：把每个横向网格节点当作一条可能的车道中心线，逐条算、取最不利
  （影响面本来就有横向维度，不用"横向分布系数"去近似）；
* 最后乘冲击（1+μ）、横向折减与车道数——与内核 `*LANE_3D` 的
  `m = lane_count · reduction` 同一口径。

边界（必须写进报告，否则会被读成规范完整的车道荷载组合）
--------------------------------------------------------
1. **单车道加载**：集中力只放一个 P（规范 Pk 是单车道值）；多车道按
   `lanes · reduction` 线性放大，不做"多车道各自最不利布载再组合"。
2. 均布按影响线符号分段满布，是**影响线法**（不是移动荷载时程），不考虑
   车辆轴距/车长限制——短跨时偏安全。
3. η 的基准态是模型当前状态（成桥态/无阶段线性态），与内核活载包络的
   基准一致才可比；施工阶段模型的影响面基准要另行说明。

本模块另有 ``surface_from_nodes()`` / ``vehicle_effects()`` /
``merge_lane_cases()`` / ``independent_lane_effects()``：把 3D
``*LANE_SURFACE_3D`` 的节点编号影响面还原成真实坐标网格，按
``SurfaceVehicleCase`` 的实际轴距/轮距在不同轮位做双线性插值扫描。
``merge_lane_cases()`` 把多条固定车道合并为共用同一纵向车头基准的并排
车队；``independent_lane_effects()`` 则让每条固定横向位置的车道各自取
纵向最不利车头位置后线性叠加包络（不是同一纵向位置的同步车队，也不保证
多响应分量并发）。该路径不乘任何隐藏的 ``lane_count/reduction`` 横向分布
系数。``SurfaceVehicleCase`` 的 ``contact_length_m`` / ``contact_width_m`` /
``contact_order`` 默认关闭；启用后按矩形轮迹面做 Gauss-Legendre 积分，
仍不等于有限元面接触、车桥耦合或 Midas 逐值对拍。固定横向单车辆/同步并排
且全部目标成功时，``surface_state_effects*`` 可按同一车头 x 组装多目标并发
状态；横向扫描与独立纵向车道组不做伪并发。逐 x 行最大值从 -inf 起算，
负影响面 Tracer 不夹到 0。
"""

from __future__ import annotations

import math
from typing import Any, Mapping, Sequence

from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator

from influence_surface_2d import (InfluenceSurface2D, SurfaceAxle,
                                  SurfaceVehicleCase, _positions,
                                  gauss_legendre_rule, scan_surface)


class SurfaceLaneGroup(BaseModel):
    """多条固定横向位置车道的独立纵向最不利叠加分组。

    每条车道必须是 ``scan_y=False``（横向位置固定）；各车道可各自设置
    轴列、方向与纵向步长。独立模式在求解时逐车道扫描，再把同一响应目标
    的逐车道最不利包络线性叠加，不代表同一纵向车头位置的同步车队。
    """

    model_config = ConfigDict(extra="forbid")

    name: str
    lanes: list[SurfaceVehicleCase] = Field(min_length=1)

    @field_validator("name")
    @classmethod
    def _nonempty_name(cls, v: str) -> str:
        s = str(v).strip()
        if not s:
            raise ValueError("车道分组 name 不能为空")
        return s

    @model_validator(mode="after")
    def _check_lanes(self) -> "SurfaceLaneGroup":
        names: list[str] = []
        for i, c in enumerate(self.lanes):
            if c.scan_y:
                raise ValueError(
                    f"lane[{i}] {c.name!r} 开启了 scan_y；独立纵向叠加要求每条"
                    "车道固定横向位置（scan_y=False）")
            names.append(c.name)
        dup = sorted({n for n in names if names.count(n) > 1})
        if dup:
            raise ValueError(f"车道分组内 lane 名称重复：{dup}")
        return self


def _as_lane_group(group: Any) -> SurfaceLaneGroup:
    """接受 SurfaceLaneGroup / 含 lanes 的分组对象 / 车道工况序列。"""
    if isinstance(group, SurfaceLaneGroup):
        return group
    if isinstance(group, Mapping) and "lanes" in group:
        try:
            return SurfaceLaneGroup.model_validate(group)
        except Exception as exc:  # noqa: BLE001
            raise ValueError(f"车道分组格式非法：{exc}") from exc
    if isinstance(group, Sequence) and not isinstance(group, (str, bytes)):
        try:
            lanes = [c if isinstance(c, SurfaceVehicleCase)
                     else SurfaceVehicleCase.model_validate(c) for c in group]
            return SurfaceLaneGroup(name="INDEPENDENT_LANES", lanes=lanes)
        except Exception as exc:  # noqa: BLE001
            raise ValueError(f"车道分组格式非法：{exc}") from exc
    raise ValueError(
        "independent_lane_effects 需要 SurfaceLaneGroup、含 lanes 的分组对象"
        "或车道工况序列")


def _series(values: dict[tuple[int, int], float], y_node: int,
            x_coord: dict[int, float]) -> list[tuple[float, float]]:
    """某条横向位置上的纵向影响线：``[(x 里程, η)]``，按里程升序。"""
    pts = [(x_coord.get(xn, float(xn)), float(v))
           for (xn, yn), v in values.items() if yn == y_node]
    pts.sort(key=lambda t: t[0])
    return pts


def _pos_neg_integral(pts: list[tuple[float, float]]) -> tuple[float, float]:
    """沿纵向分段梯形积分，正部与负部分开累计：``(∫η⁺dx, ∫η⁻dx)``。

    跨零区间按线性插值找零点、拆成两段——不这么做的话，一条在零点附近来回
    振荡的影响线会把正负面积互相抵掉，q 的效应就算小了。
    """
    pos = neg = 0.0
    for (x0, e0), (x1, e1) in zip(pts, pts[1:]):
        dx = x1 - x0
        if dx <= 0.0:
            continue
        if (e0 >= 0.0) == (e1 >= 0.0):
            area = 0.5 * (e0 + e1) * dx
            if e0 >= 0.0:
                pos += area
            else:
                neg += area
            continue
        # 跨零：按线性插值切分（三角形面积，正负各一半的一半）。
        t = abs(e0) / (abs(e0) + abs(e1))          # 零点位置比例
        area = 0.5 * abs(e0) * dx * t              # 靠 e0 一侧三角形
        area2 = 0.5 * abs(e1) * dx * (1.0 - t)
        if e0 > 0.0:
            pos += area
            neg -= area2
        else:
            neg -= area
            pos += area2
    return pos, neg


def lane_effects(values: dict[tuple[int, int], float],
                 x_coord: dict[int, float],
                 y_coord: dict[int, float],
                 *, q: float = 0.0, p: float = 0.0,
                 impact: float = 1.0, reduction: float = 1.0,
                 lanes: int = 1) -> dict[str, Any]:
    """把单位荷载影响面换算成车道荷载效应（影响线加载）。

    `q` 均布（N/m）、`p` 集中（N）；`impact` 是放大倍数（1+μ）；`reduction`
    横向折减；`lanes` 车道数。三者按 ``m = lanes · reduction`` 折进均布与集中
    两项（与内核 `Lane3D` 同口径）。返回值里 `factor = impact · lanes ·
    reduction`，报告据此说明"这就是相乘的那一步"。
    """
    if not values:
        return {"status": "empty"}
    if q < 0.0 or p < 0.0:
        raise ValueError("车道荷载 q、p 不能为负（方向由影响线符号决定）")
    m = float(lanes) * float(reduction)
    if m <= 0.0:
        raise ValueError("车道数 × 横向折减必须 > 0")
    per_lane: list[dict[str, Any]] = []
    for y_node in sorted({yn for _, yn in values}):
        pts = _series(values, y_node, x_coord)
        if len(pts) < 2:
            continue
        xs = [t[0] for t in pts]
        etas = [t[1] for t in pts]
        pos, neg = _pos_neg_integral(pts)
        imax = max(range(len(etas)), key=lambda i: etas[i])
        imin = min(range(len(etas)), key=lambda i: etas[i])
        # 最大效应：q 满布正影响区 + P 放在 η 最大处（最小效应同理取负区）。
        hi = q * pos + p * etas[imax] if etas[imax] > 0 else q * pos
        lo = q * neg + p * etas[imin] if etas[imin] < 0 else q * neg
        per_lane.append({
            "y_node": int(y_node),
            "y": float(y_coord.get(y_node, float("nan"))),
            "max": hi * m * impact,
            "max_x": xs[imax],
            "min": lo * m * impact,
            "min_x": xs[imin],
            "eta_max": etas[imax],
            "eta_min": etas[imin],
        })
    if not per_lane:
        return {"status": "empty"}
    hi = max(per_lane, key=lambda r: r["max"])
    lo = min(per_lane, key=lambda r: r["min"])
    return {
        "status": "ok",
        "max": hi["max"], "max_x": hi["max_x"], "max_y": hi["y"],
        "max_y_node": hi["y_node"],
        "min": lo["min"], "min_x": lo["min_x"], "min_y": lo["y"],
        "min_y_node": lo["y_node"],
        "per_lane": per_lane,
        "q": float(q), "p": float(p),
        "impact": float(impact), "reduction": float(reduction),
        "lanes": int(lanes), "factor": m * float(impact),
        "source": "影响面 η × 车道荷载（影响线加载，BridgeStudio 后处理）",
    }


def jtg_d60_peak(span: float) -> tuple[float, float]:
    """JTG D60 车道荷载（单车道）：qk=10.5 kN/m；Pk 按跨径线性内插。

    与内核 `*LANE_3D CODE=JTG_D60` 同一口径（L≤5 m 取 270 kN、L≥50 m 取
    360 kN，中间线性）。放在这里是为了让"影响面 → 效应"在**没有显式 q/P**
    的规范模式下也能算，而不是给一张全 0 的效应表。
    """
    q = 10.5e3
    if span <= 5.0:
        p = 270.0e3
    elif span >= 50.0:
        p = 360.0e3
    else:
        p = 270.0e3 + (360.0e3 - 270.0e3) * (span - 5.0) / 45.0
    return q, p


def _node_xy(node_xy: Mapping[Any, Any], node: int) -> tuple[float, float]:
    if node not in node_xy:
        raise ValueError(f"影响面网格节点 {node} 缺少坐标")
    raw = node_xy[node]
    if hasattr(raw, "x") and hasattr(raw, "y"):
        x, y = float(raw.x), float(raw.y)
    else:
        try:
            x, y = raw
            x, y = float(x), float(y)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"节点 {node} 坐标必须是 (x,y) 或含 .x/.y 的对象") from exc
    if not (math.isfinite(x) and math.isfinite(y)):
        raise ValueError(f"节点 {node} 坐标必须为有限数")
    return x, y


def surface_from_nodes(
    values: Mapping[tuple[int, int], float],
    x_nodes: Sequence[int], y_nodes: Sequence[int],
    node_xy: Mapping[Any, Any], *, label: str = "SURFACE_3D",
) -> InfluenceSurface2D:
    """把 ``(x_node,y_node)->eta`` 还原成真实坐标上的规则二维影响面。

    ``x_nodes`` 提供纵向坐标（取各节点的 ``x``），``y_nodes`` 提供横向坐标
    （取各节点的 ``y``）。必须存在完整笛卡尔积分点；缺交点、额外点、重复/
    非递增网格、未知节点或非有限值均拒绝，不插值补点。
    """
    if not isinstance(values, Mapping) or not values:
        raise ValueError("影响面 values 不能为空")
    xs_in = [int(x) for x in x_nodes]
    ys_in = [int(y) for y in y_nodes]
    if len(xs_in) < 2 or len(ys_in) < 1:
        raise ValueError("影响面网格至少需要 2 个纵向节点与 1 个横向节点")
    if len(set(xs_in)) != len(xs_in) or len(set(ys_in)) != len(ys_in):
        raise ValueError("影响面 x_nodes/y_nodes 不能有重复节点")
    xs_pairs = sorted((_node_xy(node_xy, n)[0], n) for n in xs_in)
    ys_pairs = sorted((_node_xy(node_xy, n)[1], n) for n in ys_in)
    xs = [p[0] for p in xs_pairs]
    ys = [p[0] for p in ys_pairs]
    if any(b <= a for a, b in zip(xs, xs[1:])):
        raise ValueError("影响面纵向节点坐标必须互异且递增（排序后仍重叠）")
    if len(ys) > 1 and any(b <= a for a, b in zip(ys, ys[1:])):
        raise ValueError("影响面横向节点坐标必须互异且递增（排序后仍重叠）")
    x_ids = [p[1] for p in xs_pairs]
    y_ids = [p[1] for p in ys_pairs]
    expected = {(xn, yn) for xn in x_ids for yn in y_ids}
    actual = set(values)
    missing = sorted(expected - actual)
    extra = sorted(actual - expected)
    if missing or extra:
        raise ValueError(
            f"影响面网格点不完整：缺少 {len(missing)} 个，额外 {len(extra)} 个"
            + (f"；缺例 {missing[:3]}" if missing else "")
            + (f"；多例 {extra[:3]}" if extra else ""))
    eta = [[float(values[(xn, yn)]) for yn in y_ids] for xn in x_ids]
    return InfluenceSurface2D(label=label, x=xs, y=ys, eta=eta)


def contact_patch_average(
    surface: InfluenceSurface2D, wheel_x: float, wheel_y: float,
    length_m: float, width_m: float, order: int = 3,
) -> float:
    """有限矩形轮迹面上的 η 平均值（沿 x 长 length_m、沿 y 宽 width_m）。

    使用 order×order Gauss-Legendre 积分；矩形完全落在影响面外时按 η=0
    处理，部分越界时界外积分点贡献 0，不向面外外推。length/width <=0 时
    退化为单点双线性插值，不改变旧点轮位口径。
    """
    if not (math.isfinite(length_m) and math.isfinite(width_m)):
        raise ValueError("接触面尺寸必须为有限数")
    if length_m < 0.0 or width_m < 0.0:
        raise ValueError("接触面尺寸不能为负")
    if length_m == 0.0 and width_m == 0.0:
        return surface.eta_at(float(wheel_x), float(wheel_y))
    if (length_m > 0.0) != (width_m > 0.0):
        raise ValueError("接触面 length_m 与 width_m 必须同时 >0 或同时为 0")
    nodes, weights = gauss_legendre_rule(order)
    total = 0.0
    for xi, wi in zip(nodes, weights):
        sx = float(wheel_x) + 0.5 * float(length_m) * xi
        for eta, wj in zip(nodes, weights):
            sy = float(wheel_y) + 0.5 * float(width_m) * eta
            total += wi * wj * surface.eta_at(sx, sy)
    return 0.25 * total


def _grid_nodes_by_coord(
    x_nodes: Sequence[int], y_nodes: Sequence[int],
    node_xy: Mapping[Any, Any], *, tol: float = 1e-7,
) -> tuple[list[float], list[float], list[list[int]]]:
    """把车行道面规则网格还原为 ``x坐标×y坐标→真实节点号``；缺交点拒绝。"""
    xs_in = [int(n) for n in x_nodes]
    ys_in = [int(n) for n in y_nodes]
    if len(xs_in) < 2 or len(ys_in) < 1:
        raise ValueError("车行道面网格至少需要 2 个纵向节点与 1 个横向节点")
    if len(set(xs_in)) != len(xs_in) or len(set(ys_in)) != len(ys_in):
        raise ValueError("车行道面 x_nodes/y_nodes 不能重复")
    x_pairs = sorted((_node_xy(node_xy, n)[0], n) for n in xs_in)
    y_pairs = sorted((_node_xy(node_xy, n)[1], n) for n in ys_in)
    xs = [p[0] for p in x_pairs]
    ys = [p[0] for p in y_pairs]
    if any(b <= a for a, b in zip(xs, xs[1:])):
        raise ValueError("车行道面纵向节点坐标必须互异")
    if len(ys) > 1 and any(b <= a for a, b in zip(ys, ys[1:])):
        raise ValueError("车行道面横向节点坐标必须互异")
    coords: list[tuple[float, float, int]] = []
    for nid, raw in node_xy.items():
        x, y = _node_xy(node_xy, nid)
        coords.append((x, y, int(nid)))
    grid: list[list[int]] = []
    for x in xs:
        row: list[int] = []
        for y in ys:
            hits = [nid for nx, ny, nid in coords
                    if abs(nx - x) <= tol and abs(ny - y) <= tol]
            if len(hits) != 1:
                raise ValueError(
                    f"车行道面交点 ({x:g}, {y:g}) 缺少唯一节点，无法分配等效静力荷载")
            row.append(hits[0])
        grid.append(row)
    return xs, ys, grid


def _bilinear_nodal_weights(
    xs: Sequence[float], ys: Sequence[float], grid: Sequence[Sequence[int]],
    px: float, py: float,
) -> list[tuple[int, float]]:
    """单个轮位在规则网格上的双线性形函数节点权重；面外返回空。"""
    tol = 1e-9
    if (px < xs[0] - tol or px > xs[-1] + tol
            or py < ys[0] - tol or py > ys[-1] + tol):
        return []
    px = min(max(float(px), xs[0]), xs[-1])
    py = min(max(float(py), ys[0]), ys[-1])
    i = 0
    while i < len(xs) - 2 and xs[i + 1] < px:
        i += 1
    x0, x1 = xs[i], xs[i + 1]
    rx = (px - x0) / (x1 - x0) if x1 > x0 else 0.0
    if len(ys) == 1:
        return [(grid[i][0], 1.0 - rx), (grid[i + 1][0], rx)]
    j = 0
    while j < len(ys) - 2 and ys[j + 1] < py:
        j += 1
    y0, y1 = ys[j], ys[j + 1]
    ry = (py - y0) / (y1 - y0) if y1 > y0 else 0.0
    vals = (
        (grid[i][j], (1.0 - rx) * (1.0 - ry)),
        (grid[i + 1][j], rx * (1.0 - ry)),
        (grid[i][j + 1], (1.0 - rx) * ry),
        (grid[i + 1][j + 1], rx * ry),
    )
    return [(node, w) for node, w in vals if abs(w) > 1e-15]


def vehicle_nodal_loads(
    x_nodes: Sequence[int], y_nodes: Sequence[int],
    node_xy: Mapping[Any, Any],
    case: SurfaceVehicleCase | Mapping[str, Any],
    *, head_x: float, head_y: float | None = None, dof: int = 3,
) -> dict[str, Any]:
    """把某控制车头位置的实际轮载分配为静态节点荷载。

    每个轮位按车行道面网格的双线性形函数分配到相邻节点；有限轮迹面沿用
    ``contact_length_m/contact_width_m/contact_order`` 高斯积分点分别分配。
    对任一与网格双线性一致的线性影响面，节点荷载加权响应严格等于原轮载响应。
    """
    obj = (case if isinstance(case, SurfaceVehicleCase)
           else SurfaceVehicleCase.model_validate(case))
    if isinstance(dof, bool) or not isinstance(dof, int) or not 1 <= dof <= 6:
        raise ValueError("静力节点荷载 dof 必须是 1~6 的整数")
    if not math.isfinite(float(head_x)):
        raise ValueError("控制车头 head_x 必须为有限数")
    if head_y is None:
        head_y_val = float(obj.y_fixed_m)
    else:
        if not math.isfinite(float(head_y)):
            raise ValueError("控制车头 head_y 必须为有限数")
        head_y_val = float(head_y)
    xs, ys, grid = _grid_nodes_by_coord(x_nodes, y_nodes, node_xy)
    active_patch = obj.contact_length_m > 0.0 and obj.contact_width_m > 0.0
    nodes_r, nodes_w = (gauss_legendre_rule(obj.contact_order)
                        if active_patch else ((0.0,), (2.0,)))
    acc: dict[int, float] = {}
    total = 0.0
    for axle in obj.axles:
        total += float(axle.load_N)
        wheel_x = (float(head_x) - float(axle.dx_m)
                   if obj.direction == "FORWARD"
                   else float(head_x) + float(axle.dx_m))
        wheel_y = head_y_val + float(axle.dy_m)
        if active_patch:
            for xi, wi in zip(nodes_r, nodes_w):
                for eta, wj in zip(nodes_r, nodes_w):
                    px = wheel_x + 0.5 * obj.contact_length_m * xi
                    py = wheel_y + 0.5 * obj.contact_width_m * eta
                    part = float(axle.load_N) * wi * wj * 0.25
                    for node, w in _bilinear_nodal_weights(xs, ys, grid, px, py):
                        acc[node] = acc.get(node, 0.0) + part * w
        else:
            for node, w in _bilinear_nodal_weights(xs, ys, grid, wheel_x, wheel_y):
                acc[node] = acc.get(node, 0.0) + float(axle.load_N) * w
    loads = [[int(node), int(dof), float(force)]
             for node, force in sorted(acc.items()) if abs(force) > 1e-12]
    assigned = sum(row[2] for row in loads)
    out: dict[str, Any] = {
        "status": "ok", "case": obj.name, "direction": obj.direction,
        "head_x_m": float(head_x), "head_y_m": head_y_val,
        "dof": int(dof), "axles": len(obj.axles),
        "total_wheel_load_N": total,
        "assigned_load_N": assigned,
        "outside_load_N": max(0.0, total - assigned),
        "nodes_loaded": len(loads), "loads": loads,
        "grid": {"x": xs, "y": ys},
        "note": (
            "按车行道面网格双线性形函数分配轮载；面外轮载计为未分配到节点。"
            "对双线性影响面响应与原轮载扫描同值；节点荷载用于静力对照/组合，"
            "不含动力冲击或规范合格判定。"),
    }
    if active_patch:
        out["contact_patch"] = {
            "active": True, "length_m": float(obj.contact_length_m),
            "width_m": float(obj.contact_width_m),
            "order": int(obj.contact_order),
            "quadrature_points_per_axle": int(obj.contact_order) ** 2,
            "quadrature": "gauss_legendre",
        }
    return out


def _scan_surface_patch(
    surface: InfluenceSurface2D, case: SurfaceVehicleCase,
    *, include_grid: bool = False,
) -> dict[str, Any]:
    """带有限轮迹面的逐位置扫描；响应键与 ``scan_surface`` 完全同构。"""
    xs = _positions(surface.x[0], surface.x[-1], case.step_x_m)
    ys = (_positions(case.y_lo_m, case.y_hi_m, case.step_y_m)
          if case.scan_y else [case.y_fixed_m])
    axles = [(float(a.load_N), float(a.dx_m), float(a.dy_m)) for a in case.axles]
    best = (0.0, xs[0], ys[0])
    worst = (0.0, xs[0], ys[0])
    tracer: list[list[float]] = []
    grid: list[list[float]] = []
    for px in xs:
        # 与 influence_surface_2d.scan_surface 同口径：负响应不得夹到 0。
        row_best = (-math.inf, ys[0])
        for py in ys:
            total = 0.0
            for load, dx, dy in axles:
                ax = px - dx if case.direction == "FORWARD" else px + dx
                eta = contact_patch_average(
                    surface, ax, py + dy,
                    case.contact_length_m, case.contact_width_m, case.contact_order)
                total += load * eta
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
    patch = {
        "active": True,
        "length_m": float(case.contact_length_m),
        "width_m": float(case.contact_width_m),
        "order": int(case.contact_order),
        "samples_per_wheel": int(case.contact_order) ** 2,
        "quadrature": "gauss_legendre",
        "outside_surface": "zero_influence",
    }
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
        "tracer": tracer, "grid": grid, "contact_patch": patch,
        "note": (f"扫描 {len(xs)}×{len(ys)} 个位置，纵向步长 {case.step_x_m:g} m；"
                 + (f"横向步长 {case.step_y_m:g} m；" if case.scan_y
                    else "横向位置固定；")
                 + f"每个轮位按 {case.contact_length_m:g}×{case.contact_width_m:g} m "
                   f"矩形轮迹面做 {case.contact_order}×{case.contact_order} "
                   "Gauss-Legendre 平均，面外积分点取零影响。"),
    }


def vehicle_effects(
    values: Mapping[tuple[int, int], float],
    x_nodes: Sequence[int], y_nodes: Sequence[int],
    node_xy: Mapping[Any, Any], case: SurfaceVehicleCase | Mapping[str, Any],
    *, label: str = "SURFACE_3D", include_grid: bool = False,
) -> dict[str, Any]:
    """在 3D 车行道面影响面上按实际轴距/轮位逐位置扫描并返回 Tracer。"""
    if isinstance(case, SurfaceVehicleCase):
        obj = case
    else:
        try:
            obj = SurfaceVehicleCase.model_validate(case)
        except Exception as exc:  # noqa: BLE001
            raise ValueError(f"车辆工况格式非法：{exc}") from exc
    surf = surface_from_nodes(values, x_nodes, y_nodes, node_xy, label=label)
    active_patch = obj.contact_length_m > 0.0 and obj.contact_width_m > 0.0
    if active_patch:
        res = _scan_surface_patch(surf, obj, include_grid=include_grid)
    else:
        res = scan_surface(surf, obj, include_grid=include_grid)
    res["surface_grid"] = {
        "x": list(surf.x), "y": list(surf.y), "points": len(values),
    }
    if active_patch:
        res["interpolation"] = "gauss_legendre_contact_patch_average_on_bilinear_eta"
        res["scope"] = "finite_wheel_contact_patch_no_lateral_distribution_factor"
    else:
        res["interpolation"] = "bilinear_on_3d_lane_surface_eta"
        res["scope"] = "actual_axle_wheel_point_loads_no_lateral_distribution_factor"
    return res


def _unique_state_components(target_meta: Sequence[Mapping[str, Any]]) -> tuple[
        list[str], list[dict[str, Any]]]:
    comps: list[str] = []
    mapping: list[dict[str, Any]] = []
    used: set[str] = set()
    for i, meta in enumerate(target_meta):
        label = str(meta.get("label") or f"target_{i + 1}")
        node, dof = meta.get("node"), meta.get("dof")
        explicit = meta.get("component")
        if explicit is not None and str(explicit).strip():
            base = str(explicit).strip()
            if base in used:
                raise ValueError(f"并发状态分量名重复：{base!r}")
            comp = base
        else:
            if node is not None and dof is not None:
                base = f"T{int(node)}_{int(dof)}"
            else:
                body = "".join(ch if ch.isalnum() else "_" for ch in label).strip("_")
                base = "T" + (body or str(i + 1))
            comp = base
            k = 2
            while comp in used:
                comp = f"{base}_{k}"
                k += 1
        used.add(comp)
        comps.append(comp)
        mapping.append({"component": comp, "label": label,
                        "node": node, "dof": dof})
    return comps, mapping


def surface_state_effects_from_effects(
    effects: Sequence[Mapping[str, Any]],
    case: SurfaceVehicleCase | Mapping[str, Any],
    *,
    target_meta: Sequence[Mapping[str, Any]] | None = None,
) -> dict[str, Any]:
    """从同一固定横向位置已算出的多目标 Tracer 组装并发状态。

    ``effects`` 每项是 ``vehicle_effects`` 的返回；全部必须为 ``scan_y=False``、
    同一组纵向车头位置与同一固定 y。只读取已算 Tracer，不重新插值。
    """
    obj = (case if isinstance(case, SurfaceVehicleCase)
           else SurfaceVehicleCase.model_validate(case))
    if obj.scan_y:
        raise ValueError("并发状态要求横向位置固定（scan_y=False）；横向扫描时各响应"
                         "最不利 y 不同，不能拼成同一车辆位置的状态")
    seq = list(effects)
    if len(seq) < 2:
        raise ValueError("多目标并发状态至少需要两个响应目标")
    if target_meta is not None and len(target_meta) != len(seq):
        raise ValueError("target_meta 数量必须与 effects 一致")
    if target_meta is None:
        target_meta = [{"label": str(e.get("label") or f"T{i + 1}")}
                       for i, e in enumerate(seq)]
    for i, eff in enumerate(seq):
        if not isinstance(eff, Mapping) or eff.get("scan_y") is not False:
            raise ValueError(f"第 {i + 1} 个效果不是固定横向扫描结果")
        if len(eff.get("tracer") or []) < 2:
            raise ValueError(f"第 {i + 1} 个效果 Tracer 点数不足 2")
    first_tr = list(seq[0]["tracer"])
    xs = [float(r[0]) for r in first_tr]
    ys = [float(r[1]) for r in first_tr]
    if any(b <= a for a, b in zip(xs, xs[1:])):
        raise ValueError("并发状态 Tracer 纵向位置非递增")
    if any(not math.isclose(y, ys[0], rel_tol=0.0, abs_tol=1e-9) for y in ys[1:]):
        raise ValueError("固定横向扫描的 Tracer y 不一致")
    vals_by_target: list[list[float]] = []
    for i, eff in enumerate(seq):
        tr = list(eff["tracer"])
        if len(tr) != len(xs):
            raise ValueError(f"第 {i + 1} 个效果 Tracer 点数不一致")
        for a, b in zip(xs, [float(r[0]) for r in tr]):
            if not math.isclose(a, b, rel_tol=1e-12, abs_tol=1e-12):
                raise ValueError("多目标 Tracer 纵向扫描位置不一致，不能按位置并发")
        for a, b in zip(ys, [float(r[1]) for r in tr]):
            if not math.isclose(a, b, rel_tol=0.0, abs_tol=1e-9):
                raise ValueError("多目标 Tracer 横向固定位置不一致")
        vals_by_target.append([float(r[2]) for r in tr])
    comps, comp_map = _unique_state_components(target_meta)
    tracer = [
        [xs[i]] + [vals_by_target[j][i] for j in range(len(seq))]
        for i in range(len(xs))
    ]
    times = [float(r[3]) if len(r) > 3 else
             (xs[i] / obj.speed_mps if obj.speed_mps > 0.0 else 0.0)
             for i, r in enumerate(first_tr)]
    extremes: dict[str, dict[str, float]] = {}
    for j, comp in enumerate(comps):
        vals = vals_by_target[j]
        imin = min(range(len(vals)), key=lambda i: vals[i])
        imax = max(range(len(vals)), key=lambda i: vals[i])
        extremes[comp] = {
            "min": vals[imin], "min_x": xs[imin],
            "max": vals[imax], "max_x": xs[imax],
        }
    out: dict[str, Any] = {
        "status": "ok",
        "mode": "synchronous_fixed_lateral_surface_vehicle_state",
        "simultaneous_positions": True,
        "direction": obj.direction, "speed_mps": float(obj.speed_mps),
        "step_x_m": float(obj.step_x_m), "y_fixed_m": float(obj.y_fixed_m),
        "x_positions": xs, "time_s": times,
        "components": comps, "component_map": {m["component"]: m for m in comp_map},
        "target_count": len(seq), "component_count": len(comps),
        "extremes": extremes, "tracer": tracer,
        "interpolation": str(seq[0].get("interpolation") or ""),
        "note": (
            "同一车头纵向位置 x 与固定横向位置 y 下同时计算全部响应目标，"
            "不把不同位置或不同最不利 y 的边际极值拼成并发状态；可经 "
            "surface_state_effect_states 转为 EffectState 进入完整状态组合。"),
    }
    if seq[0].get("contact_patch"):
        out["contact_patch"] = dict(seq[0]["contact_patch"])
    return out


def surface_state_effects(
    targets: Sequence[Mapping[str, Any]],
    x_nodes: Sequence[int], y_nodes: Sequence[int],
    node_xy: Mapping[Any, Any],
    case: SurfaceVehicleCase | Mapping[str, Any],
    *,
    component_names: Mapping[str, str] | None = None,
) -> dict[str, Any]:
    """对多目标车行道面与固定横向车辆工况做同位置并发扫描。"""
    obj = (case if isinstance(case, SurfaceVehicleCase)
           else SurfaceVehicleCase.model_validate(case))
    seq = list(targets)
    if len(seq) < 2:
        raise ValueError("多目标并发状态至少需要两个响应目标")
    if obj.scan_y:
        raise ValueError("并发状态要求横向位置固定（scan_y=False）")
    effs: list[dict[str, Any]] = []
    metas: list[dict[str, Any]] = []
    for i, target in enumerate(seq):
        if not isinstance(target, Mapping) or not isinstance(
                target.get("values"), Mapping):
            raise ValueError(f"第 {i + 1} 个响应目标缺少 values")
        label = str(target.get("label") or f"target_{i + 1}")
        effs.append(vehicle_effects(
            target["values"], x_nodes, y_nodes, node_xy, obj, label=label))
        metas.append({
            "label": label, "node": target.get("node"),
            "dof": target.get("dof"),
            "component": (component_names or {}).get(label),
        })
    return surface_state_effects_from_effects(effs, obj, target_meta=metas)


def surface_state_effect_states(
    state_scan: Mapping[str, Any], *,
    functional: Mapping[str, float] | None = None,
    name: str = "F",
) -> list[Any]:
    """把已算并发状态转为 ``EffectState`` 列表；可显式施加线性泛函。"""
    from load_combination import EffectState

    if not isinstance(state_scan, Mapping) or state_scan.get("status") != "ok":
        raise ValueError("没有成功的并发状态扫描结果")
    comps = list(state_scan.get("components") or [])
    tr = list(state_scan.get("tracer") or [])
    if not comps or not tr or any(len(r) != 1 + len(comps) for r in tr):
        raise ValueError("并发状态分量/Tracer 结构不一致")
    coeffs: dict[str, float] | None = None
    if functional is not None:
        if not isinstance(functional, Mapping) or not functional:
            raise ValueError("functional 必须是非空 {分量: 系数} 映射")
        unknown = sorted(set(functional) - set(comps))
        if unknown:
            raise ValueError(f"functional 引用了不存在的分量：{unknown}")
        coeffs = {}
        for key, value in functional.items():
            if isinstance(value, bool) or not isinstance(value, (int, float)) \
                    or not math.isfinite(float(value)):
                raise ValueError(f"functional 系数 {key!r} 非有限")
            coeffs[str(key)] = float(value)
    out: list[Any] = []
    seen: set[str] = set()
    case_name = str(state_scan.get("case") or "VEHICLE")
    for i, row in enumerate(tr):
        x = float(row[0])
        sid = f"{case_name}@x{x:.12g}"
        if sid in seen:
            sid = f"{sid}#{i}"
        seen.add(sid)
        if coeffs is None:
            comp_vals = {comp: float(row[j + 1]) for j, comp in enumerate(comps)}
        else:
            comp_vals = {name: sum(coeffs.get(comp, 0.0) * float(row[j + 1])
                                   for j, comp in enumerate(comps))}
        out.append(EffectState(sid, comp_vals))
    return out


def surface_state_table(state_scan: Mapping[str, Any]) -> dict[str, Any]:
    """并发状态摘要表物料：每目标一行极值与同一车头 x。"""
    if not isinstance(state_scan, Mapping) or state_scan.get("status") != "ok":
        return {}
    comps = list(state_scan.get("components") or [])
    ext = dict(state_scan.get("extremes") or {})
    cmap = dict(state_scan.get("component_map") or {})
    rows: list[list[Any]] = []
    for comp in comps:
        e = ext.get(comp) or {}
        m = cmap.get(comp) or {}
        rows.append([
            state_scan.get("case", "?"), comp, m.get("label", comp),
            m.get("node", "—"), m.get("dof", "—"),
            f"{float(e['min']):.6g}", f"{float(e['min_x']):.4g}",
            f"{float(e['max']):.6g}", f"{float(e['max_x']):.4g}",
        ])
    if not rows:
        return {}
    return {
        "title": f"固定横向多目标并发状态（{state_scan.get('case', '?')}）",
        "headers": ["工况", "状态分量", "响应目标标签", "节点", "DOF",
                    "最小", "位置 x (m)", "最大", "位置 x (m)"],
        "rows": rows,
        "note": (
            f"横向固定 y={float(state_scan.get('y_fixed_m') or 0.0):g} m，"
            f"同一车头 x 同时计算 {len(comps)} 个响应目标；数值沿用内核响应单位"
            "（不同 DOF 可为 m/rad 等，不互相换算），可转为 EffectState 与永久/"
            "其他作用组合。仅固定横向单车辆/同步并排，不含规范合格判定。"),
    }


def merge_lane_cases(
    cases: Sequence[SurfaceVehicleCase | Mapping[str, Any]], *,
    lateral_offsets_m: Sequence[float] | None = None,
    name: str = "MULTI_LANE",
    step_x_m: float | None = None,
    step_y_m: float | None = None,
    speed_mps: float | None = None,
) -> SurfaceVehicleCase:
    """把多条固定横向位置的车道并列为同一纵向车头基准的联合车队。

    各输入工况必须是 ``scan_y=False``（横向位置固定），其 ``y_fixed_m`` 与
    ``lateral_offsets_m`` 都显式写入每个实际轮位的 ``dy_m``；不再乘以
    ``lane_count/reduction``。当前只支持各车道共用纵向车头基准，不支持各车道
    独立纵向最不利位置优化。
    """
    seq = list(cases)
    if not seq:
        raise ValueError("merge_lane_cases 至少需要一条车道工况")
    objs: list[SurfaceVehicleCase] = []
    for i, c in enumerate(seq):
        if isinstance(c, SurfaceVehicleCase):
            objs.append(c)
        else:
            try:
                objs.append(SurfaceVehicleCase.model_validate(c))
            except Exception as exc:  # noqa: BLE001
                raise ValueError(f"cases[{i}] 车辆工况非法：{exc}") from exc
    if lateral_offsets_m is None:
        shifts = [0.0] * len(objs)
    else:
        shifts = [float(x) for x in lateral_offsets_m]
        if len(shifts) != len(objs):
            raise ValueError("lateral_offsets_m 数量必须与 cases 一致")
        if any(not math.isfinite(x) for x in shifts):
            raise ValueError("lateral_offsets_m 必须全部为有限数")
    for i, c in enumerate(objs):
        if c.scan_y:
            raise ValueError(
                f"cases[{i}] 仍是横向扫描工况；并排列车请先固定 scan_y=False "
                "并用车道中心/横向偏移显式定位")
        if c.direction != objs[0].direction:
            raise ValueError("并排列车各工况 direction 必须一致")
    for i, c in enumerate(objs[1:], start=1):
        if (not math.isclose(c.contact_length_m, objs[0].contact_length_m,
                             rel_tol=1e-12, abs_tol=1e-12)
                or not math.isclose(c.contact_width_m, objs[0].contact_width_m,
                                    rel_tol=1e-12, abs_tol=1e-12)
                or (objs[0].contact_length_m > 0.0
                    and c.contact_order != objs[0].contact_order)):
            raise ValueError(
                f"cases[{i}] 的接触面尺寸/积分阶数与首条车道不一致；"
                "并排列车必须使用相同轮迹面口径")
    if step_x_m is None:
        if any(not math.isclose(c.step_x_m, objs[0].step_x_m,
                                rel_tol=1e-12, abs_tol=1e-12) for c in objs[1:]):
            raise ValueError("各车道 step_x_m 不一致，请显式给统一 step_x_m")
        sx = objs[0].step_x_m
    else:
        sx = float(step_x_m)
        if not math.isfinite(sx) or sx <= 0.0:
            raise ValueError("step_x_m 必须为正有限数")
    sy = float(step_y_m) if step_y_m is not None else float(objs[0].step_y_m)
    if not math.isfinite(sy) or sy <= 0.0:
        raise ValueError("step_y_m 必须为正有限数")
    if speed_mps is None:
        if any(not math.isclose(c.speed_mps, objs[0].speed_mps,
                                rel_tol=1e-12, abs_tol=1e-12) for c in objs[1:]):
            raise ValueError("各车道 speed_mps 不一致，请显式给统一 speed_mps")
        speed = objs[0].speed_mps
    else:
        speed = float(speed_mps)
        if not math.isfinite(speed) or speed < 0.0:
            raise ValueError("speed_mps 必须为非负有限数")
    axles: list[SurfaceAxle] = []
    for c, shift in zip(objs, shifts):
        base_y = float(c.y_fixed_m) + shift
        for a in c.axles:
            axles.append(SurfaceAxle(
                load_N=a.load_N, dx_m=a.dx_m, dy_m=a.dy_m + base_y))
    return SurfaceVehicleCase(
        name=name, axles=axles, step_x_m=sx, step_y_m=sy,
        y_lo_m=0.0, y_hi_m=0.0, scan_y=False, y_fixed_m=0.0,
        speed_mps=speed, direction=objs[0].direction,
        contact_length_m=objs[0].contact_length_m,
        contact_width_m=objs[0].contact_width_m,
        contact_order=objs[0].contact_order)


def independent_lane_effects(
    values: Mapping[tuple[int, int], float],
    x_nodes: Sequence[int], y_nodes: Sequence[int],
    node_xy: Mapping[Any, Any],
    group: SurfaceLaneGroup | Mapping[str, Any] | Sequence[Any],
    *, label: str = "SURFACE_3D",
) -> dict[str, Any]:
    """多车道独立纵向最不利叠加包络（实际轮位，线性叠加）。

    每条车道固定横向位置（``scan_y=False``），各自在 3D 影响面上独立扫描
    车头纵向位置取极值，再把同一响应目标的逐车道最大/最小值线性相加。
    在给定离散扫描位置与线性响应前提下，独立布置的 max/min 包络就是
    Σmax/Σmin；它不是所有车道共用同一纵向车头位置的同步车队（同步车队
    用 ``merge_lane_cases`` 合并后调用 ``vehicle_effects``），也不保证不同
    响应分量之间的并发性。
    """
    obj = _as_lane_group(group)
    lanes: list[dict[str, Any]] = []
    for i, c in enumerate(obj.lanes):
        try:
            eff = vehicle_effects(
                values, x_nodes, y_nodes, node_xy, c, label=label)
        except Exception as exc:  # noqa: BLE001
            raise ValueError(f"车道 {c.name!r} 扫描失败：{exc}") from exc
        lane_rec = {
            "lane_index": i,
            "name": c.name,
            "y_fixed_m": float(c.y_fixed_m),
            "direction": c.direction,
            "step_x_m": float(c.step_x_m),
            "speed_mps": float(c.speed_mps),
            "axles": int(eff["axles"]),
            "total_load_N": float(eff["total_load_N"]),
            "max_N": float(eff["max_N"]),
            "x_max": float(eff["x_max"]),
            "y_max": float(eff["y_max"]),
            "min_N": float(eff["min_N"]),
            "x_min": float(eff["x_min"]),
            "y_min": float(eff["y_min"]),
            "tracer": eff["tracer"],
        }
        if eff.get("contact_patch"):
            lane_rec["contact_patch"] = eff["contact_patch"]
        lanes.append(lane_rec)
    total_load = sum(l["total_load_N"] for l in lanes)
    max_total = sum(l["max_N"] for l in lanes)
    min_total = sum(l["min_N"] for l in lanes)
    if not all(math.isfinite(v) for v in (total_load, max_total, min_total)):
        raise ValueError("多车道独立纵向叠加结果含非有限值")
    out = {
        "status": "ok",
        "name": obj.name,
        "mode": "independent_longitudinal_lanes",
        "simultaneous_positions": False,
        "n_lanes": len(lanes),
        "axles": sum(l["axles"] for l in lanes),
        "total_load_N": total_load,
        "max_N": max_total,
        "min_N": min_total,
        "lanes": lanes,
        "max_controls": [
            {"lane": l["name"], "x": l["x_max"], "y": l["y_max"],
             "value": l["max_N"]} for l in lanes],
        "min_controls": [
            {"lane": l["name"], "x": l["x_min"], "y": l["y_min"],
             "value": l["min_N"]} for l in lanes],
        "interpolation": "bilinear_on_3d_lane_surface_eta",
        "scope": "independent_longitudinal_lane_envelope_no_lateral_distribution_factor",
        "source": "surface_load_3d.independent_lane_effects(3D *LANE_SURFACE_3D eta)",
        "note": (
            "各车道固定在自身横向位置独立取纵向最不利车头位置后线性叠加；"
            "不是同一纵向车头位置的同步车队，也不保证不同响应分量之间并发。"
            + ("各车道按给定矩形轮迹面做 Gauss-Legendre 积分，面外积分点取"
               "零影响，" if any(l.get("contact_patch") for l in lanes)
               else "点轮位双线性插值，")
            + "不乘隐藏横向分布系数，不含车桥耦合，不等同 Midas 对拍。"),
    }
    patches = [l["contact_patch"] for l in lanes if l.get("contact_patch")]
    if patches:
        out["contact_patch"] = {
            "active": True,
            "lanes": patches,
            "note": "逐车道接触面口径见 lanes；不同车道可设置不同 Patch，但各自必须完整显式给出。",
        }
        out["interpolation"] = "gauss_legendre_contact_patch_average_on_bilinear_eta"
    return out


def vehicle_table(eff: dict[str, Any]) -> dict[str, Any]:
    """实际轴列/轮位影响面扫描的极值与位置表物料。"""
    if (not eff or eff.get("mode") == "independent_longitudinal_lanes"
            or not all(k in eff for k in ("max_N", "x_max", "y_max",
                                          "min_N", "x_min", "y_min"))):
        return {}
    rows = [
        ["最大", f"{float(eff['max_N']):.6g}",
         f"{float(eff['x_max']):.3f}", f"{float(eff['y_max']):.3f}"],
        ["最小", f"{float(eff['min_N']):.6g}",
         f"{float(eff['x_min']):.3f}", f"{float(eff['y_min']):.3f}"],
    ]
    patch = eff.get("contact_patch") or {}
    if patch.get("active"):
        method = (
            f"每轮位按 {float(patch['length_m']):g}×{float(patch['width_m']):g} m "
            f"矩形轮迹面做 {int(patch['order'])}×{int(patch['order'])} "
            "Gauss-Legendre 积分，面外积分点取零影响，峰值仍取决于扫描步长，"
            "不乘隐藏横向分布系数；不含车桥耦合，不等同 Midas 对拍。")
    else:
        method = ("按实际轴距/轮距在 3D 影响面网格上双线性插值，峰值取决于扫描步长，"
                  "不乘隐藏横向分布系数；不含轮迹面接触积分、车桥耦合，不等同 Midas 对拍。")
    return {
        "title": "实际轴列/轮位影响面扫描",
        "headers": ["极值", "响应", "车头 x (m)", "车头 y (m)"],
        "rows": rows,
        "note": (
            f"车轴数 {eff.get('axles', '?')}、总轴重 {eff.get('total_load_N', 0):g} N；"
            f"方向 {eff.get('direction', '')}，纵向步长 {eff.get('step_x_m', 0):g} m，"
            f"横向{'扫描步长 ' + format(float(eff.get('step_y_m', 0)), '.3g') + ' m' if eff.get('scan_y') else '位置固定'}；"
            + method),
    }


def independent_lane_table(eff: dict[str, Any]) -> dict[str, Any]:
    """多车道独立纵向最不利叠加包络表物料（逐车道控制位置 + 合计行）。"""
    if (not eff
            or eff.get("mode") != "independent_longitudinal_lanes"
            or not eff.get("lanes")):
        return {}
    rows: list[list[str]] = []
    for l in eff["lanes"]:
        rows.append([
            str(l.get("name", "?")),
            f"{float(l['y_fixed_m']):.3f}",
            str(l.get("direction", "")),
            f"{float(l['total_load_N']):.6g}",
            f"{float(l['max_N']):.6g}",
            f"{float(l['x_max']):.3f}",
            f"{float(l['min_N']):.6g}",
            f"{float(l['x_min']):.3f}",
        ])
    rows.append([
        "合计（独立叠加）", "—", "—",
        f"{float(eff['total_load_N']):.6g}",
        f"{float(eff['max_N']):.6g}", "逐车道独立",
        f"{float(eff['min_N']):.6g}", "逐车道独立",
    ])
    has_patch = any(l.get("contact_patch", {}).get("active")
                    for l in eff["lanes"])
    method = ("各车道按各自给定矩形轮迹面做 Gauss-Legendre 积分、面外点取零影响，"
              if has_patch else
              "按实际轴距/轮距在 3D 影响面网格上双线性插值，")
    return {
        "title": "多车道独立纵向最不利叠加包络（实际轮位）",
        "headers": ["车道", "横向中心 y (m)", "方向", "总轴重 (N)",
                    "最大响应", "控制 x_max (m)", "最小响应", "控制 x_min (m)"],
        "rows": rows,
        "note": (
            f"{len(eff['lanes'])} 条独立车道，总轴重 {float(eff['total_load_N']):g} N；"
            "每条车道固定在自己的横向位置，独立扫描取纵向最不利车头位置后再"
            "线性叠加，合计行不是同一纵向车头位置的同步车队，也不保证不同"
            "响应分量之间并发；峰值取决于各车道给定扫描步长。"
            + method
            + "不乘隐藏横向分布系数，不含车桥耦合，不等同 Midas 对拍。"),
    }


def table(eff: dict[str, Any]) -> dict[str, Any]:
    """报告表：逐横向车道的最大/最小效应 + 极值位置。"""
    if not eff or eff.get("status") != "ok":
        return {}
    rows = []
    for r in eff.get("per_lane", []):
        rows.append([
            r["y_node"],
            "—" if not math.isfinite(r["y"]) else f"{r['y']:.3f}",
            f"{r['max']:.6g}", f"{r['max_x']:.3f}",
            f"{r['min']:.6g}", f"{r['min_x']:.3f}",
        ])
    return {
        "title": "车道荷载效应（影响面影响线加载，逐横向车道）",
        "headers": ["横向节点", "横向 y (m)", "最大效应", "位置 x (m)",
                    "最小效应", "位置 x (m)"],
        "rows": rows,
        "note": (
            f"q={eff['q']:g} N/m 满布正/负影响区，P={eff['p']:g} N 置于 η 极值处；"
            f"放大系数 = 冲击 {eff['impact']:g} × 车道数 {eff['lanes']} × "
            f"横向折减 {eff['reduction']:g} = {eff['factor']:.4g}。"
            "逐横向网格节点各当作一条车道中心线取最不利（不做多车道最不利"
            "横排组合）；均布按影响线符号分段满布，不考虑车长/轴距限制。"
            f"来源：{eff['source']}。"),
    }
