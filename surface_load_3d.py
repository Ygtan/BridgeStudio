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
"""

from __future__ import annotations

import math
from typing import Any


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
