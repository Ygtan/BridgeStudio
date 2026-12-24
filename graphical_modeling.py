"""2D 图形建模基础层：模型树、节点/网格捕捉、钢束绘制与施工阶段动画。

定位：审核意见把「图形建模（模型树、捕捉、钢束绘制、施工阶段动画）」列为
相对 Midas GUI 的硬缺口。本模块提供**可审查、无第三方依赖**的 SVG/HTML 基础
能力，全部从显式 ``BridgeSpec`` 读取，不猜几何、不改 ``.dat``、不改求解结果；
在 opt-in 工作台中展示，不替代 Midas 的交互式 CAD 前后处理。
"""

from __future__ import annotations

import html
import json
import math
from typing import Any, Mapping, Sequence

SOURCE = "bridgestudio.graphical_modeling"


def model_tree(spec: Any) -> dict[str, Any]:
    """把 BridgeSpec 组织成界面模型树（分组计数 + 子项 id）。"""
    def ids(seq: Sequence[Any]) -> list[int]:
        return [int(getattr(x, "id")) for x in seq or []
                if hasattr(x, "id")]

    nodes = list(getattr(spec, "nodes", None) or [])
    elements = list(getattr(spec, "elements", None) or [])
    stages = list(getattr(spec, "stages", None) or [])
    prestresses = list(getattr(spec, "prestresses", None) or [])
    tree = {
        "source": SOURCE,
        "groups": [
            {"name": "节点", "count": len(nodes), "ids": ids(nodes)},
            {"name": "单元", "count": len(elements), "ids": ids(elements)},
            {"name": "材料", "count": len(getattr(spec, "materials", None) or []),
             "ids": ids(getattr(spec, "materials", None) or [])},
            {"name": "实常数类型", "count": len(getattr(spec, "elem_types", None) or []),
             "ids": ids(getattr(spec, "elem_types", None) or [])},
            {"name": "边界", "count": len(getattr(spec, "boundaries", None) or []),
             "nodes": [int(getattr(b, "node")) for b in
                       getattr(spec, "boundaries", None) or []]},
            {"name": "钢束", "count": len(prestresses), "ids": ids(prestresses)},
            {"name": "施工阶段", "count": len(stages), "ids": ids(stages)},
        ],
    }
    return tree


def snap(x: float, y: float, spec: Any, *, tol: float = 0.25,
         grid: float | None = None) -> dict[str, Any]:
    """捕捉最近节点 / 单元端点 / 网格点；超出容差返回 free，不伪造吸附。"""
    nodes = {int(n.id): (float(n.x), float(n.y))
             for n in getattr(spec, "nodes", None) or []}
    best: tuple[float, str, int | None] = (tol, "free", None)
    for nid, (nx, ny) in nodes.items():
        d = math.hypot(x - nx, y - ny)
        if d <= best[0]:
            best = (d, "node", nid)
    if best[1] == "node" and best[2] is not None:
        nx, ny = nodes[best[2]]
        return {"kind": "node", "id": best[2], "x": nx, "y": ny,
                "distance": best[0]}
    if grid and grid > 0.0:
        gx, gy = round(x / grid) * grid, round(y / grid) * grid
        d = math.hypot(x - gx, y - gy)
        if d <= tol:
            return {"kind": "grid", "id": None, "x": gx, "y": gy, "distance": d}
    return {"kind": "free", "id": None, "x": float(x), "y": float(y),
            "distance": None}


def tendon_overlay(spec: Any) -> list[dict[str, Any]]:
    """从显式钢束定义重建绘制折线；无几何参数时给端点虚线，不猜曲线。"""
    nodes = {int(n.id): (float(n.x), float(n.y))
             for n in getattr(spec, "nodes", None) or []}
    elements = {int(e.id): e for e in getattr(spec, "elements", None) or []}
    out: list[dict[str, Any]] = []
    for ps in getattr(spec, "prestresses", None) or []:
        elems = [int(x) for x in getattr(ps, "elems", None) or []]
        pts: list[tuple[float, float]] = []
        for eid in elems:
            e = elements.get(eid)
            if e is None:
                continue
            n1 = nodes.get(int(e.n1))
            n2 = nodes.get(int(e.n2))
            if n1 and n2:
                if not pts:
                    pts.append(n1)
                pts.append(n2)
        if len(pts) < 2:
            continue
        e1 = float(getattr(ps, "E1", 0.0) or 0.0)
        e2 = float(getattr(ps, "E2", 0.0) or 0.0)
        prof = list(getattr(ps, "profile", None) or [])
        # 内核偏心向下为正，SVG y 向下为正；常规坐标 y 向上，故取负号。
        offsets = ([-float(v) for v in prof] if len(prof) == len(pts)
                   else [-(e1 + (e2 - e1) * i / (len(pts) - 1))
                         for i in range(len(pts))])
        poly = [(px, py + dy) for (px, py), dy in zip(pts, offsets)]
        out.append({
            "id": int(getattr(ps, "id", 0) or 0),
            "method": str(getattr(ps, "method", "EQUIV") or "EQUIV"),
            "points": poly,
            "offset_source": "profile" if len(prof) == len(pts) else "E1/E2",
        })
    return out


def _active_elements(spec: Any, stage_idx: int | None) -> set[int]:
    elements = list(getattr(spec, "elements", None) or [])
    if stage_idx is None:
        return {int(e.id) for e in elements}
    stages = list(getattr(spec, "stages", None) or [])
    has_activate = any(getattr(st, "activate", None) for st in stages)
    active = set() if has_activate else {int(e.id) for e in elements}
    for st in stages[:stage_idx + 1]:
        for eid in getattr(st, "activate", None) or []:
            active.add(int(eid))
        for eid in getattr(st, "deactivate", None) or []:
            active.discard(int(eid))
    return active


def model_svg(spec: Any, *, stage: int | None = None,
              selected: Mapping[str, Sequence[int]] | None = None,
              snap_points: Sequence[dict[str, Any]] | None = None,
              width: int = 900, height: int = 320) -> str:
    """2D 模型 SVG：节点/单元可拾取，按阶段着色，叠加支座与钢束线形。"""
    nodes = {int(n.id): (float(n.x), float(n.y))
             for n in getattr(spec, "nodes", None) or []}
    elements = list(getattr(spec, "elements", None) or [])
    boundaries = list(getattr(spec, "boundaries", None) or [])
    if not nodes:
        return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}">'
                f'<text x="16" y="28">无节点可绘制</text></svg>')
    xs = [p[0] for p in nodes.values()]
    ys = [p[1] for p in nodes.values()]
    for ov in tendon_overlay(spec):
        xs.extend(p[0] for p in ov["points"])
        ys.extend(p[1] for p in ov["points"])
    xmin, xmax = min(xs), max(xs)
    ymin, ymax = min(ys), max(ys)
    pad = max(1.0, (xmax - xmin) * 0.08, (ymax - ymin) * 0.2)
    xmin, xmax = xmin - pad, xmax + pad
    ymin, ymax = ymin - pad, ymax + pad
    sx = (width - 60) / max(1e-9, xmax - xmin)
    sy = (height - 60) / max(1e-9, ymax - ymin)
    scale = min(sx, sy)

    def tx(x: float) -> float:
        return 30 + (x - xmin) * scale

    def ty(y: float) -> float:
        return height - 30 - (y - ymin) * scale

    sel = {k: set(int(v) for v in vals) for k, vals in (selected or {}).items()}
    active = _active_elements(spec, stage)
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" '
        f'data-source="{SOURCE}" data-stage="{stage if stage is not None else "final"}">',
        f'<rect width="{width}" height="{height}" fill="#fbfcfe"/>',
    ]
    for e in elements:
        eid = int(e.id)
        a, b = nodes.get(int(e.n1)), nodes.get(int(e.n2))
        if a is None or b is None:
            continue
        color = "#2563eb" if eid in active else "#cbd5e1"
        dash = "" if eid in active else ' stroke-dasharray="5 4"'
        sw = 3 if eid in sel.get("elements", set()) else 2
        parts.append(
            f'<line x1="{tx(a[0]):.2f}" y1="{ty(a[1]):.2f}" '
            f'x2="{tx(b[0]):.2f}" y2="{ty(b[1]):.2f}" '
            f'stroke="{color}" stroke-width="{sw}"{dash} '
            f'data-elem-id="{eid}" data-active="{1 if eid in active else 0}"/>')
    for ov in tendon_overlay(spec):
        pts = " ".join(f"{tx(x):.2f},{ty(y):.2f}" for x, y in ov["points"])
        parts.append(
            f'<polyline points="{pts}" fill="none" stroke="#dc2626" '
            f'stroke-width="2" stroke-dasharray="7 3" '
            f'data-tendon-id="{ov["id"]}" data-offset="{html.escape(ov["offset_source"])}"/>')
    for b in boundaries:
        p = nodes.get(int(b.node))
        if p is None:
            continue
        cx, cy = tx(p[0]), ty(p[1])
        parts.append(
            f'<polygon points="{cx:.2f},{cy + 2:.2f} {cx - 7:.2f},{cy + 14:.2f} '
            f'{cx + 7:.2f},{cy + 14:.2f}" fill="#475569" '
            f'data-boundary-node="{int(b.node)}"/>')
    for nid, (x, y) in sorted(nodes.items()):
        cx, cy = tx(x), ty(y)
        r = 5 if nid in sel.get("nodes", set()) else 3.5
        parts.append(
            f'<circle cx="{cx:.2f}" cy="{cy:.2f}" r="{r}" fill="#0f172a" '
            f'data-node-id="{nid}"/>')
        parts.append(f'<text x="{cx + 5:.2f}" y="{cy - 5:.2f}" '
                     f'font-size="10" fill="#334155">{nid}</text>')
    for sp in snap_points or []:
        cx, cy = tx(float(sp["x"])), ty(float(sp["y"]))
        parts.append(
            f'<g data-snap-kind="{html.escape(str(sp.get("kind", "")))}">'
            f'<line x1="{cx - 6:.2f}" y1="{cy:.2f}" x2="{cx + 6:.2f}" y2="{cy:.2f}" '
            f'stroke="#16a34a" stroke-width="1"/>'
            f'<line x1="{cx:.2f}" y1="{cy - 6:.2f}" x2="{cx:.2f}" y2="{cy + 6:.2f}" '
            f'stroke="#16a34a" stroke-width="1"/></g>')
    parts.append("</svg>")
    return "".join(parts)


def stage_animation_html(spec: Any, *, width: int = 900, height: int = 320) -> str:
    """施工阶段动画（纯 HTML/SVG/JS，滑块与播放逐阶段切换激活/钝化）。"""
    stages = list(getattr(spec, "stages", None) or [])
    frames = [model_svg(spec, stage=None, width=width, height=height)]
    labels = ["成桥（全部单元）"]
    for i, st in enumerate(stages):
        frames.append(model_svg(spec, stage=i, width=width, height=height))
        labels.append(f"阶段 {getattr(st, 'id', i + 1)}")
    data = json.dumps({"frames": frames, "labels": labels}, ensure_ascii=False)
    return (
        '<div class="bs-stage-anim" data-source="' + SOURCE + '">'
        f'<div class="bs-stage-label">{html.escape(labels[-1])}</div>'
        f'<div class="bs-stage-frame">{frames[-1]}</div>'
        '<input type="range" min="0" max="' + str(len(frames) - 1) +
        '" value="' + str(len(frames) - 1) + '" class="bs-stage-slider"/>'
        '<button type="button" class="bs-stage-play">播放</button>'
        f'<script type="application/json" class="bs-stage-data">{data}</script>'
        '</div>'
    )


def render_workbench_panel(spec: Any) -> str:
    """工作台展示片段：模型树 + 钢束绘制 + 阶段动画（只读、无副作用）。"""
    tree = model_tree(spec)
    rows = "".join(
        f"<li>{html.escape(str(g['name']))}：{g['count']} "
        f"（{html.escape(', '.join(str(i) for i in (g.get('ids') or g.get('nodes') or [])[:12]))}）</li>"
        for g in tree["groups"])
    return (
        '<div class="bs-graphical-modeling">'
        f'<h3>图形建模视图（{html.escape(SOURCE)}）</h3>'
        f'<ul>{rows}</ul>'
        f'{stage_animation_html(spec)}'
        '<p class="note">模型树、节点/单元拾取、钢束折线与阶段激活/钝化由显式 '
        'BridgeSpec 还原；捕捉接口见 graphical_modeling.snap。'
        '本视图不替代 Midas 交互式 CAD 前后处理。</p>'
        '</div>'
    )
