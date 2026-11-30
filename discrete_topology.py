"""离散机构拓扑图（纯 SVG，无第三方依赖，供 Streamlit 求解前预览）。

画的是 `DiscreteModel` 的力学拓扑，不是几何模型：
  - 接地节点（全约束边界）画接地符号；
  - 质量点画方块，弹簧/阻尼器/惯容器按端点并联画元件符号与参数；
  - CE 变速器画虚线与放大比标注，位移相关变速比把折线点写在旁边；
  - 节点集中力画激励箭头。

与前端主题一致：白底、深色文字，浅灰边框；返回完整 `<svg>` 字符串，
由调用方 base64 内嵌为 `<img>`（不走 matplotlib，CI 可纯 Python 守卫）。
"""
from __future__ import annotations

import html
from collections import defaultdict

from discrete_spec import DiscreteModel, DiscreteElem, DiscreteKind

_DOFS = {0: "", 1: "UX", 2: "UY", 3: "UZ", 4: "ROTX", 5: "ROTY", 6: "ROTZ"}
_C = {
    "wire": "#374151",
    "node": "#111827",
    "ground": "#4b5563",
    "spring": "#2563eb",
    "damp": "#dc2626",
    "inerter": "#7c3aed",
    "mass": "#0f766e",
    "ce": "#d97706",
    "load": "#b91c1c",
    "text": "#111827",
    "muted": "#6b7280",
    "box": "#f9fafb",
}


def _esc(s: object) -> str:
    return html.escape(str(s), quote=True)


def _fmt(v: float) -> str:
    return f"{v:.6g}"


def _polyline(points: list[tuple[float, float]], color: str,
              width: float = 2.0, kind: str = "") -> str:
    pts = " ".join(f"{x:.1f},{y:.1f}" for x, y in points)
    k = f' data-kind="{kind}"' if kind else ""
    return (f'<polyline points="{_esc(pts)}" fill="none" '
            f'stroke="{color}" stroke-width="{width}"{k} '
            f'stroke-linecap="round" stroke-linejoin="round"/>')


def _line(x1: float, y1: float, x2: float, y2: float, color: str,
          width: float = 1.5, dash: str = "", kind: str = "") -> str:
    d = f' stroke-dasharray="{dash}"' if dash else ""
    k = f' data-kind="{kind}"' if kind else ""
    return (f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" '
            f'stroke="{color}" stroke-width="{width}"{d}{k}/>')


def _text(x: float, y: float, s: str, *, color: str = "text",
          size: float = 12, anchor: str = "middle", weight: str = "normal") -> str:
    return (f'<text x="{x:.1f}" y="{y:.1f}" text-anchor="{anchor}" '
            f'font-family="sans-serif" '
            f'font-size="{size}" font-weight="{weight}" '
            f'fill="{_C[color]}">{_esc(s)}</text>')


def _node_circle(x: float, y: float, label: str | int) -> str:
    return (f'<circle cx="{x:.1f}" cy="{y:.1f}" r="6" data-kind="node" '
            f'fill="#ffffff" stroke="{_C["node"]}" stroke-width="2"/>'
            + _text(x, y - 13, str(label), color="node", size=11, weight="bold"))


def _ground(x: float, y: float) -> str:
    """节点下方的固结接地符号（三条斜线）。"""
    return (
        _line(x, y + 6, x, y + 18, _C["ground"], 1.8, kind="ground")
        + _line(x - 16, y + 18, x + 16, y + 18, _C["ground"], 1.8)
        + "".join(_line(x - 12 + i * 8, y + 18, x - 16 + i * 8, y + 25,
                        _C["ground"], 1.4) for i in range(4))
    )


def _mass(x: float, y: float, label: str) -> str:
    return (
        f'<rect x="{x - 34:.1f}" y="{y - 19:.1f}" width="68" height="38" rx="5" '
        f'data-kind="mass" fill="{_C["box"]}" '
        f'stroke="{_C["mass"]}" stroke-width="2"/>'
        + _text(x, y + 4, label, color="mass", size=11, weight="bold")
    )


def _spring(x1: float, x2: float, y: float) -> str:
    lead, zig = 16, 8
    xa, xb = x1 + lead, x2 - lead
    if xb - xa < 20:
        return _line(x1, y, x2, y, _C["spring"], 2, kind="spring")
    pts = [(x1, y), (xa, y)]
    step = (xb - xa) / zig
    for i in range(zig):
        pts.append((xa + (i + 0.5) * step, y - 9 if i % 2 == 0 else y + 9))
    pts += [(xb, y), (x2, y)]
    return _polyline(pts, _C["spring"], kind="spring")


def _damper(x1: float, x2: float, y: float) -> str:
    mid = (x1 + x2) / 2
    w = min(40, (x2 - x1) * 0.4)
    return (
        _line(x1, y, mid - w / 2, y, _C["damp"], 2)
        + f'<rect x="{mid - w / 2:.1f}" y="{y - 13:.1f}" width="{w:.1f}" '
        f'height="26" rx="3" data-kind="damper" fill="#ffffff" '
        f'stroke="{_C["damp"]}" stroke-width="2"/>'
        + _line(mid - w / 2 + 5, y - 8, mid - w / 2 + 5, y + 8, _C["damp"], 2)
        + _line(mid + w / 2 - 5, y - 8, mid + w / 2 - 5, y + 8, _C["damp"], 2)
        + _line(x1 + 16, y - 7, mid - w / 2 + 5, y - 7, _C["damp"], 1.6)
        + _line(mid + w / 2 - 5, y + 7, x2 - 16, y + 7, _C["damp"], 1.6)
        + _line(x2 - 16, y, x2, y, _C["damp"], 2)
    )


def _inerter(x1: float, x2: float, y: float) -> str:
    """惯容器：双端元件框 + 内部飞轮圆，区别于阻尼器活塞。"""
    mid = (x1 + x2) / 2
    w = min(46, (x2 - x1) * 0.44)
    return (
        _line(x1, y, mid - w / 2, y, _C["inerter"], 2)
        + f'<rect x="{mid - w / 2:.1f}" y="{y - 15:.1f}" width="{w:.1f}" '
        f'height="30" rx="4" data-kind="inerter" fill="#ffffff" '
        f'stroke="{_C["inerter"]}" stroke-width="2"/>'
        + f'<circle cx="{mid:.1f}" cy="{y:.1f}" r="8" fill="none" '
        f'stroke="{_C["inerter"]}" stroke-width="1.8"/>'
        + _line(mid - 8, y, mid + 8, y, _C["inerter"], 1.4)
        + _line(mid, y - 8, mid, y + 8, _C["inerter"], 1.4)
        + _line(mid + w / 2, y, x2, y, _C["inerter"], 2)
    )


def _load_arrow(x: float, y: float, label: str) -> str:
    """激励箭头（自上而下指向节点）。"""
    y0, y1 = y - 78, y - 30
    return (
        _line(x, y0, x, y1, _C["load"], 2.2, kind="load")
        + f'<polygon points="{x - 5:.1f},{y1 - 8:.1f} {x + 5:.1f},{y1 - 8:.1f} '
        f'{x:.1f},{y1:.1f}" fill="{_C["load"]}"/>'
        + _text(x, y0 - 8, label, color="load", size=11, weight="bold")
    )


def topology_svg(model: DiscreteModel, *, width: int = 920) -> str:
    """把离散机构画成拓扑 SVG。节点多时自动加宽画布，不裁剪。"""
    nodes = sorted(model.nodes, key=lambda n: n.id)
    if not nodes:
        return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} 90" '
                f'width="100%" role="img"><title>离散机构拓扑图</title>'
                f'<desc>模型尚无节点</desc>'
                f'<rect width="{width}" height="90" fill="#ffffff"/>'
                + _text(width / 2, 50, "模型尚无节点", color="muted", size=14)
                + '</svg>')

    n = len(nodes)
    W = max(width, 180 + (n - 1) * 170)
    links = [e for e in model.elements if e.kind != DiscreteKind.MASS]
    # 并联元件错行：同 n1/n2 的元件纵向排开，避免符号重叠。
    grouped: dict[tuple[int, int], list[DiscreteElem]] = defaultdict(list)
    for e in links:
        grouped[(min(e.n1, e.n2), max(e.n1, e.n2))].append(e)
    max_parallel = max((len(v) for v in grouped.values()), default=1)
    y_main = 150

    xs = {nd.id: 90 + i * (W - 180) / (n - 1) if n > 1 else W / 2
          for i, nd in enumerate(nodes)}
    # 跨中间节点的边（典型：辅助质量接地 0↔2 跨过主质量 N1）绕到图下方，
    # 避免弹簧/阻尼图元横穿质量块。
    detour_keys = [k for k in grouped
                   if any(xs[k[0]] < xx < xs[k[1]]
                          for nid, xx in xs.items() if nid not in k)]
    H = (250 + (max_parallel - 1) * 34 + len(model.ces) * 30
         + len(detour_keys) * 60)
    detour_y = {k: y_main + 76 + len(model.ces) * 30 + 44 + i * 34
                for i, k in enumerate(detour_keys)}
    grounded = {b.node for b in model.boundaries if b.dofs.replace(",", "").strip() == "1-6"}
    mass_of = {e.n1: e for e in model.elements if e.kind == DiscreteKind.MASS}

    out: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" '
        f'width="100%" role="img" aria-label="discrete mechanism topology">',
        '<title>离散机构拓扑图</title>',
        '<desc>质量、弹簧、阻尼器、惯容器与 CE 变速器的力学连接示意</desc>',
        f'<rect width="{W}" height="{H}" fill="#ffffff"/>',
        _text(20, 26, "离散机构拓扑（力学连接，非几何尺寸）",
              color="node", size=14, anchor="start", weight="bold"),
    ]

    # 接地节点与质量块。
    for nd in nodes:
        x = xs[nd.id]
        if nd.id in grounded:
            out.append(_ground(x, y_main))
        if nd.id in mass_of:
            out.append(_mass(x, y_main, f"m={_fmt(mass_of[nd.id].param)} kg"))
        else:
            out.append(_node_circle(x, y_main, nd.id))
        out.append(_text(x, y_main + 52, f"N{nd.id}", color="muted", size=11))

    # 弹簧/阻尼器/惯容器：按端点分组，并联错行。
    for (a, b), group in grouped.items():
        x1, x2 = xs[a], xs[b]
        if x1 > x2:
            x1, x2, a, b = x2, x1, b, a
        key = (min(a, b), max(a, b))
        for j, e in enumerate(group):
            if key in detour_y:
                y = detour_y[key] + (j - (len(group) - 1) / 2) * 34
                out.append(_line(x1, y_main + 8, x1, y, _C["wire"], 1))
                out.append(_line(x2, y, x2, y_main + 8, _C["wire"], 1))
            else:
                y = y_main + (j - (len(group) - 1) / 2) * 34
                if y != y_main:
                    out.append(_line(x1, y_main, x1, y, _C["wire"], 1))
                    out.append(_line(x2, y_main, x2, y, _C["wire"], 1))
            if e.kind == DiscreteKind.SPRING:
                out.append(_spring(x1, x2, y))
                label = f"k={_fmt(e.param)} N/m"
                color = "spring"
            elif e.kind == DiscreteKind.DAMP:
                out.append(_damper(x1, x2, y))
                label = f"c={_fmt(e.param)} N·s/m"
                color = "damp"
            else:
                out.append(_inerter(x1, x2, y))
                label = f"b={_fmt(e.param)} kg"
                color = "inerter"
            dof = _DOFS.get(e.dof, "")
            out.append(_text((x1 + x2) / 2, y - 20,
                             label + (f" · {dof}" if dof else ""),
                             color=color, size=11, weight="bold"))

    # CE 变速器：虚线连接 + 放大比；位移相关变速比附折线点。
    for i, ce in enumerate(model.ces):
        if len(ce.terms) < 2:
            continue
        y_ce = y_main + 76 + i * 30
        a, b = ce.terms[0].node, ce.terms[-1].node
        if a not in xs or b not in xs:
            continue
        x1, x2 = xs[a], xs[b]
        coef = ce.terms[0].coef
        ratio = abs(coef / ce.terms[-1].coef) if ce.terms[-1].coef else abs(coef)
        out.append(_line(x1, y_main + 28, x1, y_ce, _C["ce"], 1.2,
                         dash="4,3", kind="ce"))
        out.append(_line(x2, y_main + 28, x2, y_ce, _C["ce"], 1.2,
                         dash="4,3", kind="ce"))
        out.append(_line(x1, y_ce, x2, y_ce, _C["ce"], 1.6,
                         dash="6,4", kind="ce"))
        out.append(_text((x1 + x2) / 2, y_ce - 7,
                         f"CE{ce.id} · u{b}={_fmt(ratio)}·u{a}",
                         color="ce", size=11, weight="bold"))
        for vr in model.var_ratios:
            if vr.ce_id != ce.id:
                continue
            if len(vr.points) == 2:
                (dlo, rlo), (dhi, rhi) = vr.points
                pts = (f"|u|≤{_fmt(dlo)}m→{_fmt(rlo)}，"
                       f"≥{_fmt(dhi)}m→{_fmt(rhi)}（中间线性）")
            else:
                pts = "，".join(f"{_fmt(d)}m→{_fmt(r)}" for d, r in vr.points)
            out.append(_text((x1 + x2) / 2, y_ce + 16,
                             f"位移相关变速比：{pts}", color="ce", size=11))

    # 节点集中力。
    for ld in model.loads:
        if ld.node in xs:
            out.append(_load_arrow(xs[ld.node], y_main,
                                   f"F={_fmt(ld.value)} N · {_DOFS.get(ld.dof, '')}"))

    out.append("</svg>")
    return "\n".join(out)
