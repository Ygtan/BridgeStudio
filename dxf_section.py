#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""DXF 断面读入 + 截面特性解析（辅助层 R1，纯标准库、不进求解链）。

定位
----
把 AutoCAD 导出的 **R2000 ASCII DXF** 截面轮廓读进来，用多边形格林定理
精确计算 ``A / IY / IZ``，并从几何反推等效参数（h/tf/tw/室宽/inset），
供 ``dxf_section_compare.py`` 与参数化 ``BoxSection3D`` 对拍报警。

**只读几何、不写 .dat、不改 ModelSpec3D**：与 P1/Q1/Q2 一样是独立辅助层。

口径
----
* 支持 ``LINE`` 与 ``LWPOLYLINE`` 实体；端点拓扑追踪闭合环（度数全为 2）。
* 最大绝对面积环 = 外轮廓，其余环 = 内腔（洞）；统一绕向使洞面积为负，
  带符号累加自动实现"外减内"。
* ``A`` 用带符号面积；``IY``（绕水平轴，强轴，对应 P1 的 ``IY``）、
  ``IZ``（绕竖直轴，弱轴，对应 P1 的 ``IZ``）用格林积分后平行移轴到形心。
* 扭转 ``J`` 用**等效矩形多室 Bredt**（壁厚从几何反推，倒角/加腋不逐边积分），
  是近似量，键名带 ``_equiv`` 后缀，对拍时给宽容差并如实标注。
* **单位显式参数化**：``unit='m'`` 表示 DXF 坐标数值即米（默认，依据是本图
  数值 16.0/2.5 与 0.3m 板厚自洽）；``unit='mm'`` 则数值除以 1000。
  文档与报告必须写明所用单位，不静默猜测。

边界（诚实）
------------
* 只处理**单一闭合外轮廓 + 若干内腔**的正交/斜边多边形；自交环、度数≠2
  的开口线、圆弧轮廓直接拒绝（不静默补全）。
* 倒角、加腋、横坡按真实多边形计入 A/IY/IZ；但等效 Bredt 的 J 不含这些
  细节，且与 P1 的"顶底同厚"口径不同——差异由对拍器如实报告，不掩盖。
* 不解析文字/标注/填充，不从标注推断尺寸。
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any

__all__ = [
    "UNIT_SCALE", "parse_dxf_entities", "trace_rings", "ring_signed_area",
    "polygon_integrals", "section_from_rings", "dxf_section_properties",
    "x_extent_at_y", "infer_equivalent_params",
]

#: 图面单位 -> 米 的换算系数。默认 'm'（数值即米），见模块 docstring。
UNIT_SCALE: dict[str, float] = {
    "m": 1.0, "meter": 1.0, "mm": 1e-3, "cm": 1e-2, "in": 0.0254,
}


# ---------------------------------------------------------------------------
# 1. DXF 文本解析（仅几何实体）
# ---------------------------------------------------------------------------
def _pairs(path: str | Path, encoding: str = "gbk") -> list[tuple[str, str]]:
    raw = Path(path).read_text(encoding=encoding, errors="replace").splitlines()
    if len(raw) % 2:
        raise ValueError("DXF 行数非偶数，group code/value 不成对")
    return [(raw[i].strip(), raw[i + 1].strip()) for i in range(0, len(raw), 2)]


def parse_dxf_entities(path: str | Path, *, encoding: str = "gbk") -> dict[str, Any]:
    """读取 ENTITIES 段，返回 ``{"segments": [...], "polylines": [...]}``。

    * segment = ``(x1, y1, x2, y2)``，来自 ``LINE``。
    * polyline = ``(points, closed)``，来自 ``LWPOLYLINE``（``70 & 1``）。
    不读 INSERT 块引用、ARC、CIRCLE、HATCH、TEXT——遇到时记入 ``ignored``。
    """
    pairs = _pairs(path, encoding=encoding)
    segments: list[tuple[float, float, float, float]] = []
    polylines: list[tuple[list[tuple[float, float]], bool]] = []
    ignored: dict[str, int] = {}

    in_entities = False
    i = 0
    n = len(pairs)
    while i < n:
        code, val = pairs[i]
        if code == "0" and val == "SECTION" and i + 1 < n and pairs[i + 1] == ("2", "ENTITIES"):
            in_entities = True
            i += 2
            continue
        if code == "0" and val == "ENDSEC":
            in_entities = False
            i += 1
            continue
        if not in_entities or code != "0":
            i += 1
            continue

        etype = val
        i += 1
        ent: list[tuple[str, str]] = []
        while i < n and pairs[i][0] != "0":
            ent.append(pairs[i])
            i += 1

        if etype == "LINE":
            d: dict[str, float] = {}
            for c, v in ent:
                if c in ("10", "20", "11", "21"):
                    d[c] = float(v)
            if all(k in d for k in ("10", "20", "11", "21")):
                segments.append((d["10"], d["20"], d["11"], d["21"]))
        elif etype == "LWPOLYLINE":
            pts: list[tuple[float, float]] = []
            closed = False
            x = y = None
            for c, v in ent:
                if c == "90":
                    pass  # 顶点数，以实际出现的 10/20 对为准
                elif c == "70":
                    closed = bool(int(float(v)) & 1)
                elif c == "10":
                    x = float(v)
                    if y is not None:
                        pts.append((x, y)); y = None
                elif c == "20":
                    y = float(v)
                    if x is not None:
                        pts.append((x, y)); x = None
            if len(pts) >= 3:
                polylines.append((pts, closed))
        else:
            ignored[etype] = ignored.get(etype, 0) + 1

    return {"segments": segments, "polylines": polylines, "ignored": ignored}


# ---------------------------------------------------------------------------
# 2. 拓扑追踪闭合环
# ---------------------------------------------------------------------------
def _key(pt: tuple[float, float], tol: float) -> tuple[int, int]:
    return (int(round(pt[0] / tol)), int(round(pt[1] / tol)))


def trace_rings(segments: list[tuple[float, float, float, float]], *,
                tol: float = 1e-6) -> list[list[tuple[float, float]]]:
    """把线段端点作邻接表，走欧拉回路得到若干闭合环。

    端点度数必须全为 2，否则抛 ``ValueError``（开口线/自交/分叉不静默补全）。
    """
    if not segments:
        raise ValueError("DXF 中无 LINE 实体")
    adj: dict[tuple[int, int], list[tuple[tuple[int, int], int]]] = {}
    for idx, (x1, y1, x2, y2) in enumerate(segments):
        a, b = _key((x1, y1), tol), _key((x2, y2), tol)
        if a == b:
            raise ValueError("零长度线段，无法构成闭合环")
        adj.setdefault(a, []).append((b, idx))
        adj.setdefault(b, []).append((a, idx))
    bad = {k: len(v) for k, v in adj.items() if len(v) != 2}
    if bad:
        raise ValueError("端点度数≠2（开口/分叉/重复线段），前 3 个：%s"
                         % list(bad.items())[:3])

    used: set[int] = set()
    rings: list[list[tuple[float, float]]] = []
    for start in adj:
        if all(e in used for _, e in adj[start]):
            continue
        ring: list[tuple[float, float]] = [start]
        node = start
        while True:
            nxt = None
            for nb, e in adj[node]:
                if e not in used:
                    nxt = (nb, e)
                    break
            if nxt is None:
                break
            used.add(nxt[1])
            node = nxt[0]
            if node == start:
                break
            ring.append(node)
        else:
            break
        if len(ring) < 3:
            raise ValueError("退化环（顶点<3）")
        # 用实际坐标（key 乘回 tol）还原，避免累积舍入
        rings.append([(p[0] * tol, p[1] * tol) for p in ring])
    if len(rings) < 1:
        raise ValueError("未识别出任何闭合环")
    return rings


def ring_signed_area(ring: list[tuple[float, float]]) -> float:
    s = 0.0
    for i, (x1, y1) in enumerate(ring):
        x2, y2 = ring[(i + 1) % len(ring)]
        s += x1 * y2 - x2 * y1
    return s / 2.0


# ---------------------------------------------------------------------------
# 3. 多边形格林积分
# ---------------------------------------------------------------------------
def polygon_integrals(ring: list[tuple[float, float]]) -> dict[str, float]:
    """返回单环关于原点的带符号积分量（外减内靠符号累加）。

    ``A, Mx(=∫y dA), My(=∫x dA), Ixx_o(=∫y² dA), Iyy_o(=∫x² dA), Ixy_o``。
    """
    a = mx = my = ixx = iyy = ixy = 0.0
    n = len(ring)
    for i in range(n):
        x1, y1 = ring[i]
        x2, y2 = ring[(i + 1) % n]
        cr = x1 * y2 - x2 * y1
        a += cr
        mx += (y1 + y2) * cr
        my += (x1 + x2) * cr
        ixx += (y1 * y1 + y1 * y2 + y2 * y2) * cr
        iyy += (x1 * x1 + x1 * x2 + x2 * x2) * cr
        ixy += (2 * x1 * y1 + x1 * y2 + x2 * y1 + 2 * x2 * y2) * cr
    return {"A": a / 2.0, "MX": mx / 6.0, "MY": my / 6.0,
            "IXX_O": ixx / 12.0, "IYY_O": iyy / 12.0, "IXY_O": ixy / 24.0}


def section_from_rings(rings: list[list[tuple[float, float]]], *,
                       scale: float = 1.0,
                       E: float = 3.45e10, nu: float = 0.2,
                       rho: float = 0.0) -> dict[str, Any]:
    """多环截面：外轮廓（最大绝对面积）+ 其余内腔，算 A/IY/IZ 与形心。

    ``scale`` 为图面单位到米的换算系数；``E/nu/rho`` 仅用于输出 G/DENS，
    与几何无关。``IY`` 绕水平轴（强轴，P1 口径），``IZ`` 绕竖直轴（弱轴）。
    """
    if scale <= 0:
        raise ValueError("scale 必须为正")
    # 先平移到外轮廓 bbox 中心再积分：绝对坐标 ~1e8 量级相减会灾难性抵消，
    # 平移后 A/IY/IZ（形心轴量）不变，形心最后加回偏移即可。
    flat = [(x, y) for r in rings for (x, y) in r]
    ox = (min(p[0] for p in flat) + max(p[0] for p in flat)) / 2.0
    oy = (min(p[1] for p in flat) + max(p[1] for p in flat)) / 2.0
    rs = [[((x - ox) * scale, (y - oy) * scale) for (x, y) in r] for r in rings]
    areas = [ring_signed_area(r) for r in rs]
    oi = max(range(len(rs)), key=lambda i: abs(areas[i]))
    # 统一绕向：外轮廓恒正、内腔恒负（带符号累加 = 外减内）
    ordered: list[list[tuple[float, float]]] = []
    for i, r in enumerate(rs):
        s = 1.0 if areas[i] > 0 else -1.0
        want = 1.0 if i == oi else -1.0
        ordered.append(r if s == want else list(reversed(r)))

    acc = {k: 0.0 for k in ("A", "MX", "MY", "IXX_O", "IYY_O", "IXY_O")}
    for r in ordered:
        q = polygon_integrals(r)
        for k in acc:
            acc[k] += q[k]
    A = acc["A"]
    if A <= 0:
        raise ValueError("净截面面积非正，环识别或绕向有误")
    cx, cy = acc["MY"] / A, acc["MX"] / A   # 相对平移后原点
    IY = acc["IXX_O"] - A * cy * cy      # 绕水平（x）轴，∫(y-cy)²dA
    IZ = acc["IYY_O"] - A * cx * cx      # 绕竖直（y）轴，∫(x-cx)²dA
    IXY = acc["IXY_O"] - A * cx * cy
    if IY <= 0 or IZ <= 0:
        raise ValueError("惯性矩非正，截面几何退化")
    # 形心加回平移偏移（真实绝对坐标）；IY/IZ 为形心轴量，不受平移影响。
    # 注意 rs 已把坐标乘过 scale，ox/oy 还是图面单位——加回前必须同乘 scale。
    # 早期版本直接 `cx += ox`，在 unit='mm'（scale=1e-3）时把米单位形心
    # 加上图面单位偏移，CX/CY/GEO_CX/GEO_CY 被放大 1/scale 倍。
    ox_m, oy_m = ox * scale, oy * scale
    cx += ox_m; cy += oy_m
    outer = ordered[oi]
    xs = [p[0] for p in outer]; ys = [p[1] for p in outer]
    # 外轮廓 bbox 中心 = 参数化模型(P1/P2)默认的"几何中心"梁轴位置。
    # 形心相对它的偏移 ey 就是梁轴偏心——轴力/预应力相对梁轴产生附加弯矩 N·ey。
    geo_cx = (min(xs) + max(xs)) / 2.0 + ox_m
    geo_cy = (min(ys) + max(ys)) / 2.0 + oy_m
    # areas[oi] 是从已缩放的 rs 算出的（m²），不能再乘 scale²。早期版本
    # 多乘一次，在 scale=1e-3 时把 40 m² 的外轮廓报成 4e-5。
    return {
        "A": A, "IY": IY, "IZ": IZ, "IXY": IXY,
        "CX": cx, "CY": cy, "AREA_OUTER": abs(areas[oi]),
        "GEO_CX": geo_cx, "GEO_CY": geo_cy,
        "EX": cx - geo_cx, "EY": cy - geo_cy,   # 形心相对几何中心（梁轴）偏移
        "CY_FROM_BOTTOM": cy - (min(ys) + oy_m),
        "CY_FROM_TOP": (max(ys) + oy_m) - cy,
        "N_CELLS": len(rs) - 1,
        "G": E / (2.0 * (1.0 + nu)), "E": E, "nu": nu, "DENS": rho,
        "_outer": outer, "_holes": [r for i, r in enumerate(ordered) if i != oi],
        "_scale": scale,
    }


def x_extent_at_y(ring: list[tuple[float, float]], y: float) -> tuple[float, float]:
    """求多边形在水平线 ``y`` 上的左右交点 x（线性插值），用于反推斜腹板厚。"""
    xs: list[float] = []
    for i, (x1, y1) in enumerate(ring):
        x2, y2 = ring[(i + 1) % len(ring)]
        if y1 == y2:
            continue
        if min(y1, y2) <= y <= max(y1, y2):
            t = (y - y1) / (y2 - y1)
            xs.append(x1 + t * (x2 - x1))
    if not xs:
        raise ValueError("水平线 y=%.4f 与轮廓无交点" % y)
    return min(xs), max(xs)


def infer_equivalent_params(sec: dict[str, Any]) -> dict[str, Any]:
    """从几何反推 P1/P2 等效参数（近似：顶底同厚、矩形室、直腹板）。

    返回 ``h, B_top, B_bot, tf_top, tf_bot, tw_side, tw_mid, cell_clear_widths,
    inset, insets``；顶底不等厚时 ``tf_equiv=(tf_top+tf_bot)/2``。
    """
    outer = sec["_outer"]
    holes = sec["_holes"]
    if not holes:
        raise ValueError("无内腔，非箱梁断面")
    oy = [p[1] for p in outer]; ox = [p[0] for p in outer]
    ymin, ymax = min(oy), max(oy)
    h = ymax - ymin
    # 顶宽/底宽：取最高/最低 1% 高度带内的 x 极值
    band = max(h * 0.01, 1e-9)
    x_top = [p[0] for p in outer if p[1] >= ymax - band]
    x_bot = [p[0] for p in outer if p[1] <= ymin + band]
    B_top, B_bot = max(x_top) - min(x_top), max(x_bot) - min(x_bot)
    inset = (B_top - B_bot) / 2.0

    hboxes = []
    for r in holes:
        hx = [p[0] for p in r]; hy = [p[1] for p in r]
        hboxes.append((min(hx), max(hx), min(hy), max(hy)))
    hboxes.sort(key=lambda b: b[0])
    tf_top = ymax - max(b[3] for b in hboxes)
    tf_bot = min(b[2] for b in hboxes) - ymin
    if tf_top <= 0 or tf_bot <= 0:
        raise ValueError("顶/底板厚非正")

    # 中腹板厚：相邻内腔 bbox 的水平净距
    tw_mids = [hboxes[i + 1][0] - hboxes[i][1] for i in range(len(hboxes) - 1)]
    # 外腹板厚：在最外内腔竖向中高处，外轮廓交点与内腔边界之差
    ychk = (hboxes[0][2] + hboxes[0][3]) / 2.0
    xl, _ = x_extent_at_y(outer, ychk)
    tw_left = hboxes[0][0] - xl
    ychk_r = (hboxes[-1][2] + hboxes[-1][3]) / 2.0
    _, xr = x_extent_at_y(outer, ychk_r)
    tw_right = xr - hboxes[-1][1]
    tw_side = (tw_left + tw_right) / 2.0
    if tw_side <= 0 or any(t <= 0 for t in tw_mids):
        raise ValueError("腹板厚非正")

    return {
        "h": h, "B_top": B_top, "B_bot": B_bot, "B_equiv": (B_top + B_bot) / 2.0,
        "tf_top": tf_top, "tf_bot": tf_bot, "tf_equiv": (tf_top + tf_bot) / 2.0,
        "tw_side": tw_side, "tw_mid": (sum(tw_mids) / len(tw_mids)) if tw_mids else tw_side,
        "tw_mids": tuple(tw_mids),
        "cell_clear_widths": tuple(b[1] - b[0] for b in hboxes),
        "cell_height": sum(b[3] - b[2] for b in hboxes) / len(hboxes),
        "inset": inset,
        "cell_boxes": tuple(hboxes),
    }


def dxf_section_properties(path: str | Path, *, unit: str = "m",
                           encoding: str = "gbk", tol: float = 1e-6,
                           E: float = 3.45e10, nu: float = 0.2,
                           rho: float = 0.0) -> dict[str, Any]:
    """一步到位：DXF 文件 -> 闭合环 -> 精确 A/IY/IZ + 等效参数。

    ``unit`` 必须是 :data:`UNIT_SCALE` 的键；默认 ``'m'``（图面数值即米）。
    """
    if unit not in UNIT_SCALE:
        raise ValueError("未知单位 %r，可选：%s" % (unit, sorted(UNIT_SCALE)))
    ents = parse_dxf_entities(path, encoding=encoding)
    if ents["polylines"]:
        raise ValueError("发现 LWPOLYLINE；请先 EXPLODE 为 LINE 再导出（避免环口径分歧）")
    sec = section_from_rings(trace_rings(ents["segments"], tol=tol),
                             scale=UNIT_SCALE[unit], E=E, nu=nu, rho=rho)
    sec["UNIT"] = unit
    sec["SCALE"] = UNIT_SCALE[unit]
    sec["SOURCE"] = str(path)
    sec["IGNORED_ENTITIES"] = ents["ignored"]
    sec["PARAMS_EQ"] = infer_equivalent_params(sec)
    sec["J_EQUIV"] = _bredt_equiv(sec["PARAMS_EQ"], E=sec["E"], nu=sec["nu"])
    return sec


def _bredt_equiv(p: dict[str, Any], *, E: float, nu: float) -> dict[str, Any]:
    """等效矩形多室 Bredt 扭转常数（近似量，倒角/加腋/横坡不逐边积分）。

    与 P1 ``box_section_properties`` 同一口径：中线面积 A_m、柔度矩阵 B，
    ``It = 4·AᵀB⁻¹A``；但尺寸用 :func:`infer_equivalent_params` 从 DXF 反推的
    顶/底/腹板厚与净宽，且**顶底同厚**（取等效厚），故为近似。
    """
    from box_section_3d import solve_linear
    widths = list(p["cell_clear_widths"])
    n = len(widths)
    if n == 0:
        raise ValueError("无箱室，Bredt 不适用")
    tmid = p["tf_equiv"]
    h_mid = p["h"] - tmid
    if h_mid <= 0:
        raise ValueError("中线高度非正")
    webs = [p["tw_side"]] + [p["tw_mid"]] * (n - 1) + [p["tw_side"]]
    A_m: list[float] = []
    Bmat = [[0.0] * n for _ in range(n)]
    for i, w in enumerate(widths):
        w_mid = w + (webs[i] + webs[i + 1]) / 2.0
        A_m.append(w_mid * h_mid)
        Bmat[i][i] += 2.0 * w_mid / tmid
        Bmat[i][i] += h_mid / webs[i] + h_mid / webs[i + 1]
        if i + 1 < n:
            shared = h_mid / webs[i + 1]
            Bmat[i][i + 1] -= shared
            Bmat[i + 1][i] -= shared
    flows = solve_linear(Bmat, A_m)
    It = 4.0 * sum(a * q for a, q in zip(A_m, flows))
    if It <= 0:
        raise ValueError("等效扭转常数非正")
    return {"J": It, "A_MID": tuple(A_m), "FLOWS": tuple(flows),
            "B_FLEX": tuple(tuple(r) for r in Bmat),
            "G": E / (2.0 * (1.0 + nu)), "APPROX": True}


def _main() -> None:
    import argparse
    import json
    ap = argparse.ArgumentParser(description="DXF 截面读入 -> 截面特性（辅助层，不进求解）")
    ap.add_argument("--dxf", required=True, help="DXF 文件路径")
    ap.add_argument("--unit", default="m", choices=sorted(UNIT_SCALE),
                    help="图面单位换算（默认 m：坐标数值即米）")
    ap.add_argument("--json", action="store_true", help="输出 JSON")
    a = ap.parse_args()
    sec = dxf_section_properties(a.dxf, unit=a.unit)
    pub = {k: v for k, v in sec.items() if not k.startswith("_")}
    if a.json:
        print(json.dumps(pub, ensure_ascii=False, indent=2, default=str))
    else:
        print("DXF 截面：%s（单位 %s，换算 %.3g）" % (sec["SOURCE"], sec["UNIT"], sec["SCALE"]))
        print("  A   = %.6f m²" % sec["A"])
        print("  IY  = %.6f m⁴  (强轴，绕水平轴)" % sec["IY"])
        print("  IZ  = %.6f m⁴  (弱轴，绕竖直轴)" % sec["IZ"])
        print("  形心 = (%.4f, %.4f) m   箱室数 = %d" % (sec["CX"], sec["CY"], sec["N_CELLS"]))
        p = sec["PARAMS_EQ"]
        print("  等效参数：h=%.3f  Btop=%.3f  Bbot=%.3f  tf=%.3f/%.3f  tw=%.3f/%.3f  inset=%.3f"
              % (p["h"], p["B_top"], p["B_bot"], p["tf_top"], p["tf_bot"],
                 p["tw_side"], p["tw_mid"], p["inset"]))
        print("  内腔净宽：%s" % (tuple(round(w, 4) for w in p["cell_clear_widths"]),))


if __name__ == "__main__":
    _main()
