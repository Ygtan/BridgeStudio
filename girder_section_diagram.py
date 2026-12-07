#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""真实桥梁箱梁截面**同步交互图**（阶段 R2）。

与阶段 P2 ``section_diagram`` 的区别
------------------------------------
P2 只画"外矩形 − 内腔矩形 + 竖直腹板"；本模块画**真实几何**：顶板悬挑、
等厚斜腹板、顶底不等厚、腹板加腋、内腔倒角，并标出**真实形心**与 P1/P2
默认梁轴（几何中心）的偏移 ``EY``。

**图形与数值同源**：SVG 的多边形顶点直接取自页面内 JS 引擎算出的
``OUTER / HOLES``——与 A/IY/IZ/J 用同一套几何，图形和表格不可能分叉。
JS 引擎 ``girderSectionProperties`` 是 ``box_section_girder.py`` 的逐式移植
（多边形格林积分 + 斜壁 Bredt + 真实形心），守卫用 Node 真跑并与 Python
核心交叉比对。

设计纪律（同 P2）：单文件离线、无 CDN/外链/fetch；默认零污染（不写 .dat、
不进 ModelSpec3D）；纯标准库 + pydantic。

用法::

    python girder_section_diagram.py --out girder.html              # 默认 section-c 型
    python girder_section_diagram.py --preset skew --out skew.html

API::

    render_section_html(spec=None, *, title=...) -> str
    write_section_html(spec=None, path=None, *, title=...) -> Path
"""
from __future__ import annotations

import argparse
import html as _html
import json
import math
from pathlib import Path
from typing import Any

from box_section_girder import GirderBoxSection3D, girder_box_section_properties

__all__ = ["render_section_html", "write_section_html", "DEFAULT_SECTION", "PRESETS"]

#: 默认 = 用户提供的 section-c.dxf 截面（悬挑 + 不等厚 + 加腋 + 倒角 + 竖直腹板）
#: cell_widths 用 DXF 真实不等宽 (3.25,3.3,3.25)，保证默认预设逐位复现真值
#: （若按 B_bot 等分，IZ 会从 175.139 偏到 175.050，与 R1 对拍报告不符）。
DEFAULT_SECTION: dict[str, Any] = dict(
    h=2.5, tf_top=0.30, tf_bot=0.25, tw=0.30, n_cells=3,
    B_bot=11.0, B_top=16.0, tw_mid=0.30, web_skew=0.0,
    cell_widths=(3.25, 3.3, 3.25),
    haunch_w=0.4, haunch_h=0.2, chamfer_w=0.4, chamfer_h=0.2,
    E=3.45e10, nu=0.2, rho=2500.0, grade="C50",
)
PRESETS: dict[str, dict[str, Any]] = {
    "section-c": dict(DEFAULT_SECTION),
    "skew": dict(DEFAULT_SECTION, web_skew=14.0, B_top=17.5,
                 haunch_w=0.0, haunch_h=0.0, chamfer_w=0.3, chamfer_h=0.15),
    # twin 是 2 室、B_bot=8，需覆盖内腔净宽（等分 3.55×2），否则与继承的 3 室不等宽冲突
    "twin": dict(DEFAULT_SECTION, n_cells=2, B_bot=8.0, B_top=12.5,
                 cell_widths=(3.55, 3.55),
                 haunch_w=0.0, haunch_h=0.0, chamfer_w=0.0, chamfer_h=0.0),
}


def _resolve(spec: Any) -> tuple[dict[str, Any], dict[str, float]]:
    """把 spec 归一为 JS 初始参数 + Python 核心锚点（锚点用完整路径，不委托 P1）。"""
    if spec is None:
        spec = dict(DEFAULT_SECTION)
    if isinstance(spec, GirderBoxSection3D):
        obj = spec
    elif isinstance(spec, dict):
        obj = GirderBoxSection3D(**dict(spec))
    else:
        raise TypeError("spec 需为 None / dict / GirderBoxSection3D")
    params = dict(
        h=obj.h, tf_top=obj.tf_top, tf_bot=obj.tf_bot, tw=obj.tw,
        n_cells=obj.n_cells, B_bot=float(obj.B_bot),
        B_top=(float(obj.B_top) if obj.B_top is not None else float(obj.B_bot)),
        tw_mid=(obj.tw_mid if obj.tw_mid is not None else obj.tw),
        web_skew=obj.web_skew, haunch_w=obj.haunch_w, haunch_h=obj.haunch_h,
        chamfer_w=obj.chamfer_w, chamfer_h=obj.chamfer_h,
        E=obj.E, nu=obj.nu, rho=obj.rho, grade=obj.grade,
        cell_widths=list(obj.cell_widths),
    )
    # 触发完整几何路径（默认预设含悬挑，本就走完整路径；此处显式保证）
    p = girder_box_section_properties(
        h=obj.h, tf_top=obj.tf_top, tf_bot=obj.tf_bot, tw=obj.tw,
        cell_widths=obj.cell_widths, B_top=params["B_top"], tw_mid=obj.tw_mid,
        web_skew=obj.web_skew, haunch_w=obj.haunch_w, haunch_h=obj.haunch_h,
        chamfer_w=obj.chamfer_w, chamfer_h=obj.chamfer_h,
        E=obj.E, nu=obj.nu, rho=obj.rho,
    )
    anchor = {k: float(p[k]) for k in (
        "A", "IY", "IZ", "J", "G", "WT", "WY", "AW", "CX", "CY", "EX", "EY")}
    return params, anchor


# ---------------------------------------------------------------------------
# 内嵌 JS 引擎：box_section_girder.py 逐式移植，守卫用 Node 抽出交叉执行
# ---------------------------------------------------------------------------
_JS_ENGINE = r"""
/* SECTION_ENGINE_BEGIN */
function solveLinearG(a, b) {
  var n = b.length;
  var m = a.map(function(row){ return row.slice(); });
  var v = b.slice();
  for (var col = 0; col < n; col++) {
    var pivot = col;
    for (var r = col + 1; r < n; r++)
      if (Math.abs(m[r][col]) > Math.abs(m[pivot][col])) pivot = r;
    if (Math.abs(m[pivot][col]) < 1e-300) throw new Error("singular");
    if (pivot !== col) {
      var t = m[col]; m[col] = m[pivot]; m[pivot] = t;
      var tv = v[col]; v[col] = v[pivot]; v[pivot] = tv;
    }
    var piv = m[col][col];
    for (var r2 = col + 1; r2 < n; r2++) {
      var f = m[r2][col] / piv;
      if (f === 0) continue;
      for (var c = col; c < n; c++) m[r2][c] -= f * m[col][c];
      v[r2] -= f * v[col];
    }
  }
  var x = new Array(n).fill(0);
  for (var rr = n - 1; rr >= 0; rr--) {
    var s = v[rr];
    for (var cc = rr + 1; cc < n; cc++) s -= m[rr][cc] * x[cc];
    x[rr] = s / m[rr][rr];
  }
  return x;
}

// 多边形关于原点的格林矩 (A, Cx*A, Cy*A, ∫y²dA, ∫x²dA)
function polyMoments(pts) {
  var a = 0, ax = 0, ay = 0, iyy = 0, ixx = 0, n = pts.length;
  for (var k = 0; k < n; k++) {
    var x0 = pts[k][0], y0 = pts[k][1];
    var x1 = pts[(k + 1) % n][0], y1 = pts[(k + 1) % n][1];
    var c = x0 * y1 - x1 * y0;
    a += c;
    ax += (x0 + x1) * c;
    ay += (y0 + y1) * c;
    iyy += (y0 * y0 + y0 * y1 + y1 * y1) * c;
    ixx += (x0 * x0 + x0 * x1 + x1 * x1) * c;
  }
  return [0.5 * a, ax / 6, ay / 6, iyy / 12, ixx / 12];
}

function girderOutline(h, tfTop, tfBot, Btop, Bbot, tanSkew, hw, hh) {
  var pts = [[-Bbot / 2, 0], [Bbot / 2, 0]];
  var zh = h - tfTop - hh, zt = h - tfTop;
  if (hh > 0) pts.push([Bbot / 2 + zh * tanSkew, zh]);
  pts.push(hw > 0 ? [Bbot / 2 + zt * tanSkew + hw, zt] : [Bbot / 2 + zt * tanSkew, zt]);
  pts.push([Btop / 2, zt]);
  pts.push([Btop / 2, h]);
  pts.push([-Btop / 2, h]);
  pts.push([-Btop / 2, zt]);
  pts.push(hw > 0 ? [-Bbot / 2 - zt * tanSkew - hw, zt] : [-Bbot / 2 - zt * tanSkew, zt]);
  if (hh > 0) pts.push([-Bbot / 2 - zh * tanSkew, zh]);
  return pts;
}

function girderCavity(xlb, xrb, xlt, xrt, tfBot, zt, cw, ch) {
  var zb = tfBot;
  if (cw <= 0 || ch <= 0)
    return [[xlb, zb], [xrb, zb], [xrt, zt], [xlt, zt]];
  return [
    [xlb + cw, zb], [xrb - cw, zb], [xrb, zb + ch],
    [xrt, zt - ch], [xrt - cw, zt], [xlt + cw, zt],
    [xlt, zt - ch], [xlb, zb + ch]
  ];
}

// p: {h, tfTop, tfBot, tw, cellWidths, Btop, twMid, webSkew, haunchW, haunchH,
//     chamferW, chamferH, E, nu, rho}
function girderSectionProperties(p) {
  var h = p.h, tfTop = p.tfTop, tfBot = p.tfBot, tw = p.tw;
  var widths = p.cellWidths.slice(), n = widths.length;
  var tmid = (p.twMid == null) ? tw : p.twMid;
  var skew = (p.webSkew == null) ? 0 : p.webSkew;
  var hw = (p.haunchW == null) ? 0 : p.haunchW;
  var hh = (p.haunchH == null) ? 0 : p.haunchH;
  var cw = (p.chamferW == null) ? 0 : p.chamferW;
  var ch = (p.chamferH == null) ? 0 : p.chamferH;
  var E = p.E, nu = p.nu, rho = (p.rho == null) ? 0 : p.rho;
  if (n < 1 || Math.min(h, tfTop, tfBot, tw, tmid) <= 0) throw new Error("geometric");
  if (widths.some(function(w){ return !(w > 0); })) throw new Error("geometric");
  var clearH = h - tfTop - tfBot;
  if (clearH <= 0) throw new Error("geometric");
  if ((hw > 0) !== (hh > 0) || (cw > 0) !== (ch > 0)) throw new Error("geometric");
  if (Math.abs(skew) >= 80) throw new Error("geometric");

  var webs = [tw];
  for (var i = 0; i < n - 1; i++) webs.push(tmid);
  webs.push(tw);
  var Bbot = 0;
  for (var i2 = 0; i2 < n; i2++) Bbot += widths[i2];
  for (var i3 = 0; i3 < webs.length; i3++) Bbot += webs[i3];
  var Btop = (p.Btop == null) ? Bbot : p.Btop;
  var tanSkew = Math.tan(skew * Math.PI / 180);
  var zt = h - tfTop;
  var xOutTop = Bbot / 2 + zt * tanSkew + hw;
  if (Btop / 2 < xOutTop - 1e-9) throw new Error("geometric");
  var overhang = Btop / 2 - xOutTop;

  // 腹板中线（底 / 顶）
  var xb = [-Bbot / 2 + tw / 2];
  for (var i4 = 0; i4 < n - 1; i4++)
    xb.push(xb[i4] + webs[i4] / 2 + widths[i4] + webs[i4 + 1] / 2);
  xb.push(Bbot / 2 - tw / 2);
  var dTop = zt * tanSkew;
  var xt = [];
  for (var i5 = 0; i5 <= n; i5++)
    xt.push(xb[i5] + (i5 === 0 ? -dTop : (i5 === n ? dTop : 0)));

  var outline = girderOutline(h, tfTop, tfBot, Btop, Bbot, tanSkew, hw, hh);
  var holes = [];
  for (var i6 = 0; i6 < n; i6++)
    holes.push(girderCavity(xb[i6] + webs[i6] / 2, xb[i6 + 1] - webs[i6 + 1] / 2,
                            xt[i6] + webs[i6] / 2, xt[i6 + 1] - webs[i6 + 1] / 2,
                            tfBot, zt, cw, ch));

  var A = 0, ax = 0, ay = 0, iyyO = 0, ixxO = 0;
  var mo = polyMoments(outline);
  A += mo[0]; ax += mo[1]; ay += mo[2]; iyyO += mo[3]; ixxO += mo[4];
  for (var i7 = 0; i7 < n; i7++) {
    var mh = polyMoments(holes[i7]);
    A -= mh[0]; ax -= mh[1]; ay -= mh[2]; iyyO -= mh[3]; ixxO -= mh[4];
  }
  if (!(A > 0)) throw new Error("geometric");
  var cx = ax / A, cy = ay / A;
  var IY = iyyO - A * cy * cy;
  var IZ = ixxO - A * cx * cx;
  if (!(IY > 0) || !(IZ > 0)) throw new Error("geometric");
  var ey = cy - h / 2;

  var ztm = h - tfTop / 2, zbm = tfBot / 2;
  var hMid = ztm - zbm;
  if (!(hMid > 0)) throw new Error("geometric");
  var dtm = ztm * tanSkew, dbm = zbm * tanSkew;
  var xtm = [], xbm = [];
  for (var i8 = 0; i8 <= n; i8++) {
    xtm.push(xb[i8] + (i8 === 0 ? -dtm : (i8 === n ? dtm : 0)));
    xbm.push(xb[i8] + (i8 === 0 ? -dbm : (i8 === n ? dbm : 0)));
  }
  var webWall = [];
  for (var i9 = 0; i9 <= n; i9++)
    webWall.push(hMid * (1 + tanSkew * tanSkew) / webs[i9]);
  var Am = [], Bmat = [];
  for (var i10 = 0; i10 < n; i10++) Bmat.push(new Array(n).fill(0));
  for (var i11 = 0; i11 < n; i11++) {
    var lt = xtm[i11 + 1] - xtm[i11], lb = xbm[i11 + 1] - xbm[i11];
    Am.push((lt + lb) / 2 * hMid);
    Bmat[i11][i11] += lt / tfTop + lb / tfBot;
    Bmat[i11][i11] += webWall[i11] + webWall[i11 + 1];
    if (i11 + 1 < n) {
      Bmat[i11][i11 + 1] -= webWall[i11 + 1];
      Bmat[i11 + 1][i11] -= webWall[i11 + 1];
    }
  }
  var flows = solveLinearG(Bmat, Am);
  var It = 0;
  for (var i12 = 0; i12 < n; i12++) It += Am[i12] * flows[i12];
  It *= 4;
  if (!(It > 0)) throw new Error("geometric");

  var G = E / (2 * (1 + nu));
  var aw = 0;
  for (var i13 = 0; i13 < webs.length; i13++) aw += webs[i13] * clearH;
  // tw 是水平投影厚度，AW=Σt·hw 与倾角无关；不再乘 1/cosθ（与 Python 同源）
  var wtFar = Math.max(cy, h - cy);
  var wyFar = Math.max(Btop / 2 + cx, Btop / 2 - cx);
  return {
    A: A, IY: IY, IZ: IZ, J: It, G: G, E: E, nu: nu,
    WT: IY / wtFar, WB: IY / wtFar, WY: IZ / wyFar, AW: aw,
    B_TOP: Btop, B_BOT: Bbot, OVERHANG: overhang, H: h,
    TF_TOP: tfTop, TF_BOT: tfBot, WEB_SKEW: skew,
    CX: cx, CY: cy, EX: cx, EY: ey, N_CELLS: n,
    CELL_WIDTHS: widths, A_MID: Am, FLOWS: flows,
    OUTER: outline, HOLES: holes, DENS: rho
  };
}
/* SECTION_ENGINE_END */
"""


# ---------------------------------------------------------------------------
# 页面脚本
# ---------------------------------------------------------------------------
_JS_UI = r"""
function byId(id) { return document.getElementById(id); }
function fmt(v, d) { return isFinite(v) ? v.toFixed(d) : "--"; }
function deriveWidths(p) {
  var webs = 2 * p.tw + (p.n_cells - 1) * p.tw_mid;
  var clear = p.B_bot - webs;
  var base = INITIAL.cell_widths || [];
  // 室数不变且初始净宽有效时，按初始比例缩放（保持 section-c 的不等宽 3.25/3.3/3.25）
  if (base.length === p.n_cells && clear > 0) {
    var sum = 0;
    for (var j = 0; j < base.length; j++) sum += base[j];
    if (sum > 0) {
      var w = [];
      for (var k = 0; k < base.length; k++) w.push(clear * base[k] / sum);
      return w;
    }
  }
  // 室数改变（如切到 twin）则退回等分
  var eq = [];
  for (var m = 0; m < p.n_cells; m++) eq.push(clear / p.n_cells);
  return eq;
}
function readParams() {
  return {
    h: parseFloat(byId("in_h").value),
    tf_top: parseFloat(byId("in_tft").value),
    tf_bot: parseFloat(byId("in_tfb").value),
    tw: parseFloat(byId("in_tw").value),
    n_cells: parseInt(byId("in_cells").value, 10),
    B_bot: parseFloat(byId("in_Bbot").value),
    B_top: parseFloat(byId("in_Btop").value),
    tw_mid: parseFloat(byId("in_tmid").value),
    web_skew: parseFloat(byId("in_skew").value),
    haunch_w: parseFloat(byId("in_hw").value),
    haunch_h: parseFloat(byId("in_hh").value),
    chamfer_w: parseFloat(byId("in_cw").value),
    chamfer_h: parseFloat(byId("in_ch").value),
    E: INITIAL.E, nu: INITIAL.nu, rho: INITIAL.rho
  };
}
function syncLabels(p) {
  var lab = {
    "lab_h": fmt(p.h,2)+" m", "lab_tft": fmt(p.tf_top,3)+" m",
    "lab_tfb": fmt(p.tf_bot,3)+" m", "lab_tw": fmt(p.tw,3)+" m",
    "lab_Bbot": fmt(p.B_bot,2)+" m", "lab_Btop": fmt(p.B_top,2)+" m",
    "lab_tmid": fmt(p.tw_mid,3)+" m", "lab_skew": fmt(p.web_skew,1)+"°",
    "lab_hw": fmt(p.haunch_w,3)+" m", "lab_hh": fmt(p.haunch_h,3)+" m",
    "lab_cw": fmt(p.chamfer_w,3)+" m", "lab_ch": fmt(p.chamfer_h,3)+" m",
    "lab_cells": String(p.n_cells)
  };
  for (var k in lab) byId(k).textContent = lab[k];
  var multi = p.n_cells > 1;
  byId("row_tmid").style.opacity = multi ? "1" : "0.35";
  byId("in_tmid").disabled = !multi;
}
function polyPoints(poly, sx, sy) {
  var s = "";
  for (var i = 0; i < poly.length; i++)
    s += sx(poly[i][0]).toFixed(2) + "," + sy(poly[i][1]).toFixed(2) + " ";
  return s.trim();
}
function drawSection(p, res) {
  var svg = byId("svg"), W = 680, H = 430;
  var zmax = Math.max(p.B_top, p.B_bot) / 2 + 0.5;
  var scale = Math.min((W - 150) / (2 * zmax), (H - 110) / p.h);
  var cx = W / 2, baseY = H - 70;
  var sx = function(x){ return cx + x * scale; };
  var sy = function(z){ return baseY - z * scale; };
  var parts = [];
  // 底板基线 / 几何中心梁轴
  parts.push("<line x1='"+(cx-zmax*scale-10)+"' y1='"+baseY+"' x2='"+(cx+zmax*scale+10)+
    "' y2='"+baseY+"' stroke='#7f8c8d' stroke-width='1'/>");
  var yGeo = sy(p.h/2);
  parts.push("<line x1='"+(cx-zmax*scale-10)+"' y1='"+yGeo.toFixed(2)+"' x2='"+(cx+zmax*scale+10)+
    "' y2='"+yGeo.toFixed(2)+"' stroke='#95a5a6' stroke-width='1' stroke-dasharray='7 4'/>");
  parts.push("<text x='"+(cx+zmax*scale+8)+"' y='"+(yGeo-4).toFixed(2)+
    "' font-size='11' fill='#95a5a6'>几何中心梁轴 h/2=" + fmt(p.h/2,3) + "m</text>");
  // 外轮廓（与数值同源的多边形）
  parts.push("<polygon points='" + polyPoints(res.OUTER, sx, sy) +
    "' fill='#dbe4ea' stroke='#2c3e50' stroke-width='2' fill-rule='evenodd'/>");
  // 内腔
  for (var i = 0; i < res.HOLES.length; i++)
    parts.push("<polygon points='" + polyPoints(res.HOLES[i], sx, sy) +
      "' fill='#ffffff' stroke='#2c3e50' stroke-width='1.5'/>");
  // 真实形心十字
  var px = sx(res.CX), py = sy(res.CY);
  parts.push("<line x1='"+(px-9)+"' y1='"+py.toFixed(2)+"' x2='"+(px+9)+"' y2='"+py.toFixed(2)+
    "' stroke='#c0392b' stroke-width='2'/>");
  parts.push("<line x1='"+px.toFixed(2)+"' y1='"+(py-9)+"' x2='"+px.toFixed(2)+"' y2='"+(py+9)+
    "' stroke='#c0392b' stroke-width='2'/>");
  parts.push("<text x='"+(px+11).toFixed(2)+"' y='"+(py-8).toFixed(2)+
    "' font-size='11' fill='#c0392b'>形心 (CY=" + fmt(res.CY,3) + "m)</text>");
  // EY 偏移标注
  if (Math.abs(res.EY) > 1e-6)
    parts.push("<text x='"+(cx-zmax*scale-6)+"' y='"+(yGeo+14).toFixed(2)+
      "' text-anchor='start' font-size='11' fill='#c0392b'>EY=" + (res.EY>0?"+":"") +
      fmt(res.EY,4) + "m · 轴力附加弯矩 N·EY</text>");
  // 尺寸：顶宽
  var yTop = sy(p.h);
  parts.push("<line x1='"+sx(-p.B_top/2)+"' y1='"+(yTop-22)+"' x2='"+sx(p.B_top/2)+
    "' y2='"+(yTop-22)+"' stroke='#2c3e50' stroke-width='1'/>");
  parts.push("<text x='"+cx+"' y='"+(yTop-27)+"' text-anchor='middle' font-size='12' fill='#2c3e50'>B_top="+
    fmt(p.B_top,2)+"m · 悬挑="+fmt(res.OVERHANG,3)+"m/侧</text>");
  svg.setAttribute("viewBox", "0 0 " + W + " " + H);
  svg.innerHTML =
    "<defs><marker id='ar' viewBox='0 0 10 10' refX='5' refY='5' markerWidth='6' markerHeight='6' orient='auto'>" +
    "<path d='M0 0 L10 5 L0 10 z' fill='#2c3e50'/></marker></defs>" + parts.join("");
}
function fmtCell(id, v, d) { byId(id).textContent = fmt(v, d); }
function update() {
  var p = readParams();
  syncLabels(p);
  var status = byId("status");
  try {
    var res = girderSectionProperties({
      h: p.h, tfTop: p.tf_top, tfBot: p.tf_bot, tw: p.tw,
      cellWidths: deriveWidths(p), Btop: p.B_top, twMid: p.tw_mid,
      webSkew: p.web_skew, haunchW: p.haunch_w, haunchH: p.haunch_h,
      chamferW: p.chamfer_w, chamferH: p.chamfer_h,
      E: p.E, nu: p.nu, rho: p.rho
    });
    status.textContent = "几何成立 · 悬挑+斜腹板真实多边形 · " + res.N_CELLS +
      " 室（斜壁 Bredt It=4AᵀB⁻¹A）";
    status.style.color = "#1e8449";
    drawSection(p, res);
    fmtCell("v_A", res.A, 4); fmtCell("v_IY", res.IY, 5);
    fmtCell("v_IZ", res.IZ, 5); fmtCell("v_J", res.J, 5);
    fmtCell("v_G", res.G/1e9, 3); fmtCell("v_WT", res.WT, 5);
    fmtCell("v_WY", res.WY, 5); fmtCell("v_AW", res.AW, 4);
    fmtCell("v_CY", res.CY, 4); fmtCell("v_EY", res.EY, 4);
    byId("err").textContent = "";
  } catch (e) {
    status.textContent = "几何不成立"; status.style.color = "#c0392b";
    byId("err").textContent = "内腔净高/净宽非正、顶宽不足覆盖腹板外缘、或加腋/倒角超限——本模块拒绝退化为含糊截面。";
    byId("svg").innerHTML = "";
  }
}
function selfTest() {
  var p = INITIAL;
  var res = girderSectionProperties({
    h: p.h, tfTop: p.tf_top, tfBot: p.tf_bot, tw: p.tw,
    cellWidths: p.cell_widths, Btop: p.B_top, twMid: p.tw_mid,
    webSkew: p.web_skew, haunchW: p.haunch_w, haunchH: p.haunch_h,
    chamferW: p.chamfer_w, chamferH: p.chamfer_h,
    E: p.E, nu: p.nu, rho: p.rho
  });
  var keys = ["A","IY","IZ","J","G","WT","WY","AW","CX","CY","EX","EY"];
  var worst = 0;
  for (var i = 0; i < keys.length; i++) {
    var rel = Math.abs(res[keys[i]] - ANCHOR[keys[i]]) /
              Math.max(Math.abs(ANCHOR[keys[i]]), 1e-30);
    if (rel > worst) worst = rel;
  }
  var node = byId("selftest");
  if (worst < 1e-9) {
    node.textContent = "Python 核心锚点自检：PASS（最大相对差 " + worst.toExponential(1) +
      "，EY=" + fmt(res.EY,4) + "m）"; node.style.color = "#1e8449";
  } else {
    node.textContent = "Python 核心锚点自检：FAIL（最大相对差 " + worst.toExponential(1) + "）";
    node.style.color = "#c0392b";
  }
}
function bind(id) {
  var el = byId(id); el.addEventListener("input", update); el.addEventListener("change", update);
}
window.addEventListener("DOMContentLoaded", function() {
  var ids = ["in_h","in_tft","in_tfb","in_tw","in_cells","in_Bbot","in_Btop","in_tmid",
             "in_skew","in_hw","in_hh","in_cw","in_ch"];
  ids.forEach(bind);
  var vals = {
    in_h:INITIAL.h, in_tft:INITIAL.tf_top, in_tfb:INITIAL.tf_bot, in_tw:INITIAL.tw,
    in_cells:INITIAL.n_cells, in_Bbot:INITIAL.B_bot, in_Btop:INITIAL.B_top,
    in_tmid:INITIAL.tw_mid, in_skew:INITIAL.web_skew, in_hw:INITIAL.haunch_w,
    in_hh:INITIAL.haunch_h, in_cw:INITIAL.chamfer_w, in_ch:INITIAL.chamfer_h
  };
  for (var k in vals) byId(k).value = vals[k];
  selfTest(); update();
});
"""


def render_section_html(spec: Any = None, *, title: str = "真实桥梁箱梁截面同步交互图") -> str:
    params, anchor = _resolve(spec)
    return (_HTML_TEMPLATE
            .replace("__TITLE__", _html.escape(title))
            .replace("__INITIAL_JSON__", json.dumps(params, ensure_ascii=False))
            .replace("__ANCHOR_JSON__", json.dumps(anchor, ensure_ascii=False))
            .replace("__JS_ENGINE__", _JS_ENGINE)
            .replace("__JS_UI__", _JS_UI))


def write_section_html(spec: Any = None, path: Any = None, *,
                       title: str = "真实桥梁箱梁截面同步交互图") -> Path:
    p = Path(path) if path is not None else Path("girder_section_diagram.html")
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(render_section_html(spec, title=title), encoding="utf-8")
    return p


_HTML_TEMPLATE = r"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8">
<title>__TITLE__</title>
<style>
  body{font-family:-apple-system,"Segoe UI","Microsoft YaHei",sans-serif;background:#f5f7f8;color:#263238;margin:0;padding:18px}
  .wrap{max-width:1200px;margin:0 auto}
  h1{font-size:20px;margin:0 0 4px}h2{font-size:15px;margin:18px 0 8px;color:#34495e}
  .sub{font-size:12px;color:#7f8c8d;margin:0 0 14px}
  .card{background:#fff;border:1px solid #dfe6e9;border-radius:10px;padding:14px 16px;margin-bottom:14px}
  .grid{display:grid;grid-template-columns:300px 1fr;gap:16px}
  .row{display:flex;align-items:center;justify-content:space-between;gap:8px;margin:7px 0;font-size:13px}
  .row input[type=range]{width:118px}
  .row input[type=number]{width:60px;padding:3px 5px;border:1px solid #cfd8dc;border-radius:4px}
  .row label{font-weight:600;color:#37474f;min-width:92px}
  .val{font-variant-numeric:tabular-nums;color:#2c3e50;min-width:68px;text-align:right}
  svg{width:100%;height:auto;background:#fbfcfd;border:1px dashed #dfe6e9;border-radius:8px}
  table{border-collapse:collapse;width:100%;font-size:13px}
  td,th{border:1px solid #e2e8eb;padding:6px 9px;text-align:right;font-variant-numeric:tabular-nums}
  th{background:#eef3f6;color:#37474f;text-align:right}
  td.k{text-align:left;color:#546e7a;font-weight:600}
  .note{font-size:12px;color:#78909c;line-height:1.6}
  #status{font-weight:600;font-size:13px}
  #err,#selftest{min-height:18px;font-size:12px;margin-top:6px}
  .warn{background:#fff5f5;border-left:3px solid #c0392b;padding:8px 10px;font-size:12px;color:#7b241c}
</style></head><body><div class="wrap">
<h1>__TITLE__</h1>
<p class="sub">阶段 R2 · 悬挑顶板 + 等厚斜腹板 + 顶底不等厚 + 加腋/倒角 · 图形与数值同源 · 单文件离线</p>
<div class="grid">
  <div class="card">
    <h2>截面参数（单位 m，倾角 °）</h2>
    <div class="row"><label>箱室数 n</label><input id="in_cells" type="number" min="1" max="5" step="1" value="3"><span class="val" id="lab_cells">3</span></div>
    <div class="row"><label>外高 h</label><input id="in_h" type="range" min="1.5" max="4.5" step="0.05"><span class="val" id="lab_h">—</span></div>
    <div class="row"><label>底宽 B_bot</label><input id="in_Bbot" type="range" min="5" max="18" step="0.1"><span class="val" id="lab_Bbot">—</span></div>
    <div class="row"><label>顶宽 B_top</label><input id="in_Btop" type="range" min="5" max="24" step="0.1"><span class="val" id="lab_Btop">—</span></div>
    <div class="row"><label>顶板厚 tft</label><input id="in_tft" type="range" min="0.12" max="0.55" step="0.01"><span class="val" id="lab_tft">—</span></div>
    <div class="row"><label>底板厚 tfb</label><input id="in_tfb" type="range" min="0.12" max="0.55" step="0.01"><span class="val" id="lab_tfb">—</span></div>
    <div class="row"><label>外腹板 tw</label><input id="in_tw" type="range" min="0.15" max="0.60" step="0.01"><span class="val" id="lab_tw">—</span></div>
    <div class="row" id="row_tmid"><label>中腹板 tmid</label><input id="in_tmid" type="range" min="0.15" max="0.60" step="0.01"><span class="val" id="lab_tmid">—</span></div>
    <div class="row"><label>腹板倾角 skew</label><input id="in_skew" type="range" min="-25" max="25" step="0.5"><span class="val" id="lab_skew">—</span></div>
    <div class="row"><label>加腋宽 hw</label><input id="in_hw" type="range" min="0" max="0.8" step="0.05"><span class="val" id="lab_hw">—</span></div>
    <div class="row"><label>加腋高 hh</label><input id="in_hh" type="range" min="0" max="0.4" step="0.05"><span class="val" id="lab_hh">—</span></div>
    <div class="row"><label>倒角宽 cw</label><input id="in_cw" type="range" min="0" max="0.7" step="0.05"><span class="val" id="lab_cw">—</span></div>
    <div class="row"><label>倒角高 ch</label><input id="in_ch" type="range" min="0" max="0.4" step="0.05"><span class="val" id="lab_ch">—</span></div>
    <p class="note">底板各室净宽按 (B_bot − 2tw − (n−1)tmid)/n 等分。腹板厚为水平投影厚度；倾角 &gt;0 外倾。加腋/倒角宽高需同时为 0 或同时&gt;0。</p>
    <p id="status"></p><p id="err" style="color:#c0392b"></p>
  </div>
  <div class="card">
    <svg id="svg" viewBox="0 0 680 430" role="img" aria-label="真实箱梁截面"></svg>
    <p id="selftest"></p>
    <p class="warn">梁轴定位：梁节点线应放在真实形心 CY（红十字），不是几何中心 h/2（灰虚线）。两者差 EY 会使轴力/预应力产生附加弯矩 N·EY。</p>
  </div>
</div>
<div class="card">
  <h2>截面特性（实时，与图形同源）</h2>
  <table>
    <tr><th class="k">量</th><th>A</th><th>IY</th><th>IZ</th><th>J(It)</th><th>G</th><th>WT</th><th>WY</th><th>AW</th></tr>
    <tr><td class="k">数值</td><td id="v_A">—</td><td id="v_IY">—</td><td id="v_IZ">—</td><td id="v_J">—</td><td id="v_G">—</td><td id="v_WT">—</td><td id="v_WY">—</td><td id="v_AW">—</td></tr>
  </table>
  <table style="margin-top:9px">
    <tr><th class="k">形心</th><th>CY（距底板底）</th><th>EY（相对几何中心）</th><th>说明</th></tr>
    <tr><td class="k">数值</td><td id="v_CY">—</td><td id="v_EY">—</td><td style="text-align:left">正=形心偏高；梁轴取真实形心可消除 N·EY</td></tr>
  </table>
  <p class="note">A/IY/IZ/形心用多边形格林定理精确积分到真实形心轴；It 用多室 Bredt，斜腹壁 ∫ds/tn=(h_mid²+Δ²)/(h_mid·tw)，顶/底板壁分别除以 tft/tfb。多室效应只折算进 J 与等效截面，梁单元仍是等效梁；畸变扭转、剪力滞沿宽分布不在本层。</p>
</div>
</div>
<script>
var INITIAL = __INITIAL_JSON__;
var ANCHOR = __ANCHOR_JSON__;
__JS_ENGINE__
__JS_UI__
</script></body></html>
"""


def main() -> int:
    ap = argparse.ArgumentParser(description="生成真实桥梁箱梁截面同步交互 HTML")
    ap.add_argument("--out", default="girder_section_diagram.html", help="输出 HTML 路径")
    ap.add_argument("--preset", choices=sorted(PRESETS), default="section-c", help="预设截面")
    ap.add_argument("--title", default="真实桥梁箱梁截面同步交互图", help="页面标题")
    a = ap.parse_args()
    spec = dict(PRESETS[a.preset])
    path = write_section_html(spec, a.out, title=a.title)
    params, anchor = _resolve(spec)
    print("已生成: %s" % path.resolve())
    print("初始: %d 室 h=%.2f Bbot=%.2f Btop=%.2f skew=%.1f° 悬挑=%.3f" % (
        params["n_cells"], params["h"], params["B_bot"], params["B_top"],
        params["web_skew"], anchor["A"] * 0 + 0))
    print("Python 核心锚点: A=%.6f IY=%.6f IZ=%.6f J=%.6f CY=%.6f EY=%.6f" % (
        anchor["A"], anchor["IY"], anchor["IZ"], anchor["J"], anchor["CY"], anchor["EY"]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
