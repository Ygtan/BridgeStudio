#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""参数化箱梁截面**交互图**（阶段 P2 / 交互层）。

把 P1 的 ``BoxSection3D`` 核心层变成一个**单文件离线 HTML**：拖动滑块改
``h / tf / tw / n_cells / B / tw_mid``，二维截面 SVG 与截面特性
``A / IY / IZ / J(It) / G / WT / WY / AW`` 实时联动，所见即所得。

设计纪律（与 P1 一脉相承）
------------------------------------
* **零外部依赖**：HTML 内嵌全部 CSS/JS/SVG，无 CDN、无 ``<script src>``、无
  ``fetch``；双击即开，可发给不懂本程序的人审图（同 ``view_3d.write_html`` 的
  离线纪律，但不引 4 MB 的 plotly.js——二维截面用原生 SVG 足够）。
* **数值同源**：页面内 JS 引擎 ``boxSectionProperties`` 与 Python
  ``box_section_3d.box_section_properties`` **逐式同构**（含多室 Bredt 剪流
  ``It = 4·AᵀB⁻¹A`` 与高斯消元）。页面加载时用 Python 核心生成的锚点自检；
  守卫用 Node 真跑 JS 引擎，与 Python 多组参数逐位交叉比对，防止"两边一起错"。
* **同 P1 的诚实口径**：只处理闭口箱形，内腔净高/净宽 ≤ 0 直接拒绝（不退化
  成开口公式）；矩形截面 + 竖直腹板；多室效应只折算进 ``J`` 与等效截面，梁
  单元仍是等效梁；梯形腹板/畸变扭转/剪力滞沿宽分布不在本层。
* **默认零污染**：本模块不写 ``.dat``、不 import ``model_spec_3d``、不碰归档；
  只用纯标准库 + pydantic。

用法::

    python section_diagram.py                     # 生成默认双室截面 HTML
    python section_diagram.py --preset single --out sec.html
    python section_diagram.py --h 3.4 --tf 0.28 --tw 0.30 --cells 2 --B 13.0

API::

    render_section_html(spec=None, *, title=...) -> str
    write_section_html(spec=None, path=None, *, title=...) -> Path
"""
from __future__ import annotations

import argparse
import html as _html
import json
from pathlib import Path
from typing import Any

from box_section_3d import BoxSection3D

__all__ = ["render_section_html", "write_section_html", "DEFAULT_SECTION", "PRESETS"]

#: 默认 C50 双室箱梁，恰为 P1 守卫锚点（It = 44.689655 m⁴）
DEFAULT_SECTION: dict[str, Any] = dict(
    h=3.25, tf=0.25, tw=0.30, n_cells=2, B=12.30, tw_mid=0.25,
    E=3.45e10, nu=0.2, rho=2500.0, grade="C50",
)
PRESETS: dict[str, dict[str, Any]] = {
    "single": dict(DEFAULT_SECTION, n_cells=1, tw_mid=0.30, B=12.00),
    "twin": dict(DEFAULT_SECTION),
    "triple": dict(DEFAULT_SECTION, n_cells=3, B=18.60),
}


def _resolve(spec: Any) -> tuple[dict[str, Any], dict[str, float]]:
    """把 spec（None / dict / BoxSection3D）归一为 JS 初始参数 + Python 核心锚点。"""
    if spec is None:
        spec = dict(DEFAULT_SECTION)
    if isinstance(spec, BoxSection3D):
        obj = spec
    elif isinstance(spec, dict):
        obj = BoxSection3D(**dict(spec))
    else:
        raise TypeError("spec 需为 None / dict / BoxSection3D")
    p = obj.properties()
    params = dict(
        h=obj.h, tf=obj.tf, tw=obj.tw, n_cells=obj.n_cells,
        B=float(obj.B), tw_mid=(obj.tw_mid if obj.tw_mid is not None else obj.tw),
        E=obj.E, nu=obj.nu, rho=obj.rho, grade=obj.grade,
        cell_widths=list(obj.cell_widths),
    )
    anchor = {k: float(p[k]) for k in ("A", "IY", "IZ", "J", "G", "WT", "WY", "AW")}
    return params, anchor


# ---------------------------------------------------------------------------
# 内嵌 JS 引擎：与 box_section_3d.py 逐式同构，守卫用 Node 抽出交叉执行
# ---------------------------------------------------------------------------
_JS_ENGINE = r"""
/* SECTION_ENGINE_BEGIN */
function solveLinear(a, b) {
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

// p: {h, tf, tw, cellWidths, twMid, E, nu, rho}
function boxSectionProperties(p) {
  var h = p.h, tf = p.tf, tw = p.tw;
  var widths = p.cellWidths.slice();
  var n = widths.length;
  var tmid = (p.twMid == null) ? tw : p.twMid;
  var E = p.E, nu = p.nu, rho = (p.rho == null) ? 0 : p.rho;
  if (n < 1 || h <= 0 || tf <= 0 || tw <= 0 || tmid <= 0) throw new Error("geometric");
  if (widths.some(function(w){ return !(w > 0); })) throw new Error("geometric");
  var hw = h - 2 * tf;
  if (hw <= 0) throw new Error("geometric");
  var webs = [tw];
  for (var i = 0; i < n - 1; i++) webs.push(tmid);
  webs.push(tw);
  var B = 0;
  for (var i2 = 0; i2 < n; i2++) B += widths[i2];
  for (var i3 = 0; i3 < webs.length; i3++) B += webs[i3];

  var sumWH = 0, sumWH3 = 0;
  for (var i4 = 0; i4 < n; i4++) {
    sumWH += widths[i4] * hw;
    sumWH3 += widths[i4] * hw * hw * hw;
  }
  var A = B * h - sumWH;
  var IY = (B * h * h * h - sumWH3) / 12;

  var xEdge = -B / 2 + tw;
  var centers = [];
  for (var i5 = 0; i5 < n; i5++) {
    centers.push(xEdge + widths[i5] / 2);
    xEdge += widths[i5] + webs[i5 + 1];
  }
  var IZsum = 0;
  for (var i6 = 0; i6 < n; i6++) {
    var yc = centers[i6];
    IZsum += hw * widths[i6] * widths[i6] * widths[i6] / 12 + widths[i6] * hw * yc * yc;
  }
  var IZ = h * B * B * B / 12 - IZsum;

  var hMid = h - tf;
  if (hMid <= 0) throw new Error("geometric");
  var A_m = [];
  var Bmat = [];
  for (var i7 = 0; i7 < n; i7++) Bmat.push(new Array(n).fill(0));
  for (var i8 = 0; i8 < n; i8++) {
    var wMid = widths[i8] + (webs[i8] + webs[i8 + 1]) / 2;
    A_m.push(wMid * hMid);
    Bmat[i8][i8] += 2 * wMid / tf;
    Bmat[i8][i8] += hMid / webs[i8] + hMid / webs[i8 + 1];
    if (i8 + 1 < n) {
      var shared = hMid / webs[i8 + 1];
      Bmat[i8][i8 + 1] -= shared;
      Bmat[i8 + 1][i8] -= shared;
    }
  }
  var flows = solveLinear(Bmat, A_m);
  var It = 0;
  for (var i9 = 0; i9 < n; i9++) It += A_m[i9] * flows[i9];
  It *= 4;
  if (!(It > 0)) throw new Error("geometric");

  var G = E / (2 * (1 + nu));
  var websSum = 0;
  for (var i10 = 0; i10 < webs.length; i10++) websSum += webs[i10];
  var AW = websSum * hw;
  var sharedFlow = [];
  for (var i11 = 0; i11 < n - 1; i11++) sharedFlow.push(flows[i11] - flows[i11 + 1]);

  return {
    A: A, IY: IY, IZ: IZ, J: It, G: G, E: E, nu: nu,
    WT: IY / (h / 2), WB: IY / (h / 2), WY: IZ / (B / 2),
    WTORS: It / Math.max(tw, tmid), AW: AW,
    T_PLATE: Math.max(tw, tf, tmid) * 1000,
    B: B, H: h, TF: tf, TW: tw, TW_MID: tmid, HW: hw,
    N_CELLS: n, CELL_WIDTHS: widths, CELL_CENTERS: centers,
    A_MID: A_m, FLOWS: flows, SHARED_FLOW: sharedFlow, DENS: rho
  };
}
/* SECTION_ENGINE_END */
"""


# ---------------------------------------------------------------------------
# 页面脚本：读滑块 -> 推导等分净宽 -> 调引擎 -> 更新 SVG + 表格 + 自检
# ---------------------------------------------------------------------------
_JS_UI = r"""
function byId(id) { return document.getElementById(id); }
function fmt(v, d) {
  if (!isFinite(v)) return "--";
  return v.toFixed(d);
}
function deriveWidths(p) {
  var webs = 2 * p.tw + (p.n_cells - 1) * p.tw_mid;
  var clear = (p.B - webs) / p.n_cells;
  var w = [];
  for (var i = 0; i < p.n_cells; i++) w.push(clear);
  return w;
}
function readParams() {
  return {
    h: parseFloat(byId("in_h").value),
    tf: parseFloat(byId("in_tf").value),
    tw: parseFloat(byId("in_tw").value),
    n_cells: parseInt(byId("in_cells").value, 10),
    B: parseFloat(byId("in_B").value),
    tw_mid: parseFloat(byId("in_tmid").value),
    E: INITIAL.E, nu: INITIAL.nu, rho: INITIAL.rho
  };
}
function syncLabels(p) {
  byId("lab_h").textContent = fmt(p.h, 2) + " m";
  byId("lab_tf").textContent = fmt(p.tf, 3) + " m";
  byId("lab_tw").textContent = fmt(p.tw, 3) + " m";
  byId("lab_B").textContent = fmt(p.B, 2) + " m";
  byId("lab_tmid").textContent = fmt(p.tw_mid, 3) + " m";
  byId("lab_cells").textContent = String(p.n_cells);
  byId("row_tmid").style.opacity = (p.n_cells > 1) ? "1" : "0.35";
  byId("in_tmid").disabled = (p.n_cells <= 1);
}
function cell(p) {
  var s = "<line x1='0' y1='0' x2='0' y2='0'/>";
  return s;
}
function svgEsc(x) { return String(x).replace(/&/g, "&amp;").replace(/</g, "&lt;"); }

function drawSection(p, res) {
  var svg = byId("svg");
  var W = 680, H = 420, cx = W / 2, cy = 196;
  var scale = Math.min(560 / p.B, 300 / p.h);
  var w = p.B * scale, hgt = p.h * scale;
  var x0 = cx - w / 2, y0 = cy - hgt / 2;
  var hw = res.HW * scale;
  var sx = function(xm) { return cx + xm * scale; };
  var sy = function(zm) { return cy - zm * scale; };
  var parts = [];
  parts.push("<rect x='" + x0.toFixed(2) + "' y='" + y0.toFixed(2) +
    "' width='" + w.toFixed(2) + "' height='" + hgt.toFixed(2) +
    "' fill='#dbe4ea' stroke='#2c3e50' stroke-width='2'/>");
  // 中心线
  parts.push("<line x1='" + (x0-14) + "' y1='" + cy + "' x2='" + (x0+w+14) +
    "' y2='" + cy + "' stroke='#7f8c8d' stroke-width='1' stroke-dasharray='8 5 2 5'/>");
  // 内腔（外减内 = 腹板 + 翼缘）
  for (var i = 0; i < res.N_CELLS; i++) {
    var c = res.CELL_CENTERS[i], ww = res.CELL_WIDTHS[i] * scale;
    var ix = sx(c - res.CELL_WIDTHS[i] / 2), iy = cy - hw / 2;
    parts.push("<rect x='" + ix.toFixed(2) + "' y='" + iy.toFixed(2) +
      "' width='" + ww.toFixed(2) + "' height='" + hw.toFixed(2) +
      "' fill='#ffffff' stroke='#2c3e50' stroke-width='1.5'/>");
    parts.push("<text x='" + sx(c).toFixed(2) + "' y='" + (cy + 5) +
      "' text-anchor='middle' font-size='13' fill='#34495e'>" +
      "室" + (i+1) + " · q<sub>i</sub>=" + fmt(res.FLOWS[i], 2) + "</text>");
    if (i < res.N_CELLS - 1) {
      parts.push("<text x='" + sx(c + res.CELL_WIDTHS[i]/2 + res.TW_MID/2).toFixed(2) +
        "' y='" + (y0-8) + "' text-anchor='middle' font-size='11' fill='#c0392b'>" +
        "Δq=" + fmt(Math.abs(res.SHARED_FLOW[i]), 2) + "</text>");
    }
  }
  // 尺寸标注：B（底）、h（左）、tf（右）、tw（左上）
  var yb = y0 + hgt + 30;
  parts.push("<line x1='" + x0 + "' y1='" + (y0+hgt) + "' x2='" + x0 + "' y2='" + yb +
    "' stroke='#7f8c8d' stroke-width='1'/>");
  parts.push("<line x1='" + (x0+w) + "' y1='" + (y0+hgt) + "' x2='" + (x0+w) + "' y2='" + yb +
    "' stroke='#7f8c8d' stroke-width='1'/>");
  parts.push("<line x1='" + x0 + "' y1='" + (yb-6) + "' x2='" + (x0+w) + "' y2='" + (yb-6) +
    "' stroke='#2c3e50' stroke-width='1' marker-start='url(#ar)' marker-end='url(#ar)'/>");
  parts.push("<text x='" + cx + "' y='" + (yb+14) + "' text-anchor='middle' font-size='13' fill='#2c3e50'>B = " +
    fmt(p.B, 2) + " m</text>");
  var xl = x0 - 26;
  parts.push("<line x1='" + xl + "' y1='" + y0 + "' x2='" + (x0) + "' y2='" + y0 +
    "' stroke='#7f8c8d' stroke-width='1'/>");
  parts.push("<line x1='" + xl + "' y1='" + (y0+hgt) + "' x2='" + (x0) + "' y2='" + (y0+hgt) +
    "' stroke='#7f8c8d' stroke-width='1'/>");
  parts.push("<line x1='" + (xl+6) + "' y1='" + y0 + "' x2='" + (xl+6) + "' y2='" + (y0+hgt) +
    "' stroke='#2c3e50' stroke-width='1' marker-start='url(#ar)' marker-end='url(#ar)'/>");
  parts.push("<text x='" + (xl-4) + "' y='" + cy + "' text-anchor='end' font-size='13' fill='#2c3e50'>h=" +
    fmt(p.h, 2) + "</text>");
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
    var res = boxSectionProperties({
      h: p.h, tf: p.tf, tw: p.tw, cellWidths: deriveWidths(p),
      twMid: p.tw_mid, E: p.E, nu: p.nu, rho: p.rho
    });
    status.textContent = "几何成立 · 闭口箱形 · " + res.N_CELLS + " 室（中线 Bredt 剪流，It=4·AᵀB⁻¹A）";
    status.style.color = "#1e8449";
    drawSection(p, res);
    fmtCell("v_A", res.A, 4);
    fmtCell("v_IY", res.IY, 5);
    fmtCell("v_IZ", res.IZ, 5);
    fmtCell("v_J", res.J, 5);
    fmtCell("v_G", res.G / 1e9, 3);
    fmtCell("v_WT", res.WT, 5);
    fmtCell("v_WY", res.WY, 5);
    fmtCell("v_AW", res.AW, 4);
    fmtCell("v_B", res.B, 3);
    fmtCell("v_HW", res.HW, 3);
    byId("v_units").textContent = "A/AW [m²] · IY/IZ/J [m⁴] · WT/WY [m³] · G [GPa] · B/HW [m]";
    byId("err").textContent = "";
  } catch (e) {
    status.textContent = "几何不成立";
    status.style.color = "#c0392b";
    byId("err").textContent = "内腔净高 / 净宽 ≤ 0——本模块只处理闭口箱形，拒绝退化为开口公式（与 P1 口径一致）。";
    byId("svg").innerHTML = "";
  }
}
function selfTest() {
  var p = INITIAL;
  var res = boxSectionProperties({
    h: p.h, tf: p.tf, tw: p.tw, cellWidths: p.cell_widths,
    twMid: p.tw_mid, E: p.E, nu: p.nu, rho: p.rho
  });
  var keys = ["A", "IY", "IZ", "J", "G", "WT", "WY", "AW"];
  var worst = 0;
  for (var i = 0; i < keys.length; i++) {
    var a = res[keys[i]], b = ANCHOR[keys[i]];
    var rel = Math.abs(a - b) / Math.max(Math.abs(b), 1e-30);
    if (rel > worst) worst = rel;
  }
  var node = byId("selftest");
  if (worst < 1e-9) {
    node.textContent = "Python 核心锚点自检：PASS（最大相对差 " + worst.toExponential(1) +
      "，J(It) = " + fmt(res.J, 6) + " m⁴）";
    node.style.color = "#1e8449";
  } else {
    node.textContent = "Python 核心锚点自检：FAIL（最大相对差 " + worst.toExponential(1) + "）";
    node.style.color = "#c0392b";
  }
}
function bind(id) {
  var el = byId(id);
  el.addEventListener("input", update);
  el.addEventListener("change", update);
}
window.addEventListener("DOMContentLoaded", function() {
  ["in_h", "in_tf", "in_tw", "in_cells", "in_B", "in_tmid"].forEach(bind);
  byId("in_h").value = INITIAL.h;
  byId("in_tf").value = INITIAL.tf;
  byId("in_tw").value = INITIAL.tw;
  byId("in_cells").value = INITIAL.n_cells;
  byId("in_B").value = INITIAL.B;
  byId("in_tmid").value = INITIAL.tw_mid;
  selfTest();
  update();
});
"""


def render_section_html(spec: Any = None, *, title: str = "参数化箱梁截面交互图") -> str:
    """生成单文件离线 HTML（自包含 CSS/JS/SVG，无外链）。"""
    params, anchor = _resolve(spec)
    tpl = _HTML_TEMPLATE
    return (tpl
            .replace("__TITLE__", _html.escape(title))
            .replace("__INITIAL_JSON__", json.dumps(params, ensure_ascii=False))
            .replace("__ANCHOR_JSON__", json.dumps(anchor, ensure_ascii=False))
            .replace("__JS_ENGINE__", _JS_ENGINE)
            .replace("__JS_UI__", _JS_UI))


def write_section_html(spec: Any = None, path: Any = None, *,
                       title: str = "参数化箱梁截面交互图") -> Path:
    """写出 HTML 文件并返回路径。``path=None`` 时写到当前目录 ``section_diagram.html``。"""
    p = Path(path) if path is not None else Path("section_diagram.html")
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(render_section_html(spec, title=title), encoding="utf-8")
    return p


_HTML_TEMPLATE = r"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8">
<title>__TITLE__</title>
<style>
  body{font-family:-apple-system,"Segoe UI","Microsoft YaHei",sans-serif;background:#f5f7f8;color:#263238;margin:0;padding:18px}
  .wrap{max-width:1180px;margin:0 auto}
  h1{font-size:20px;margin:0 0 4px}h2{font-size:15px;margin:18px 0 8px;color:#34495e}
  .sub{font-size:12px;color:#7f8c8d;margin:0 0 14px}
  .card{background:#fff;border:1px solid #dfe6e9;border-radius:10px;padding:14px 16px;margin-bottom:14px}
  .grid{display:grid;grid-template-columns:280px 1fr;gap:16px}
  .row{display:flex;align-items:center;justify-content:space-between;gap:8px;margin:9px 0;font-size:13px}
  .row input[type=range]{width:120px}
  .row input[type=number]{width:64px;padding:3px 5px;border:1px solid #cfd8dc;border-radius:4px}
  .row label{font-weight:600;color:#37474f;min-width:96px}
  .val{font-variant-numeric:tabular-nums;color:#2c3e50;min-width:66px;text-align:right}
  svg{width:100%;height:auto;background:#fbfcfd;border:1px dashed #dfe6e9;border-radius:8px}
  table{border-collapse:collapse;width:100%;font-size:13px}
  td,th{border:1px solid #e2e8eb;padding:6px 10px;text-align:right;font-variant-numeric:tabular-nums}
  th{background:#eef3f6;color:#37474f;text-align:right}
  td.k{text-align:left;color:#546e7a;font-weight:600}
  .note{font-size:12px;color:#78909c;line-height:1.6}
  #status{font-weight:600;font-size:13px}
  #err,#selftest{min-height:18px;font-size:12px;margin-top:6px}
</style></head><body><div class="wrap">
<h1>__TITLE__</h1>
<p class="sub">阶段 P2 交互层 · 与 P1 <code>BoxSection3D</code> 数值同源 · 单文件离线（无外链，双击即开）</p>
<div class="grid">
  <div class="card">
    <h2>截面参数</h2>
    <div class="row"><label>箱室数 n</label><input id="in_cells" type="number" min="1" max="4" step="1" value="2"><span class="val" id="lab_cells">2</span></div>
    <div class="row"><label>外高 h</label><input id="in_h" type="range" min="1.5" max="4.0" step="0.05"><span class="val" id="lab_h">—</span></div>
    <div class="row"><label>外宽 B</label><input id="in_B" type="range" min="6" max="20" step="0.1"><span class="val" id="lab_B">—</span></div>
    <div class="row"><label>翼缘厚 tf</label><input id="in_tf" type="range" min="0.12" max="0.50" step="0.01"><span class="val" id="lab_tf">—</span></div>
    <div class="row"><label>外腹板 tw</label><input id="in_tw" type="range" min="0.15" max="0.60" step="0.01"><span class="val" id="lab_tw">—</span></div>
    <div class="row" id="row_tmid"><label>中腹板 tw_mid</label><input id="in_tmid" type="range" min="0.15" max="0.60" step="0.01"><span class="val" id="lab_tmid">—</span></div>
    <p class="note">各室净宽按 (B − 2·tw − (n−1)·tw_mid)/n 等分，与 <code>BoxSection3D</code> 的 B 模式一致。单位：m。</p>
    <p id="status"></p><p id="err" style="color:#c0392b"></p>
  </div>
  <div class="card">
    <svg id="svg" viewBox="0 0 680 420" role="img" aria-label="箱梁截面"></svg>
    <p id="selftest"></p>
  </div>
</div>
<div class="card">
  <h2>截面特性（实时）</h2>
  <table>
    <tr><th class="k">量</th><th>A</th><th>IY</th><th>IZ</th><th>J (It)</th><th>G</th><th>WT</th><th>WY</th><th>AW</th></tr>
    <tr><td class="k">数值</td><td id="v_A">—</td><td id="v_IY">—</td><td id="v_IZ">—</td><td id="v_J">—</td><td id="v_G">—</td><td id="v_WT">—</td><td id="v_WY">—</td><td id="v_AW">—</td></tr>
  </table>
  <p id="v_units" class="note"></p>
  <p class="note">推导：A/IY/IZ 用外矩形减各内腔（平行移轴）；It 用薄壁闭口多室 Bredt 剪流 <code>It=4·AᵀB⁻¹A</code>，柔度矩阵对角 Σ(l/t)、共享壁 −Σ(l/t)，壁厚取中线。多室效应只折算进 J 与等效截面，梁单元仍是等效梁。</p>
  <p class="note">边界：矩形截面 + 竖直腹板；梯形腹板、畸变扭转、剪力滞沿宽分布不在本层，不冒充验算结论。</p>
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
    ap = argparse.ArgumentParser(description="生成参数化箱梁截面交互 HTML")
    ap.add_argument("--out", default="section_diagram.html", help="输出 HTML 路径")
    ap.add_argument("--preset", choices=sorted(PRESETS), default="twin", help="预设截面")
    ap.add_argument("--h", type=float, default=None, help="覆盖外高 m")
    ap.add_argument("--tf", type=float, default=None, help="覆盖翼缘厚 m")
    ap.add_argument("--tw", type=float, default=None, help="覆盖外腹板厚 m")
    ap.add_argument("--cells", type=int, default=None, help="覆盖箱室数")
    ap.add_argument("--B", type=float, default=None, help="覆盖外宽 m")
    ap.add_argument("--title", default="参数化箱梁截面交互图", help="页面标题")
    a = ap.parse_args()
    spec = dict(PRESETS[a.preset])
    for attr in ("h", "tf", "tw", "cells", "B"):
        v = getattr(a, attr)
        if v is not None:
            spec["n_cells" if attr == "cells" else attr] = v
    path = write_section_html(spec, a.out, title=a.title)
    params, anchor = _resolve(spec)
    print("已生成: %s" % path.resolve())
    print("初始: %d 室, h=%.2f B=%.2f tf=%.3f tw=%.3f tw_mid=%.3f" % (
        params["n_cells"], params["h"], params["B"], params["tf"],
        params["tw"], params["tw_mid"]))
    print("Python 核心锚点: A=%.6f IY=%.6f IZ=%.6f J(It)=%.6f" % (
        anchor["A"], anchor["IY"], anchor["IZ"], anchor["J"]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
