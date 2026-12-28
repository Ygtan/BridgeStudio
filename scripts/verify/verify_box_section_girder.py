#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R2 真实桥梁箱梁截面（悬挑+斜腹板+不等厚+倒角加腋+钢筋派生）独立守卫。

锁住：
- 默认（无悬挑/等厚/竖直/无加腋倒角）与 P1 ``box_section_properties`` 多组
  截面逐位一致（A/IY/IZ/J/G/WT/WY/AW），默认零污染；
- section-c.dxf 真值复现：A/IY/IZ 与 ``dxf_section`` 精确值相对差 < 1e-9，
  形心偏移 EY 一致（用户当场指出的梁轴问题）；
- 多边形 A/IY/IZ/形心与**独立三角扇算法**（不同公式路径）逐值对拍；
- 等厚斜腹板：外倾/内倾 A/IY/IZ/Bredt 与独立闭式对拍，形心随倾角单调；
- 单室 Bredt 闭式 4A_m²/∮ds/t 对拍；多室共享壁剪流留痕；
- 钢筋派生 ``derive_rebar_fields`` / ``to_rebar_spec``：
  - 几何字段 bf=顶全宽(含悬挑)、bf_neg=底宽、hf/hf_neg 顶底不等厚、
    b=Σ腹板水平投影厚、hollow、outer_bf 留痕、ey_mm 留痕；
  - 负弯矩面默认启用、bf_neg≠bf（不沿用顶板）；梁格 n_lines 均分；
  - 派生 ``RebarSpec3D`` 贯通 ``result_3d._capacity_sections`` →
    ``flexural_capacity`` 正/负弯矩面 + ``shear_capacity``，不脱节；
  - 拒绝编配筋（As<=0）、n_lines 非整数、厚度/面积负例；
- 交互图 ``girder_section_diagram``：单文件自包含（无 CDN/fetch/script src）、
  Node 真跑页面内 JS 引擎与 Python 核心多组截面交叉执行（A/IY/IZ/J/形心）、
  内嵌脚本语法完整、CLI 预设；Node 缺失时 SKIP 不 FAIL；
- 契约：纯标准库+pydantic、不写 .dat、App 副本同步。

用法::

    C:/Users/user/anaconda3/python.exe verify_box_section_girder.py
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
import json
import math
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

sys.path.insert(0, str(ROOT))
from box_section_3d import box_section_properties as p1_props  # noqa: E402
from box_section_girder import (  # noqa: E402
    GirderBoxSection3D, derive_rebar_fields, girder_box_section_properties as gp,
)
from girder_section_diagram import PRESETS, render_section_html  # noqa: E402

RESULTS: list[tuple[bool, str, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    RESULTS.append((bool(ok), name, detail))
    print("  {} {:<58s} {}".format("PASS" if ok else "FAIL", name, detail))


def close(a: float, b: float, rtol: float = 1e-9, atol: float = 1e-12) -> bool:
    return abs(a - b) <= atol + rtol * max(abs(a), abs(b))


def tri_moments(poly: list[tuple[float, float]]) -> tuple[float, float, float, float, float]:
    """独立三角扇算法：A, ∫x dA, ∫y dA, ∫x²dA, ∫y²dA（与格林公式不同路径）。"""
    A = mx = my = iyy = ixx = 0.0
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        c = x1 * y2 - x2 * y1
        A += c / 2.0
        mx += (x1 + x2) * c / 6.0
        my += (y1 + y2) * c / 6.0
        iyy += (y1 * y1 + y1 * y2 + y2 * y2) * c / 12.0   # ∫y²dA（水平轴）
        ixx += (x1 * x1 + x1 * x2 + x2 * x2) * c / 12.0   # ∫x²dA（竖直轴）
    return A, mx, my, iyy, ixx


def indep_from_polygons(sec: dict) -> dict[str, float]:
    A = mx = my = iyy = ixx = 0.0
    for poly, sgn in [(sec["OUTER"], 1.0)] + [(h, -1.0) for h in sec["HOLES"]]:
        a, px, py, iy, ix = tri_moments(list(poly))
        A += sgn * a
        mx += sgn * px
        my += sgn * py
        iyy += sgn * iy
        ixx += sgn * ix
    cx, cy = mx / A, my / A
    return {
        "A": A, "CX": cx, "CY": cy,
        "IY": iyy - A * cy * cy, "IZ": ixx - A * cx * cx,
    }


#: 函数接口用（cell_widths 推断室数，无 n_cells / B_bot）
SEC_C = dict(
    h=2.5, tf_top=0.30, tf_bot=0.25, tw=0.30,
    cell_widths=(3.25, 3.3, 3.25), B_top=16.0, tw_mid=0.30, web_skew=0.0,
    haunch_w=0.4, haunch_h=0.2, chamfer_w=0.4, chamfer_h=0.2,
)
#: 类接口用（字段与 Pydantic 模型一致）
SEC_C_OBJ = dict(
    h=2.5, tf_top=0.30, tf_bot=0.25, tw=0.30, n_cells=3,
    B_bot=11.0, B_top=16.0, tw_mid=0.30, web_skew=0.0,
    haunch_w=0.4, haunch_h=0.2, chamfer_w=0.4, chamfer_h=0.2,
)


def run() -> int:
    print("=" * 72)
    print("R2 真实桥梁箱梁截面 + 钢筋派生 守卫")
    print("=" * 72)

    # ---- [1] 默认零污染：与 P1 逐位一致 ----
    print("\n[1] 默认零污染（与 P1 逐位一致）")
    cases = [
        dict(h=3.25, tf=.25, tw=.30, cell_widths=(5.725, 5.725), tw_mid=.25),
        dict(h=2.5, tf=.28, tw=.45, cell_widths=(3.25, 3.3, 3.25), tw_mid=.45),
        dict(h=4.0, tf=.32, tw=.40, cell_widths=(4.0, 4.5, 5.0), tw_mid=.35),
    ]
    for i, kw in enumerate(cases):
        p = p1_props(**kw)
        q = gp(h=kw["h"], tf_top=kw["tf"], tf_bot=kw["tf"], tw=kw["tw"],
               cell_widths=kw["cell_widths"], tw_mid=kw["tw_mid"])
        worst = max(abs(p[k] - q[k]) / max(abs(p[k]), 1e-30)
                    for k in ("A", "IY", "IZ", "J", "G", "WT", "WY", "AW"))
        check("case%d 默认 8 量与 P1 逐位一致" % i, worst < 1e-12,
              "worst_rel=%.2e" % worst)

    # ---- [2] section-c 真值复现 ----
    print("\n[2] section-c.dxf 真值复现（A/IY/IZ/形心）")
    dxf_path = ROOT / "section-c.dxf"
    if dxf_path.exists():
        from dxf_section import dxf_section_properties
        truth = dxf_section_properties(str(dxf_path), unit="m")
        r2 = gp(**SEC_C)
        for k in ("A", "IY", "IZ"):
            rel = abs(r2[k] - truth[k]) / truth[k]
            check("section-c %s 与 DXF 精确值一致" % k, rel < 1e-9,
                  "R2=%.8f DXF=%.8f rel=%.2e" % (r2[k], truth[k], rel))
        check("section-c 形心偏移 EY 一致", close(r2["EY"], truth["EY"], atol=1e-6),
              "R2 EY=%.6f DXF EY=%.6f" % (r2["EY"], truth["EY"]))
        check("section-c 形心距底一致",
              close(r2["CY_FROM_BOTTOM"], truth["CY_FROM_BOTTOM"], atol=1e-6),
              "CY从底=%.6f" % r2["CY_FROM_BOTTOM"])
        # 默认预设（section-c）也须逐位复现真值，不能按 B_bot 等分净宽
        from girder_section_diagram import DEFAULT_SECTION
        default_obj = GirderBoxSection3D(**DEFAULT_SECTION)
        check("默认预设 cell_widths=DXF 真实不等宽",
              tuple(default_obj.cell_widths) == (3.25, 3.3, 3.25),
              str(tuple(default_obj.cell_widths)))
        for k in ("A", "IY", "IZ"):
            dp = default_obj.properties()
            check("默认预设 %s 逐位复现真值" % k,
                  abs(dp[k] - truth[k]) / truth[k] < 1e-9,
                  "default=%.8f DXF=%.8f" % (dp[k], truth[k]))
    else:
        check("section-c.dxf 存在", False, "缺输入文件")

    # ---- [3] 三角扇独立对拍（多组含悬挑/斜腹板/加腋倒角）----
    print("\n[3] 多边形 A/IY/IZ/形心 与独立三角扇对拍")
    indep_cases = [
        SEC_C,
        dict(cell_widths=(3.7, 3.7), h=2.5, tf_top=.30, tf_bot=.25, tw=.30,
             B_top=12.0, tw_mid=.30, haunch_w=0, haunch_h=0,
             chamfer_w=0, chamfer_h=0),
        dict(h=3.0, tf_top=.28, tf_bot=.22, tw=.32, cell_widths=(6.0,),
             B_top=9.5, web_skew=15.0, chamfer_w=.3, chamfer_h=.15),
        dict(h=3.4, tf_top=.30, tf_bot=.26, tw=.35, cell_widths=(3.0, 3.5, 3.0),
             B_top=13.0, web_skew=-12.0, haunch_w=.5, haunch_h=.25),
    ]
    for i, kw in enumerate(indep_cases):
        s = gp(**kw)
        ind = indep_from_polygons(s)
        # CX 在对称截面理论为 0，用 atol 避免相对差在零点爆炸
        worst = max(abs(ind[k] - s[k]) / max(abs(s[k]), 1e-10)
                    for k in ("A", "IY", "IZ"))
        cx_ok = close(ind["CX"], s["CX"], atol=1e-9)
        check("case%d 三角扇 4 量对拍" % i, worst < 1e-10 and cx_ok,
              "worst_rel=%.2e CX_abs=%.1e" % (worst, abs(ind["CX"] - s["CX"])))

    # ---- [4] 斜腹板单调性 + Bredt 闭式 ----
    print("\n[4] 等厚斜腹板单调性与单室 Bredt 闭式")
    eys = []
    for skew in (-15.0, -8.0, 0.0, 8.0, 15.0):
        s = gp(h=3.0, tf_top=.25, tf_bot=.25, tw=.30, cell_widths=(6.0,),
               B_top=9.5, web_skew=skew)
        eys.append(s["EY"])
        ind = indep_from_polygons(s)
        check("skew=%+.0f° 三角扇对拍" % skew,
              all(close(ind[k], s[k], rtol=1e-9) for k in ("A", "IY", "IZ")),
              "EY=%.5f" % s["EY"])
        # 单室 Bredt 闭式
        tan = math.tan(math.radians(skew))
        h_mid = (3.0 - .25 / 2.0) - (.25 / 2.0)
        ztm, zbm = 3.0 - .25 / 2.0, .25 / 2.0
        # 中线宽：B_bot = cell_width + 2tw = 6.0+0.6 = 6.6；外倾使顶/底中线各偏 zt·tan / zb·tan
        B_bot_1c = 6.0 + 2.0 * .30
        xb0, xb1 = -B_bot_1c / 2 + .30 / 2, B_bot_1c / 2 - .30 / 2
        lt = (xb1 + ztm * tan) - (xb0 - ztm * tan)
        lb = (xb1 + zbm * tan) - (xb0 - zbm * tan)
        am = (lt + lb) / 2.0 * h_mid
        web_int = h_mid * (1.0 + tan * tan) / .30
        bflex = lt / .25 + lb / .25 + 2.0 * web_int
        j_ind = 4.0 * am * am / bflex
        check("skew=%+.0f° 单室 Bredt 闭式" % skew, close(s["J"], j_ind, rtol=1e-9),
              "J=%.6f ind=%.6f" % (s["J"], j_ind))
    # 外倾（tan>0）使腹板顶部外移、底部内收，更多面积集中在下部 → 形心相对
    # 几何中心下移（EY 递减）。此处锁的是单调性与方向，数值由几何决定。
    check("斜腹板外倾使形心单调下移（EY 递减）",
          all(eys[i] > eys[i + 1] for i in range(len(eys) - 1)),
          "EY=" + ",".join("%.4f" % v for v in eys))

    # ---- [5] 钢筋派生几何字段 ----
    print("\n[5] 钢筋派生几何字段（几何能推的全派生）")
    obj = GirderBoxSection3D(**SEC_C_OBJ)
    f = derive_rebar_fields(obj.properties())
    check("bf=顶全宽含悬挑 16000mm", close(f["bf"], 16000.0),
          "bf=%.1f" % f["bf"])
    check("bf_neg=底宽 11000mm（不沿用顶板）", close(f["bf_neg"], 11000.0),
          "bf_neg=%.1f" % f["bf_neg"])
    check("hf=顶板厚 300mm", close(f["hf"], 300.0))
    check("hf_neg=底板厚 250mm（不沿用顶板）", close(f["hf_neg"], 250.0))
    b_expect = (2 * 0.30 + 2 * 0.30) * 1000.0   # 4 道腹板水平投影
    check("b=Σ腹板水平投影 1200mm", close(f["b"], b_expect),
          "b=%.1f expect=%.1f" % (f["b"], b_expect))
    check("h=外高 2500mm", close(f["h"], 2500.0))
    check("hollow=True", f["hollow"] is True)
    check("outer_bf 留痕=顶全宽", close(f["outer_bf"], 16000.0))
    check("EY 留痕=209.226mm", close(f["ey_mm"], 209.226, atol=1e-2),
          "ey_mm=%.3f" % f["ey_mm"])
    check("CY 从底留痕=1459.226mm",
          close(f["cy_from_bottom_mm"], 1459.226, atol=1e-2))

    # ---- [6] to_rebar_spec 契约与验算链贯通 ----
    print("\n[6] to_rebar_spec 契约与验算链贯通")
    rb = obj.to_rebar_spec(As=30000, Asv=1200, sv=150, as_=60, asp=50, As_neg=20000)
    check("negative_given 默认 True", rb.negative_given is True)
    check("派生 bf/bf_neg 进契约", close(rb.bf, 16000.0) and close(rb.bf_neg, 11000.0))
    check("配筋量按字面值（不编造）", close(rb.As, 30000.0) and close(rb.As_neg, 20000.0))
    rb3 = obj.to_rebar_spec(As=30000, n_lines=3)
    check("梁格 n_lines=3：bf/bf_neg/b/As 均分",
          close(rb3.bf, 16000 / 3) and close(rb3.bf_neg, 11000 / 3)
          and close(rb3.b, 400.0) and close(rb3.As, 10000.0),
          "bf=%.1f b=%.1f As=%.1f" % (rb3.bf, rb3.b, rb3.As))
    for kw, label in [(dict(As=0), "As<=0 拒绝编配筋"),
                      (dict(As=1, n_lines=2.5), "n_lines 非整数拒绝"),
                      (dict(As=1, Asv=-1), "Asv 负拒绝")]:
        try:
            obj.to_rebar_spec(**kw)
            check(label, False, "未拒绝")
        except ValueError:
            check(label, True)

    # 全链：RebarSpec3D -> _capacity_sections -> flexural/shear
    from model_spec_3d import (ModelSpec3D, Node3D, Material3D, RealConst3D,
                               ElemTypeDef3D, Element3D)
    from result_3d import _capacity_sections
    from section_strength import flexural_capacity, shear_capacity
    model = ModelSpec3D(
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=1, y=0, z=0)],
        materials=[Material3D(id=1, E=3.45e10, dens=2500, grade="C50")],
        reals=[RealConst3D(id=1, **obj.to_real_const_kwargs(), rebar=rb)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
    )
    out = _capacity_sections(model)
    check("派生配筋贯通 _capacity_sections", len(out) == 1,
          "sections=%d" % len(out))
    if out:
        _, cs, _ = out[0]
        check("验算层正弯矩面 bf=顶全宽", close(cs.bf, 16000.0))
        pos = flexural_capacity(cs, 1e6)
        neg = flexural_capacity(cs, -1e6)
        check("正弯矩承载力 > 0 且顶板受压",
              pos["Mu"] > 0 and "顶板受压" in pos["face"],
              "Mu=%.0f %s" % (pos["Mu"], pos["face"]))
        check("负弯矩承载力 > 0 且底板受压（bf_neg 生效）",
              neg["Mu"] > 0 and "底板受压" in neg["face"],
              "Mu=%.0f %s" % (neg["Mu"], neg["face"]))
        check("负弯矩面独立登记（非对称近似）", "对称近似" not in neg["face"],
              neg["face"])
        check("抗剪 Vu > 0（b=腹板投影和）", shear_capacity(cs)["Vu"] > 0)

    # ---- [7] 负例 ----
    print("\n[7] 几何负例")
    bad = [
        (dict(h=0.2, tf_top=.15, tf_bot=.15, tw=.3, cell_widths=(6.0,)), "腹板净高非正"),
        (dict(h=2.5, tf_top=.3, tf_bot=.25, tw=.3, cell_widths=(-1.0,)), "净宽非正"),
        (dict(h=2.5, tf_top=.3, tf_bot=.25, tw=0.0, cell_widths=(6.0,)), "腹板厚非正"),
        (dict(SEC_C, web_skew=85.0), "倾角超限"),
        (dict(SEC_C, B_top=10.0), "顶宽不足覆盖悬挑"),
        (dict(SEC_C, haunch_w=0.4, haunch_h=0.0), "加腋宽高不同给"),
    ]
    for kw, label in bad:
        try:
            gp(**kw)
            check("拒绝：" + label, False, "未拒绝")
        except ValueError:
            check("拒绝：" + label, True)

    # ---- [8] 交互图：自包含 + Node 交叉执行 + 语法 ----
    print("\n[8] 交互图自包含 + Node↔Python 交叉执行")
    html = render_section_html(dict(SEC_C_OBJ))
    check("HTML 无 <script src>", "<script src" not in html.lower())
    check("HTML 无 CDN/http 外链",
          "http://" not in html and "https://" not in html)
    check("HTML 无 fetch", "fetch(" not in html)
    check("HTML 含 JS 引擎标记",
          "SECTION_ENGINE_BEGIN" in html and "SECTION_ENGINE_END" in html)

    node = shutil.which("node")
    if node:
        td = Path(tempfile.gettempdir()) / "verify_r2_section"
        td.mkdir(exist_ok=True)
        (td / "page.html").write_text(html, encoding="utf-8")
        (td / "engine.js").write_text(r"""const fs = require('fs');
const h = fs.readFileSync(process.argv[2], 'utf8');
const m = h.match(/SECTION_ENGINE_BEGIN \*\/([\s\S]*?)\/\* SECTION_ENGINE_END/);
if (!m) { console.error('engine not found'); process.exit(2); }
eval(m[1]);
const cs = JSON.parse(fs.readFileSync(process.argv[3], 'utf8'));
console.log(JSON.stringify(cs.map(function(p){ return girderSectionProperties(p); })));
""", encoding="utf-8")
        xcases = []
        refs = []
        for spec in [dict(SEC_C_OBJ), PRESETS["skew"], PRESETS["twin"],
                     dict(h=3.2, tf_top=.32, tf_bot=.24, tw=.34, n_cells=2,
                          B_bot=9.0, B_top=13.5, tw_mid=.30, web_skew=10.0,
                          chamfer_w=.3, chamfer_h=.15)]:
            webs = 2 * spec["tw"] + (spec["n_cells"] - 1) * spec.get("tw_mid", spec["tw"])
            clear = (spec["B_bot"] - webs) / spec["n_cells"]
            xcases.append(dict(
                h=spec["h"], tfTop=spec["tf_top"], tfBot=spec["tf_bot"],
                tw=spec["tw"], cellWidths=[clear] * spec["n_cells"],
                Btop=spec["B_top"], twMid=spec.get("tw_mid", spec["tw"]),
                webSkew=spec.get("web_skew", 0.0),
                haunchW=spec.get("haunch_w", 0.0), haunchH=spec.get("haunch_h", 0.0),
                chamferW=spec.get("chamfer_w", 0.0), chamferH=spec.get("chamfer_h", 0.0),
                E=3.45e10, nu=0.2, rho=2500.0))
            refs.append(gp(
                h=spec["h"], tf_top=spec["tf_top"], tf_bot=spec["tf_bot"], tw=spec["tw"],
                cell_widths=(clear,) * spec["n_cells"], B_top=spec["B_top"],
                tw_mid=spec.get("tw_mid", spec["tw"]), web_skew=spec.get("web_skew", 0.0),
                haunch_w=spec.get("haunch_w", 0.0), haunch_h=spec.get("haunch_h", 0.0),
                chamfer_w=spec.get("chamfer_w", 0.0), chamfer_h=spec.get("chamfer_h", 0.0)))
        (td / "cases.json").write_text(json.dumps(xcases), encoding="utf-8")
        proc = subprocess.run([node, str(td / "engine.js"), str(td / "page.html"),
                               str(td / "cases.json")],
                              capture_output=True, text=True)
        check("Node 抽出并执行页面 JS 引擎", proc.returncode == 0, proc.stderr[:120])
        if proc.returncode == 0:
            js_out = json.loads(proc.stdout)
            keys = ("A", "IY", "IZ", "J", "WT", "WY", "AW", "CY", "EY")
            worst = 0.0
            for js, py in zip(js_out, refs):
                for k in keys:
                    worst = max(worst, abs(js[k] - py[k]) / max(abs(py[k]), 1e-30))
            check("JS↔Python 4 组×9 量交叉一致", worst < 1e-9,
                  "worst_rel=%.2e" % worst)
        # 内嵌脚本语法
        syntax = r"""const fs=require('fs');
const h=fs.readFileSync(process.argv[2],'utf8');
const ss=[...h.matchAll(/<script>([\s\S]*?)<\/script>/g)].map(m=>m[1]);
ss.forEach(function(s,i){ try { new Function(s); } catch(e){ console.error('block '+i+': '+e.message); process.exit(1); } });
console.log('OK '+ss.length);
"""
        (td / "syntax.js").write_text(syntax, encoding="utf-8")
        proc2 = subprocess.run([node, str(td / "syntax.js"), str(td / "page.html")],
                               capture_output=True, text=True)
        check("内嵌脚本语法完整", proc2.returncode == 0, proc2.stdout.strip())
    else:
        print("  SKIP Node 交叉执行（未找到 node）")

    # ---- [9] 契约：不写 dat / App 副本 ----
    print("\n[9] 契约与 App 副本")
    src = (ROOT / "box_section_girder.py").read_text(encoding="utf-8")
    check("核心模块不写 .dat", "to_dat" not in src and "open(" not in src)
    app_dir = ROOT.parent / "BridgeStudio-App" / "app"
    if app_dir.is_dir():
        for name in ("box_section_girder.py", "girder_section_diagram.py"):
            dst = app_dir / name
            check("App 副本存在: " + name, dst.exists())
            if dst.exists():
                check("App 副本同步: " + name,
                      dst.read_bytes() == (ROOT / name).read_bytes())
    else:
        print("  SKIP  App 副本同步（独立包目录不存在）")

    # ---- 汇总 ----
    passed = sum(1 for ok, _, _ in RESULTS if ok)
    total = len(RESULTS)
    print("\n" + "=" * 72)
    print("汇总: %d/%d %s" % (passed, total, "PASS" if passed == total else "FAIL"))
    print("=" * 72)
    if passed != total:
        for ok, name, detail in RESULTS:
            if not ok:
                print("  FAIL:", name, detail)
    return 0 if passed == total else 1


if __name__ == "__main__":
    raise SystemExit(run())
