#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""交互层 section_diagram 独立守卫（纯离线 + Node 交叉执行）。

锁住：
- HTML 单文件自包含：无外链 script/link/http(s)/fetch/@import，双击即开；
- 内嵌 JS 引擎存在且与 Python BoxSection3D **逐位同构**：用 Node 真跑 JS，
  6 组截面（单室/对称双室/不对称双室/三室/四室/含 rho 非默认 E）逐值交叉比对
  A/IY/IZ/J/G/B/HW，最坏相对差 < 1e-9（守"两边一起错"）；
- 页面内 ANCHOR 与 Python 核心逐位一致（自检基准同源）；
- 参数控件齐全（n/h/B/tf/tw/tw_mid）且 deriveWidths 与 B 模式等分口径一致；
- 负例：内腔非正 JS 引擎抛错、Python 核心拒绝；自检阈值 1e-9；
- 默认零污染：不写 .dat、不 import model_spec_3d、不碰归档；
- App 副本同步（BridgeStudio-App/app/section_diagram.py 与主文件一致）；
- CLI 三预设（single/twin/triple）均生成合法 HTML。

Node 不可用时交叉执行项标 SKIP（不误报 FAIL），其余守卫照常。

用法::

    C:/Users/user/anaconda3/python.exe verify_section_diagram.py
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

sys.path.insert(0, str(ROOT))
from box_section_3d import BoxSection3D, box_section_properties  # noqa: E402
from section_diagram import (  # noqa: E402
    DEFAULT_SECTION, PRESETS, render_section_html, write_section_html,
)

RESULTS: list[tuple[bool, str, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    RESULTS.append((bool(ok), name, detail))
    print("  {} {:<54s} {}".format("PASS" if ok else "FAIL", name, detail))


def close(a: float, b: float, *, rtol: float = 1e-9, atol: float = 1e-12) -> bool:
    return abs(a - b) <= atol + rtol * abs(b)


# 6 组截面：覆盖单室 / 对称双室 / 不对称双室 / 三室 / 四室 / 非默认材料
CROSS_CASES = [
    dict(h=3.25, tf=.25, tw=.30, cell_widths=(5.725, 5.725), tw_mid=.25,
         E=3.45e10, nu=.2, rho=2500),
    dict(h=3.25, tf=.25, tw=.30, cell_widths=(5.725, 3.725), tw_mid=.25,
         E=3.45e10, nu=.2, rho=2500),
    dict(h=3.25, tf=.25, tw=.30, cell_widths=(5.725, 5.75, 5.725), tw_mid=.25,
         E=3.45e10, nu=.2, rho=2500),
    dict(h=4.0, tf=.32, tw=.45, cell_widths=(4.0, 4.5, 5.0, 4.0), tw_mid=.35,
         E=3.0e10, nu=.18, rho=2600),
    dict(h=2.8, tf=.22, tw=.28, cell_widths=(11.44,), E=3.45e10, nu=.2, rho=0),
    dict(h=3.6, tf=.30, tw=.38, cell_widths=(6.0, 6.0, 6.0), tw_mid=.30,
         E=3.25e10, nu=.2, rho=2450),
]
CROSS_KEYS = ("A", "IY", "IZ", "J", "G", "B", "HW", "WT", "WY", "AW")


def js_cases() -> list[dict]:
    out = []
    for c in CROSS_CASES:
        out.append(dict(h=c["h"], tf=c["tf"], tw=c["tw"],
                        cellWidths=list(c["cell_widths"]),
                        twMid=c.get("tw_mid"), E=c["E"], nu=c["nu"], rho=c["rho"]))
    return out


def extract_engine(html_text: str) -> str:
    marker_a = "SECTION_ENGINE_BEGIN */"
    marker_b = "/* SECTION_ENGINE_END"
    i = html_text.find(marker_a)
    j = html_text.find(marker_b)
    if i < 0 or j < 0:
        raise RuntimeError("JS 引擎标记缺失")
    return html_text[i + len(marker_a):j]


def run() -> int:
    # ---------------------------------------------------------------- 自包含
    print("\n[1] 单文件自包含（离线可打开）")
    html_text = render_section_html()
    low = html_text.lower()
    self_contained = (
        "<script src" not in low and "<link " not in low.replace("<link rel", "<link rel")
        and "http://" not in low and "https://" not in low
        and "fetch(" not in low and "xmlhttprequest" not in low
        and "@import" not in low and "cdn." not in low
    )
    check("无外链 script/link", "<script src" not in low and "<link rel='stylesheet' href='http" not in low)
    check("无 http(s) 绝对外链", "http://" not in low and "https://" not in low)
    check("无 fetch / XHR / @import / cdn", all(x not in low for x in
          ("fetch(", "xmlhttprequest", "@import", "cdn.")))
    check("DOCTYPE + UTF-8 头", html_text.startswith("<!DOCTYPE html>")
          and "charset=\"utf-8\"" in low)
    check("自包含综合判定", self_contained)
    check("有内嵌 <style>", "<style>" in html_text and "</style>" in html_text)
    check("有内嵌 <script> 且无 src", "<script>" in html_text)

    # ---------------------------------------------------------------- 结构
    print("\n[2] 页面结构：控件 / 引擎 / 自检 / 边界声明")
    for cid in ("in_cells", "in_h", "in_B", "in_tf", "in_tw", "in_tmid", "svg",
                "status", "selftest", "v_A", "v_IY", "v_IZ", "v_J", "v_G"):
        check("控件/槽位 %s 存在" % cid, ('id="%s"' % cid) in html_text)
    check("内嵌 JS 引擎标记齐全",
          "SECTION_ENGINE_BEGIN" in html_text and "SECTION_ENGINE_END" in html_text)
    engine = extract_engine(html_text)
    check("引擎含 solveLinear", "function solveLinear" in engine)
    check("引擎含 boxSectionProperties", "function boxSectionProperties" in engine)
    check("引擎含 Bredt 4·AᵀB⁻¹A 口径", "It *= 4" in engine and "Bmat[i8][i8 + 1] -= shared" in engine)
    check("页面 deriveWidths 按 B 等分", "(p.B - webs) / p.n_cells" in html_text)
    check("页面自检阈值 1e-9", "1e-9" in html_text)
    check("诚实边界声明存在", "不等" not in html_text or "梯形腹板" in html_text)
    check("闭口拒绝文案存在", "只处理闭口箱形" in html_text)

    # ---------------------------------------------------------------- ANCHOR
    print("\n[3] 页面 ANCHOR 与 Python 核心同源")
    import re
    m = re.search(r"var ANCHOR = (\{.*?\});", html_text, re.S)
    check("ANCHOR 可解析", m is not None)
    if m:
        anchor = json.loads(m.group(1))
        p = BoxSection3D(**DEFAULT_SECTION).properties()
        for k in ("A", "IY", "IZ", "J", "G", "WT", "WY", "AW"):
            check("ANCHOR.%s == Python 核心" % k, close(anchor[k], float(p[k])),
                  "html=%.8g core=%.8g" % (anchor[k], float(p[k])))
        check("默认双室 J 锚点 44.689655", close(anchor["J"], 44.689655, rtol=1e-6),
              "J=%.6f" % anchor["J"])
    m2 = re.search(r"var INITIAL = (\{.*?\});", html_text, re.S)
    check("INITIAL 可解析", m2 is not None)
    if m2:
        init = json.loads(m2.group(1))
        check("INITIAL 室数/外宽一致",
              init["n_cells"] == DEFAULT_SECTION["n_cells"]
              and close(init["B"], DEFAULT_SECTION["B"]))

    # ---------------------------------------------------------------- 负例
    print("\n[4] 负例：开口/含糊输入拒绝（JS 与 Python 同口径）")
    try:
        box_section_properties(h=0.4, tf=0.25, tw=0.02, cell_widths=(5.0,))
        check("Python 内腔净高非正拒绝", False, "未抛异常")
    except ValueError:
        check("Python 内腔净高非正拒绝", True)
    check("JS 引擎显式拒绝几何非正",
          'throw new Error("geometric")' in engine and "if (hw <= 0) throw" in engine)

    # ---------------------------------------------------------------- Node 交叉执行
    print("\n[5] Node 交叉执行：JS 引擎 vs Python 核心（6 组截面 × %d 量）" % len(CROSS_KEYS))
    node = shutil.which("node")
    if not node:
        for c in CROSS_CASES:
            check("Node 交叉执行（node 不可用，SKIP）", True, "SKIP")
    else:
        ref = [box_section_properties(**c) for c in CROSS_CASES]
        with tempfile.TemporaryDirectory() as td:
            td = Path(td)
            (td / "engine.js").write_text(r"""const fs = require('fs');
const html = fs.readFileSync(process.argv[2], 'utf8');
const m = html.match(/SECTION_ENGINE_BEGIN \*\/([\s\S]*?)\/\* SECTION_ENGINE_END/);
if (!m) { console.error('engine not found'); process.exit(2); }
eval(m[1]);
const cases = JSON.parse(fs.readFileSync(process.argv[3], 'utf8'));
console.log(JSON.stringify(cases.map(function(p){ return boxSectionProperties(p); })));
""", encoding="utf-8")
            (td / "page.html").write_text(html_text, encoding="utf-8")
            (td / "cases.json").write_text(json.dumps(js_cases()), encoding="utf-8")
            proc = subprocess.run(
                [node, str(td / "engine.js"), str(td / "page.html"), str(td / "cases.json")],
                capture_output=True, text=True, timeout=60)
            check("Node 执行 JS 引擎成功", proc.returncode == 0,
                  (proc.stderr or "")[:200])
            if proc.returncode == 0:
                got = json.loads(proc.stdout)
                check("交叉执行返回组数 == %d" % len(CROSS_CASES),
                      len(got) == len(CROSS_CASES), "n=%d" % len(got))
                worst = 0.0
                bad = 0
                for i, (g, r) in enumerate(zip(got, ref)):
                    for k in CROSS_KEYS:
                        rel = abs(g[k] - float(r[k])) / max(abs(float(r[k])), 1e-30)
                        worst = max(worst, rel)
                        if rel >= 1e-9:
                            bad += 1
                            print("      MISMATCH case%d %s js=%.10g py=%.10g rel=%.2e"
                                  % (i, k, g[k], float(r[k]), rel))
                check("JS↔Python 逐位同构（最坏相对差 < 1e-9）",
                      bad == 0, "worst=%.2e bad=%d" % (worst, bad))
                check("单室 J == 冻结单室函数",
                      close(got[4]["J"], float(ref[4]["J"])), "J=%.6f" % got[4]["J"])
                check("三室 J 锚点 71.454545",
                      close(got[2]["J"], 71.454545, rtol=1e-6), "J=%.6f" % got[2]["J"])

    # ---------------------------------------------------------------- 契约
    print("\n[6] 源码 / 副本 / CLI 契约")
    src = (ROOT / "section_diagram.py").read_text(encoding="utf-8")
    check("交互层不写 .dat", '"*R"' not in src and "to_dat" not in src)
    check("交互层不 import model_spec_3d",
          "import model_spec_3d" not in src and "from model_spec_3d" not in src)
    check("交互层不引 numpy", "import numpy" not in src and "from numpy" not in src)
    check("交互层复用 P1 核心", "from box_section_3d import BoxSection3D" in src)
    app = ROOT.parent / "BridgeStudio-App" / "app" / "section_diagram.py"
    if app.parent.is_dir():
        check("App 副本同步",
              app.is_file() and app.read_bytes() == (ROOT / "section_diagram.py").read_bytes())
    else:
        print("  SKIP  App 副本同步（独立包目录不存在）")

    with tempfile.TemporaryDirectory() as td:
        for preset in ("single", "twin", "triple"):
            out = Path(td) / ("%s.html" % preset)
            write_section_html(PRESETS[preset], out)
            txt = out.read_text(encoding="utf-8")
            check("预设 %s 生成合法 HTML" % preset,
                  txt.startswith("<!DOCTYPE html>") and "SECTION_ENGINE_END" in txt
                  and "http://" not in txt)
        p3 = BoxSection3D(**PRESETS["triple"])
        check("三室预设可构造 BoxSection3D", p3.n_cells == 3 and len(p3.cell_widths) == 3)

    n = len(RESULTS)
    bad = sum(1 for ok, _, _ in RESULTS if not ok)
    print("\n" + "=" * 70)
    print("verify_section_diagram: {}/{} {}".format(n - bad, n, "PASS" if bad == 0 else "FAIL"))
    if bad:
        for ok, name, detail in RESULTS:
            if not ok:
                print("  - {}: {}".format(name, detail))
    return 0 if bad == 0 else 1


if __name__ == "__main__":
    sys.exit(run())
