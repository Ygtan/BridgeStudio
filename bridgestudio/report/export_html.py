"""
export_html.py —— 把当前模型 + 求解结果导出成一份**自包含 HTML 报告**
========================================================================
Streamlit 界面需要跑服务才能看；这份 HTML 是静态文件，**双击即可用浏览器打开**，
也方便直接发给同事或存档。所有图形（matplotlib PNG / FEM-Eigen SVG）都以内嵌
base64 或内联 SVG 的形式写进文件，不依赖任何外部资源、不需要联网。

用法：
    python export_html.py                          # 用内置示例模型
    python export_html.py --text "跨度30米简支钢梁，矩形截面高1.2米宽0.6米，20kN/m"
    python export_html.py --no-fem                 # 只做本地草算，不调 FEM-Eigen
    python export_html.py -o my_report.html
"""

from __future__ import annotations

import base64
import html
import io
from datetime import datetime
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")

from viz import draw_deformed, draw_moment, draw_model, draw_section_fig

DEMO_TEXT = "一座跨度30米的简支钢梁，矩形截面高1.2米宽0.6米，承受20kN/m均布荷载"

SVG_LABELS = {
    "model": "模型图",
    "disp": "位移图",
    "moment": "弯矩图",
    "shear": "剪力图",
    "axial": "轴力图",
    "stress_top": "上缘应力",
    "stress_bottom": "下缘应力",
}


def _svg_key(p: Path) -> str:
    stem = p.stem
    for k in SVG_LABELS:
        if stem.endswith("_" + k):
            return k
    return stem.split("_")[-1]


def _fig_b64(fig) -> str:
    buf = io.BytesIO()
    fig.savefig(buf, format="png", dpi=110, bbox_inches="tight")
    buf.seek(0)
    return base64.b64encode(buf.read()).decode("ascii")


def _inline_svg(p: Path) -> str:
    """内联 SVG：去掉 XML 声明后直接嵌进 HTML，可被浏览器缩放且不失真。"""
    txt = p.read_text(encoding="utf-8", errors="replace")
    txt = txt.replace('<?xml version="1.0" encoding="UTF-8"?>', "").strip()
    i = txt.find("<svg")
    return txt[i:] if i >= 0 else ""


CSS = """
:root{--bd:#d0d7de;--mut:#57606a;--bg:#f6f8fa}
body{font-family:-apple-system,"Segoe UI","Microsoft YaHei",sans-serif;
     margin:0;padding:32px;color:#1f2328;background:#fff;line-height:1.6}
h1{font-size:22px;margin:0 0 4px;font-weight:600}
h2{font-size:16px;margin:28px 0 12px;font-weight:600;
   border-bottom:1px solid var(--bd);padding-bottom:6px}
.sub{color:var(--mut);font-size:13px;margin-bottom:20px}
table{border-collapse:collapse;font-size:13px;width:100%;max-width:760px}
th,td{border:1px solid var(--bd);padding:6px 10px;text-align:left}
th{background:var(--bg);font-weight:600;width:150px}
.cards{display:flex;gap:12px;flex-wrap:wrap;margin:12px 0}
.card{border:1px solid var(--bd);border-radius:8px;padding:12px 16px;min-width:150px}
.card .k{font-size:12px;color:var(--mut)}
.card .v{font-size:19px;font-weight:600;margin-top:2px}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(320px,1fr));gap:16px}
figure{margin:0;border:1px solid var(--bd);border-radius:8px;padding:8px;background:#fff}
figure svg,figure img{width:100%;height:auto;display:block}
figcaption{font-size:12px;color:var(--mut);text-align:center;padding-top:6px}
pre{background:#f6f8fa;border:1px solid var(--bd);border-radius:8px;
    padding:12px;overflow:auto;font-size:12px;max-height:340px}
.note{background:#fff8c5;border:1px solid #d4a72c;border-radius:8px;
      padding:10px 14px;font-size:13px;margin:10px 0}
"""


def write_calculation_html(res, model, out_path: str | Path, *,
                           project: str = "") -> Path:
    """三维计算书的 HTML。内容就是 report_3d 那份 Report，不另写一套结论。"""
    from report_3d import build_document, write_html

    out = Path(out_path)
    rep = build_document(res, model, project=project, out_dir=out.parent)
    return write_html(rep, out)


def _concurrent_combo_html(res: Any) -> str:
    """并发设计组合章：与旧「分量包络上界」表同页对照，不替换旧表。"""
    cc = getattr(res, "concurrent_combos", None) or {}
    if str(cc.get("status")) != "ok":
        return ("<h2>并发设计组合（JTG 完整状态）</h2>"
                f"<div class=\"note\">未生成完整状态并发组合（状态："
                f"{html.escape(str(cc.get('status') or 'not_requested'))}）；"
                "下方旧规范组合表仅为分量包络上界，不得视为并发设计值。</div>")
    tables = (res.concurrent_combo_tables()
              if hasattr(res, "concurrent_combo_tables") else {})
    chunks = ["<h2>并发设计组合（JTG 完整状态）</h2>",
              "<div class=\"note\">N、My、Vz 极值取自同一车辆加载位置的"
              "完整状态向量；基本组合 γ_G 不利 1.2 / 有利 1.0 同时枚举，"
              "γ_Q=1.4 含冲击；频遇/准永久 ψ1=0.7 / ψ2=0.4 不计冲击。"
              "下方旧「规范组合（控制弯矩）」表仅作分量包络上界对照。</div>"]
    for key in ("ultimate", "frequent", "quasi"):
        t = tables.get(key)
        if not t:
            continue
        chunks.append(f"<h3>{html.escape(str(t['title']))}</h3>")
        chunks.append("<table><tr>" + "".join(
            f"<th>{html.escape(str(h))}</th>" for h in t["headers"]) + "</tr>")
        for row in t["rows"]:
            chunks.append("<tr>" + "".join(
                f"<td>{html.escape(str(c))}</td>" for c in row) + "</tr>")
        chunks.append("</table>")
        chunks.append(f"<div class=\"note\">{html.escape(str(t['note']))}</div>")
    return "".join(chunks)


def _action_scope_html(res: Any) -> str:
    """设计作用清单与未验清单章：把没做的项逐条写明，不计入通过。"""
    from default_action_scope import scope_tables

    scope = getattr(res, "action_scope", None) or {}
    if str(scope.get("status")) == "not_requested":
        return ""
    tabs = scope_tables(scope)
    chunks = [
        "<h2>设计作用清单与未验清单</h2>",
        f"<p>{html.escape(str(scope.get('cover', '')))}</p>",
    ]
    for t in tabs.values():
        chunks.append(f"<h3>{html.escape(str(t['title']))}</h3>")
        chunks.append("<table><tr>" + "".join(
            f"<th>{html.escape(str(h))}</th>" for h in t["headers"]) + "</tr>")
        for row in t["rows"]:
            chunks.append("<tr>" + "".join(
                f"<td>{html.escape(str(c))}</td>" for c in row) + "</tr>")
        chunks.append("</table>")
        chunks.append(f"<div class=\"note\">{html.escape(str(t['note']))}</div>")
    return "".join(chunks)


def _psc_closed_loop_html(res: Any) -> str:
    """PSC 张拉/成桥/运营三阶段应力与 JTG 3362 验算闭环章。"""
    import psc_closed_loop as pcl

    state = getattr(res, "psc_closed_loop", None) or {}
    if state.get("status") == "not_applicable":
        return ""
    chunks = ["<h2>PSC 三阶段应力与 JTG 3362 验算闭环</h2>",
              f"<div class=\"note\">来源：{html.escape(str(state.get('source', pcl.SOURCE)))}；"
              "张拉 / 成桥 / 运营三阶段逐项追溯数据来源；"
              "未验项逐项列出，不混入通过统计。</div>"]
    for key, label in (("psc_loss_trace_table", "三阶段有效预应力追溯"),
                       ("psc_tension_stress_table", "张拉阶段混凝土应力"),
                       ("psc_completion_stress_table", "成桥态混凝土应力"),
                       ("psc_service_stress_table", "运营并发设计应力"),
                       ("psc_checks_table", "验算与未验清单")):
        t = (state.get("tables") or {}).get(key)
        if not t:
            continue
        chunks.append(f"<h3>{html.escape(str(t['title']))}</h3>")
        chunks.append("<table><tr>" + "".join(
            f"<th>{html.escape(str(h))}</th>" for h in t["headers"]) + "</tr>")
        for row in t["rows"]:
            chunks.append("<tr>" + "".join(
                f"<td>{html.escape(str(c))}</td>" for c in row) + "</tr>")
        chunks.append("</table>")
        chunks.append(f"<div class=\"note\">{html.escape(str(t['note']))}</div>")
    return "".join(chunks)


def _crack_width_html(res: Any) -> str:
    """JTG 3362 §6.4 RC/B 类 PSC 裂缝宽度与次弯矩分离章；默认全空串。"""
    import crack_width_3362 as cw
    import psc_secondary_2d as ps2

    state = getattr(res, "crack_width", None) or {}
    sec = getattr(res, "psc_secondary", None) or {}
    if state.get("status") == "not_requested" and sec.get("status") != "ok":
        return ""
    chunks = ["<h2>JTG 3362 §6.4 裂缝宽度验算</h2>"]
    if sec.get("status") == "ok":
        chunks.append(f"<div class=\"note\">{html.escape(ps2.status_text(sec))}</div>")
        for t in (sec.get("tables") or {}).values():
            chunks.append(f"<h3>{html.escape(str(t['title']))}</h3>")
            chunks.append("<table><tr>" + "".join(
                f"<th>{html.escape(str(h))}</th>" for h in t["headers"]) + "</tr>")
            for row in t["rows"]:
                chunks.append("<tr>" + "".join(
                    f"<td>{html.escape(str(c))}</td>" for c in row) + "</tr>")
            chunks.append("</table>")
            chunks.append(f"<div class=\"note\">{html.escape(str(t['note']))}</div>")
    if state.get("status") == "not_requested":
        return "".join(chunks)
    chunks.append(f"<div class=\"note\">{html.escape(cw.status_text(state))}</div>")
    for t in (state.get("tables") or {}).values():
        chunks.append(f"<h3>{html.escape(str(t['title']))}</h3>")
        chunks.append("<table><tr>" + "".join(
            f"<th>{html.escape(str(h))}</th>" for h in t["headers"]) + "</tr>")
        for row in t["rows"]:
            chunks.append("<tr>" + "".join(
                f"<td>{html.escape(str(c))}</td>" for c in row) + "</tr>")
        chunks.append("</table>")
        chunks.append(f"<div class=\"note\">{html.escape(str(t['note']))}</div>")
    for u in state.get("unverified") or []:
        chunks.append(f"<div class=\"note\">未验项：{html.escape(str(u['name']))}"
                      f"（{html.escape(str(u['reason']))}）</div>")
    return "".join(chunks)


def _crack_resistance_html(res: Any) -> str:
    """JTG 3362 §6.3 正截面抗裂章；默认 not_requested 时返回空串。"""
    import crack_resistance_3362 as cr

    state = getattr(res, "crack_resistance", None) or {}
    if state.get("status") in (None, "not_requested"):
        return ""
    chunks = ["<h2>正截面抗裂验算（JTG 3362 §6.3.1）</h2>",
              f"<div class=\"note\">{html.escape(cr.status_text(state))}</div>"]
    for t in (state.get("tables") or {}).values():
        chunks.append(f"<h3>{html.escape(str(t['title']))}</h3>")
        chunks.append("<table><tr>" + "".join(
            f"<th>{html.escape(str(h))}</th>" for h in t["headers"]) + "</tr>")
        for row in t["rows"]:
            chunks.append("<tr>" + "".join(
                f"<td>{html.escape(str(c))}</td>" for c in row) + "</tr>")
        chunks.append("</table>")
        chunks.append(f"<div class=\"note\">{html.escape(str(t['note']))}</div>")
    for u in state.get("unverified") or []:
        chunks.append(f"<div class=\"note\">未验项：{html.escape(str(u['name']))}"
                      f"（{html.escape(str(u['reason']))}）</div>")
    return "".join(chunks)


def _shear_crack_html(res: Any) -> str:
    """JTG 3362 §6.3.1 第 2 款 / §6.3.3 斜截面抗裂章；默认 not_requested 返回空串。"""
    import shear_crack_3362 as sc

    state = getattr(res, "shear_crack", None) or {}
    if state.get("status") in (None, "not_requested"):
        return ""
    chunks = ["<h2>斜截面抗裂验算（JTG 3362 §6.3.1 第 2 款 / §6.3.3）</h2>",
              f"<div class=\"note\">{html.escape(sc.status_text(state))}</div>"]
    for t in (state.get("tables") or {}).values():
        chunks.append(f"<h3>{html.escape(str(t['title']))}</h3>")
        chunks.append("<table><tr>" + "".join(
            f"<th>{html.escape(str(h))}</th>" for h in t["headers"]) + "</tr>")
        for row in t["rows"]:
            chunks.append("<tr>" + "".join(
                f"<td>{html.escape(str(c))}</td>" for c in row) + "</tr>")
        chunks.append("</table>")
        chunks.append(f"<div class=\"note\">{html.escape(str(t['note']))}</div>")
    for u in state.get("unverified") or []:
        chunks.append(f"<div class=\"note\">未验项：{html.escape(str(u['name']))}"
                      f"（{html.escape(str(u['reason']))}）</div>")
    return "".join(chunks)


def _fatigue_html(res: Any) -> str:
    """JTG D60 §4.3.7 疲劳荷载应力幅章；默认 not_requested 时返回空串。"""
    import fatigue_d60 as fd

    state = getattr(res, "fatigue", None) or {}
    if state.get("status") == "not_requested":
        return ""
    chunks = ["<h2>JTG D60-2015 §4.3.7 疲劳荷载应力幅</h2>",
              f"<div class=\"note\">{html.escape(fd.status_text(state))}</div>"]
    for t in (state.get("tables") or {}).values():
        chunks.append(f"<h3>{html.escape(str(t['title']))}</h3>")
        chunks.append("<table><tr>" + "".join(
            f"<th>{html.escape(str(h))}</th>" for h in t["headers"]) + "</tr>")
        for row in t["rows"]:
            chunks.append("<tr>" + "".join(
                f"<td>{html.escape(str(c))}</td>" for c in row) + "</tr>")
        chunks.append("</table>")
        chunks.append(f"<div class=\"note\">{html.escape(str(t['note']))}</div>")
    for u in state.get("unverified") or []:
        chunks.append(f"<div class=\"note\">未验项：{html.escape(str(u['name']))}"
                      f"（{html.escape(str(u['reason']))}）</div>")
    return "".join(chunks)


def write_2d_html(res, spec, out_path: str | Path) -> Path:
    """二维桥梁 HTML。只列求解结果里已有的成桥内力、挠度和规范组合。"""
    title = str(getattr(spec, "title", "") or getattr(res, "title", "") or "二维桥梁")
    rows = []
    for (eid, end), f in sorted(res.final_beam.items()):
        rows.append(
            "<tr>"
            f"<td>{eid}</td><td>{html.escape(str(end))}</td>"
            f"<td>{f.get('N', 0.0) / 1e3:.1f}</td>"
            f"<td>{f.get('My', 0.0) / 1e3:.1f}</td>"
            f"<td>{f.get('Vz', 0.0) / 1e3:.1f}</td>"
            "</tr>"
        )
    defl = res.max_vertical_deflection()
    defl_txt = "—" if defl is None else f"节点 {defl[0]}　{defl[1] * 1000:.2f} mm"
    live_v = ""
    disp = getattr(res, "live_disp", None) or {}
    if disp:
        node, pair = min(disp.items(), key=lambda kv: kv[1][1])
        bare = pair[1]  # 位移包络已不计冲击（冲击只放大内力）
        from solve_2d import _max_vertical_span
        span = _max_vertical_span(spec)
        extra = ""
        if span > 0.0:
            lim = span / 600.0
            extra += (
                f"表 4.3.2 限值 L/600 = {lim * 1000:.1f} mm"
                f"（最大跨径 {span:.0f} m），"
                + ("满足。" if abs(bare) <= lim else "超出。")
            )
        live_v = (
            "<h2>车道活载竖向位移（不计冲击）</h2>"
            f"<p>向下最大：节点 {node}　{bare * 1000:.2f} mm。"
            f"{html.escape(extra)}</p>"
        )
    diags = "".join(f"<li>{html.escape(str(d))}</li>" for d in res.diagnostics)
    # 2D 自振 / 屈曲（opt-in）：默认 not_requested 时整章不出现，未请求的
    # 计算书逐位不变；请求了却没结果也照出章节 + 中文说明，不摆空表。
    modal_html = ""
    _m = getattr(res, "modal", None) or {}
    if _m.get("status") != "not_requested":
        from modal_2d import status_text

        _chunks = ["<h2>2D 自振特性与线性屈曲</h2>"]
        _tables = res.modal_tables() if hasattr(res, "modal_tables") else {}
        for _key in ("modal_table", "buckling_table",
                     "modal_detail_table", "modal_shape_table"):
            _t = _tables.get(_key)
            if not _t:
                continue
            _chunks.append(f"<h3>{html.escape(str(_t['title']))}</h3>")
            _chunks.append("<table><tr>" + "".join(
                f"<th>{html.escape(str(h))}</th>" for h in _t["headers"]) + "</tr>")
            for _row in _t["rows"]:
                _chunks.append("<tr>" + "".join(
                    f"<td>{html.escape(str(c))}</td>" for c in _row) + "</tr>")
            _chunks.append("</table>")
            _chunks.append(
                f"<div class=\"note\">{html.escape(str(_t['note']))}</div>")
        if not _tables or "buckling_table" not in _tables:
            _chunks.append(
                f"<div class=\"note\">{html.escape(status_text(_m))}</div>")
        _cons = _m.get("consistency") or {}
        if _cons.get("note"):
            _chunks.append(
                f"<div class=\"note\">{html.escape(str(_cons['note']))}</div>")
        modal_html = "".join(_chunks)
    # 2D 截面应力验算（opt-in）：默认 not_requested 时整章不出现，未请求的
    # 计算书逐位不变；开启但被拒绝时照出章节 + 中文说明，不摆空表、不补零。
    # 承载力 Mu/Vu 由第十二次新增的独立 opt-in 章出表；本应力章的边界措辞
    # 按 res.capacity 的实际状态选择，避免两章一个说做了、一个说没做。
    strength_html = ""
    _s = getattr(res, "strength", None) or {}
    if _s.get("status") != "not_requested":
        from strength_2d import capacity_note_for
        from strength_2d import status_text as strength_status_text

        _chunks = ["<h2>2D 截面应力验算</h2>"]
        _tables = res.strength_tables() if hasattr(res, "strength_tables") else {}
        for _t in _tables.values():
            _chunks.append(f"<h3>{html.escape(str(_t['title']))}</h3>")
            _chunks.append("<table><tr>" + "".join(
                f"<th>{html.escape(str(h))}</th>" for h in _t["headers"]) + "</tr>")
            for _row in _t["rows"]:
                _chunks.append("<tr>" + "".join(
                    f"<td>{html.escape(str(c))}</td>" for c in _row) + "</tr>")
            _chunks.append("</table>")
            _chunks.append(
                f"<div class=\"note\">{html.escape(str(_t['note']))}</div>")
        if not _tables:
            _chunks.append(
                f"<div class=\"note\">{html.escape(strength_status_text(_s))}</div>")
        _chunks.append(f"<div class=\"note\">{html.escape(capacity_note_for(getattr(res, 'capacity', None)))}</div>")
        strength_html = "".join(_chunks)
    # 2D 分项预应力损失明细（第十次 opt-in）：默认 not_requested 时整章不出现，
    # 请求了却没结果也照出章节 + 中文说明，不摆空表、不补零。
    loss_html = ""
    _l = getattr(res, "prestress_loss", None) or {}
    if _l.get("status") != "not_requested":
        from prestress_loss_2d import status_text as loss_status_text

        _chunks = ["<h2>2D 分项预应力损失明细</h2>"]
        _tables = (res.prestress_loss_tables()
                   if hasattr(res, "prestress_loss_tables") else {})
        for _t in _tables.values():
            _chunks.append(f"<h3>{html.escape(str(_t['title']))}</h3>")
            _chunks.append("<table><tr>" + "".join(
                f"<th>{html.escape(str(h))}</th>" for h in _t["headers"]) + "</tr>")
            for _row in _t["rows"]:
                _chunks.append("<tr>" + "".join(
                    f"<td>{html.escape(str(c))}</td>" for c in _row) + "</tr>")
            _chunks.append("</table>")
            _chunks.append(
                f"<div class=\"note\">{html.escape(str(_t['note']))}</div>")
        if not _tables:
            _chunks.append(
                f"<div class=\"note\">{html.escape(loss_status_text(_l))}</div>")
        loss_html = "".join(_chunks)
    # 2D σl2(x) 沿程分布（opt-in 设计辅助）：默认 profile_not_requested 时
    # 整章不出现；非 ok 只给中文状态，不摆空表、不补零。
    profile_html = ""
    _prof2 = getattr(res, "prestress_loss_profile", None) or {}
    _sprof2 = getattr(res, "prestress_stage_loss_profile", None) or {}
    if (_prof2.get("status") not in (None, "profile_not_requested")
            and not (_prof2.get("status") == "profile_no_section"
                     and _sprof2.get("status") == "profile_ok")):
        from prestress_loss_profile_2d import (
            profile_table as _l2_profile_table,
            status_text as _l2_profile_status)

        _chunks = ["<h2>σl2(x) 沿程分布（附录 G，设计辅助）</h2>"]
        _pt = _l2_profile_table(_prof2)
        if _pt:
            _chunks.append(f"<h3>{html.escape(str(_pt['title']))}</h3>")
            _chunks.append("<table><tr>" + "".join(
                f"<th>{html.escape(str(h))}</th>" for h in _pt["headers"])
                + "</tr>")
            for _row in _pt["rows"]:
                _chunks.append("<tr>" + "".join(
                    f"<td>{html.escape(str(c))}</td>" for c in _row)
                    + "</tr>")
            _chunks.append("</table>")
            _chunks.append(
                f"<div class=\"note\">{html.escape(str(_pt['note']))}</div>")
        else:
            _chunks.append(
                f"<div class=\"note\">{html.escape(_l2_profile_status(_prof2))}</div>")
        profile_html = "".join(_chunks)
    # 2D 阶段 σl2(x) 沿程分布（opt-in 设计辅助）：独立章，默认不出。
    stage_profile_html = ""
    if (_sprof2.get("status") not in (None, "profile_not_requested")
            and not (_sprof2.get("status") == "profile_no_section"
                     and _prof2.get("status") == "profile_ok")):
        from prestress_loss_profile_2d import (
            stage_profile_table as _l2_stage_profile_table,
            status_text as _l2_stage_profile_status)

        _chunks = ["<h2>2D 阶段 σl2(x) 沿程分布（附录 G，设计辅助）</h2>"]
        _spt = _l2_stage_profile_table(_sprof2)
        if _spt:
            _chunks.append(f"<h3>{html.escape(str(_spt['title']))}</h3>")
            _chunks.append("<table><tr>" + "".join(
                f"<th>{html.escape(str(h))}</th>" for h in _spt["headers"])
                + "</tr>")
            for _row in _spt["rows"]:
                _chunks.append("<tr>" + "".join(
                    f"<td>{html.escape(str(c))}</td>" for c in _row)
                    + "</tr>")
            _chunks.append("</table>")
            _chunks.append(
                f"<div class=\"note\">{html.escape(str(_spt['note']))}</div>")
        else:
            _chunks.append(
                f"<div class=\"note\">{html.escape(_l2_stage_profile_status(_sprof2))}</div>")
        stage_profile_html = "".join(_chunks)
    # 2D 内层 Newton 逐迭代过程量（第十一次 opt-in）：默认 not_requested 时
    # 整章不出现，请求了却没结果也照出章节 + 中文说明，不摆空表、不补零。
    newton_html = ""
    _n = getattr(res, "newton", None) or {}
    if _n.get("status") != "not_requested":
        from newton_2d import status_text as newton_status_text

        _chunks = ["<h2>2D 内层 Newton 逐迭代过程量</h2>"]
        _tables = (res.newton_tables()
                   if hasattr(res, "newton_tables") else {})
        for _t in _tables.values():
            _chunks.append(f"<h3>{html.escape(str(_t['title']))}</h3>")
            _chunks.append("<table><tr>" + "".join(
                f"<th>{html.escape(str(h))}</th>" for h in _t["headers"]) + "</tr>")
            for _row in _t["rows"]:
                _chunks.append("<tr>" + "".join(
                    f"<td>{html.escape(str(c))}</td>" for c in _row) + "</tr>")
            _chunks.append("</table>")
            _chunks.append(
                f"<div class=\"note\">{html.escape(str(_t['note']))}</div>")
        if not _tables:
            _chunks.append(
                f"<div class=\"note\">{html.escape(newton_status_text(_n))}</div>")
        newton_html = "".join(_chunks)
    # 2D 正截面抗弯 Mu / 斜截面抗剪 Vu（第十二次 opt-in，纯 BS 侧）：
    # 默认 not_requested 时整章不出现；缺 RebarSpec2D 配筋时整章拒绝，
    # 只出中文说明，不摆空表、不补零。公式唯一来源 section_strength.py。
    capacity_html = ""
    _cap = getattr(res, "capacity", None) or {}
    if _cap.get("status") != "not_requested":
        from capacity_2d import BOUNDARY_NOTE as CAPACITY_BOUNDARY_NOTE
        from capacity_2d import status_text as capacity_status_text

        _chunks = ["<h2>2D 正截面抗弯 / 斜截面抗剪承载力</h2>"]
        _tables = (res.capacity_tables()
                   if hasattr(res, "capacity_tables") else {})
        for _t in _tables.values():
            _chunks.append(f"<h3>{html.escape(str(_t['title']))}</h3>")
            _chunks.append("<table><tr>" + "".join(
                f"<th>{html.escape(str(h))}</th>" for h in _t["headers"]) + "</tr>")
            for _row in _t["rows"]:
                _chunks.append("<tr>" + "".join(
                    f"<td>{html.escape(str(c))}</td>" for c in _row) + "</tr>")
            _chunks.append("</table>")
            _chunks.append(
                f"<div class=\"note\">{html.escape(str(_t['note']))}</div>")
        if not _tables:
            _chunks.append(
                f"<div class=\"note\">{html.escape(capacity_status_text(_cap))}</div>")
        _chunks.append(
            f"<div class=\"note\">{html.escape(CAPACITY_BOUNDARY_NOTE)}</div>")
        capacity_html = "".join(_chunks)
    # 2D 压弯 / 轴压（第十六次 opt-in，纯 BS 侧独立口径层）：
    # 默认 not_requested 时整章不出现；状态非 ok 只出中文说明，不摆空表。
    # 占位符与 capacity_html 同一行，默认渲染为空串不改动默认 HTML 一个字节。
    axial_html = ""
    _ax = getattr(res, "axial_capacity", None) or {}
    if _ax.get("status") != "not_requested":
        from capacity_axial_2d import BOUNDARY_NOTE as AXIAL_BOUNDARY_NOTE
        from capacity_axial_2d import status_text as axial_status_text

        _chunks = ["<h2>2D 偏心受压（压弯）/ 轴心受压承载力</h2>"]
        _tables = (res.axial_capacity_tables()
                   if hasattr(res, "axial_capacity_tables") else {})
        for _t in _tables.values():
            _chunks.append(f"<h3>{html.escape(str(_t['title']))}</h3>")
            _chunks.append("<table><tr>" + "".join(
                f"<th>{html.escape(str(h))}</th>" for h in _t["headers"]) + "</tr>")
            for _row in _t["rows"]:
                _chunks.append("<tr>" + "".join(
                    f"<td>{html.escape(str(c))}</td>" for c in _row) + "</tr>")
            _chunks.append("</table>")
            _chunks.append(
                f"<div class=\"note\">{html.escape(str(_t['note']))}</div>")
        if not _tables:
            _chunks.append(
                f"<div class=\"note\">{html.escape(axial_status_text(_ax))}</div>")
        _chunks.append(
            f"<div class=\"note\">{html.escape(AXIAL_BOUNDARY_NOTE)}</div>")
        axial_html = "".join(_chunks)
    # 2D 平面索长闭合 [LENGTH2D]（第十三次 opt-in，FE 内核新造力学）：
    # 默认 not_requested 时整章不出现；无契约 / 内核 ERROR / 解析拒绝时
    # 只出中文说明，不摆空表、不补零。三张表由 length_2d.tables 唯一给出。
    length_html = ""
    _lg = getattr(res, "length", None) or {}
    if _lg.get("status") != "not_requested":
        from length_2d import BOUNDARY_NOTE as LENGTH_BOUNDARY_NOTE
        from length_2d import status_text as length_status_text

        _chunks = ["<h2>2D 平面索长闭合（无应力下料长度）</h2>"]
        _tables = (res.length_tables()
                   if hasattr(res, "length_tables") else {})
        for _t in _tables.values():
            _chunks.append(f"<h3>{html.escape(str(_t['title']))}</h3>")
            _chunks.append("<table><tr>" + "".join(
                f"<th>{html.escape(str(h))}</th>" for h in _t["headers"]) + "</tr>")
            for _row in _t["rows"]:
                _chunks.append("<tr>" + "".join(
                    f"<td>{html.escape(str(c))}</td>" for c in _row) + "</tr>")
            _chunks.append("</table>")
            _chunks.append(
                f"<div class=\"note\">{html.escape(str(_t['note']))}</div>")
        if not _tables:
            _chunks.append(
                f"<div class=\"note\">{html.escape(length_status_text(_lg))}</div>")
        _chunks.append(
            f"<div class=\"note\">{html.escape(LENGTH_BOUNDARY_NOTE)}</div>")
        length_html = "".join(_chunks)
    # 2D 平面索力优化 [OPT2D]（第十四次 opt-in，FE 内核新造力学）：
    # 默认 not_requested 时整章不出现；非 ok 时只出中文说明 + 边界 note，
    # 不摆空表、不补零。四张表由 opt_2d.tables 唯一给出，只在 ok 时出现。
    opt_html = ""
    _op = getattr(res, "opt", None) or {}
    if _op.get("status") != "not_requested":
        from opt_2d import BOUNDARY_NOTE as OPT_BOUNDARY_NOTE
        from opt_2d import status_text as opt_status_text

        _chunks = ["<h2>2D 平面索力优化（MINMAXM · 过程量）</h2>"]
        _tables = (res.opt_tables()
                   if hasattr(res, "opt_tables") else {})
        for _t in _tables.values():
            _chunks.append(f"<h3>{html.escape(str(_t['title']))}</h3>")
            _chunks.append("<table><tr>" + "".join(
                f"<th>{html.escape(str(h))}</th>" for h in _t["headers"]) + "</tr>")
            for _row in _t["rows"]:
                _chunks.append("<tr>" + "".join(
                    f"<td>{html.escape(str(c))}</td>" for c in _row) + "</tr>")
            _chunks.append("</table>")
            _chunks.append(
                f"<div class=\"note\">{html.escape(str(_t['note']))}</div>")
        if not _tables:
            _chunks.append(
                f"<div class=\"note\">{html.escape(opt_status_text(_op))}</div>")
        _chunks.append(
            f"<div class=\"note\">{html.escape(OPT_BOUNDARY_NOTE)}</div>")
        opt_html = "".join(_chunks)
    age_rows = []
    for s in getattr(spec, "stages", []) or []:
        t = float(getattr(s, "time", 0.0) or 0.0)
        if t > 0.0:
            age_rows.append(f"<tr><td>{s.id}</td><td>{t:g}</td></tr>")
    age_html = ""
    if age_rows:
        rh = float(getattr(spec, "creep_rh", 0.0) or 0.0)
        if rh > 0.0:
            from model_doc import jtg3362_nominal_creep, jtg3362_shrinkage_nominal
            h = float(getattr(spec, "creep_h", 0.0) or 0.0)
            fcm = float(spec.creep_fcm)
            t0 = float(getattr(spec, "creep_t0", 7.0) or 7.0)
            if h > 0.0:
                phi0, beta = jtg3362_nominal_creep(rh, h, fcm, t0)
                eps = jtg3362_shrinkage_nominal(rh, fcm)
                thick = (f"名义徐变系数 φ0={phi0:.3f}，βH={beta:.1f}，"
                         f"名义收缩系数 {eps:.3e}。")
            else:
                hs = [float(getattr(t, "h_th_mm", 0.0) or 0.0)
                      for t in getattr(spec, "elem_types", []) or []]
                hs = [x for x in hs if x > 0.0]
                thick = ("未写统一理论厚度，各混凝土截面按外轮廓 h=2A/u："
                         + "、".join(f"{x:.1f} mm" for x in hs) + "。")
            age_note = (
                "混凝土梁和桥塔按 JTG 3362 从这些龄期徐变、收缩。"
                + thick
                + "拉索保持原弹性模量。上面的成桥挠度已经含这段徐变。"
            )
            if getattr(spec, "lanes", None):
                age_note += "车道活载仍按未徐变的弹性模量，不乘 1+χφ。"
        else:
            age_note = "这些龄期写在阶段上，但本次没有按规范曲线计算徐变和收缩。"
        age_html = (
            "<h2>施工阶段龄期</h2>"
            f"<div class=\"note\">{html.escape(age_note)}</div>"
            "<table><tr><th>阶段</th><th>末龄期 (天)</th></tr>"
            + "".join(age_rows) + "</table>"
        )
    env_rows = []
    for eid, f in sorted(getattr(res, "beam", {}).items()):
        env_rows.append(
            "<tr>"
            f"<td>{eid}</td>"
            f"<td>{f.get('Mmin', 0.0) / 1e3:.1f}</td>"
            f"<td>{f.get('Mmax', 0.0) / 1e3:.1f}</td>"
            f"<td>{f.get('Vmin', 0.0) / 1e3:.1f}</td>"
            f"<td>{f.get('Vmax', 0.0) / 1e3:.1f}</td>"
            "</tr>"
        )
    live_rows = []
    for (eid, end), f in sorted(
            (getattr(res, "live_beam", None) or {}).items(),
            key=lambda kv: (kv[0][0], kv[0][1])):
        live_rows.append(
            "<tr>"
            f"<td>{eid}</td><td>{html.escape(str(end))}</td>"
            f"<td>{f.get('NMin', 0.0) / 1e3:.1f}</td>"
            f"<td>{f.get('NMax', 0.0) / 1e3:.1f}</td>"
            f"<td>{f.get('MyMin', 0.0) / 1e3:.1f}</td>"
            f"<td>{f.get('MyMax', 0.0) / 1e3:.1f}</td>"
            f"<td>{f.get('VzMin', 0.0) / 1e3:.1f}</td>"
            f"<td>{f.get('VzMax', 0.0) / 1e3:.1f}</td>"
            "</tr>"
        )
    live_html = ""
    if live_rows:
        live_html = (
            "<h2>车道活载内力包络</h2>"
            "<div class=\"note\">这是车道影响线最不利布载的内力，已含 1+μ。"
            "下面的规范组合已经用过这份包络，不要再加一次。</div>"
            "<table><tr><th>单元</th><th>端</th>"
            "<th>N min (kN)</th><th>N max (kN)</th>"
            "<th>My min (kN·m)</th><th>My max (kN·m)</th>"
            "<th>Vz min (kN)</th><th>Vz max (kN)</th></tr>"
            + "".join(live_rows) + "</table>"
        )
    env_html = ""
    if env_rows:
        env_html = (
            "<h2>施工阶段内力包络</h2>"
            "<div class=\"note\">包络含未成桥的临时构型，例如边跨还是简支时的跨中弯矩。"
            "不能把这份极值与运营期活载相加。</div>"
            "<table><tr><th>单元</th><th>My min (kN·m)</th><th>My max (kN·m)</th>"
            "<th>Vz min (kN)</th><th>Vz max (kN)</th></tr>"
            + "".join(env_rows) + "</table>"
        )
    combo_rows = []
    live_note = ""
    for c in res.combinations():
        worst = c.worst("My")
        if worst is None:
            continue
        (eid, end), val = worst
        combo_rows.append(
            "<tr>"
            f"<td>{html.escape(c.spec.name)}</td>"
            f"<td>{html.escape(c.spec.expr)}</td>"
            f"<td>{eid}·{html.escape(end)}</td>"
            f"<td>{val / 1e3:.1f}</td>"
            "</tr>"
        )
        if not c.has_live:
            live_note = ("<div class=\"note\">没有车道活载包络，组合里只有恒载项。"
                         "这不是完整的正常使用验算。</div>")
    _scope_cover = str((getattr(res, "action_scope", None) or {}).get("cover", "") or "")
    action_cover_html = (
        f"<div class=\"note\">{html.escape(_scope_cover)}</div>"
        if _scope_cover else "")
    body = f"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8"/>
<title>{html.escape(title)}</title>
<style>{CSS}</style></head><body>
<h1>{html.escape(title)}</h1>
<div class="sub">二维桥梁 · {html.escape(res.solver or "FEM-Eigen")} · 指纹 {html.escape(res.fingerprint)}</div>
{action_cover_html}
<h2>最大竖向位移</h2>
<p>{html.escape(defl_txt)}</p>
{age_html}
{live_v}
{modal_html}
{strength_html}
{loss_html}
{profile_html}
{stage_profile_html}
{newton_html}
{capacity_html}{axial_html}
{length_html}{opt_html}
<h2>成桥态梁端内力</h2>
<table>
<tr><th>单元</th><th>端</th><th>N (kN)</th><th>My (kN·m)</th><th>Vz (kN)</th></tr>
{''.join(rows)}
</table>
{env_html}
{live_html}
{_concurrent_combo_html(res)}
{_action_scope_html(res)}
{_psc_closed_loop_html(res)}
{_crack_width_html(res)}
{_crack_resistance_html(res)}
{_shear_crack_html(res)}
{_fatigue_html(res)}
<h2>规范组合（控制弯矩）</h2>
<div class="note">下表为各分量分别取极值得到的「分量包络上界」，
不保证同一车辆位置并发；并发设计值见上方「并发设计组合」章。</div>
{live_note}
<table>
<tr><th>组合</th><th>表达式</th><th>截面</th><th>My (kN·m)</th></tr>
{''.join(combo_rows)}
</table>
{"<h2>诊断</h2><ul>" + diags + "</ul>" if diags else ""}
</body></html>"""
    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(body, encoding="utf-8")
    return out


def export_calculation_book(doc, out_path: str | Path) -> Path:
    """ModelDoc 三维模型：求解后导出与计算书相同的 HTML。"""
    doc.build()
    res = doc.solve(out_dir=Path(out_path).parent / "solve")
    title = str(getattr(doc.model, "title", "") or "")
    return write_calculation_html(res, doc.model, out_path, project=title)


def build_report(
    spec,
    use_fem: bool = True,
    out_path: str | Path = "nl_fe_report.html",
    self_weight: bool = False,
) -> Path:
    # 仅完整 HTML 草算报告需要旧 anastruct 求解器；write_2d_html 等纯导出
    # 入口不应因缺少该可选依赖而无法导入。
    from fe_solver import solve

    result = solve(spec)

    total_load = sum(
        (ld.value * (ld.end - ld.start if ld.end is not None else spec.length))
        if ld.type == "udl" else ld.value
        for ld in spec.loads
    )
    sum_reac = -sum(v.get("Fy", 0) for v in result["reactions"].values()) / 1000.0

    # --- FEM-Eigen ---
    dat_text = ""
    svg_parts: list[tuple[str, str]] = []
    fem_metrics = ""
    fem_note = ""
    if use_fem:
        try:
            from fem_eigen_export import export_dat, parse_result, run_fem_eigen

            outdir = Path("out/html_run")
            outdir.mkdir(parents=True, exist_ok=True)
            dat = export_dat(spec, outdir / "model.dat",
                             self_weight=self_weight)
            dat_text = dat.read_text(encoding="utf-8")
            info = run_fem_eigen(dat, workdir=outdir)
            if info["ok"]:
                for p in info["svgs"]:
                    svg_parts.append((SVG_LABELS.get(_svg_key(p), _svg_key(p)), _inline_svg(p)))
                if info["result"]:
                    rr = parse_result(info["result"])
                    v_f = min((n["v"] for n in rr["nodes"].values()), default=0.0)
                    m_f = max((max(abs(e["M1"]), abs(e["M2"]))
                               for e in rr["elements"].values()), default=0.0)
                    r_f = sum(v["value"] for v in rr["reactions"].values() if v["dof"] == 2)
                    if not self_weight:
                        dv = abs(v_f - result["max_deflection"]) / abs(result["max_deflection"]) * 100 \
                            if result["max_deflection"] else 0.0
                        dm = abs(m_f - abs(result["max_moment"])) / abs(result["max_moment"]) * 100 \
                            if result["max_moment"] else 0.0
                        fem_metrics = (
                            f'<div class="cards">'
                            f'<div class="card"><div class="k">FEM-Eigen 最大挠度</div>'
                            f'<div class="v">{v_f*1000:.3f} mm</div></div>'
                            f'<div class="card"><div class="k">FEM-Eigen 最大弯矩</div>'
                            f'<div class="v">{m_f/1000:.2f} kN·m</div></div>'
                            f'<div class="card"><div class="k">FEM-Eigen 反力合计</div>'
                            f'<div class="v">{r_f/1000:.2f} kN</div></div>'
                            f'<div class="card"><div class="k">与草算最大差异</div>'
                            f'<div class="v">{max(dv, dm):.4f} %</div></div></div>'
                        )
                    else:
                        fem_note = (
                            '<div class="note">已计入自重：本地 anastruct 草算内核不含重力项，'
                            '两者不可比，故未做交叉比对。请以 FEM-Eigen 结果为准。</div>'
                        )
            else:
                fem_note = ("<div class=\"note\">未找到 FEM-Eigen 可执行文件，"
                            "本节只有本地草算结果。</div>")
        except Exception as e:
            fem_note = f'<div class="note">FEM-Eigen 调用失败：{html.escape(str(e))}</div>'

    p = result["props"]
    figs = [
        ("截面", draw_section_fig(spec)),
        ("模型", draw_model(spec)),
        ("变形", draw_deformed(spec, result)),
        ("弯矩", draw_moment(spec, result)),
    ]
    fig_html = "".join(
        f'<figure><img src="data:image/png;base64,{_fig_b64(f)}" alt="{n}"/>'
        f'<figcaption>{n}</figcaption></figure>'
        for n, f in figs
    )
    svg_html = "".join(
        f'<figure>{s}<figcaption>FEM-Eigen · {n}</figcaption></figure>'
        for n, s in svg_parts
    )

    doc = f"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8"/>
<meta name="viewport" content="width=device-width,initial-scale=1"/>
<title>NL-FE 模型报告 · {html.escape(spec.name)}</title>
<style>{CSS}</style></head><body>
<h1>自然语言有限元前处理 · 模型报告</h1>
<div class="sub">生成时间 {datetime.now():%Y-%m-%d %H:%M} ｜
求解内核：anastruct（草算）{" ＋ FEM-Eigen（交付级）" if use_fem else ""}</div>

<h2>① 模型参数</h2>
<pre>{html.escape(spec.summary())}</pre>
<table>
<tr><th>截面面积 A</th><td>{p['A']:.4f} m²</td></tr>
<tr><th>惯性矩 I</th><td>{p['I']:.5e} m⁴</td></tr>
<tr><th>弹性模量 E</th><td>{spec.E/1e9:g} GPa</td></tr>
<tr><th>材料</th><td>{html.escape(spec.material_name)}</td></tr>
</table>

<h2>② 草算结果（anastruct）</h2>
<div class="cards">
<div class="card"><div class="k">最大挠度</div><div class="v">{result['max_deflection']*1000:.2f} mm</div></div>
<div class="card"><div class="k">最大弯矩</div><div class="v">{result['max_moment']/1000:.1f} kN·m</div></div>
<div class="card"><div class="k">总竖向荷载</div><div class="v">{total_load:.1f} kN</div></div>
<div class="card"><div class="k">支座反力合计</div><div class="v">{sum_reac:.1f} kN</div></div>
</div>
<div class="sub">平衡校验：荷载 {total_load:.1f} kN ≈ 反力 {sum_reac:.1f} kN
（差异 {abs(total_load-sum_reac):.2f} kN）</div>
<div class="grid">{fig_html}</div>

<h2>③ FEM-Eigen 求解与可视化</h2>
{fem_note}{fem_metrics}
<div class="grid">{svg_html or '<div class="sub">（无 SVG）</div>'}</div>
{f'<h2>④ 导出的 .dat（FEM-Eigen new format）</h2><pre>{html.escape(dat_text)}</pre>' if dat_text else ''}
</body></html>"""

    out = Path(out_path)
    out.write_text(doc, encoding="utf-8")
    return out


def main() -> int:
    import argparse

    from model_doc import ModelDoc

    ap = argparse.ArgumentParser(description="导出自包含 HTML 模型报告")
    ap.add_argument("--text", default=DEMO_TEXT, help="自然语言描述")
    ap.add_argument("-o", "--output", default="nl_fe_report.html")
    ap.add_argument("--no-fem", action="store_true", help="不调用 FEM-Eigen（仅单梁）")
    ap.add_argument("--self-weight", action="store_true", help="计入自重（仅单梁）")
    # 2D 同源四出口是 opt-in：默认仍只写原来的单份 HTML，一个字节不改。
    ap.add_argument("--four-exports", action="store_true",
                    help="二维模型额外出同源四出口（HTML / DOCX / CSV / PDF），默认关闭")
    args = ap.parse_args()

    doc, source, _diag = ModelDoc.from_text(args.text)
    print(f"解析来源：{source}")
    if doc.is_3d:
        print(doc.model.title if hasattr(doc.model, "title") else doc.kind)
        out = export_calculation_book(doc, args.output)
    elif doc.kind == "beam":
        print(doc.model.summary())
        out = build_report(doc.model, use_fem=not args.no_fem,
                           out_path=args.output, self_weight=args.self_weight)
    else:
        print(getattr(doc.model, "title", doc.kind))
        res = doc.solve(out_dir=Path(args.output).parent / "solve2d")
        out = write_2d_html(res, doc.model, args.output)
        if args.four_exports:
            import sys

            from report_2d import build_and_write
            from report_3d import PDFExportError, write_pdf

            rdir = Path(args.output).parent / "report2d"
            # 三件套先落盘，PDF 单独打印：一次浏览器失败只降级这一个出口，
            # 不吞掉另外三份，也不生成占位 PDF。
            rep, paths = build_and_write(res, doc.model, rdir,
                                         stem="report2d", pdf=False)
            try:
                paths["pdf"] = write_pdf(rep, rdir / "report2d.pdf")
            except PDFExportError as e:
                print(f"PDF 计算书未生成：{e}", file=sys.stderr)
                print("HTML / DOCX / CSV 三份已保留，没有生成占位 PDF。",
                      file=sys.stderr)
                return 1
            for k, p in paths.items():
                print(f"  {k}: {p.resolve()}")
    print(f"\n已生成：{out.resolve()}")
    print(f"大小：{out.stat().st_size/1024:.1f} KB（双击即可用浏览器打开）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
