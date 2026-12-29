#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""箱梁翼缘有效宽度（剪力滞）可审查报告层 · JTG 3362-2018 §4.3.4（阶段 D）。

定位与边界
----------
* **唯一公式口径层**是 :mod:`shear_lag_jtg`；本模块只做「截面几何 → 逐腹板
  翼缘实际宽 b_i → 跨径体系工况 → 可审查报告块」的组装，不写第二套多项式。
* 从 ``BoxSection3D`` / ``GirderBoxSection3D`` 或其等价字典推导顶板与底板
  逐腹板 b_i；有悬挑顶板时把单侧悬挑宽计入最外侧两条翼缘带，并如实标注。
* 只输出 JTG 3362 §4.3.4 的 ``b_mi / ρ`` 设计辅助量：**不接回求解**、
  不改 A/IY/IZ/It、不写 ``.dat``、不作板梁耦合或局部应力分析。
* ``b_i / l_i > 0.25``（§4.3.4 注 1）、非箱梁截面、缺跨径或非法体系一律
  显式 ``ValueError`` 拒绝，不截断、不补零、不静默降级为 ρ=1。
* 默认不进入任何求解或冻结报告；由 ``report_3d.build_document`` 的
  ``shear_lag_report`` 与工作台 opt-in 开关显式传入时才追加附录。
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Mapping, Sequence

import shear_lag_jtg as slj

__all__ = [
    "ShearLagReport", "flange_strips_from_section", "build_shear_lag_report",
    "as_report", "SYSTEM_LABELS", "POSITION_LABELS", "SIDE_LABELS",
]

SYSTEM_LABELS = {
    "simple": "简支梁",
    "cantilever": "悬臂梁",
    "continuous": "连续梁",
}
POSITION_LABELS = {
    "mid": "跨中段",
    "support": "支点段",
    "transition": "支点过渡段",
}
SIDE_LABELS = {"left": "左端", "right": "右端", "": "—"}
_ALLOWED_SYSTEMS = tuple(SYSTEM_LABELS)
_ALLOWED_POSITIONS = tuple(POSITION_LABELS)
_GOVERN_LABELS = {
    "formula": "按 ρ 折减",
    "height": "h ≥ b_i/0.3 取实际宽",
    "cap": "ρ>1 截到实际宽",
    "transition": "过渡段直线插值",
}


def _section_field(sec: Any, name: str, default: Any = None) -> Any:
    if isinstance(sec, Mapping):
        return sec.get(name, default)
    return getattr(sec, name, default)


def _f(value: Any, label: str) -> float:
    try:
        v = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"截面字段 {label} 必须为有限数值") from exc
    if v != v or v in (float("inf"), float("-inf")):
        raise ValueError(f"截面字段 {label} 必须为有限数值")
    return v


def flange_strips_from_section(section: Any) -> dict[str, Any]:
    """从 3D 箱梁截面推导顶板 / 底板逐腹板翼缘实际宽 b_i。

    接受 ``BoxSection3D`` / ``GirderBoxSection3D`` 或等价 dict（至少含
    ``h``、``tw``、``B`` 或 ``B_bot`` 或 ``cell_widths``）。

    返回 ``top`` / ``bottom`` 两个 b_i 元组、``h``、``B_top``、``B_bot``、
    ``overhang_each``（单侧悬挑宽）与 ``approx_note``（等效几何说明）。
    """
    h = _f(_section_field(section, "h"), "h")
    tw = _f(_section_field(section, "tw"), "tw")
    tw_mid = _section_field(section, "tw_mid")
    cell_widths = _section_field(section, "cell_widths", ()) or ()
    B = _section_field(section, "B")
    B_bot = _section_field(section, "B_bot")
    B_top = _section_field(section, "B_top")
    n_cells = int(_section_field(section, "n_cells", 0) or 0)
    web_skew = _f(_section_field(section, "web_skew", 0.0), "web_skew")
    haunch_w = _f(_section_field(section, "haunch_w", 0.0), "haunch_w")
    chamfer_w = _f(_section_field(section, "chamfer_w", 0.0), "chamfer_w")

    if h <= 0 or tw <= 0:
        raise ValueError("箱梁截面 h 与 tw 必须为正")
    widths = tuple(_f(w, "cell_widths") for w in cell_widths)
    if not widths:
        raw_b = B_bot if B_bot is not None else B
        if raw_b is None:
            raise ValueError("箱梁截面需给 cell_widths、B 或 B_bot")
        if n_cells <= 0:
            raise ValueError("箱梁截面需给正整数 n_cells")
        clear = (_f(raw_b, "B/B_bot") - (2.0 * tw + (n_cells - 1) * _f(
            tw_mid if tw_mid is not None else tw, "tw_mid"))) / n_cells
        if clear <= 0:
            raise ValueError("箱梁底板宽不足以容纳腹板，内腔净宽非正")
        widths = (clear,) * n_cells
    elif n_cells > 0 and len(widths) != n_cells:
        raise ValueError("cell_widths 数量与 n_cells 不一致")

    bi_bot = slj.box_flange_bi(widths, tw, tw_mid)
    B_bot_val = _f(B_bot if B_bot is not None else B, "B_bot/B")
    if abs(sum(bi_bot) - B_bot_val) > 1e-6:
        raise ValueError("截面底宽与 cell_widths / tw 划分不自洽")
    B_top_val = _f(B_top if B_top is not None else B_bot_val, "B_top")
    if B_top_val < B_bot_val - 1e-9:
        raise ValueError("顶板宽小于底板宽，不在本层箱梁翼缘口径内")
    overhang_each = (B_top_val - B_bot_val) / 2.0
    bi_top = (bi_bot[0] + overhang_each,) + bi_bot[1:-1] + (
        bi_bot[-1] + overhang_each,)
    if abs(sum(bi_top) - B_top_val) > 1e-6:
        raise ValueError("顶板翼缘带划分与 B_top 不自洽")

    notes: list[str] = []
    if overhang_each > 1e-9:
        notes.append(
            f"悬挑顶板单侧 {overhang_each:.4f} m 计入两侧外腹板翼缘带；"
            "按 JTG §4.3.4 翼缘带划分近似，不等于板壳精细解。")
    if web_skew > 1e-9 or haunch_w > 1e-9 or chamfer_w > 1e-9:
        notes.append(
            "斜腹板 / 加腋 / 倒角截面按顶底外宽与腹板水平投影厚度等效划分，"
            "不含畸变扭转与剪力滞沿宽分布。")
    return dict(top=bi_top, bottom=bi_bot, h=h, B_top=B_top_val,
                B_bot=B_bot_val, overhang_each=overhang_each,
                n_webs=len(bi_bot), approx_note=" ".join(notes))


@dataclass(frozen=True)
class SpanCase:
    """单个跨 / 位置 / 翼缘的有效宽度工况结果。"""
    span_index: int
    position: str
    side: str
    system: str
    l: float
    li: float
    li_support: float
    x: float
    c: float
    zone: str
    flange: str
    B: float
    rows: tuple[dict[str, Any], ...]
    b_eff_total: float
    ratio: float
    degraded: bool = False

    @property
    def govern_summary(self) -> str:
        vals = sorted({str(r["govern"]) for r in self.rows})
        return "、".join(_GOVERN_LABELS.get(v, v) for v in vals)

    def to_dict(self) -> dict[str, Any]:
        return dict(span_index=self.span_index, position=self.position,
                    side=self.side,
                    system=self.system, l=self.l, li=self.li,
                    li_support=self.li_support, x=self.x, c=self.c,
                    zone=self.zone, flange=self.flange, B=self.B,
                    rows=[dict(r) for r in self.rows],
                    b_eff_total=self.b_eff_total, ratio=self.ratio,
                    degraded=self.degraded,
                    govern_summary=self.govern_summary)


@dataclass(frozen=True)
class ShearLagReport:
    """可审查的翼缘有效宽度报告对象（与 ``dim_parity.ParityReport`` 同风格）。"""
    strips: dict[str, Any]
    spans: tuple[float, ...]
    system: str
    cases: tuple[SpanCase, ...] = field(default_factory=tuple)
    section_label: str = "箱梁截面"

    def to_dict(self) -> dict[str, Any]:
        return dict(section_label=self.section_label,
                    strips=dict(self.strips),
                    spans=list(self.spans), system=self.system,
                    cases=[c.to_dict() for c in self.cases])

    def to_markdown(self) -> str:
        lines = ["## 箱梁翼缘有效宽度（剪力滞）可审查表 · JTG 3362-2018 §4.3.4", ""]
        lines.append("| 跨 | 位置 | 端 | 翼缘 | 计算跨径 l (m) | l_i 跨中 (m) | l_i 工况 (m) | "
                     "ρ 范围 | b_eff / B (m) | 有效宽比 | 控制口径 |")
        lines.append("|---|---|---|---|---|---|---|---|---|---|---|")
        for c in self.cases:
            rhos = [float(r["rho"]) for r in c.rows]
            li_used = c.li_support if c.position != "mid" else c.li
            lines.append(
                f"| {c.span_index} | {POSITION_LABELS.get(c.position, c.position)} "
                f"| {SIDE_LABELS.get(c.side, c.side)} "
                f"| {'顶板' if c.flange == 'top' else '底板'} | {c.l:.3f} | "
                f"{c.li:.3f} | {li_used:.3f} | {min(rhos):.4f}~{max(rhos):.4f} | "
                f"{c.b_eff_total:.3f} / {c.B:.3f} | {c.ratio:.4f} | "
                f"{c.govern_summary} |")
        lines.append("")
        lines.append("逐腹板明细：" + "；".join(
            f"跨{c.span_index}-{POSITION_LABELS.get(c.position, c.position)}"
            f"-{SIDE_LABELS.get(c.side, c.side)}-"
            f"{'顶板' if c.flange == 'top' else '底板'}："
            + "/".join(
                f"腹板{r['web'] + 1} b_i={r['bi']:.3f}, ρ={r['rho']:.4f}, "
                f"b_mi={r['b_mi']:.3f}" for r in c.rows)
            for c in self.cases))
        lines.append("")
        lines.append("边界：" + _BOUNDARY_TEXT)
        return "\n".join(lines)

    def to_blocks(self) -> list[dict[str, object]]:
        """转成 ``report_3d.Report`` 同构的块列表。"""
        blocks: list[dict[str, object]] = [
            {"type": "h1", "text": "箱梁翼缘有效宽度（剪力滞）可审查表 · JTG 3362-2018 §4.3.4"},
            {"type": "p", "text": (
                "本附录由 opt-in 剪力滞有效宽度层生成，只按 §4.3.4 给出箱梁腹板两侧"
                "上、下翼缘的有效宽度 b_mi = ρ·b_i 与设计辅助比值，不接回求解、"
                "不改 A/IY/IZ/It，也不替代板梁耦合或局部应力分析。")},
            {"type": "p", "text": (
                f"截面：{self.section_label}；体系："
                f"{SYSTEM_LABELS.get(self.system, self.system)}；"
                f"计算跨径：{', '.join(f'{s:.3f} m' for s in self.spans)}。")},
        ]
        if self.strips.get("approx_note"):
            blocks.append({"type": "note", "text": str(self.strips["approx_note"])})
        for c in self.cases:
            li_used = c.li_support if c.position != "mid" else c.li
            blocks.append({"type": "h2", "text": (
                f"第 {c.span_index} 跨 · {POSITION_LABELS.get(c.position, c.position)} · "
                f"{SIDE_LABELS.get(c.side, c.side)} · "
                f"{'顶板' if c.flange == 'top' else '底板'}"
                f"（l={c.l:.3f} m，l_i 跨中={c.li:.3f} m，l_i 工况={li_used:.3f} m）")})
            blocks.append({"type": "bullets", "items": [
                f"有效宽度合计：b_eff={c.b_eff_total:.4f} m / B={c.B:.4f} m，"
                f"比值 {c.ratio:.4f}；控制口径：{c.govern_summary}。",
                "逐腹板（b_i / ρ / b_mi）：" + "；".join(
                    f"腹板{r['web'] + 1} {r['bi']:.4f} / {r['rho']:.4f} / "
                    f"{r['b_mi']:.4f} m（{_GOVERN_LABELS.get(r['govern'], r['govern'])}）"
                    for r in c.rows),
                (f"过渡段 x={c.x:.4f} m，c=0.1l={c.c:.4f} m，"
                 f"插值比例 t={c.rows[0].get('t', 1.0):.4f}；"
                 if c.position == "transition" else "")
                + ("相邻跨信息不足，支点理论跨径已降级为跨中值（如实标注）。"
                   if c.degraded else "理论跨径按 §4.3.4 表 4.3.4 取值。"),
            ]})
        blocks.append({"type": "note", "text": _BOUNDARY_TEXT})
        return blocks


_BOUNDARY_TEXT = (
    "边界：本表仅为 JTG 3362-2018 §4.3.4 翼缘有效宽度设计辅助量；"
    "ρ>1 或 h ≥ b_i/0.3 时截到实际宽，b_i/l_i>0.25 超出公式适用范围则整章拒绝。"
    "不含板梁耦合、剪力滞沿宽分布、畸变扭转与局部应力，不升格能力矩阵为 Y。")


def _case(section_h: float, strips: dict[str, Any], flange: str,
          *, span_index: int, position: str, side: str, l: float,
          system: str,
          mid_system: str, l_left: float | None, l_right: float | None,
          x: float) -> SpanCase:
    bi_values = strips[flange]
    B = strips["B_top" if flange == "top" else "B_bot"]
    li_mid = slj.theoretical_span(l, system=mid_system,
                                  l_left=l_left, l_right=l_right)
    degraded = False
    if position == "transition":
        rows = []
        li_sup = c = 0.0
        zone = ""
        for web, bi in enumerate(bi_values):
            r = slj.effective_width_along_span(
                bi, l=l, system=mid_system, x=x, l_left=l_left, l_right=l_right,
                h=section_h, support_system=system)
            rows.append(dict(web=web, bi=r["bi"], li=r["li"], r=r["r"],
                             li_support=r["li_support"], rho=r["rho"],
                             b_mi=r["b_mi"], govern=r["govern"],
                             zone=r["zone"], t=r["t"]))
            li_sup, c, zone = r["li_support"], r["c"], r["zone"]
            degraded = degraded or bool(r["support_span_degraded"])
    else:
        if position == "mid":
            li = li_mid
            zone = slj.ZONE_MID
            li_sup = li_mid
        else:
            li = slj.theoretical_span(l, system=system,
                                      l_left=l_left, l_right=l_right)
            li_sup = li
            zone = slj.ZONE_SUPPORT
        rows = []
        for web, bi in enumerate(bi_values):
            r = slj.effective_width(bi, li, zone=zone, h=section_h)
            rows.append(dict(web=web, bi=r["bi"], li=r["li"], r=r["r"],
                             rho=r["rho"], b_mi=r["b_mi"],
                             govern=r["govern"], zone=r["zone"]))
        c = 0.1 * l
    b_eff = sum(float(r["b_mi"]) for r in rows)
    return SpanCase(span_index=span_index, position=position, side=side,
                    system=system,
                    l=l, li=li_mid, li_support=li_sup, x=x, c=c, zone=zone,
                    flange=flange, B=B, rows=tuple(rows),
                    b_eff_total=b_eff, ratio=b_eff / B, degraded=degraded)


def build_shear_lag_report(
    section: Any, *, spans: Sequence[float], system: str = "continuous",
    positions: Sequence[str] = ("mid", "support", "transition"),
    x_fraction: float = 1.0, flange: str = "both",
    section_label: str = "箱梁截面",
) -> ShearLagReport:
    """组装 JTG 3362 §4.3.4 有效宽度可审查报告。

    ``spans`` 为逐跨计算跨径（m）；``system`` 取 ``simple`` / ``cantilever`` /
    ``continuous``。``positions`` 可取 ``mid`` / ``support`` / ``transition``；
    ``mid`` 每跨一条，``support`` / ``transition`` 同时输出左右端各一条（含
    ``side=left/right``），内部支点显式使用相邻两跨。
    ``x_fraction`` ∈ (0, 1] 表示过渡段取 ``x = x_fraction · 0.1l``。
    ``flange`` 取 ``both`` / ``top`` / ``bottom``。
    """
    if system not in _ALLOWED_SYSTEMS:
        raise ValueError("未知结构体系 %r，允许：%s" % (system, ", ".join(_ALLOWED_SYSTEMS)))
    span_vals = tuple(_f(s, "spans") for s in spans)
    if not span_vals or any(s <= 0 for s in span_vals):
        raise ValueError("spans 必须为非空正跨径序列")
    if system in ("simple", "cantilever") and len(span_vals) != 1:
        raise ValueError("简支 / 悬臂体系只接受单跨；多跨请用 continuous")
    pos_vals = tuple(positions)
    if not pos_vals or any(p not in _ALLOWED_POSITIONS for p in pos_vals):
        raise ValueError("positions 只能包含 %s 且非空" % ", ".join(_ALLOWED_POSITIONS))
    xf = _f(x_fraction, "x_fraction")
    if not (0.0 < xf <= 1.0):
        raise ValueError("x_fraction 必须落在 (0, 1]")
    if flange not in ("both", "top", "bottom"):
        raise ValueError("flange 必须为 both / top / bottom")

    strips = flange_strips_from_section(section)
    flanges = ("top", "bottom") if flange == "both" else (flange,)
    cases: list[SpanCase] = []
    n_span = len(span_vals)
    for i, l in enumerate(span_vals):
        if system == "continuous":
            mid_sys = "continuous_end" if (i == 0 or i == n_span - 1) \
                else "continuous_mid"
        else:
            mid_sys = system
        for pos in pos_vals:
            variants: list[tuple[str, str, float | None, float | None]] = []
            if pos == "mid":
                variants.append(("", mid_sys, None, None))
            else:
                for side in ("left", "right"):
                    if system != "continuous":
                        sup_sys, l_left, l_right = mid_sys, None, None
                    elif side == "left":
                        if i == 0:
                            sup_sys, l_left, l_right = "continuous_end", None, None
                        else:
                            sup_sys = "continuous_support"
                            l_left, l_right = span_vals[i - 1], l
                    else:
                        if i == n_span - 1:
                            sup_sys, l_left, l_right = "continuous_end", None, None
                        else:
                            sup_sys = "continuous_support"
                            l_left, l_right = l, span_vals[i + 1]
                    variants.append((side, sup_sys, l_left, l_right))
            x = xf * 0.1 * l if pos == "transition" else 0.0
            for side, sup_sys, l_left, l_right in variants:
                for fl in flanges:
                    cases.append(_case(
                        strips["h"], strips, fl, span_index=i + 1,
                        position=pos, side=side, l=l, system=sup_sys,
                        mid_system=mid_sys, l_left=l_left, l_right=l_right,
                        x=x))
    return ShearLagReport(strips=strips, spans=span_vals, system=system,
                          cases=tuple(cases), section_label=section_label)


def as_report(obj: ShearLagReport | dict[str, Any] | None) -> ShearLagReport | None:
    """把 ``ShearLagReport`` 或其 ``to_dict()`` 归一成报告对象。"""
    if obj is None:
        return None
    if isinstance(obj, ShearLagReport):
        return obj
    if isinstance(obj, dict) and isinstance(obj.get("cases"), list):
        cases = tuple(
            c if isinstance(c, SpanCase) else SpanCase(**{
                k: (c.get("side", "") if k == "side" else
                    tuple(c[k]) if k == "rows" else c[k])
                for k in ("span_index", "position", "side", "system", "l", "li",
                          "li_support", "x", "c", "zone", "flange", "B",
                          "rows", "b_eff_total", "ratio", "degraded")
                if k in c or k == "side"})
            for c in obj["cases"])
        return ShearLagReport(
            strips=dict(obj.get("strips") or {}),
            spans=tuple(obj.get("spans") or ()),
            system=str(obj.get("system") or "continuous"),
            cases=cases,
            section_label=str(obj.get("section_label") or "箱梁截面"))
    return None
