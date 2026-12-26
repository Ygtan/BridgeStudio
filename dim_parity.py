#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""dim_parity.py —— 2D / 3D 平行差异显式诊断与 opt-in 对齐守卫。

背景（外部第三方审核建设性意见第三条）
------------------------------------
2D 与 3D 是两套平行产品：平面约定、重力默认、索单元物理、重复编号守卫、
阶段荷载语义都不一致。继续按桥型堆建造器，会把这些差异固化进计算书。
本模块**不重算力学、不改内核、不改任何默认 .dat 与报告**，只做三件事：

1. 静态读取同一工程的 2D 与 3D ``.dat`` 文本，逐项给出五类差异的诊断
   （``aligned`` / ``differs`` / ``requires_opt_in`` / ``invalid_input``）、
   2D 与 3D 各自口径、对结果的影响与显式对齐建议；
2. 提供 opt-in 严格守卫 ``require_aligned()``：仅当调用方显式打开
   ``strict=True`` 时，对高危差异（重力默认不一致、索单元物理不一致、
   输入身份违规）抛出中文 ``ParityViolation``，阻止跨维度直接引用数值；
3. 提供 ``ParityReport.to_blocks()`` / ``to_markdown()``，供 opt-in 计算书
   附录与工作台显示差异清单，避免把 2D/3D 差异静默固化进结论。

**这里不宣称 2D≡3D**：平面约定与 Z-up 属结构性差异，只作显式提示，
不提供“一键对齐”数值变换；重力与索单元只给显式输入口径与开关建议。
"""
from __future__ import annotations

import math
import re
from dataclasses import dataclass
from typing import Any

TOPICS: tuple[str, ...] = (
    "input_identity",
    "gravity_default",
    "cable_physics",
    "plane_convention",
    "stage_load_semantics",
)
HIGH_RISK_TOPICS: frozenset[str] = frozenset(
    {"input_identity", "gravity_default", "cable_physics"})
STATUS_LABELS: dict[str, str] = {
    "aligned": "已对齐",
    "differs": "存在差异",
    "requires_opt_in": "需显式 opt-in 通道",
    "invalid_input": "输入违规（内核将非零退出）",
}
DO_LIMIT = 100000
_DO_HEAD = re.compile(r"^\*DO(?:\s|$)", re.I)


class ParityViolation(ValueError):
    """opt-in 严格模式下发现高危 2D/3D 口径差异。"""


@dataclass(frozen=True)
class ParityItem:
    topic: str
    status: str
    basis: str
    detail_2d: str
    detail_3d: str
    impact: str
    alignment: str

    def to_dict(self) -> dict[str, str]:
        return {
            "topic": self.topic, "status": self.status,
            "status_label": STATUS_LABELS.get(self.status, self.status),
            "basis": self.basis,
            "detail_2d": self.detail_2d, "detail_3d": self.detail_3d,
            "impact": self.impact, "alignment": self.alignment,
        }


@dataclass(frozen=True)
class ParityReport:
    items: tuple[ParityItem, ...]

    def by_topic(self, topic: str) -> ParityItem:
        for it in self.items:
            if it.topic == topic:
                return it
        raise KeyError(topic)

    def blocking(self) -> tuple[ParityItem, ...]:
        return tuple(it for it in self.items
                     if it.status in ("differs", "requires_opt_in",
                                      "invalid_input"))

    def high_risk(self) -> tuple[ParityItem, ...]:
        return tuple(it for it in self.blocking()
                     if it.topic in HIGH_RISK_TOPICS)

    def to_dict(self) -> dict[str, object]:
        return {
            "items": [it.to_dict() for it in self.items],
            "blocking_topics": [it.topic for it in self.blocking()],
            "high_risk_topics": [it.topic for it in self.high_risk()],
        }

    def to_markdown(self) -> str:
        lines = ["## 2D / 3D 平行差异显式诊断（opt-in）", ""]
        lines.append("| 主题 | 状态 | 2D 口径 | 3D 口径 | 对齐建议 |")
        lines.append("|---|---|---|---|---|")
        for it in self.items:
            lines.append("| {topic} | {status} | {d2} | {d3} | {align} |".format(
                topic=it.topic,
                status=STATUS_LABELS.get(it.status, it.status),
                d2=it.detail_2d.replace("|", "/"),
                d3=it.detail_3d.replace("|", "/"),
                align=it.alignment.replace("|", "/")))
        lines.append("")
        lines.append("判据与影响：" + "；".join(
            f"{it.topic}（{it.basis} → {it.impact}）" for it in self.items))
        return "\n".join(lines)

    def to_blocks(self) -> list[dict[str, object]]:
        """转成 ``report_3d.Report`` / ``report_2d.Report`` 同构的块列表。"""
        blocks: list[dict[str, object]] = [
            {"type": "h1", "text": "2D / 3D 平行差异显式诊断（opt-in）"},
            {"type": "p", "text": (
                "本附录由 opt-in 口径差异守卫生成，仅静态核对同一工程的 2D 与 "
                "3D 输入文本，不重算力学、不改变上述结果。跨维度引用数值前须逐项"
                "核对下列差异；「已对齐」不表示 2D≡3D。")},
        ]
        for it in self.items:
            blocks.append({"type": "h2", "text": (
                f"{it.topic} · {STATUS_LABELS.get(it.status, it.status)}")})
            blocks.append({"type": "bullets", "items": [
                f"判据：{it.basis}",
                f"2D：{it.detail_2d}",
                f"3D：{it.detail_3d}",
                f"影响：{it.impact}",
                f"对齐建议：{it.alignment}",
            ]})
        return blocks


def as_report(obj: ParityReport | dict[str, Any] | None) -> ParityReport | None:
    """把 ``ParityReport`` 或其 ``to_dict()`` 结果归一成报告对象。"""
    if obj is None:
        return None
    if isinstance(obj, ParityReport):
        return obj
    if isinstance(obj, dict) and isinstance(obj.get("items"), list):
        keys = ("topic", "status", "basis", "detail_2d", "detail_3d",
                "impact", "alignment")
        items = tuple(
            it if isinstance(it, ParityItem) else
            ParityItem(**{k: it[k] for k in keys if k in it})
            for it in obj["items"])
        return ParityReport(items=items)
    raise TypeError("parity_report 必须是 ParityReport 或含 items 的字典")


def require_aligned(report: ParityReport, *, strict: bool = False) -> list[str]:
    """返回高危差异说明；``strict=True`` 时抛 :class:`ParityViolation`。

    默认 ``strict=False`` 只返回说明，不拦截；opt-in 严格模式用于禁止把
    未对齐的 2D/3D 数值直接写进同一张对照表或同一份施工图结论。
    """
    msgs = [f"{it.topic}：{it.impact}（{it.alignment}）"
            for it in report.high_risk()]
    if strict and msgs:
        raise ParityViolation("2D/3D 高危口径差异未对齐：" + "；".join(msgs))
    return msgs


def _split_sections(text: str) -> list[tuple[str, list[str]]]:
    """把 .dat 切成 (段名, 数据行) 序列，忽略注释与空行。"""
    out: list[tuple[str, list[str]]] = []
    section = ""
    buf: list[str] = []
    for raw in text.splitlines():
        line = raw.split("!", 1)[0].strip()
        if not line:
            continue
        head = line.split(None, 1)[0].upper()
        if line.startswith("*"):
            if buf:
                out.append((section, buf))
                buf = []
            section = head
            # 段头可同行携带参数（如 *ELEMENT, TYPE=... / *EN 1 ...）
            if len(line) > len(head):
                rest = line[len(head):].lstrip().lstrip(",").strip()
                if rest:
                    buf.append(rest)
            continue
        buf.append(line)
    if buf:
        out.append((section, buf))
    return out


def _floats(line: str) -> list[float]:
    vals: list[float] = []
    for tok in re.split(r"[\s,=]+", line):
        try:
            vals.append(float(tok))
        except ValueError:
            continue
    return vals


def _scan_dat(text: str, dimension: str) -> dict[str, object]:
    """静态扫描 .dat，只提取口径诊断所需的事实，不解析全部力学语义。"""
    sections = _split_sections(text)
    nodes: dict[int, tuple[float, ...]] = {}
    dup_nodes: list[int] = []
    nonfinite = 0
    for sec, lines in sections:
        if sec != "*NODE":
            continue
        for line in lines:
            toks = re.split(r"[\s,]+", line.strip())
            if len(toks) < (4 if dimension == "3d" else 3):
                continue
            try:
                nid = int(float(toks[0]))
                coords = tuple(float(x) for x in toks[1:4 if dimension == "3d" else 3])
            except ValueError:
                continue
            if any(not math.isfinite(x) for x in coords):
                nonfinite += 1
            if nid in nodes:
                dup_nodes.append(nid)
            nodes[nid] = coords

    # 单元类型：旧式 *ELEMENT 用模板 TYPE=，现代 *EN 用 *TYPE 或行内 TYPE=
    legacy_type = ""
    active_type = ""
    elements: dict[int, str] = {}
    dup_elems: list[int] = []
    for sec, lines in sections:
        if sec == "*ELEMENT":
            m = re.search(r"TYPE\s*=\s*([A-Za-z0-9_]+)", " ".join(lines), re.I)
            if m:
                legacy_type = m.group(1).upper()
        elif sec == "*TYPE":
            for line in lines:
                toks = re.split(r"[\s,]+", line.strip())
                if toks and toks[0]:
                    active_type = toks[0].upper()
        elif sec in ("*ELEMENT", "*EN"):
            for line in lines:
                toks = re.split(r"[\s,]+", line.strip())
                if not toks:
                    continue
                try:
                    eid = int(float(toks[0]))
                except ValueError:
                    continue
                m = re.search(r"TYPE\s*=\s*([A-Za-z0-9_]+)", line, re.I)
                kind = (m.group(1).upper() if m else
                        (legacy_type if sec == "*ELEMENT" else active_type))
                # 形如 "1 TRUSS 2 3" 的内联类型
                if not m and len(toks) > 2 and toks[1].upper() in (
                        "BEAM", "TRUSS", "CABLE", "STRUT", "FRAME"):
                    kind = toks[1].upper()
                if eid in elements:
                    dup_elems.append(eid)
                elements[eid] = kind

    # 竖向重力分量：2D 取 gy（第 2 个），3D 取 gz（第 3 个）。
    gravity: tuple[float, ...] | None = None
    for sec, lines in sections:
        if sec == "*GRAVITY" and lines:
            vals = _floats(lines[0])
            if vals:
                idx = 2 if dimension == "3d" else 1
                gravity = (vals[idx] if len(vals) > idx else vals[-1],)
                break

    do_bad = 0
    do_lines = 0
    for raw in text.splitlines():
        line = raw.split("!", 1)[0].strip()
        if not _DO_HEAD.match(line):
            continue
        do_lines += 1
        toks = re.split(r"[\s,]+", line.strip())
        if len(toks) < 4:
            do_bad += 1
            continue
        try:
            lo, hi = int(float(toks[2])), int(float(toks[3]))
        except ValueError:
            do_bad += 1
            continue
        if hi < lo or hi - lo + 1 > DO_LIMIT:
            do_bad += 1

    cable_count = sum(1 for k in elements.values() if "CABLE" in k)
    if not cable_count:
        for sec, lines in sections:
            if sec != "*ET":
                continue
            for line in lines:
                toks = re.split(r"[\s,]+", line.strip())
                if len(toks) >= 2 and "CABLE" in toks[1].upper():
                    cable_count = 1
                    break
    stage_secs = sorted({sec for sec, _ in sections if sec.startswith("*STAGE")})
    return {
        "dimension": dimension,
        "nodes": nodes,
        "dup_nodes": dup_nodes,
        "dup_elems": dup_elems,
        "nonfinite": nonfinite,
        "elements": elements,
        "gravity": gravity,
        "cable_count": cable_count,
        "tension_only": "*CABLE_TENSION_ONLY" in text.upper(),
        "nonlinear": "*NONLINEAR" in text.upper(),
        "stage_sections": stage_secs,
        "do_lines": do_lines,
        "do_bad": do_bad,
    }


def diagnose(dat_2d: str, dat_3d: str) -> ParityReport:
    """静态诊断同一工程 2D 与 3D 两份 ``.dat`` 的口径差异。"""
    a = _scan_dat(dat_2d, "2d")
    b = _scan_dat(dat_3d, "3d")
    items: list[ParityItem] = []

    # 1) 输入身份守卫（已对齐；静态扫描发现违规则显式标红）
    bad = (a["dup_nodes"] or b["dup_nodes"] or a["dup_elems"]
           or b["dup_elems"] or a["nonfinite"] or b["nonfinite"]
           or a["do_bad"] or b["do_bad"])
    detail = (f"重复节点 {len(a['dup_nodes'])} / 重复单元 {len(a['dup_elems'])} / "
              f"非有限 {a['nonfinite']} / *DO 非法 {a['do_bad']}")
    detail3 = (f"重复节点 {len(b['dup_nodes'])} / 重复单元 {len(b['dup_elems'])} / "
               f"非有限 {b['nonfinite']} / *DO 非法 {b['do_bad']}")
    items.append(ParityItem(
        topic="input_identity",
        status="invalid_input" if bad else "aligned",
        basis="2D/3D 内核均对重复节点/单元、非有限坐标、*DO 次数上限与语法错误非零退出",
        detail_2d=detail, detail_3d=detail3,
        impact="非法输入会导致结果不可比；内核守卫已拒绝" if bad else "两份输入均通过静态身份扫描",
        alignment="修正非法输入后重跑；不得以退出码 0 的旧结果继续对比",
    ))

    # 2) 重力默认（2D gy=-9.81 vs 3D g=(0,0,0)）
    g2, g3 = a["gravity"], b["gravity"]
    g2_txt = ("未显式写 *GRAVITY（内核默认 gy=-9.81）" if g2 is None
              else f"*GRAVITY gy={g2[0]:g}")
    g3_txt = ("未显式写 *GRAVITY（内核默认 g=(0,0,0)）" if g3 is None
              else f"*GRAVITY gz={g3[0]:g}")
    g_ok = (g2 is not None and g3 is not None
            and math.isclose(g2[0], g3[0], rel_tol=1e-12, abs_tol=1e-12))
    items.append(ParityItem(
        topic="gravity_default",
        status="aligned" if g_ok else "differs",
        basis="2D 内核 gy 默认 -9.81；3D 内核 g 默认零向量，必须显式 *GRAVITY",
        detail_2d=g2_txt, detail_3d=g3_txt,
        impact=("显式重力一致" if g_ok else
                "同一套「自重」在两套内核含义不同，位移/内力/反力不可直接对比"),
        alignment="两份 .dat 显式写同一重力值（2D *GRAVITY 0 -9.81 ↔ 3D *GRAVITY 0 0 -9.81）"
                  "或显式均置零；strict 模式拒绝未显式声明的算例",
    ))

    # 3) 索单元物理
    c2, c3 = int(a["cable_count"]), int(b["cable_count"])
    t3, nl2 = bool(b["tension_only"]), bool(a["nonlinear"])
    if c2 == 0 and c3 == 0:
        c_stat = "aligned"
        c_imp = "两份模型均无 CABLE 单元，不涉及索物理差异"
    elif t3 and (nl2 or c2 == 0):
        c_stat = "requires_opt_in"
        c_imp = "3D 已启用只受拉活动集，2D 线性路径仍须显式声明或走非线性"
    else:
        c_stat = "differs"
        c_imp = ("2D 线性 CABLE 按线弹性杆、3D 线性 CABLE 按可压 TRUSS，"
                 "索受压区刚度与内力重分配不一致")
    items.append(ParityItem(
        topic="cable_physics",
        status=c_stat,
        basis="2D 线性把 CABLE 当线弹性杆（非线性有单向激活）；3D 线性默认可压 TRUSS，"
              "opt-in *CABLE_TENSION_ONLY 活动集退出受压",
        detail_2d=f"CABLE 单元 {c2}；非线性段={'有' if nl2 else '无'}",
        detail_3d=f"CABLE 单元 {c3}；*CABLE_TENSION_ONLY={'有' if t3 else '无'}",
        impact=c_imp,
        alignment="3D 显式启用 *CABLE_TENSION_ONLY 且 2D 走非线性/只受拉，"
                  "或在报告中如实写明「按可压桁架计算」，不得当作只受拉索结论",
    ))

    # 4) 平面与坐标约定（结构性别，只能显式提示）
    y2 = [p[1] for p in a["nodes"].values()]
    z3 = [p[2] for p in b["nodes"].values()]
    items.append(ParityItem(
        topic="plane_convention",
        status="differs",
        basis="2D 为 x-y 平面（y 竖向）；3D 为 x-y 水平 + z 竖向（Z-up 硬编码 G19），"
              "竖柱局部轴与 Midas 差 −90°（G16）",
        detail_2d=(f"节点 {len(a['nodes'])}；y 范围 "
                   f"{min(y2):.3g}~{max(y2):.3g}" if y2 else "无节点"),
        detail_3d=(f"节点 {len(b['nodes'])}；z 范围 "
                   f"{min(z3):.3g}~{max(z3):.3g}" if z3 else "无节点"),
        impact="跨维度映射固定 2D y ↔ 3D z；含竖向不等惯矩构件或 Y-up 模型时位移可差数倍",
        alignment="不提供自动变换：逐模型核对局部轴与竖向约定，禁止把 2D/3D 数值当同一模型互校",
    ))

    # 5) 阶段荷载语义
    s2, s3 = list(a["stage_sections"]), list(b["stage_sections"])
    st_stat = "aligned" if (not s2 and not s3) else (
        "differs" if bool(s2) != bool(s3) else "requires_opt_in")
    items.append(ParityItem(
        topic="stage_load_semantics",
        status=st_stat,
        basis="2D 卸荷只作用于累计阶段均布荷载；3D 阶段仅 NODE/DOF 卸荷、"
              "阶段模型拒绝顶层 *GRAVITY/*SELF_WEIGHT（改用 *STAGE_*）",
        detail_2d=("无阶段段" if not s2 else "、".join(s2)),
        detail_3d=("无阶段段" if not s3 else "、".join(s3)),
        impact=("不涉及阶段荷载" if st_stat == "aligned" else
                "阶段激活/卸荷/温度/重力通道口径不同，阶段内力不能跨维度直接引用"),
        alignment="按 §7.2 / §7.6 与工程状态第 167/171 条逐项核对阶段段；"
                  "跨维度仅比较成桥态同口径子集",
    ))
    return ParityReport(items=tuple(items))
