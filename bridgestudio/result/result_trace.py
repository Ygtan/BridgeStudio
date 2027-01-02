"""B-8 控制结果血缘统一契约（与 B-6 阶段预应力 / B-7 并发车辆共用）。

评审要求：「每个控制结果能定位到阶段、工况/组合、车辆位置、单元/截面、
端部和应力纤维；列出所用规范版本、未验项和假设。只有完整输入且所有要求项
已判断，才生成『校核完成』结论。」

本模块不重算力学，只把已有结果按统一血缘模式绑定并**诚实判定完整性**：
缺少车辆位置、纤维、分项损失或规范条款时进入 ``unverified``，结论一律
「未校核完成」，绝不把信息项或缺失项写成通过。
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable, Mapping

TRACE_SCHEMA = "bridgestudio.control_trace"
SOURCE_2D = "Solve2DResult.psc_closed_loop"
SOURCE_2D_CRACK = "Solve2DResult.crack_width"
SOURCE_2D_ANTICRACK = "Solve2DResult.crack_resistance"
SOURCE_2D_SHEAR_ANTICRACK = "Solve2DResult.shear_crack"
SOURCE_2D_FATIGUE = "Solve2DResult.fatigue"
SOURCE_CABLE_3D = "SolveResult.cables"
SOURCE_STAGE_CABLE = "SolveResult.stage_cables"
TRACE_VERSION = 1

CONCLUSION_COMPLETE = "校核完成"
CONCLUSION_INCOMPLETE = "未校核完成"
CONCLUSION_NOT_APPLICABLE = "不适用"
CONCLUSION_INFO = "仅说明"

VALID_STATUS = frozenset({"pass", "warning", "fail", "info",
                          "not_checked", "not_applicable"})
ID_SAFE = re.compile(r"[^A-Za-z0-9_.:-]+")


def _finite(v: Any) -> bool:
    try:
        x = float(v)
    except (TypeError, ValueError):
        return False
    return math.isfinite(x)


def _clean(s: Any) -> str:
    return str(s or "").strip()


@dataclass
class ControlTrace:
    """一条控制结果的可审查血缘。"""
    check_name: str
    status: str = "not_checked"
    location: dict[str, Any] = field(default_factory=dict)
    code_version: str = ""
    code_clause: str = ""
    parameter_sources: list[dict[str, Any]] = field(default_factory=list)
    value: float | None = None
    limit: float | None = None
    unit: str = ""
    detail: str = ""
    assumptions: list[str] = field(default_factory=list)
    unverified: list[str] = field(default_factory=list)
    source: str = ""
    required_location: tuple[str, ...] = (
        "stage", "load_case", "element", "end", "fiber")
    require_code: bool = True

    def __post_init__(self) -> None:
        if self.status not in VALID_STATUS:
            raise ValueError(f"未知控制结论状态：{self.status!r}")
        if not _clean(self.check_name):
            raise ValueError("控制结果缺少 check_name")
        for label, val in (("value", self.value), ("limit", self.limit)):
            if val is not None and not _finite(val):
                raise ValueError(f"{label} 必须是有限数")

    @property
    def control_id(self) -> str:
        loc = ".".join(f"{k}={self.location.get(k)}"
                       for k in sorted(self.location)
                       if self.location.get(k) not in (None, ""))
        raw = f"{self.check_name}|{self.code_clause}|{loc}"
        return ID_SAFE.sub("_", raw)[:180]

    def completeness(self) -> tuple[str, list[str]]:
        """返回 (complete/incomplete/not_applicable, 缺口清单)。"""
        missing = [k for k in self.required_location
                   if self.location.get(k) in (None, "", {})]
        unverified = list(self.unverified)
        if self.status in ("pass", "warning", "fail") and self.require_code:
            if not _clean(self.code_version):
                unverified.append("缺少规范版本")
            if not _clean(self.code_clause):
                unverified.append("缺少规范条款")
            if not self.parameter_sources:
                unverified.append("缺少参数来源")
        if self.status == "not_checked":
            unverified.append("控制结果尚未判断")
        complete = (not missing and not unverified
                    and self.status in ("pass", "warning", "fail"))
        return ("complete" if complete else "incomplete",
                missing + unverified)

    @property
    def conclusion(self) -> str:
        if self.status == "not_applicable":
            return CONCLUSION_NOT_APPLICABLE
        if self.status == "info":
            return CONCLUSION_INFO
        state, _ = self.completeness()
        return CONCLUSION_COMPLETE if state == "complete" else CONCLUSION_INCOMPLETE

    def to_dict(self) -> dict[str, Any]:
        state, gaps = self.completeness()
        return {
            "schema": TRACE_SCHEMA, "schema_version": TRACE_VERSION,
            "control_id": self.control_id,
            "check_name": self.check_name,
            "status": self.status,
            "conclusion": self.conclusion,
            "completeness": state,
            "gaps": gaps,
            "location": dict(self.location),
            "code_version": self.code_version,
            "code_clause": self.code_clause,
            "parameter_sources": [dict(x) for x in self.parameter_sources],
            "value": self.value, "limit": self.limit, "unit": self.unit,
            "detail": self.detail,
            "assumptions": list(self.assumptions),
            "unverified": list(self.unverified),
            "source": self.source,
        }

    def to_markdown_row(self) -> str:
        d = self.to_dict()
        loc = " / ".join(f"{k}={v}" for k, v in d["location"].items()
                         if v not in (None, "", {}))
        return (f"| {self.check_name} | {d['conclusion']} | "
                f"{self.code_version} {self.code_clause} | {loc} | "
                f"{'；'.join(d['gaps']) or '—'} |")


def bundle(traces: Iterable[ControlTrace], *,
           code_version: str = "") -> dict[str, Any]:
    """把一组控制血缘汇总为可写入结果 JSON / 计算书的审计包。"""
    items = [t.to_dict() for t in traces]
    by_status: dict[str, int] = {}
    by_conclusion: dict[str, int] = {}
    for it in items:
        by_status[it["status"]] = by_status.get(it["status"], 0) + 1
        by_conclusion[it["conclusion"]] = by_conclusion.get(it["conclusion"], 0) + 1
    ready = bool(items) and all(it["conclusion"] in (
        CONCLUSION_COMPLETE, CONCLUSION_NOT_APPLICABLE, CONCLUSION_INFO)
        for it in items)
    return {
        "schema": TRACE_SCHEMA, "schema_version": TRACE_VERSION,
        "code_version": code_version,
        "ready_for_conclusion": ready,
        "counts": {"status": by_status, "conclusion": by_conclusion},
        "traces": items,
    }


def derive_traces_from_result(res: Any) -> list[ControlTrace]:
    """从真实 ``SolveResult`` 字段自动派生 B-8 控制血缘。

    只消费内核已产出的阶段预应力状态表与并发车辆状态，不重算力学、
    不虚构车辆轮位或应力纤维：若结果没有分项损失 / 混凝土阶段应力 /
    次内力分离 / 轮位 / 纤维，对应条目照实进入 ``unverified``，
    结论为「未校核完成」。调用方可另行提供这些字段以补齐血缘。
    B-6a：分项损失先经 ``psc_stage_timeline.evaluate`` 同源互核后才交给
    ``psc_stage_traces``，坏行/缺项一律不冒充完整分项追溯。
    B-6 内核主线：``stage_prestress_secondary``（SECONDARY=1）逐梁端主/次
    弯矩分离经互核后单独出血缘，明确标注仅预应力等效荷载工况，不冒充全耦合。
    """
    if res is None:
        return []
    out: list[ControlTrace] = []
    # B-8 阶段 5：2D 结果（Solve2DResult.psc_closed_loop）自动派生血缘；
    # 3D 结果没有该字段（getattr 返回 None），链路逐位不变。
    cl2d = getattr(res, "psc_closed_loop", None)
    if isinstance(cl2d, Mapping) and (cl2d.get("stages") or cl2d.get("unverified")):
        out.extend(psc_closed_loop_traces_2d(cl2d))
    # B-8 阶段 7：2D 裂缝宽度验算（opt-in）自动派生；仅在有逐梁端 rows 的
    # 终态（ok / fail）时产出，not_requested / refused / not_applicable 不产。
    cw2d = getattr(res, "crack_width", None)
    if isinstance(cw2d, Mapping) and cw2d.get("rows"):
        out.extend(crack_width_traces_2d(cw2d))
    # B-8 阶段 10：2D 正截面抗裂（opt-in，含全预应力 / A 类 / B 类）自动派生；
    # 只有产出逐梁端 rows 时才生成（refused / not_requested / not_applicable
    # 不产）。
    cr2d = getattr(res, "crack_resistance", None)
    if isinstance(cr2d, Mapping) and cr2d.get("rows"):
        out.extend(crack_resistance_traces_2d(cr2d))
    # B-8 阶段 11：2D 斜截面抗裂（opt-in）自动派生；只有产出逐梁端 rows 时
    # 才生成（refused / not_requested / not_applicable 不产）。
    sc2d = getattr(res, "shear_crack", None)
    if isinstance(sc2d, Mapping) and sc2d.get("rows"):
        out.extend(shear_crack_traces_2d(sc2d))
    # B-8 阶段 9：2D 疲劳通道（opt-in）自动派生；仅「已判定」条目（显式
    # 许用应力幅对照 / Miner 累积损伤）产出，stress_range_only 不产。
    ftg2d = getattr(res, "fatigue", None)
    if isinstance(ftg2d, Mapping):
        out.extend(fatigue_traces_2d(ftg2d))
    # B-8 阶段 8：索承成桥态逐索（斜拉/悬索 [CABLE] 段）与施工阶段逐索。
    cbl = getattr(res, "cables", None)
    if isinstance(cbl, list) and cbl:
        out.extend(cable_completion_traces(
            cbl, getattr(res, "cable_length", None)))
    stc = getattr(res, "stage_cables", None)
    if isinstance(stc, dict) and stc:
        out.extend(stage_cable_traces(stc))
    pstate = getattr(res, "stage_prestress_state", None)
    if isinstance(pstate, Mapping):
        import psc_stage_timeline
        tl = psc_stage_timeline.evaluate(res)
        out.extend(psc_stage_traces(
            pstate,
            loss_components=(getattr(res, "psc_loss_components", None)
                             or psc_stage_timeline.loss_components_map(tl)),
            concrete_stress=(getattr(res, "psc_concrete_stress", None)
                             or psc_stage_timeline.concrete_stress_map(tl)),
            secondary_moment=(getattr(res, "psc_secondary_moment", None)
                              or psc_stage_timeline.secondary_moment_map(tl))))
    sec = getattr(res, "stage_prestress_secondary", None)
    if isinstance(sec, Mapping) and sec.get("rows"):
        import psc_secondary_3d
        rows = list(sec["rows"])
        out.extend(psc_secondary_3d.secondary_traces(
            rows, audit=psc_secondary_3d.audit_secondary_rows(rows)))
    stf = getattr(res, "stage_section_stiffness", None)
    stf_rows = list(stf["rows"]) if isinstance(stf, Mapping) and stf.get("rows") else []
    if stf_rows:
        import psc_section_stiffness_3d
        out.extend(psc_section_stiffness_3d.section_stiffness_traces(
            stf_rows,
            audit=psc_section_stiffness_3d.audit_section_stiffness_rows(stf_rows)))
    bsl = getattr(res, "stage_bond_slip", None)
    if isinstance(bsl, Mapping) and bsl.get("rows"):
        import psc_bond_slip_3d
        brows = list(bsl["rows"])
        out.extend(psc_bond_slip_3d.bond_slip_traces(
            brows,
            section_rows=stf_rows,
            bond_params=getattr(res, "stage_bond_params", None)))
    c3d = getattr(res, "concurrent_3d", None)
    if isinstance(c3d, Mapping):
        out.extend(concurrent_vehicle_traces(
            c3d,
            vehicle_positions=getattr(res, "vehicle_positions", None),
            fiber_detail=getattr(res, "concurrent_fiber_detail", None)))
    scc = getattr(res, "surface_concurrent_combo", None)
    if isinstance(scc, Mapping):
        out.extend(concurrent_surface_traces(
            scc,
            fiber_detail=getattr(res, "concurrent_surface_fiber_detail", None)))
    ccc = getattr(res, "cable_concurrent_combo", None)
    if isinstance(ccc, Mapping):
        out.extend(concurrent_cable_traces(
            ccc,
            fiber_detail=getattr(res, "concurrent_cable_fiber_detail", None)))
    return out


def write_trace_bundle(data: dict[str, Any], path: str | Path) -> Path:
    from artifact_lineage import atomic_write_text
    import json
    return atomic_write_text(
        path, json.dumps(data, ensure_ascii=False, indent=2,
                         allow_nan=False) + "\n")


# ------------------------------------------------------------ B-6：PSC 阶段预应力

def psc_stage_traces(
    state: Mapping[str, Any] | None,
    *,
    code_version: str = "JTG 3362-2018",
    loss_components: Mapping[Any, Any] | None = None,
    concrete_stress: Mapping[Any, Any] | None = None,
    secondary_moment: Mapping[Any, Any] | None = None,
) -> list[ControlTrace]:
    """把内核阶段预应力状态表（``prestress_stage_state``）逐阶段束绑定血缘。

    状态表只证明「张拉/龄期演化状态已由内核算出」；逐阶段 σl1..σl6 分项
    损失、混凝土阶段应力、次内力分离需由调用方显式提供，缺项一律进未验清单。
    """
    state = state or {}
    if str(state.get("status") or "") != "state_ok":
        return []
    rows = state.get("rows") or []
    source = str(state.get("source") or "prestress_stage_state")
    out: list[ControlTrace] = []
    for row in rows:
        if not isinstance(row, Mapping):
            continue
        stage = int(row.get("stage") or 0)
        t_stage = int(row.get("tension_stage") or 0)
        pid = int(row.get("id") or row.get("pid") or 0)
        key = (stage, pid)
        unverified: list[str] = []
        params = [
            {"name": n, "value": row.get(n), "source": source}
            for n in ("SIGMA_CON", "T0", "T", "P", "LOSS", "PE", "SPE", "SL6")
            if row.get(n) is not None
        ]
        if loss_components and key in loss_components:
            params.append({
                "name": "σl1..σl6",
                "value": dict(loss_components[key]),
                "source": "stage_prestress_loss",
            })
        if not loss_components or key not in loss_components:
            unverified.append("逐阶段 σl1..σl6 分项损失未完整追溯")
        if not concrete_stress or key not in concrete_stress:
            unverified.append("混凝土阶段应力未追溯")
        if not secondary_moment or key not in secondary_moment:
            unverified.append("钢束—混凝土协同次内力未分离追溯")
        out.append(ControlTrace(
            check_name=f"PSC阶段预应力状态 STAGE{stage} T{t_stage} P{pid}",
            status="pass",
            location={"stage": stage,
                      "load_case": f"张拉阶段 T{t_stage}",
                      "element": None, "end": None, "fiber": None},
            required_location=("stage", "load_case"),
            code_version=code_version,
            code_clause="JTG 3362-2018 §6.1 / 附录 G（阶段有效预应力）",
            parameter_sources=params,
            value=float(row.get("PE") or 0.0) if _finite(row.get("PE")) else None,
            unit="Pa",
            detail=f"T={row.get('T')}d, LOSS={row.get('LOSS')}, SPE={row.get('SPE')}",
            assumptions=["阶段状态表由内核结果段读取，本层不重算力学"],
            unverified=unverified, source=source,
        ))
    return out


# ------------------------------------------------------------ B-7：并发车辆状态

def concurrent_vehicle_traces(
    concurrent: Mapping[str, Any] | None,
    *,
    vehicle_positions: Mapping[str, Any] | None = None,
    code_version: str = "JTG D60-2015",
    code_clause: str = "JTG D60-2015 §4.3.1（汽车荷载并发组合）",
    fiber_detail: Mapping[Any, Any] | None = None,
) -> list[ControlTrace]:
    """把 ``concurrent_3d`` 完整状态并发设计值绑定车辆位置与截面血缘。

    ``vehicle_positions`` 提供 ``state_id → {lane,x,vehicles}`` 映射；未给
    时控制车辆位置记为未验，绝不虚构轮位。非并发包络路径不得调用本函数。
    """
    concurrent = concurrent or {}
    if str(concurrent.get("status") or "") != "ok":
        return []
    if str(concurrent.get("basis") or "") != "concurrent_state":
        return []
    source = str(concurrent.get("source") or "concurrent_3d")
    positions = vehicle_positions or {}
    sections = concurrent.get("sections") or {}
    out: list[ControlTrace] = []
    for sec_key, by_rule in sections.items():
        if isinstance(sec_key, (tuple, list)) and len(sec_key) >= 2:
            elem, end = sec_key[0], sec_key[1]
        else:
            elem, end = sec_key, None
        if not isinstance(by_rule, Mapping):
            continue
        for rule_key, vectors in by_rule.items():
            if not vectors:
                continue
            gov = max(vectors, key=lambda v: abs(float(v.get("My") or 0.0)))
            sid = str(gov.get("state_id") or "")
            fdetail = (fiber_detail or {}).get((elem, end, rule_key))
            pos = positions.get(sid)
            unverified: list[str] = []
            if not isinstance(pos, Mapping) or not pos:
                unverified.append("控制车辆位置未追溯（state_id 无轮位映射）")
            if not isinstance(fdetail, Mapping) or not fdetail:
                unverified.append("应力纤维与截面验算输入未追溯")
            params = [
                {"name": n, "value": gov.get(n), "source": f"{source}#{sid}"}
                for n in ("N", "My", "Vz") if gov.get(n) is not None
            ]
            out.append(ControlTrace(
                check_name=f"并发汽车设计内力 {rule_key} E{elem}/{end}",
                status="pass",
                location={"stage": None, "load_case": "汽车并发",
                          "combination": rule_key,
                          "vehicle_position": dict(pos) if isinstance(pos, Mapping) else None,
                          "element": elem, "end": end,
                          "fiber": fdetail.get("fiber") if isinstance(fdetail, Mapping) else None},
                required_location=("load_case", "combination", "vehicle_position",
                                   "element", "end", "fiber"),
                code_version=code_version, code_clause=code_clause,
                parameter_sources=params,
                value=float(gov["My"]) if _finite(gov.get("My")) else None,
                unit="N*m",
                detail=f"state_id={sid}，同一完整并发状态（非分量极值拼接）",
                assumptions=["仅消费并发状态向量，不回退到分量包络角点"],
                unverified=unverified, source=source,
            ))
    return out


# ------------------------------------------------------------ B-7a：面道同位置并发状态

def concurrent_surface_traces(
    surface_combo: Mapping[str, Any] | None,
    *,
    code_version: str = "JTG D60-2015",
    code_clause: str = "JTG D60-2015 §4.3.1（汽车荷载并发组合）",
    fiber_detail: Mapping[Any, Any] | None = None,
) -> list[ControlTrace]:
    """把面道同位置并发状态控制效应绑定车头位置/车道/组合与纤维血缘。

    只接受 ``basis=concurrent_state`` 且 ``status=ok`` 的面道并发组合包；
    独立纵向车道 Σmax/Σmin 包络不得进入本函数。缺少车头位置或应力纤维一律
    记入 ``unverified``，结论为「未校核完成」。
    """
    combo = surface_combo or {}
    if str(combo.get("status") or "") != "ok":
        return []
    if str(combo.get("basis") or "") != "concurrent_state":
        return []
    source = str(combo.get("source") or "surface_concurrent_combo_3d")
    positions = combo.get("vehicle_positions") or {}
    governing = combo.get("governing") or {}
    out: list[ControlTrace] = []
    for rule_key, comps in governing.items():
        if not isinstance(comps, Mapping):
            continue
        for comp, rec in comps.items():
            if not isinstance(rec, Mapping):
                continue
            sid = str(rec.get("state_id") or "")
            pos = positions.get(sid)
            fdetail = (fiber_detail or {}).get((rule_key, comp))
            unverified: list[str] = []
            if not isinstance(pos, Mapping) or not pos:
                unverified.append("控制车辆位置未追溯（state_id 无车头/车道映射）")
            if not isinstance(fdetail, Mapping) or not fdetail:
                unverified.append("应力纤维与截面验算输入未追溯")
            params = [
                {"name": comp, "value": rec.get("value"),
                 "source": f"{source}#{sid}"},
            ]
            out.append(ControlTrace(
                check_name=f"并发面道汽车设计效应 {rule_key} {comp}",
                status="pass",
                location={"stage": None, "load_case": "汽车并发（面道）",
                          "combination": rule_key, "component": comp,
                          "vehicle_position": dict(pos) if isinstance(pos, Mapping) else None,
                          "element": None, "end": None,
                          "fiber": fdetail.get("fiber") if isinstance(fdetail, Mapping) else None},
                required_location=("load_case", "combination", "vehicle_position",
                                   "component", "fiber"),
                code_version=code_version, code_clause=code_clause,
                parameter_sources=params,
                value=float(rec["value"]) if _finite(rec.get("value")) else None,
                unit="",
                detail=f"state_id={sid}，同一车头位置同步多车道完整并发状态",
                assumptions=["仅消费同位置并发状态向量，不拼独立纵向车道 Σmax/Σmin"],
                unverified=unverified, source=source,
            ))
    return out


# ------------------------------------------------------------ B-7b：索承体系全并发

def concurrent_cable_traces(
    cable_combo: Mapping[str, Any] | None,
    *,
    code_version: str = "JTG D60-2015",
    code_clause: str = "JTG D60-2015 §4.3.1（汽车荷载并发组合）",
    fiber_detail: Mapping[Any, Any] | None = None,
) -> list[ControlTrace]:
    """把索承体系成桥态切线刚度的并发设计效应绑定车头位置/车道/组合与纤维血缘。

    只接受 ``basis=concurrent_state`` 且 ``status=ok`` 的组合包；缺车头位置
    或应力纤维写入 ``unverified``，结论标「未校核完成」。不消费逐车道
    N/My/Vz 分量极值角点。
    """
    combo = cable_combo or {}
    if str(combo.get("status") or "") != "ok":
        return []
    if str(combo.get("basis") or "") != "concurrent_state":
        return []
    source = str(combo.get("source") or "cable_concurrent_combo_3d")
    positions = combo.get("vehicle_positions") or {}
    governing = combo.get("governing") or {}
    out: list[ControlTrace] = []
    for rule_key, comps in governing.items():
        if not isinstance(comps, Mapping):
            continue
        for comp, rec in comps.items():
            if not isinstance(rec, Mapping):
                continue
            sid = str(rec.get("state_id") or "")
            pos = positions.get(sid)
            fdetail = (fiber_detail or {}).get((rule_key, comp))
            unverified: list[str] = []
            if not isinstance(pos, Mapping) or not pos:
                unverified.append("控制车辆位置未追溯（state_id 无车头/车道映射）")
            if not isinstance(fdetail, Mapping) or not fdetail:
                unverified.append("应力纤维与截面验算输入未追溯")
            params = [
                {"name": comp, "value": rec.get("value"),
                 "source": f"{source}#{sid}"},
            ]
            out.append(ControlTrace(
                check_name=f"索承并发汽车设计效应 {rule_key} {comp}",
                status="pass",
                location={"stage": None, "load_case": "汽车并发（索承）",
                          "combination": rule_key, "component": comp,
                          "vehicle_position": dict(pos) if isinstance(pos, Mapping) else None,
                          "element": rec.get("element"), "end": rec.get("end"),
                          "fiber": fdetail.get("fiber") if isinstance(fdetail, Mapping) else None},
                required_location=("load_case", "combination", "component",
                                   "vehicle_position", "element", "end", "fiber"),
                code_version=code_version, code_clause=code_clause,
                parameter_sources=params,
                value=float(rec["value"]) if _finite(rec.get("value")) else None,
                unit="",
                detail=f"state_id={sid}，成桥态切线刚度同车头位置多车道并发状态",
                assumptions=["仅消费同位置并发状态向量，不拼逐车道 N/My/Vz 分量极值角点",
                             "活载按成桥态一致切线刚度线性化，不含几何非线性活载重解"],
                unverified=unverified, source=source,
            ))
    return out


# ============================================================================
# 全报告逐条血缘改造（B-8 阶段 1）：汇总级 Check × 细粒度 ControlTrace 族绑定
#
# `res.checks()` 产出的是**汇总级**校核条目（如「张拉控制应力」「活载梁内力
# 包络」），而血缘派生产出的是**细粒度**逐束/逐梁端/逐分量 trace。两者靠
# 下面这张**显式注册**的族绑定表关联：键 = Check 名称（或动态名前缀），
# 值 = 期望的证据族（trace.check_name 前缀）。绑定规则宁缺勿错——没有
# 把握语义对应关系的 Check 一律不注册，渲染时如实显示「未注册血缘族」，
# 绝不伪造绑定。
#
# 各族前缀与产出方：
#   PSC阶段预应力状态        result_trace.psc_stage_traces
#   PSC主次弯矩分离          psc_secondary_3d.secondary_traces
#   PSC组合截面协同刚度      psc_section_stiffness_3d.section_stiffness_traces
#   PSC粘结滑移—开裂耦合    psc_bond_slip_3d.bond_slip_traces
#   并发汽车设计内力          result_trace.concurrent_vehicle_traces
#   并发面道汽车设计效应    result_trace.concurrent_surface_traces
#   索承并发汽车设计效应    result_trace.concurrent_cable_traces
#
# 阶段 2（2026-12-31）：绑定主通道改为 Check **源头声明**（`Check.trace_
# family`，见 `result_3d._strength_check_rows` 并发路径），注册表作为无源头
# 声明时的回退。「活载梁内力包络」已从注册表移除——它的证据是 [GIRDER_LIVE]
# 分量包络（不能定位同一车辆位置）且全部为说明条目，注册到并发族属错绑。
# ============================================================================
CHECK_TRACE_FAMILIES: dict[str, tuple[str, ...]] = {
    # ---- PSC 阶段预应力族：束应力 / 损失 / 生命周期的证据都是逐束行 ----
    "最终有效预应力合计": ("PSC阶段预应力状态",),
    "有效预加力与分项损失同源": ("PSC阶段预应力状态",),
    "张拉控制应力": ("PSC阶段预应力状态",),
    "有效预应力未超过 0.75 fpk": ("PSC阶段预应力状态",),
    "分项预应力损失结果": ("PSC阶段预应力状态",),
    "阶段预应力生命周期": ("PSC阶段预应力状态",),
    "施工阶段预应力结果": ("PSC阶段预应力状态",),
    # ---- B-8 阶段 6：2D PSC 闭环判定条目（report_2d 工程校核章） ----
    "钢束有效预应力三阶段追溯": ("2D-PSC 钢束有效预应力",),
    "成桥态混凝土应力（量级判据 0.5fck）": ("2D-PSC 成桥态混凝土应力",),
    "运营基本组合并发应力": ("2D-PSC 运营组合应力",),
    "RC 受弯构件最大裂缝宽度（JTG 3362 §6.4）": ("2D-RC 裂缝宽度",),
    # ---- B-8 阶段 10：2D 正截面抗裂判定条目（全预应力 / A 类 / B 类） ----
    "全预应力混凝土受弯构件正截面抗裂（JTG 3362 §6.3.1）": (
        "2D-正截面抗裂",),
    "A 类预应力混凝土受弯构件正截面抗裂（JTG 3362 §6.3.1）": (
        "2D-正截面抗裂",),
    "B 类预应力混凝土受弯构件结构自重下受拉边缘不得消压（JTG 3362 §6.3.1）": (
        "2D-正截面抗裂",),
    # ---- B-8 阶段 11：2D 斜截面抗裂判定条目（全预应力 / A 类 / B 类） ----
    "全预应力混凝土受弯构件斜截面抗裂（JTG 3362 §6.3.1 第 2 款）": (
        "2D-斜截面抗裂",),
    "A 类预应力混凝土受弯构件斜截面抗裂（JTG 3362 §6.3.1 第 2 款）": (
        "2D-斜截面抗裂",),
    "B 类预应力混凝土受弯构件斜截面抗裂（JTG 3362 §6.3.1 第 2 款）": (
        "2D-斜截面抗裂",),
    # ---- B-8 阶段 9：2D 疲劳通道判定条目（使用方显式限值 / S-N 曲线） ----
    "疲劳累积损伤 Palmgren-Miner（显式 S-N 曲线与通过次数）": (
        "2D-疲劳累积损伤",),
    "疲劳累积损伤 Palmgren-Miner（显式 S-N 曲线、通过次数与车队混合谱）": (
        "2D-疲劳累积损伤",),
    # ---- B-8 阶段 8：索承/悬索体系自洽判定（证据 = [CABLE] 逐索 T） ----
    "几何闭合误差": ("索承成桥态",),
    "竖向平衡（ΣT·ez + 支座 = 桥面恒载）": ("索承成桥态",),
    "索承担桥面恒载": ("索承成桥态",),
    "索无受压": ("索承成桥态",),
    "找形矢高命中": ("索承成桥态",),
    "矢跨比": ("索承成桥态",),
    "竖向平衡（Σ支座反力 = Σ竖向荷载）": ("索承成桥态",),
    "索力达到找形目标（偏差 ≤ 10%）": ("索承成桥态",),
    "主缆与吊索无受压": ("索承成桥态",),
    "地锚体系自洽（梁轴力 ≈ 0）": ("索承成桥态",),
    "吊索力均匀（最大/最小 ≤ 1.30）": ("索承成桥态",),
    "施工阶段索不出现受压（全过程）": ("施工阶段索力",),
}
# 动态命名的 Check（名称带运行时计数的）按前缀匹配；前缀必须足够独特。
CHECK_TRACE_FAMILY_PREFIXES: dict[str, tuple[str, ...]] = {
    # f"有效预加力为正（{n} 束·阶段）"
    "有效预加力为正（": ("PSC阶段预应力状态",),
    # f"阶段 {last} 有效预加力合计"（当前唯一以「阶段 」开头的 Check）
    "阶段 ": ("PSC阶段预应力状态",),
    # f"末阶段索力 vs 设计目标（{n} 根）" / f"施工期索力峰值 vs 设计目标（{n} 根）"
    "末阶段索力 vs 设计目标（": ("施工阶段索力",),
    "施工期索力峰值 vs 设计目标（": ("施工阶段索力",),
    # f"JTG D60 §4.3.7 疲劳模型 {m} 受拉钢筋应力幅（显式限值）"（B-8 阶段 9）
    "JTG D60 §4.3.7 疲劳模型 ": ("2D-疲劳应力幅",),
}

STATE_BOUND_COMPLETE = "bound_complete"
STATE_BOUND_INCOMPLETE = "bound_incomplete"
STATE_UNBOUND = "unbound"
STATE_NO_FAMILY = "no_family"
STATE_INFO = "info"


def _families_for_check(c: Any) -> tuple[str, ...]:
    """取 Check 的证据族：**源头声明优先**（`Check.trace_family`），
    无声明时回退名称注册表（精确名 → 动态名前缀）。"""
    fams = getattr(c, "trace_family", ())
    if fams:
        if isinstance(fams, str):
            return (fams,)
        return tuple(str(f) for f in fams)
    name = str(getattr(c, "name", "") or "")
    if not name:
        return ()
    reg = CHECK_TRACE_FAMILIES.get(name)
    if reg:
        return reg
    for prefix, pfams in CHECK_TRACE_FAMILY_PREFIXES.items():
        if name.startswith(prefix):
            return pfams
    return ()


def families_for_check(check: Any) -> tuple[str, ...]:
    """公开入口：解析 Check 的证据族（源头声明优先，名称注册表回退）。

    报告层（report_2d）只持有 Check 对象时走此入口，避免自行猜族。
    """
    return _families_for_check(check)


def bind_check_traces(checks: Iterable[Any],
                      traces: Iterable[Mapping[str, Any]]) -> list[dict[str, Any]]:
    """把汇总级 Check 与细粒度 ControlTrace 族逐条绑定，返回绑定审计。

    每项返回::

        {"check_name", "level", "check_status", "state", "families",
         "n_traces", "n_complete", "n_incomplete", "gaps"}

    state 语义（不伪造，缺什么写什么）：
      - ``info``              说明/口径条目，血缘不适用；
      - ``bound_complete``    绑定族存在且全部 trace「校核完成」；
      - ``bound_incomplete``  绑定族存在但有「未校核完成」项（gaps 汇总去重）；
      - ``unbound``           注册了族但结果里没有该族 trace（opt-in 未启用
                              或结果版本过旧），如实标注；
      - ``no_family``         未注册绑定规则（过程量自检/其他专项），
                              如实标注，不冒充已绑定。
    """
    tlist = [t for t in traces if isinstance(t, Mapping) and t.get("check_name")]
    out: list[dict[str, Any]] = []
    for c in checks:
        name = getattr(c, "name", "") or str(getattr(c, "name", ""))
        level = str(getattr(c, "level", "") or "")
        status = str(getattr(c, "status", "") or "")
        if level == "info":
            out.append({"check_name": name, "level": level,
                        "check_status": status, "state": STATE_INFO,
                        "families": (), "n_traces": 0, "n_complete": 0,
                        "n_incomplete": 0, "gaps": []})
            continue
        fams = _families_for_check(c)
        if not fams:
            out.append({"check_name": name, "level": level,
                        "check_status": status, "state": STATE_NO_FAMILY,
                        "families": (), "n_traces": 0, "n_complete": 0,
                        "n_incomplete": 0, "gaps": []})
            continue
        bound = [t for t in tlist
                 if any(str(t.get("check_name") or "").startswith(f)
                        for f in fams)]
        if not bound:
            out.append({"check_name": name, "level": level,
                        "check_status": status, "state": STATE_UNBOUND,
                        "families": fams, "n_traces": 0, "n_complete": 0,
                        "n_incomplete": 0, "gaps": []})
            continue
        n_complete = sum(1 for t in bound
                         if t.get("conclusion") == CONCLUSION_COMPLETE)
        n_inc = len(bound) - n_complete
        gaps: list[str] = []
        for t in bound:
            for g in (t.get("gaps") or []):
                gs = str(g)
                if gs not in gaps:
                    gaps.append(gs)
        out.append({"check_name": name, "level": level,
                    "check_status": status,
                    "state": (STATE_BOUND_COMPLETE if n_inc == 0
                              else STATE_BOUND_INCOMPLETE),
                    "families": fams, "n_traces": len(bound),
                    "n_complete": n_complete, "n_incomplete": n_inc,
                    "gaps": gaps[:3]})
    return out


def trace_audit_summary(audit: Iterable[Mapping[str, Any]]) -> str:
    """绑定审计的一句话汇总（供报告 note 与守卫断言）。"""
    items = [a for a in audit if isinstance(a, Mapping)]
    by_state: dict[str, int] = {}
    for a in items:
        s = str(a.get("state") or "")
        by_state[s] = by_state.get(s, 0) + 1
    parts = []
    labels = ((STATE_BOUND_COMPLETE, "绑定族全部校核完成"),
              (STATE_BOUND_INCOMPLETE, "绑定族存在未校核完成"),
              (STATE_UNBOUND, "注册族未产出"),
              (STATE_NO_FAMILY, "未注册血缘族"),
              (STATE_INFO, "说明条目不适用"))
    for state, label in labels:
        if by_state.get(state):
            parts.append(f"{label} {by_state[state]} 条")
    n_reg = len(CHECK_TRACE_FAMILIES) + len(CHECK_TRACE_FAMILY_PREFIXES)
    return (f"血缘绑定（注册 {n_reg} 条规则）："
            + ("；".join(parts) if parts else "无条目") + "。"
            "「未注册血缘族」「注册族未产出」均如实标注，不冒充已绑定。")


def psc_closed_loop_traces_2d(closed_loop: Mapping[str, Any] | None) -> list[ControlTrace]:
    """B-8 阶段 5：2D PSC 闭环（psc_closed_loop）→ 统一控制血缘。

    只消费已产出的闭环明细，不重算力学、不虚构截面参数：
    - 逐梁端行（completion / service / tension）逐条 trace，定位到
      stage / load_case / element / end / fiber（top/bot）；缺显式截面/牌号
      参数的行如实 ``not_checked``（结论=未校核完成），不冒充通过；
    - 闭环 ``unverified`` 清单（裂缝宽度 / 疲劳 / 协同次内力等 not_supported
      条目）逐条 ``not_applicable``——结论「不适用」并保留原因，供审计表
      如实呈现「未开展」而不是静默消失。
    """
    cl = closed_loop or {}
    stages = cl.get("stages") or {}
    out: list[ControlTrace] = []
    code3362_7 = ("JTG 3362-2018", "§7.1.5（section_strength.check 同源）")
    code_d60 = ("JTG D60-2015 + JTG 3362-2018",
                "§4.1.5 + §7.1.5（基本组合并发应力）")

    def _row_traces(key: str, check_name_prefix: str, load_case: str,
                    codes: tuple[str, str], *,
                    with_util: bool, stage: Any = None) -> None:
        rows = ((stages.get(key) or {}).get("rows") or [])
        for r in rows if isinstance(rows, list) else []:
            if not isinstance(r, Mapping):
                continue
            ok = r.get("status") == "ok"
            unv: list[str] = []
            if not ok:
                unv.append("缺显式截面/牌号参数（未验算，不是通过）")
            loc: dict[str, Any] = {
                "stage": stage if stage is not None else key,
                "load_case": load_case,
                "element": r.get("elem"), "end": r.get("end"),
                "fiber": "top/bot"}
            util = r.get("util") if with_util else None
            out.append(ControlTrace(
                check_name=f"{check_name_prefix} E{r.get('elem')}/{r.get('end')}",
                status="pass" if ok else "not_checked",
                location=loc,
                required_location=("stage", "load_case", "element", "end",
                                   "fiber"),
                code_version=codes[0], code_clause=codes[1],
                parameter_sources=[
                    {"name": "sigma_top", "value": r.get("sigma_top"),
                     "source": f"{SOURCE_2D}#{key}"},
                    {"name": "sigma_bot", "value": r.get("sigma_bot"),
                     "source": f"{SOURCE_2D}#{key}"},
                    {"name": "tau", "value": r.get("tau"),
                     "source": f"{SOURCE_2D}#{key}"},
                    {"name": "util", "value": util,
                     "source": f"{SOURCE_2D}#{key}"},
                ],
                value=_finite(util) if with_util else None, unit="1",
                detail=(f"status={r.get('status')} "
                        f"σtop={r.get('sigma_top')} σbot={r.get('sigma_bot')}"
                        + (f" util={util} control={r.get('control')}"
                           if with_util else "")),
                assumptions=["2D PSC 闭环逐梁端应力由 section_strength.check "
                             "同源给出；2D 平面应力口径，不含 3D 横向效应"],
                unverified=unv, source=SOURCE_2D,
            ))

    _row_traces("completion", "2D-PSC 成桥态混凝土应力", "恒载（2D）",
                code3362_7, with_util=False)
    _row_traces("service", "2D-PSC 运营组合应力", "运营基本组合（2D）",
                code_d60, with_util=True)
    _row_traces("tension", "2D-PSC 张拉阶段应力", "张拉阶段（2D）",
                code3362_7, with_util=False)

    for t in cl.get("tendons") or []:
        if not isinstance(t, Mapping):
            continue
        usable = bool(t.get("effective_from_sigma"))
        unv: list[str] = []
        if not usable:
            unv.append("σcon 与 Ap 不可用（P 无法同源追溯）")
        if not t.get("loss_detail"):
            unv.append("未请求 loss_detail / stage_force_detail，"
                       "只按模型参数追溯张拉力，不虚构损失数值")
        if t.get("P_completion") is None:
            unv.append("成桥态有效预加力不可得")
        out.append(ControlTrace(
            check_name=(f"2D-PSC 钢束有效预应力 T{t.get('id')}"
                        f" STAGE{t.get('stage')}"),
            status="pass" if (usable and t.get("P_completion") is not None
                              and t.get("loss_detail")) else "not_checked",
            location={"stage": t.get("stage"),
                      "load_case": "三阶段有效预应力追溯（2D）",
                      "tendon": t.get("id")},
            required_location=("stage", "load_case", "tendon"),
            code_version=code3362_7[0], code_clause=code3362_7[1],
            parameter_sources=[
                {"name": k, "value": t.get(k), "source": f"{SOURCE_2D}#tendons"}
                for k in ("sigma_con", "short_loss", "long_loss",
                          "P_tension", "P_completion")],
            value=_finite(t.get("P_completion")), unit="N",
            detail=(f"σcon={t.get('sigma_con')} P_tension={t.get('P_tension')} "
                    f"P_completion={t.get('P_completion')} "
                    f"loss_detail={bool(t.get('loss_detail'))}"),
            assumptions=["P_t = (σcon − Σσl1..l4)·Ap、P_c = (σcon − Σσl1..l6)·Ap；"
                         "明细来自同批分项损失，不以成桥态倒推张拉态"],
            unverified=unv, source=SOURCE_2D,
        ))

    for u in cl.get("unverified") or []:
        if not isinstance(u, Mapping):
            continue
        out.append(ControlTrace(
            check_name=str(u.get("name") or u.get("key") or "未开展条目"),
            status="not_applicable",
            location={"load_case": "2D PSC 闭环"},
            required_location=(),
            require_code=False,
            detail=str(u.get("reason") or ""),
            assumptions=["闭环明确标注 not_supported/not_verified 的条目"
                         "在本血缘中如实保留，不以近似公式替代"],
            source=SOURCE_2D,
        ))
    return out


def fatigue_traces_2d(state: Mapping[str, Any] | None) -> list[ControlTrace]:
    """B-8 阶段 9：2D 疲劳通道（fatigue_d60）→ 统一控制血缘。

    只产出**已判定**条目的逐端血缘：① 显式许用应力幅对照（``rows[*].ok``
    非空）；② Palmgren-Miner 累积损伤（``miner.status`` 为 ok/fail）。
    ``stress_range_only``（只给应力幅、无判据）、``refused`` /
    ``not_requested`` 不产出——没有控制判据就没有「校核完成」可谈。判据值
    来自使用方显式给出的许用应力幅 / S-N 曲线与通过次数（非 JTG 3362
    条文）；``fail`` 仍是校核完成（验算已做、结论超限）。
    """
    st = state or {}
    out: list[ControlTrace] = []
    model = str(st.get("model") or "I")
    rows = [r for r in (st.get("rows") or []) if isinstance(r, Mapping)]
    if rows and all(r.get("ok") is not None for r in rows):
        for r in rows:
            eid, end = r.get("elem"), r.get("end")
            ok = bool(r.get("ok"))
            sig = (float(r["sigma_delta_MPa"])
                   if _finite(r.get("sigma_delta_MPa")) else None)
            lim = (float(r["allowable_MPa"])
                   if _finite(r.get("allowable_MPa")) else None)
            sv = f"{sig:.2f}" if sig is not None else "—"
            lv = f"{lim:.2f}" if lim is not None else "—"
            is_unc = str(r.get("psc_class") or "") in ("full", "a")
            if is_unc:
                psc_d = r.get("psc") if isinstance(r.get("psc"), Mapping) else {}
                fiber = "tendon"
                clause = (
                    f"§4.3.7 疲劳荷载模型 {model}；未裂截面线弹性平截面假定 "
                    "Δσp=(Ep/Ec)·ΔM·e_p0/I0（非 JTG 3362 疲劳条文；许用应力幅"
                    "为使用方显式限值）")
                params = [
                    {"name": k, "value": r.get(k),
                     "source": f"{SOURCE_2D_FATIGUE}#rows"}
                    for k in ("dN_kNm", "dMy_kNm", "dVz_kN",
                              "sigma_delta_MPa", "allowable_MPa")]
                params += [
                    {"name": k, "value": psc_d.get(k),
                     "source": f"{SOURCE_2D_FATIGUE}#rows.psc"}
                    for k in ("alpha_Ep", "I0_mm4", "e_p0_mm", "Ep_MPa",
                              "Ec_MPa", "sigma_c_top_MPa", "sigma_c_bot_MPa")]
                detail_txt = f"Δσp={sv} MPa / 显式限值 {lv} MPa"
                asm = [
                    "线弹性未裂截面：预应力筋 Δσp=α_Ep·ΔM·e_p0/I0、"
                    "混凝土边缘 Δσc=ΔM/W0（W0 以 ElemTypeDef WT/WB 代替，"
                    "不做孔道换算折减）",
                    "JTG 3362-2018 未设混凝土疲劳验算专章；限值由使用方显式"
                    "给出，不构成规范验算通过"]
            else:
                fiber = "rebar"
                clause = (
                    f"§4.3.7 疲劳荷载模型 {model}；许用应力幅为使用方显式"
                    "限值（非 JTG 3362 条文规定）")
                params = [
                    {"name": k, "value": r.get(k),
                     "source": f"{SOURCE_2D_FATIGUE}#rows"}
                    for k in ("dN_kNm", "dMy_kNm", "dVz_kN",
                              "sigma_delta_MPa", "allowable_MPa")]
                detail_txt = f"Δσs={sv} MPa / 显式限值 {lv} MPa"
                asm = [
                    "线弹性应力幅 Δσs=ΔM/(0.87·As·h0)，与 JTG 3362 §6.4.4-2 "
                    "开裂截面应力同口径",
                    "JTG 3362-2018 未设混凝土疲劳验算专章；限值由使用方显式"
                    "给出，不构成规范验算通过"]
            out.append(ControlTrace(
                check_name=f"2D-疲劳应力幅 E{eid}/{end}",
                status="pass" if ok else "fail",
                location={"stage": "成桥态（线性疲劳荷载效应）",
                          "load_case": f"疲劳荷载模型 {model}（JTG D60 §4.3.7）",
                          "element": eid, "end": end, "fiber": fiber},
                code_version="JTG D60-2015",
                code_clause=clause,
                parameter_sources=params,
                value=sig, limit=lim, unit="MPa",
                detail=detail_txt,
                assumptions=asm,
                source=SOURCE_2D_FATIGUE,
            ))
    mn = st.get("miner") or {}
    if (isinstance(mn, Mapping) and mn.get("status") in ("ok", "fail")
            and mn.get("rows")):
        lo = (float(mn["damage_limit"])
              if _finite(mn.get("damage_limit")) else None)
        method = str(mn.get("method") or "equal_amplitude")
        if method == "fleet_spectrum":
            spec_txt = "车队混合谱（各车型逐车头位置雨流计数，按占比叠加）"
        elif method == "rainflow_spectrum":
            spec_txt = "变幅雨流谱（ASTM E1049-85 逐档累计）"
        else:
            spec_txt = "等幅近似"
        curve = mn.get("curve") or {}
        src_name = str(curve.get("source") or "未声明")
        gm = mn.get("goodman") if isinstance(mn.get("goodman"), Mapping) else None
        if gm:
            su_v = _finite(gm.get("ultimate_MPa"))
            su_txt = "—" if su_v is None else f"{su_v:g}"
            spec_txt += f"，Goodman 平均应力修正 σ_u={su_txt} MPa"
        unc_miner = any(str(x.get("psc_class") or "") in ("full", "a")
                        for x in rows)
        if gm:
            if unc_miner:
                miner_fiber = "tendon"
                miner_asm = [
                    "线弹性应力幅 + Goodman 平均应力修正（σ_u 由使用方显式给出、"
                    "非规范条文规定）+ 线性 Palmgren-Miner 累积损伤；不含次序效应、"
                    "裂纹扩展与钢筋连接细节",
                    "通过次数来自使用方交通量数据源；谱口径：" + spec_txt]
            else:
                miner_fiber = "rebar"
                miner_asm = [
                    "线弹性应力幅 + Goodman 平均应力修正（σ_u 由使用方显式给出、"
                    "非规范条文规定）+ 线性 Palmgren-Miner 累积损伤；不含次序效应、"
                    "裂纹扩展与 PSC 预应力筋应力幅",
                    "通过次数来自使用方交通量数据源；谱口径：" + spec_txt]
        elif unc_miner:
            miner_fiber = "tendon"
            miner_asm = [
                "线弹性应力幅 + 线性 Palmgren-Miner 累积损伤；不含平均"
                "应力修正（Goodman）、次序效应、裂纹扩展与钢筋连接细节",
                "通过次数来自使用方交通量数据源；谱口径：" + spec_txt]
        else:
            miner_fiber = "rebar"
            miner_asm = [
                "线弹性应力幅 + 线性 Palmgren-Miner 累积损伤；不含平均"
                "应力修正（Goodman）、次序效应、裂纹扩展与 PSC 预应力筋"
                "应力幅",
                "通过次数来自使用方交通量数据源；谱口径：" + spec_txt]
        for r in mn.get("rows") or []:
            if not isinstance(r, Mapping):
                continue
            eid, end = r.get("elem"), r.get("end")
            dmg = float(r["damage"]) if _finite(r.get("damage")) else None
            ok = dmg is not None and lo is not None and dmg <= lo
            params = [
                {"name": k, "value": r.get(k),
                 "source": f"{SOURCE_2D_FATIGUE}#miner.rows"}
                for k in ("delta_sigma_MPa", "n", "N_f", "damage",
                          "cycles_per_pass")]
            params += [
                {"name": k, "value": mn.get(k),
                 "source": f"{SOURCE_2D_FATIGUE}#miner"}
                for k in ("cycles", "damage_limit", "method")]
            params += [
                {"name": f"SNCurve.{k}", "value": curve.get(k),
                 "source": f"{SOURCE_2D_FATIGUE}#miner.curve"}
                for k in ("delta_sigma_C_MPa", "m", "source",
                          "delta_sigma_D_MPa", "N_D", "m_beyond",
                          "delta_sigma_L_MPa")
                if k in curve]
            if gm:
                params += [
                    {"name": f"goodman.{k}", "value": gm.get(k),
                     "source": f"{SOURCE_2D_FATIGUE}#miner.goodman"}
                    for k in ("ultimate_MPa", "mean_offset_MPa", "formula")
                    if k in gm]
                if _finite(r.get("delta_sigma_eq_MPa")) is not None:
                    params.append({
                        "name": "delta_sigma_eq_MPa",
                        "value": r.get("delta_sigma_eq_MPa"),
                        "source": f"{SOURCE_2D_FATIGUE}#miner.rows"})
            dv = f"{dmg:.4g}" if dmg is not None else "—"
            lv = f"{lo:g}" if lo is not None else "—"
            detail = f"D={dv} / 限值 {lv}"
            if method == "rainflow_spectrum":
                detail += f"（{len(r.get('bins') or [])} 档变幅）"
            if gm:
                detail += "（Goodman 平均应力修正）"
            out.append(ControlTrace(
                check_name=f"2D-疲劳累积损伤 E{eid}/{end}",
                status="pass" if ok else "fail",
                location={"stage": "设计基准期交通荷载",
                          "load_case": f"疲劳荷载模型 {model}（{spec_txt}）",
                          "element": eid, "end": end,
                          "fiber": miner_fiber},
                code_version=f"显式 S-N 曲线（{src_name}）",
                code_clause=(
                    "Palmgren-Miner 线性累积损伤 D=Σn/N；判据 D ≤ "
                    "damage_limit（使用方显式，非规范条文判定）"),
                parameter_sources=params,
                value=dmg, limit=lo, unit="1", detail=detail,
                assumptions=miner_asm,
                source=SOURCE_2D_FATIGUE,
            ))
    return out


def crack_width_traces_2d(state: Mapping[str, Any] | None) -> list[ControlTrace]:
    """B-8 阶段 7：2D 裂缝宽度验算（crack_width_3362）→ 统一控制血缘。

    逐梁端 Wcr 行逐条 trace：``r["ok"]`` 为真 → pass，超限 → **fail**
    （规范判定，不是 not_checked）；汇总条目与 unverified 清单由调用方
    经注册表绑定呈现。refused / not_requested / not_applicable 状态
    不产出（调用方只在有 rows 时调用）。
    """
    st = state or {}
    out: list[ControlTrace] = []
    for r in st.get("rows") or []:
        if not isinstance(r, Mapping):
            continue
        ok = bool(r.get("ok"))
        out.append(ControlTrace(
            check_name=f"2D-RC 裂缝宽度 E{r.get('elem')}/{r.get('end')}",
            status="pass" if ok else "fail",
            location={"stage": "运营（频遇/准永久组合，2D）",
                      "load_case": "裂缝宽度验算",
                      "element": r.get("elem"), "end": r.get("end"),
                      "fiber": "rebar"},
            required_location=("stage", "load_case", "element", "end",
                               "fiber"),
            code_version="JTG 3362-2018",
            code_clause="§6.4.3（最大裂缝宽度 Wcr ≤ 限值）",
            parameter_sources=[
                {"name": k, "value": r.get(k),
                 "source": f"{SOURCE_2D_CRACK}#rows"}
                for k in ("Ms_kNm", "Ml_kNm", "sigma_ss_MPa", "C1", "C2",
                          "C3", "rho_te", "w_cr_mm", "w_lim_mm")],
            value=(float(r["w_cr_mm"]) if _finite(r.get("w_cr_mm")) else None),
            limit=(float(r["w_lim_mm"]) if _finite(r.get("w_lim_mm")) else None),
            unit="mm",
            detail=(f"Wcr={r.get('w_cr_mm')} mm / 限值 {r.get('w_lim_mm')} mm"
                    f"（{r.get('exposure')} 类环境）"),
            assumptions=["频遇组合 M_s 与准永久组合 M_l 包络极值配对计算 C2，"
                         "偏保守、不保证来自同一加载位置；汽车不计冲击；"
                         "B 类 PSC 裂缝宽度与钢束-混凝土协同仍未开展"],
            source=SOURCE_2D_CRACK,
        ))
    return out


def crack_resistance_traces_2d(
        state: Mapping[str, Any] | None) -> list[ControlTrace]:
    """B-8 阶段 10：2D 正截面抗裂（crack_resistance_3362）→ 统一控制血缘。

    逐梁端一行出 trace：全预应力一条（σ_st − k·σ_pc ≤ 0，式 6.3.1-1 /
    6.3.1-2）；A 类两条（频遇 σ_st − σ_pc ≤ 0.7 f_tk，式 6.3.1-3；准永久
    σ_lt − σ_pc ≤ 0，式 6.3.1-4）；B 类一条（结构自重单独状态下受拉边缘
    不消压 σ_G1 − σ_pc ≤ 0，§6.3.1 第 1 款 3)）。``fail`` 仍是校核完成
    （验算已做、结论超限）。refused / not_requested / not_applicable 不产出
    （调用方只在有逐梁端 rows 时调用）。
    """
    st = state or {}
    out: list[ControlTrace] = []
    asm = [
        "A_0/W_0 以模型 ElemTypeDef 的 A/WT/WB 代替（不做孔道换算截面折减）；"
        "后张法预施应力阶段改用净截面 W_n 的注未单独建模",
        "B 类结构自重单独状态：非阶段模型、只计 *GRAVITY + 材料 DENS/ADDMASS "
        "的自动自重，不含 *SELF_WEIGHT（含二期恒载）、预应力与其它荷载；"
        "阶段模型未开展",
        "只做正截面抗裂：斜截面主拉应力 σ_tp 见 shear_crack_3362 §6.3.3",
        "σ_st / σ_lt 取同批频遇 / 准永久并发状态逐状态包络（汽车不计冲击；"
        "B 类取结构自重单独状态）；未与 Midas PSC 抗裂逐值对拍",
    ]
    keys_f = ("Np0_kN", "e_p0_mm", "k_pc", "ftk_MPa",
              "sigma_pc_top_MPa", "sigma_pc_bot_MPa",
              "sigma_st_top_MPa", "sigma_st_bot_MPa")
    keys_q = ("sigma_lt_top_MPa", "sigma_lt_bot_MPa")
    for r in st.get("rows") or []:
        if not isinstance(r, Mapping):
            continue
        cls = str(r.get("crack_class") or "")
        eid, end = r.get("elem"), r.get("end")
        if cls == "b":
            edge_b = str(r.get("ctrl_g1_edge") or "")
            cg = (float(r["ctrl_g1_MPa"])
                  if _finite(r.get("ctrl_g1_MPa")) else None)
            lg = (float(r["limit_g1_MPa"])
                  if _finite(r.get("limit_g1_MPa")) else None)
            ok_b = cg is not None and lg is not None and cg <= lg + 1e-9
            keys_g = ("Np0_kN", "e_p0_mm", "M_G1_kNm",
                      "sigma_pc_top_MPa", "sigma_pc_bot_MPa",
                      "sigma_g1_top_MPa", "sigma_g1_bot_MPa")
            out.append(ControlTrace(
                check_name=f"2D-正截面抗裂 E{eid}/{end}",
                status="pass" if ok_b else "fail",
                location={
                    "stage": "结构自重单独状态（2D）",
                    "load_case": "B 类正截面抗裂验算（不消压）",
                    "element": eid, "end": end,
                    "fiber": ("concrete_top" if edge_b == "上缘"
                              else "concrete_bot"),
                },
                required_location=("stage", "load_case", "element", "end",
                                   "fiber"),
                code_version="JTG 3362-2018",
                code_clause=("§6.3.1 第 1 款 3)（B 类：结构自重作用下受拉边缘"
                             "不得消压，σ_G1 − σ_pc ≤ 0）、§6.1.6"),
                parameter_sources=[
                    {"name": k, "value": r.get(k),
                     "source": f"{SOURCE_2D_ANTICRACK}#rows"} for k in keys_g],
                value=cg, limit=lg, unit="MPa",
                detail=(f"B 类结构自重：σG1−σpc={cg} MPa / 限值 {lg} MPa"
                        f"（控制边 {edge_b}）"),
                assumptions=asm,
                source=SOURCE_2D_ANTICRACK,
            ))
            continue
        edge = str(r.get("ctrl_freq_edge") or "")
        fiber = "concrete_top" if edge == "上缘" else "concrete_bot"
        loc = {"stage": "运营（频遇/准永久组合，2D）",
               "load_case": "正截面抗裂验算",
               "element": eid, "end": end, "fiber": fiber}
        cf = (float(r["ctrl_freq_MPa"])
              if _finite(r.get("ctrl_freq_MPa")) else None)
        lf = (float(r["limit_freq_MPa"])
              if _finite(r.get("limit_freq_MPa")) else None)
        freq_ok = cf is not None and lf is not None and cf <= lf + 1e-9
        params = [
            {"name": k, "value": r.get(k),
             "source": f"{SOURCE_2D_ANTICRACK}#rows"} for k in keys_f]
        if cls == "full":
            clause = str(r.get("basis") or
                         "§6.3.1 第 1 款 1)（σ_st − k·σ_pc ≤ 0）")
            detail = (f"{'预制 0.85' if r.get('fabrication') == 'precast' else '分段 0.80'}"
                      f"：σst−{r.get('k_pc')}σpc={cf} MPa / 限值 {lf} MPa"
                      f"（控制边 {edge}）")
        else:
            clause = ("§6.3.1 第 1 款 2) 式(6.3.1-3)（频遇 σ_st − σ_pc ≤ "
                      "0.7 f_tk）、§6.3.2、§6.1.6")
            detail = (f"A 类频遇：σst−σpc={cf} MPa / 限值 0.7f_tk={lf} MPa"
                      f"（控制边 {edge}）")
        out.append(ControlTrace(
            check_name=f"2D-正截面抗裂 E{eid}/{end}",
            status="pass" if freq_ok else "fail",
            location=loc,
            required_location=("stage", "load_case", "element", "end",
                               "fiber"),
            code_version="JTG 3362-2018",
            code_clause=clause,
            parameter_sources=params,
            value=cf, limit=lf, unit="MPa",
            detail=detail, assumptions=asm,
            source=SOURCE_2D_ANTICRACK,
        ))
        if cls == "a":
            cq = (float(r["ctrl_quasi_MPa"])
                  if _finite(r.get("ctrl_quasi_MPa")) else None)
            lq = (float(r["limit_quasi_MPa"])
                  if _finite(r.get("limit_quasi_MPa")) else None)
            quasi_ok = cq is not None and lq is not None and cq <= lq + 1e-9
            params_q = list(params) + [
                {"name": k, "value": r.get(k),
                 "source": f"{SOURCE_2D_ANTICRACK}#rows"} for k in keys_q]
            out.append(ControlTrace(
                check_name=f"2D-正截面抗裂准永久 E{eid}/{end}",
                status="pass" if quasi_ok else "fail",
                location={**loc, "fiber": (
                    "concrete_top" if r.get("ctrl_quasi_edge") == "上缘"
                    else "concrete_bot")},
                required_location=("stage", "load_case", "element", "end",
                                   "fiber"),
                code_version="JTG 3362-2018",
                code_clause=("§6.3.1 第 1 款 2) 式(6.3.1-4)（准永久 σ_lt − "
                             "σ_pc ≤ 0）、§6.3.2、§6.1.6"),
                parameter_sources=params_q,
                value=cq, limit=lq, unit="MPa",
                detail=(f"A 类准永久：σlt−σpc={cq} MPa / 限值 {lq} MPa"
                        f"（控制边 {r.get('ctrl_quasi_edge')}）"),
                assumptions=asm,
                source=SOURCE_2D_ANTICRACK,
            ))
    return out


def shear_crack_traces_2d(
        state: Mapping[str, Any] | None) -> list[ControlTrace]:
    """B-8 阶段 11：2D 斜截面抗裂（shear_crack_3362）→ 统一控制血缘。

    逐梁端一行出 trace：σ_tp ≤ k·f_tk（§6.3.1 第 2 款，k 按类别与施工工艺
    取 0.6/0.4/0.7/0.5）。``fail`` 仍是校核完成（验算已做、结论超限）。
    refused / not_requested / not_applicable 不产出（调用方只在有逐梁端
    rows 时调用）。
    """
    st = state or {}
    out: list[ControlTrace] = []
    asm = [
        "b/S_0/I_0/y_0 由 psc_crack['oblique'] 显式给出（不由模型 A/WT/WB "
        "反推）；A_0 以 ElemTypeDef.A 代替、不做孔道换算截面折减",
        "σ_cy 与弯起束扣减 τ_bend 由契约显式给出；不含扭矩剪应力、"
        "σ_cy 分项自动计算与箱梁面内主应力",
        "σ_tp 按式(6.3.3-1) 逐频遇并发状态计算后取包络（汽车不计冲击）；"
        "未与 Midas 斜截面抗裂逐值对拍",
    ]
    keys = ("Np0_kN", "e_p0_mm", "y0_mm", "b_mm", "S0_mm3", "I0_mm4",
            "sigma_pc_MPa", "sigma_cy_MPa", "tau_bend_MPa", "tau_MPa",
            "sigma_cx_MPa", "M_s_kNm", "V_s_kN", "ftk_MPa")
    for r in st.get("rows") or []:
        if not isinstance(r, Mapping):
            continue
        eid, end = r.get("elem"), r.get("end")
        cls = str(r.get("crack_class") or "")
        site = str(r.get("site_type") or "")
        tp = (float(r["sigma_tp_MPa"])
              if _finite(r.get("sigma_tp_MPa")) else None)
        lim = (float(r["limit_MPa"])
               if _finite(r.get("limit_MPa")) else None)
        ok = tp is not None and lim is not None and tp <= lim + 1e-9
        label = {"full": "全预应力", "a": "A 类", "b": "B 类"}.get(cls, cls)
        site_l = ("预制" if site == "precast"
                  else "现场浇筑（含预制拼装）" if site == "cast_in_situ"
                  else site)
        out.append(ControlTrace(
            check_name=f"2D-斜截面抗裂 E{eid}/{end}",
            status="pass" if ok else "fail",
            location={"stage": "运营（频遇组合，2D）",
                      "load_case": "斜截面抗裂验算",
                      "element": eid, "end": end, "fiber": "web"},
            required_location=("stage", "load_case", "element", "end",
                               "fiber"),
            code_version="JTG 3362-2018",
            code_clause=(
                "§6.3.1 第 2 款（σ_tp 限值）· §6.3.3（σ_tp/σ_cp、σ_cx、τ）"),
            parameter_sources=[
                {"name": k, "value": r.get(k),
                 "source": f"{SOURCE_2D_SHEAR_ANTICRACK}#rows"} for k in keys],
            value=tp, limit=lim, unit="MPa",
            detail=(f"{label}（{site_l}）：σtp={tp} MPa / 限值 "
                    f"{r.get('k_oblique')}f_tk={lim} MPa"
                    f"（控制状态 {r.get('ctrl_state')}，"
                    f"M_s={r.get('M_s_kNm')} kN·m，V_s={r.get('V_s_kN')} kN）"),
            assumptions=asm,
            source=SOURCE_2D_SHEAR_ANTICRACK,
        ))
    return out


def cable_completion_traces(cables: Iterable[Any],
                            cable_length: Mapping[str, Any] | None
                            ) -> list[ControlTrace]:
    """B-8 阶段 8：索承成桥态逐索血缘（斜拉/悬索共用 [CABLE] 段）。

    逐索 T/L0/dL 全部入参数来源；``T <= 0`` 判 ``fail``——受压索是异常
    信号（血缘层仍是校核完成：验算已做、结论超限/异常），与 Check 层的
    体系判定（「索无受压」等）分层各司其职。找形坐标（悬索 cable_shape）
    由调用方经 Check 层呈现，此处不重复派生。
    """
    out: list[ControlTrace] = []
    for c in cables or []:
        if not isinstance(c, Mapping):
            continue
        t = c.get("T")
        ok = _finite(t) and t > 0
        out.append(ControlTrace(
            check_name=f"索承成桥态索力 E{c.get('elem')}",
            status="pass" if ok else "fail",
            location={"stage": "成桥态",
                      "load_case": "自重+初应变非线性平衡",
                      "element": c.get("elem"), "end": "cable"},
            required_location=("stage", "load_case", "element", "end"),
            code_version="FEM-Eigen 内核成桥态平衡解",
            code_clause="[CABLE] 段逐索轴力（受压即异常信号）",
            parameter_sources=[
                {"name": k, "value": c.get(k), "source": f"{SOURCE_CABLE_3D}#cables"}
                for k in ("T", "L0", "chord", "Ltarget", "dL")],
            value=(float(t) if _finite(t) else None), unit="N",
            detail=(f"T={t} L0={c.get('L0')} dL={c.get('dL')} "
                    f"anchor={c.get('anchor')}"),
            assumptions=["成桥索力来自内核非线性平衡解；线性阶段索按桁架"
                         "允许受压，由调用方口径区分异常"],
            source=SOURCE_CABLE_3D,
        ))
    cl = cable_length or {}
    if isinstance(cl, Mapping) and cl.get("status"):
        out.append(ControlTrace(
            check_name="索承成桥态几何闭合",
            status=("pass" if str(cl.get("status")) == "ok"
                    and cl.get("converged") else "fail"),
            location={"stage": "成桥态", "load_case": "几何闭合迭代",
                      "element": "system", "end": "cable"},
            required_location=("stage", "load_case", "element", "end"),
            code_version="FEM-Eigen 内核",
            code_clause="[LENGTH] 几何闭合迭代（MAXLENITER/TOL）",
            parameter_sources=[
                {"name": k, "value": cl.get(k),
                 "source": f"{SOURCE_CABLE_3D}#cable_length"}
                for k in ("status", "converged", "niter", "error", "kind")],
            value=(_finite(cl.get("niter")) and float(cl["niter"]) or None),
            unit="1",
            detail=(f"status={cl.get('status')} converged={cl.get('converged')} "
                    f"niter={cl.get('niter')} kind={cl.get('err_kind')}"),
            assumptions=["几何闭合误差是过程收敛量，不作规范合格判定"],
            source=SOURCE_CABLE_3D,
        ))
    return out


def stage_cable_traces(stage_cables: Mapping[Any, Any]) -> list[ControlTrace]:
    """B-8 阶段 8：施工阶段逐索血缘（拱桥调索等，键 (stage, elem)）。"""
    out: list[ControlTrace] = []
    for key, row in (stage_cables or {}).items():
        if not isinstance(row, Mapping):
            continue
        st, eid = key if isinstance(key, tuple) else (None, None)
        t = row.get("T")
        out.append(ControlTrace(
            check_name=f"施工阶段索力 STAGE{st} E{eid}",
            status="pass" if (_finite(t) and t > 0) else "fail",
            location={"stage": st, "load_case": "本阶段目标索力张拉",
                      "element": eid, "end": "cable"},
            required_location=("stage", "load_case", "element", "end"),
            code_version="FEM-Eigen 内核阶段正装",
            code_clause="[CABLE_STAGE] 逐阶段逐索轴力与目标偏差",
            parameter_sources=[
                {"name": k, "value": row.get(k),
                 "source": f"{SOURCE_STAGE_CABLE}#stage_cables"}
                for k in ("T", "L0", "target", "dev", "Tdes", "devDes")],
            value=(float(t) if _finite(t) else None), unit="N",
            detail=(f"T={t} target={row.get('target')} dev={row.get('dev')} "
                    f"Tdes={row.get('Tdes')} devDes={row.get('devDes')}"),
            assumptions=["阶段索力为目标索力张拉后的平衡值；线性阶段索按"
                         "桁架允许受压，由调用方口径区分异常"],
            source=SOURCE_STAGE_CABLE,
        ))
    return out


def trace_cell(item: Mapping[str, Any]) -> str:
    """把一条绑定审计渲染成「血缘」列单元格文本（报告渲染共用）。"""
    state = str(item.get("state") or "")
    fams = tuple(item.get("families") or ())
    label = fams[0] if fams else ""
    if len(fams) > 1:
        label += f"+{len(fams) - 1} 族"
    n, nc, ni = (int(item.get("n_traces") or 0),
                 int(item.get("n_complete") or 0),
                 int(item.get("n_incomplete") or 0))
    if state == STATE_INFO:
        return "—"
    if state == STATE_NO_FAMILY:
        return "未注册血缘族"
    if state == STATE_UNBOUND:
        return f"未绑定（{label} 未产出）" if label else "未绑定"
    if state == STATE_BOUND_COMPLETE:
        return f"{label} {n}/{n} 校核完成"
    if state == STATE_BOUND_INCOMPLETE:
        return f"{label} {nc}/{n} 完成，{ni} 未完成"
    return "未注册血缘族"
