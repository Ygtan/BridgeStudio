"""B-6b / B-6c 内核主线：3D 阶段钢束—混凝土组合截面协同刚度演化（*STAGE COUPLE=1）。

FEM-Eigen 在 COUPLE=1 时，把本阶段活跃且给出 AP/EP 的束按平行轴定理并入
混凝土阶段组合截面刚度（混凝土项沿用 B2c 的时变有效模量 Eeff(t)）：
    EA  = Eeff·A   + Σ Ep·Ap
    EIy = Eeff·Iy  + Σ Ep·Ap·⟨e_z²⟩
⟨e_z²⟩ 为竖向偏心沿单元长度的精确积分均值。仅当本阶段活跃束显式给出
EY=/EYPROFILE= 时（B-6c），追加水平向与扭转列：
    EIz = Eeff·Iz  + Σ Ep·Ap·⟨e_y²⟩
    GJ  = θ·G·J    + Σ Ep·Ap·⟨e_y²+e_z²⟩    (θ = Eeff/E)
且恒有 GJP = EIYP + EIZP。所有新增列均为可选：未出现时严格保持 B-6b
口径，不臆造补零。

本模块只读消费内核 ``stage section stiffness`` 段，逐阶段逐单元做同源互核
并生成 B-8 血缘；不重算力学、不把等效荷载口径冒充钢筋—混凝土粘结滑移/
开裂非线性。默认未开启 COUPLE=1 时结果为空，不产生任何血缘，既有算例
逐位不变。
"""

from __future__ import annotations

import math
import re
from typing import Any

SECTION = "stage section stiffness"
CODE_VERSION = "JTG 3362-2018"
CODE_CLAUSE = "JTG 3362-2018 组合截面弹性阶段刚度等效（My/EIy，竖向偏心）"
CODE_CLAUSE_LATERAL = (
    "JTG 3362-2018 组合截面弹性阶段刚度等效（My/Mz/T，双向偏心与扭转）")
RE_ROW = re.compile(r"^STAGE(\d+)\s+E(\d+)\s+(.*)$")
NUM_KEYS = ("Eeff", "A", "IY", "EAC", "EIYC", "EAP", "EIYP", "EA", "EIY")
LATERAL_KEYS = ("IZ", "G", "J", "EIZC", "EIZP", "EIZ", "GJC", "GJP", "GJ")


def _f(v: Any) -> float | None:
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if math.isfinite(x) else None


def _kv(rest: str) -> dict[str, str]:
    out: dict[str, str] = {}
    for tok in rest.split():
        key, sep, val = tok.partition("=")
        if sep and key:
            out[key] = val
    return out


def parse_section_stiffness_section(lines: list[str] | None) -> list[dict[str, Any]]:
    """把内核 ``stage section stiffness`` 段行解析为结构化明细（新列可选）。"""
    rows: list[dict[str, Any]] = []
    for raw in lines or []:
        line = str(raw).strip()
        if not line:
            continue
        m = RE_ROW.match(line)
        if not m:
            continue
        kv = _kv(m.group(3))
        tstr = kv.get("T") or "0"
        tids = [] if tstr == "0" else [
            x for x in tstr.split(",") if x.strip()]
        row: dict[str, Any] = {
            "stage": int(m.group(1)),
            "elem": int(m.group(2)),
            "tendons": tids,
        }
        for k in NUM_KEYS + LATERAL_KEYS:
            if k in kv:
                row[k] = _f(kv[k])
        rows.append(row)
    return rows


def _close(a: float | None, b: float, scale: float, rtol: float,
           atol: float) -> bool:
    if a is None:
        return False
    return abs(a - b) <= max(atol, rtol * scale)


def audit_section_stiffness_rows(rows: list[dict[str, Any]] | None,
                                 *, rtol: float = 1e-6,
                                 atol: float = 1e-2) -> dict[str, Any]:
    """逐阶段逐单元同源互核；坏行记 violations 且整体状态 failed。"""
    items = rows or []
    violations: list[dict[str, Any]] = []
    by_stage: dict[int, dict[str, int]] = {}

    def bad(row: dict[str, Any], why: str) -> None:
        violations.append({"stage": row.get("stage"), "elem": row.get("elem"),
                           "reason": why})

    for r in items:
        st = int(r.get("stage") or 0)
        agg = by_stage.setdefault(st, {"rows": 0, "coupled_rows": 0,
                                       "lateral_rows": 0})
        agg["rows"] += 1
        vals = {k: _f(r.get(k)) for k in NUM_KEYS}
        if any(v is None for v in vals.values()):
            bad(r, "组合截面刚度行缺字段或非有限数")
            continue
        ee, a, iy = vals["Eeff"], vals["A"], vals["IY"]
        eac, eiyc, eap, eiyp = (vals[k] for k in ("EAC", "EIYC", "EAP", "EIYP"))
        ea, eiy = vals["EA"], vals["EIY"]
        tids = list(r.get("tendons") or [])
        if not (ee > 0.0 and a > 0.0 and iy > 0.0):
            bad(r, "混凝土 Eeff / A / IY 必须为正")
            continue
        if eap < 0.0 or eiyp < 0.0:
            bad(r, "钢束组合刚度项 EAP / EIYP 不可为负")
        if not _close(eac, ee * a, max(1.0, abs(eac)), rtol, atol):
            bad(r, "EAC ≠ Eeff·A")
        if not _close(eiyc, ee * iy, max(1.0, abs(eiyc)), rtol, atol):
            bad(r, "EIYC ≠ Eeff·IY")
        if not _close(ea, eac + eap, max(1.0, abs(ea)), rtol, atol):
            bad(r, "EA ≠ EAC + EAP")
        if not _close(eiy, eiyc + eiyp, max(1.0, abs(eiy)), rtol, atol):
            bad(r, "EIY ≠ EIYC + EIYP")
        if (eap == 0.0) != (eiyp == 0.0):
            bad(r, "EAP 与 EIYP 必须同时为 0 或同时为正")
        if (not tids) != (eap == 0.0):
            bad(r, "T=0 与 EAP/EIYP 活跃状态不一致")
        if len(set(tids)) != len(tids):
            bad(r, "同一单元重复引用同一阶段束")

        present = [k for k in LATERAL_KEYS if r.get(k) is not None]
        if present and len(present) != len(LATERAL_KEYS):
            bad(r, "水平/扭转列必须完整给出（IZ/G/J/EIZC/EIZP/EIZ/GJC/GJP/GJ）")
            continue
        if not present:
            if tids:
                agg["coupled_rows"] += 1
            continue
        lvals = {k: _f(r.get(k)) for k in LATERAL_KEYS}
        iz, g, j, eizc, eizp, eiz, gjc, gjp, gj = (lvals[k] for k in LATERAL_KEYS)
        if not (iz > 0.0 and g > 0.0 and j > 0.0
                and gjc > 0.0 and eizp >= 0.0 and gjp >= 0.0):
            bad(r, "水平/扭转列的 IZ/G/J/GJC 必须为正且 EIZP/GJP 不可为负")
        else:
            theta = ee * a / eac   # = Eeff / E0（混凝土 E/G 同步时变折减系数）
            if not _close(eizc, ee * iz, max(1.0, abs(eizc)), rtol, atol):
                bad(r, "EIZC ≠ Eeff·IZ")
            elif not _close(gjc, theta * g * j, max(1.0, abs(gjc)), rtol, atol):
                bad(r, "GJC ≠ (Eeff·A/EAC)·G·J")
            elif not _close(eiz, eizc + eizp, max(1.0, abs(eiz)), rtol, atol):
                bad(r, "EIZ ≠ EIZC + EIZP")
            elif not _close(gjp, eiyp + eizp, max(1.0, abs(gjp)), rtol, atol):
                bad(r, "GJP ≠ EIYP + EIZP（平行轴极惯性恒等式）")
            elif not _close(gj, gjc + gjp, max(1.0, abs(gj)), rtol, atol):
                bad(r, "GJ ≠ GJC + GJP")
        agg["lateral_rows"] += 1
        if tids:
            agg["coupled_rows"] += 1
    return {"status": "ok" if not violations else "failed",
            "rows": len(items), "violations": violations,
            "by_stage": by_stage, "source": SECTION}


def section_stiffness_traces(rows: list[dict[str, Any]] | None,
                             *, audit: dict[str, Any] | None = None,
                             code_version: str = CODE_VERSION,
                             code_clause: str = CODE_CLAUSE) -> list[Any]:
    """把逐阶段逐单元组合截面刚度明细绑定 B-8 统一控制血缘。"""
    from bridgestudio.result.result_trace import ControlTrace

    items = rows or []
    aud = audit or audit_section_stiffness_rows(items)
    bad_by_row: dict[tuple[Any, ...], list[str]] = {}
    for v in aud.get("violations") or []:
        bad_by_row.setdefault((v.get("stage"), v.get("elem")),
                              []).append(str(v.get("reason")))
    out: list[Any] = []
    for r in items:
        key = (r.get("stage"), r.get("elem"))
        unverified = list(bad_by_row.get(key, []))
        lateral = all(r.get(k) is not None for k in LATERAL_KEYS)
        keys = NUM_KEYS + (LATERAL_KEYS if lateral else ())
        params = [
            {"name": k, "value": r.get(k), "source": SECTION}
            for k in keys
        ]
        detail = (f"Eeff={r.get('Eeff')} EAC={r.get('EAC')} "
                  f"EIYC={r.get('EIYC')} EAP={r.get('EAP')} "
                  f"EIYP={r.get('EIYP')}")
        if lateral:
            detail += (" IZ=" + str(r.get("IZ"))
                       + " G=" + str(r.get("G"))
                       + " J=" + str(r.get("J"))
                       + " EIZC=" + str(r.get("EIZC"))
                       + " EIZP=" + str(r.get("EIZP"))
                       + " EIZ=" + str(r.get("EIZ"))
                       + " GJC=" + str(r.get("GJC"))
                       + " GJP=" + str(r.get("GJP"))
                       + " GJ=" + str(r.get("GJ")))
        detail += " T=" + (",".join(r.get("tendons") or []) or "0")
        assumptions = (
            [
                "混凝土项沿用 B2c 的时变有效模量 Eeff(t)=E/(1+χ·φ(t))",
                "钢束项 ΣEp·Ap 与 ΣEp·Ap·⟨e_z²⟩ 按平行轴定理并入 EA/EIy",
                "⟨e_z²⟩ 为竖向偏心沿单元长度的精确积分均值（曲线筋按分段线性）",
                "仅竖向偏心（My/EIy）协同；不含水平向偏心、扭转协同、"
                "粘结滑移与开裂非线性本构",
            ] if not lateral else [
                "混凝土项沿用 B2c 的时变有效模量 Eeff(t)=E/(1+χ·φ(t))，"
                "混凝土 E/G 同按 θ=Eeff/E0 折减（等效恒定泊松比）",
                "钢束项按平行轴定理并入 EA/EIy/EIz/GJ："
                "EIzp=ΣEp·Ap·⟨e_y²⟩、GJp=ΣEp·Ap·⟨e_y²+e_z²⟩=EIYP+EIZP",
                "⟨e_z²⟩/⟨e_y²⟩ 为偏心沿单元长度的精确积分均值（分段线性）",
                "不含惯性积耦合 ⟨e_y·e_z⟩、钢束自身 Saint-Venant 极惯性、"
                "BEAM7 翘曲常数 Iw 协同、粘结滑移与开裂非线性本构",
            ])
        out.append(ControlTrace(
            check_name=f"PSC组合截面协同刚度 STAGE{r['stage']} E{r['elem']}",
            status="fail" if unverified else "pass",
            location={"stage": int(r["stage"]),
                      "load_case": ("施工阶段组合截面（双向偏心与扭转）" if lateral
                                    else "施工阶段组合截面（竖向偏心）"),
                      "element": int(r["elem"])},
            required_location=("stage", "load_case", "element"),
            code_version=code_version,
            code_clause=(CODE_CLAUSE_LATERAL if lateral else code_clause),
            parameter_sources=params,
            value=_f(r.get("GJ")) if lateral else _f(r.get("EIY")),
            unit="N*m^2",
            detail=detail,
            assumptions=assumptions,
            unverified=unverified, source=SECTION,
        ))
    return out


def evaluate(bundle: dict[str, Any] | None) -> dict[str, Any]:
    """对 ``raw['stage_section_stiffness']`` 包做解析状态与互核。"""
    bundle = bundle or {}
    rows = list(bundle.get("rows") or [])
    aud = audit_section_stiffness_rows(rows)
    return {"status": aud["status"], "rows": rows, "audit": aud,
            "traces": section_stiffness_traces(rows, audit=aud),
            "source": SECTION}
