"""B-6 内核主线：3D 阶段预应力主/次弯矩分离（*STAGE SECONDARY=1）。

FEM-Eigen 在 SECONDARY=1 时真跑「仅本阶段预应力等效荷载」工况，回算每根
梁端 Np、Mr（My），并按同阶段张拉束净截面偏心给出 M1 = Σ(−Pe·e_pn)；
M_p2 = M_r − M_1（JTG 3362-2018 §6.1.6 条文说明）。

本模块只读消费内核写出的 ``stage prestress secondary`` 段，做同源互核并
生成 B-8 控制血缘；不重算力学、不把外荷载或累计效应混入 M_r。默认未开启
SECONDARY=1 时结果为空，不产生任何血缘，既有算例逐位不变。
"""

from __future__ import annotations

import math
import re
from typing import Any

SECTION = "stage prestress secondary"
CODE_VERSION = "JTG 3362-2018"
CODE_CLAUSE = "JTG 3362-2018 §6.1.6 条文说明（M_p2 = M_r − M_1）"
RE_ROW = re.compile(r"^STAGE(\d+)\s+E(\d+)\s*([ij])\s+(.*)$")


def _f(v: Any) -> float | None:
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if math.isfinite(x) else None


def _kv(rest: str) -> dict[str, str]:
    """按空白拆顶层 ``KEY=VALUE`` 令牌（PS 内嵌 '=' 但不含空格）。"""
    out: dict[str, str] = {}
    for tok in rest.split():
        key, sep, val = tok.partition("=")
        if sep and key:
            out[key] = val
    return out


def _contribs(ps: str) -> list[dict[str, Any]]:
    """解析 ``PS=1:Pe=900000,e=-0.4,M1=360000;2:...``；``0`` 表示无束。"""
    if not ps or ps == "0":
        return []
    out: list[dict[str, Any]] = []
    for item in ps.split(";"):
        if not item.strip():
            continue
        head, _, rest = item.partition(":")
        vals = {}
        for tok in rest.split(","):
            key, sep, val = tok.partition("=")
            if sep and key:
                vals[key] = val
        out.append({
            "tendon": int(head),
            "Pe": _f(vals.get("Pe")),
            "e": _f(vals.get("e")),
            "M1": _f(vals.get("M1")),
        })
    return out


def parse_secondary_section(lines: list[str] | None) -> list[dict[str, Any]]:
    """把内核 ``stage prestress secondary`` 段行解析为结构化明细。"""
    rows: list[dict[str, Any]] = []
    for raw in lines or []:
        line = str(raw).strip()
        if not line:
            continue
        m = RE_ROW.match(line)
        if not m:
            continue
        kv = _kv(m.group(4))
        tids = [int(x) for x in (kv.get("P") or "").split(",")
                if x.strip() and x.strip() not in ("0", "-")]
        ps = _contribs(kv.get("PS") or "")
        rows.append({
            "stage": int(m.group(1)),
            "elem": int(m.group(2)),
            "end": m.group(3),
            "tendons": tids,
            "Np": _f(kv.get("Np")),
            "Mr": _f(kv.get("Mr")),
            "M1": _f(kv.get("M1")),
            "Mp2": _f(kv.get("Mp2")),
            "pe": [c["Pe"] for c in ps],
            "ecc": [c["e"] for c in ps],
            "m1": [c["M1"] for c in ps],
            "contributions": ps,
        })
    return rows


def _close(a: float | None, b: float, scale: float, rtol: float,
           atol: float) -> bool:
    if a is None:
        return False
    return abs(a - b) <= max(atol, rtol * scale)


def audit_secondary_rows(rows: list[dict[str, Any]] | None,
                         *, rtol: float = 1e-6,
                         atol: float = 1e-3) -> dict[str, Any]:
    """逐梁端同源互核：M_p2=Mr−M1、M1=Σm1、m1=−Pe·e_pn、Pe>0。

    任一不满足就把该行记入 ``violations`` 且整体状态为 ``failed``；
    绝不把可疑行写成「校核完成」。
    """
    items = rows or []
    violations: list[dict[str, Any]] = []
    by_stage: dict[int, dict[str, int]] = {}

    def bad(row: dict[str, Any], why: str) -> None:
        violations.append({"stage": row.get("stage"), "elem": row.get("elem"),
                           "end": row.get("end"), "reason": why})

    for r in items:
        st = int(r.get("stage") or 0)
        agg = by_stage.setdefault(st, {"rows": 0, "tendon_ends": 0})
        agg["rows"] += 1
        np_, mr, m1, mp2 = (_f(r.get(k)) for k in ("Np", "Mr", "M1", "Mp2"))
        tids = list(r.get("tendons") or [])
        pe = list(r.get("pe") or [])
        ecc = list(r.get("ecc") or [])
        m1s = list(r.get("m1") or [])
        if any(v is None for v in (np_, mr, m1, mp2)):
            bad(r, "梁端 Np/Mr/M1/Mp2 缺失或非有限数")
            continue
        if not (len(tids) == len(pe) == len(ecc) == len(m1s)):
            bad(r, "P/PS 贡献列长度不一致")
            continue
        if tids:
            agg["tendon_ends"] += 1
        scale_m = max(1.0, abs(mr), abs(m1))
        if not _close(mp2, mr - m1, scale_m, rtol, atol):
            bad(r, f"Mp2 ≠ Mr−M1（{mp2} vs {mr - m1}）")
        if not _close(m1, sum(float(x or 0.0) for x in m1s),
                      max(1.0, abs(m1)), rtol, atol):
            bad(r, "M1 ≠ Σ(各束 M1)")
        if len(set(tids)) != len(tids):
            bad(r, "同一梁端重复束号")
        ax_sign: float | None = None
        for tid, p, e, c in zip(tids, pe, ecc, m1s):
            if p is None or e is None or c is None:
                bad(r, f"P{tid} 的 Pe/e/M1 缺失")
                continue
            if p <= 0.0:
                bad(r, f"P{tid} 的有效预加力 Pe 非正")
            prod = p * e
            sc = max(1.0, abs(c), abs(prod))
            if abs(prod) > atol and not _close(abs(c), abs(prod), sc, rtol, atol):
                bad(r, f"P{tid} 的 |M1| ≠ |Pe·e|")
            if abs(c) > atol and abs(prod) > atol:
                sgn = 1.0 if (c * prod > 0) else -1.0
                if ax_sign is None:
                    ax_sign = sgn
                elif ax_sign != sgn:
                    bad(r, f"P{tid} 偏心符号与同端其他束不一致")
    return {"status": "ok" if not violations else "failed",
            "rows": len(items), "violations": violations,
            "by_stage": by_stage, "source": SECTION}


def secondary_moment_map(rows: list[dict[str, Any]] | None) -> dict[tuple[int, int], dict[str, Any]]:
    """按 (阶段, 束号) 汇总通过的次弯矩分离结果，供上层显式补齐血缘。"""
    out: dict[tuple[int, int], dict[str, Any]] = {}
    for r in rows or []:
        if not r.get("tendons"):
            continue
        for tid in r["tendons"]:
            key = (int(r["stage"]), int(tid))
            agg = out.setdefault(key, {"Mp2": 0.0, "Mr": 0.0, "M1": 0.0, "ends": 0})
            for k in ("Mp2", "Mr", "M1"):
                agg[k] += float(r.get(k) or 0.0)
            agg["ends"] += 1
    return out


def secondary_traces(rows: list[dict[str, Any]] | None,
                     *, audit: dict[str, Any] | None = None,
                     code_version: str = CODE_VERSION,
                     code_clause: str = CODE_CLAUSE) -> list[Any]:
    """把逐梁端主/次弯矩分离明细绑定 B-8 统一控制血缘。"""
    from bridgestudio.result.result_trace import ControlTrace

    items = rows or []
    aud = audit or audit_secondary_rows(items)
    bad_by_row: dict[tuple[Any, ...], list[str]] = {}
    for v in aud.get("violations") or []:
        bad_by_row.setdefault((v.get("stage"), v.get("elem"), v.get("end")),
                              []).append(str(v.get("reason")))
    out: list[Any] = []
    for r in items:
        key = (r.get("stage"), r.get("elem"), r.get("end"))
        unverified = list(bad_by_row.get(key, []))
        params = [
            {"name": "Np", "value": r.get("Np"), "source": SECTION},
            {"name": "Mr", "value": r.get("Mr"), "source": SECTION},
            {"name": "M1", "value": r.get("M1"), "source": SECTION},
        ]
        for c in r.get("contributions") or []:
            tid = c.get("tendon")
            params.extend([
                {"name": f"P{tid}:Pe", "value": c.get("Pe"), "source": SECTION},
                {"name": f"P{tid}:e", "value": c.get("e"), "source": SECTION},
                {"name": f"P{tid}:M1", "value": c.get("M1"), "source": SECTION},
            ])
        out.append(ControlTrace(
            check_name=f"PSC主次弯矩分离 STAGE{r['stage']} E{r['elem']}/{r['end']}",
            status="fail" if unverified else "pass",
            location={"stage": int(r["stage"]),
                      "load_case": "仅预应力等效荷载",
                      "element": int(r["elem"]), "end": r["end"]},
            required_location=("stage", "load_case", "element", "end"),
            code_version=code_version, code_clause=code_clause,
            parameter_sources=params,
            value=_f(r.get("Mp2")), unit="N*m",
            detail=(f"Mr={r.get('Mr')} M1={r.get('M1')} Mp2={r.get('Mp2')} "
                    f"P={','.join(str(t) for t in (r.get('tendons') or [])) or '-'}"),
            assumptions=[
                "Mr 由内核真跑仅本阶段预应力等效荷载工况逐梁端回算，不含外荷载与累计效应",
                "M1 = Σ(−Pe·e_pn) 由同阶段张拉束净截面偏心给出",
                "M_p2 为截面端弯矩合力，不涉及应力纤维",
            ],
            unverified=unverified, source=SECTION,
        ))
    return out


def evaluate(bundle: dict[str, Any] | None) -> dict[str, Any]:
    """对 ``raw['stage_prestress_secondary']`` 包做解析状态与互核。"""
    bundle = bundle or {}
    rows = list(bundle.get("rows") or [])
    aud = audit_secondary_rows(rows)
    return {"status": aud["status"], "rows": rows, "audit": aud,
            "traces": secondary_traces(rows, audit=aud),
            "source": SECTION}
