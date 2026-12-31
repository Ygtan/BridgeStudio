"""B-6d 内核主线：3D 施工阶段粘结滑移—开裂本构耦合（*STAGE BOND=1）。

FEM-Eigen 在 ``COUPLE=1`` 的组合截面刚度上，按 ``section.hpp`` 混凝土纤维
受拉开裂本构（与 CR 纤维梁 ``crMakeElemData`` 同源的 8×4 Gauss 等效矩形
纤维）统计受拉开裂纤维面积比 ρcr，再由唯象双线性粘结滑移本构得传递效率 η：

    s  = Lb · ρcr · (σp / Ep)             （平均相对滑移，m）
    η  = 1                                s <= s0
    η  = (su − s) / (su − s0)             s0 < s < su
    η  = 0                                s >= su

以 η 折减钢束对 EA / EIy / EIz / GJ 的贡献并固定点迭代至自洽。本模块只
读消费内核 ``stage bond slip`` 段，与 ``stage section stiffness`` 段逐行
同源互核并生成 B-8 血缘；不重算力学，默认未开启 BOND=1 时结果为空。

口径与边界（如实写入血缘 assumptions）：按**本阶段增量位移**反算混凝土端
截面应变，不含累计裂缝历史、循环荷载退化、钢筋/箍筋屈服、裂缝间张力
stiffening 的 3D 实体粘结场、惯性积耦合 ⟨ey·ez⟩、钢束自身极惯性与 BEAM7
翘曲 Iw。
"""

from __future__ import annotations

import math
import re
from typing import Any

SECTION = "stage bond slip"
CODE_VERSION = "JTG 3362-2018"
CODE_CLAUSE = (
    "JTG 3362-2018 预应力混凝土开裂截面粘结传力折减"
    "（唯象双线性 bond-slip + 纤维受拉开裂退出）")
RE_ROW = re.compile(r"^STAGE(\d+)\s+E(\d+)\s+(.*)$")
NUM_KEYS = (
    "RHOCR", "SLIP", "ETA", "SIGMAP", "EAP", "EAP_EFF",
    "EIYP_EFF", "EA", "EIY")
LATERAL_KEYS = ("EIZP_EFF", "GJP_EFF", "EIZ", "GJ")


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


def parse_bond_slip_section(lines: list[str] | None) -> list[dict[str, Any]]:
    """把内核 ``stage bond slip`` 段行解析为结构化明细（水平向列可选）。"""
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
        # B-6e：CRACKHIST=1 的阶段行可选携带累计开裂比；缺失 = 本阶段未启用。
        if "RHOHIST" in kv:
            row["RHOHIST"] = _f(kv["RHOHIST"])
            row["crack_hist"] = True
        for k in ("ITER", "CONV"):
            if k in kv:
                try:
                    row[k] = int(kv[k])
                except ValueError:
                    row[k] = None
        rows.append(row)
    return rows


def _close(a: float | None, b: float, scale: float, rtol: float,
           atol: float) -> bool:
    if a is None or not math.isfinite(a) or not math.isfinite(b):
        return False
    return abs(a - b) <= max(atol, rtol * max(scale, abs(b)))


def audit_bond_slip_rows(
    rows: list[dict[str, Any]] | None,
    *,
    section_rows: list[dict[str, Any]] | None = None,
    bond_params: dict[int, tuple[float, float]] | None = None,
    rtol: float = 1e-7,
    atol: float = 1e-6,
) -> dict[str, Any]:
    """逐行同源互核：区间、η·EAP 折减、双线性滑移自洽、与组合刚度一致。"""
    items = rows or []
    violations: list[dict[str, Any]] = []
    by_stage: dict[int, int] = {}
    sec_of = {(int(r["stage"]), int(r["elem"])): r for r in (section_rows or [])}
    lateral_seen = 0
    hist_seen: dict[Any, float] = {}

    def bad(r: dict[str, Any], reason: str) -> None:
        violations.append({"stage": r.get("stage"), "elem": r.get("elem"),
                           "reason": reason})

    for r in items:
        st = r.get("stage")
        if isinstance(st, int):
            by_stage[st] = by_stage.get(st, 0) + 1
        vals = {k: _f(r.get(k)) for k in NUM_KEYS}
        missing = [k for k in NUM_KEYS if vals[k] is None]
        if missing:
            bad(r, "缺少数值列 " + ",".join(missing))
            continue
        rho, slip, eta, sigp = (vals[k] for k in ("RHOCR", "SLIP", "ETA", "SIGMAP"))
        eap, eapeff, eiypeff, ea, eiy = (
            vals[k] for k in ("EAP", "EAP_EFF", "EIYP_EFF", "EA", "EIY"))
        iters, conv = r.get("ITER"), r.get("CONV")
        if not (0.0 <= rho <= 1.0 and slip >= 0.0 and 0.0 <= eta <= 1.0
                and sigp >= 0.0 and eap >= 0.0 and eapeff >= 0.0
                and ea > 0.0 and eiy > 0.0):
            bad(r, "RHOCR/SLIP/ETA/SIGMAP/EAP/EA/EIY 越界或非正")
            continue
        if not isinstance(iters, int) or iters < 1 or conv not in (0, 1):
            bad(r, "ITER/CONV 非法")
            continue
        if conv != 1:
            bad(r, "粘结滑移固定点未收敛")
            continue
        if not _close(eapeff, eta * eap, max(1.0, abs(eap)), rtol, atol):
            bad(r, "EAP_EFF ≠ ETA·EAP")
            continue
        bp = (bond_params or {}).get(st)
        if bp is not None:
            s0, su = bp
            expect = (1.0 if slip <= s0 else
                      0.0 if slip >= su else (su - slip) / (su - s0))
            if not _close(eta, expect, 1.0, rtol, atol):
                bad(r, "ETA 与双线性 bond-slip 本构不符")
                continue
        elif slip == 0.0 and eta != 1.0:
            bad(r, "SLIP=0 时 ETA 必须为 1")
            continue
        present = [k for k in LATERAL_KEYS if r.get(k) is not None]
        if present and len(present) != len(LATERAL_KEYS):
            bad(r, "水平/扭转列必须完整给出（EIZP_EFF/GJP_EFF/EIZ/GJ）")
            continue
        # B-6e：累计开裂比行必须有限且不小于本阶段即时 ρ；同单元跨阶段单调
        # 不减（受拉开裂不可逆，包络只增不减）。
        rho_hist = _f(r.get("RHOHIST"))
        if r.get("crack_hist"):
            if rho_hist is None or not (rho_hist >= rho):
                bad(r, "RHOHIST 缺失或小于本阶段即时 RHOCR")
                continue
            prev = hist_seen.get(r.get("elem"))
            if prev is not None and rho_hist < prev - 1e-12:
                bad(r, "RHOHIST 相对本阶段序号出现回退（违反不可逆包络）")
                continue
            hist_seen[r.get("elem")] = rho_hist
        if present:
            lateral_seen += 1
            lv = {k: _f(r.get(k)) for k in LATERAL_KEYS}
            if not (lv["GJP_EFF"] >= 0.0 and lv["EIZP_EFF"] >= 0.0
                    and lv["EIZ"] > 0.0 and lv["GJ"] > 0.0
                    and not _close(lv["GJP_EFF"],
                                   eiypeff + lv["EIZP_EFF"],
                                   max(1.0, abs(lv["GJP_EFF"])), rtol, atol)):
                bad(r, "GJP_EFF ≠ EIYP_EFF + EIZP_EFF（平行轴极惯性恒等式）")
                continue
        key = (st, r.get("elem"))
        if key in sec_of:
            sr = sec_of[key]
            checks = [("EAP", "EAP_EFF"), ("EIYP", "EIYP_EFF"),
                      ("EA", "EA"), ("EIY", "EIY")]
            if present:
                checks += [("EIZP", "EIZP_EFF"), ("GJ", "GJ"),
                           ("EIZ", "EIZ")]
            for sk, bk in checks:
                sv = _f(sr.get(sk))
                if sv is None or not _close(vals[bk], sv,
                                            max(1.0, abs(sv)), rtol, atol):
                    bad(r, f"{bk} 与 stage section stiffness 的 {sk} 不一致")
                    break
    return {"status": "ok" if not violations else "failed",
            "rows": len(items), "violations": violations,
            "by_stage": by_stage, "lateral_rows": lateral_seen,
            "source": SECTION}


def bond_slip_traces(
    rows: list[dict[str, Any]] | None,
    *,
    audit: dict[str, Any] | None = None,
    section_rows: list[dict[str, Any]] | None = None,
    bond_params: dict[int, tuple[float, float]] | None = None,
    code_version: str = CODE_VERSION,
) -> list[Any]:
    """把逐阶段逐单元粘结滑移明细绑定 B-8 统一控制血缘。"""
    from bridgestudio.result.result_trace import ControlTrace

    items = rows or []
    aud = audit or audit_bond_slip_rows(
        items, section_rows=section_rows, bond_params=bond_params)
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
        detail = (f"RHOCR={r.get('RHOCR')} SLIP={r.get('SLIP')} "
                  f"ETA={r.get('ETA')} SIGMAP={r.get('SIGMAP')} "
                  f"EAP={r.get('EAP')} EAP_EFF={r.get('EAP_EFF')} "
                  f"EIYP_EFF={r.get('EIYP_EFF')} EA={r.get('EA')} "
                  f"EIY={r.get('EIY')}")
        if lateral:
            detail += (f" EIZP_EFF={r.get('EIZP_EFF')}"
                       f" GJP_EFF={r.get('GJP_EFF')}"
                       f" EIZ={r.get('EIZ')} GJ={r.get('GJ')}")
        hist = _f(r.get("RHOHIST"))
        if r.get("crack_hist"):
            detail += f" RHOHIST={hist}"
        detail += " T=" + (",".join(r.get("tendons") or []) or "0")
        assumptions = [
            "按本阶段增量位移反算混凝土端截面应变；ρcr 由与 CR 梁同源的"
            " 8×4 Gauss 等效矩形纤维按 materialStress(CONCRETE, ft) 统计",
            "s = Lb·ρcr·(σp/Ep)，η 取双线性退化 "
            "1 / (su−s)/(su−s0) / 0（唯象平均滑移折减，非 3D 实体粘结单元）",
        ]
        if r.get("crack_hist"):
            assumptions.append(
                "本阶段启用累计裂缝历史（CRACKHIST=1）：受拉开裂不可逆，"
                f"有效开裂比取 ρ_hist=max(此前阶段包络, 本阶段即时 ρ)="
                f"{r.get('RHOHIST')}（即时 ρ={r.get('RHOCR')}）参与滑移与 η")
        assumptions.append(
            "以 η 折减钢束组合刚度并固定点迭代；不含疲劳 S-N 循环荷载退化、"
            "钢筋/箍筋屈服、裂缝间张力 stiffening 场、惯性积耦合 ⟨ey·ez⟩、"
            "钢束自身极惯性与 BEAM7 翘曲 Iw")
        params_keys = list(keys)
        if r.get("crack_hist"):
            params_keys.append("RHOHIST")
        params = [{"name": k, "value": r.get(k), "source": SECTION}
                  for k in params_keys]
        params += [{"name": k, "value": r.get(k), "source": SECTION}
                   for k in ("ITER", "CONV")]
        out.append(ControlTrace(
            check_name=f"PSC粘结滑移—开裂耦合 STAGE{r['stage']} E{r['elem']}",
            status="fail" if unverified else "pass",
            location={"stage": int(r["stage"]),
                      "load_case": ("施工阶段粘结滑移（双向偏心与扭转）" if lateral
                                    else "施工阶段粘结滑移（竖向偏心）"),
                      "element": int(r["elem"])},
            required_location=("stage", "load_case", "element"),
            code_version=code_version,
            code_clause=CODE_CLAUSE,
            parameter_sources=params,
            value=_f(r.get("ETA")),
            unit="1",
            detail=detail,
            assumptions=assumptions,
            unverified=unverified, source=SECTION,
        ))
    return out


def evaluate(bundle: dict[str, Any] | None) -> dict[str, Any]:
    """对 ``raw['stage_bond_slip']`` 包做解析状态、同源互核与血缘派生。"""
    bundle = bundle or {}
    rows = list(bundle.get("rows") or [])
    if not rows and bundle.get("lines"):
        rows = parse_bond_slip_section(bundle["lines"])
    sec_rows = list(bundle.get("section_rows") or [])
    params = bundle.get("bond_params") or {}
    aud = audit_bond_slip_rows(rows, section_rows=sec_rows, bond_params=params)
    return {"status": aud["status"], "rows": rows, "audit": aud,
            "traces": bond_slip_traces(rows, audit=aud,
                                       section_rows=sec_rows,
                                       bond_params=params),
            "source": SECTION}
