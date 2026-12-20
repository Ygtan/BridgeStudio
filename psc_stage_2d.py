"""psc_stage_2d.py —— 2D 阶段束 PSC 应力/伸长量信息表（opt-in，设计辅助）。

只把同一次 ``example_stage.exe --stage-prestress-force`` 写出的 Pe 与模型
阶段束的 Ap/Ep/fpk 整理成信息表：

* σpe = Pe / Ap；
* 0.75·fpk 上限比较（与 3D ``tendon_geometry.psc_check_table`` 同口径）；
* 平均力弹性伸长量粗估 Δl ≈ (P+Pe)·L / (2·Ap·Ep)。

不反算 Pe、不重算损失、不建立真实筋单元、不改变任何求解结果，也不构成
规范承载力/裂缝或正常使用合格判定。L 由同一 ELEM 链按模型节点坐标与
E1/E2/F 或逐节点 PROFILE 重建为离散束线折线长度（F=0/常量 PROFILE 退化为
梁链长度；摩阻与锚固回缩
不另加）。
"""

from __future__ import annotations

import math
from typing import Any, Mapping

from psc_tendon_2d import tendon_polyline_geometry
from stage_lifecycle import lifecycle_summary

SOURCE = ("BridgeSpec.stages[].prestresses(Ap/Ep/fpk) + "
          "Solve2DResult.prestress_stage_force")
STATE_SOURCE = ("BridgeSpec.stages[].prestresses(Ap/Ep/fpk) + "
                "Solve2DResult.prestress_stage_state（STAGEEVOL 最后阶段当前状态）")
DEFAULT_FPK = 1.86e9
CONTROL_RATIO = 0.75
BOUNDARY_NOTE = (
    "本表为 2D 阶段等效荷载束的 PSC 信息性辅助表：Pe 取自内核同一次 "
    "stage prestress force 段，σpe=Pe/Ap 与 0.75fpk 仅作张拉控制应力层面的"
    "信息性比较；伸长量按 P/Pe 平均力与离散束线长度（含 E1/E2/F 或 PROFILE）粗估，未计"
    "孔道摩阻、锚具回缩、松弛收缩徐变与真实筋—混凝土协同，也不是 Midas PSC "
    "验算或规范合格判定。Ap=0 时写「未做：未给 Ap」，不猜面积。"
)
STATE_BOUNDARY_NOTE = (
    "本表为 STAGEEVOL=1 模型在最后施工阶段末的 PSC 信息性辅助表：Pe 取自同一次"
    "阶段求解的 prestress_stage_state（不是张拉阶段即时值），σpe=Pe/Ap 与"
    "0.75fpk 仅作当前状态的张拉控制应力层面比较；伸长量仍按平均力与离散束线"
    "长度粗估，未计真实筋—混凝土协同或迭代耦合，也不构成规范合格判定。"
)

STATUS_TEXT: dict[str, str] = {
    "not_requested": "本次未请求 2D 阶段 PSC 应力/伸长量信息表（默认关闭），不出表。",
    "no_force": "本次没有可用的阶段有效预加力明细；需开启「2D 阶段有效预加力明细」并产生 force_ok，才出 PSC 信息表。",
    "no_stage_prestress": "模型没有施工阶段预应力束，无法生成 2D 阶段 PSC 信息表。",
    "ok": "2D 阶段 PSC 信息表：{n} 束，σpe=Pe/Ap 与 0.75fpk 仅作信息性比较。",
}
STATE_STATUS_TEXT: dict[str, str] = {
    "not_requested": "本次未启用 STAGEEVOL=1，不生成最终状态 PSC 信息表。",
    "no_state": "没有可用的阶段预应力演化状态，无法生成最终状态 PSC 信息表。",
    "no_stage_prestress": "模型没有施工阶段预应力束，无法生成最终状态 PSC 信息表。",
    "ok": "2D 最终状态 PSC 信息表：{n} 束，Pe 取自 STAGEEVOL 最后阶段当前值。",
}


def _fmt(v: float | None, digits: int = 2) -> str:
    if v is None or not math.isfinite(float(v)):
        return "—"
    return f"{float(v):.{digits}f}"


def status_text(d: dict[str, Any] | None) -> str:
    d = d or {}
    st = str(d.get("status") or "not_requested")
    text = STATUS_TEXT.get(st, "2D 阶段 PSC 信息表状态未知，不出表、不补零。")
    if st == "ok":
        return text.format(n=len(d.get("rows") or []))
    reason = d.get("reason")
    return text + (" 信息：" + str(reason)[-160:] if reason else "")


def _chain_length(spec: Any, elems: list[int] | None) -> float | None:
    """ELEM 链按模型节点坐标求和；缺节点/单元或长度非正返回 None。"""
    nodes = {int(getattr(n, "id", 0)): (
        float(getattr(n, "x", 0.0) or 0.0),
        float(getattr(n, "y", 0.0) or 0.0))
        for n in (getattr(spec, "nodes", None) or [])}
    by_id = {int(getattr(e, "id", 0)): e
             for e in (getattr(spec, "elements", None) or [])}
    total = 0.0
    found = False
    for eid in elems or []:
        e = by_id.get(int(eid))
        if e is None:
            continue
        a = nodes.get(int(getattr(e, "n1", 0) or 0))
        b = nodes.get(int(getattr(e, "n2", 0) or 0))
        if a is None or b is None:
            continue
        total += math.hypot(b[0] - a[0], b[1] - a[1])
        found = True
    return total if found and total > 0.0 else None


def _stage_length(spec: Any, ps: Any) -> float | None:
    """优先用与内核同式的离散束线长度；几何不完整时回退梁链弦长。"""
    geo = tendon_polyline_geometry(spec, ps)
    if geo is not None:
        return geo[1]
    return _chain_length(spec, getattr(ps, "elems", None) or [])


def evaluate(spec: Any, stage_force: dict[str, Any] | None, *,
             state_active: Mapping[tuple[int, int], bool] | None = None,
             lifecycle_used: bool = False) -> dict[str, Any]:
    """从模型阶段束 + 已解析 stage force 生成信息表状态与行。"""
    force = stage_force or {}
    fst = str(force.get("status") or "force_not_requested")
    if fst in ("force_not_requested", "not_requested"):
        return {"status": "not_requested", "source": SOURCE, "rows": []}
    if fst == "force_no_model":
        return {"status": "no_stage_prestress", "source": SOURCE, "rows": []}
    if fst != "force_ok":
        return {"status": "no_force", "source": SOURCE, "rows": [],
                "reason": fst + (": " + str(force.get("reason"))
                                 if force.get("reason") else "")}
    force_rows = force.get("rows") or []
    if not force_rows:
        return {"status": "no_force", "source": SOURCE, "rows": [],
                "reason": "force_ok 但无数据行"}
    force_map = {(int(r["stage"]), int(r["id"])): r for r in force_rows}
    tables = getattr(spec, "prestress_losses", None) or {}
    summary = lifecycle_summary(getattr(spec, "stages", None),
                                prestress_attr="prestresses")
    model_lifecycle = bool(summary.get("has_lifecycle", False))
    state_released = bool(state_active is not None
                          and any(not bool(v) for v in state_active.values()))
    used_lifecycle = bool(model_lifecycle or lifecycle_used or state_released)
    rows: list[list[str]] = []
    for st in getattr(spec, "stages", None) or []:
        sid = int(getattr(st, "id", 0) or 0)
        for idx, ps in enumerate(getattr(st, "prestresses", None) or [], 1):
            f = force_map.get((sid, idx))
            ap = float(getattr(ps, "Ap", 0.0) or 0.0)
            ep = float(getattr(ps, "Ep", 0.0) or 0.0) or 1.95e11
            fpk = float(getattr(ps, "fpk", 0.0) or 0.0)
            if fpk <= 0.0:
                lref = int(getattr(ps, "loss_ref", 0) or 0)
                lt = tables.get(lref)
                fpk = float(getattr(lt, "fpk", 0.0) or 0.0) if lt is not None else 0.0
            if fpk <= 0.0:
                fpk = DEFAULT_FPK
            p_val = float(f["P"]) if (f is not None and f.get("P") is not None) else None
            pe_val = float(f["PE"]) if (f is not None and f.get("PE") is not None) else None
            chain_len = _stage_length(spec, ps)
            sig = lim = elong = None
            key = (sid, idx)
            released = bool(
                model_lifecycle
                and not summary.get("final_active", {}).get(key, True))
            if state_active is not None and key in state_active:
                released = released or not bool(state_active[key])
            if released:
                status = "最终已放张（不评估）"
            elif ap <= 0.0:
                status = "未做：未给 Ap"
            elif p_val is None or pe_val is None:
                status = "未做：无同阶段有效预加力结果"
            else:
                sig = pe_val / ap
                lim = CONTROL_RATIO * fpk
                if chain_len is not None and ep > 0.0:
                    elong = 0.5 * (p_val + pe_val) * chain_len / (ap * ep)
                status = ("信息性通过" if sig <= lim * (1.0 + 1e-9)
                          else "信息性超限")
            rows.append([
                f"{sid} / {idx}",
                _fmt(ap * 1e6, 0),
                _fmt(p_val / 1e3 if p_val is not None else None, 1),
                _fmt(pe_val / 1e3 if pe_val is not None else None, 1),
                _fmt(sig / 1e6 if sig is not None else None, 2),
                _fmt(lim / 1e6 if lim is not None else None, 1),
                _fmt(chain_len, 3),
                _fmt(elong * 1000.0 if elong is not None else None, 2),
                status,
            ])
    if not rows:
        return {"status": "no_stage_prestress", "source": SOURCE, "rows": []}
    return {"status": "ok", "source": SOURCE, "rows": rows,
            "lifecycle_used": used_lifecycle}


def evaluate_state(spec: Any, stage_state: dict[str, Any] | None) -> dict[str, Any]:
    """用 STAGEEVOL 最后阶段当前状态生成 PSC 辅助表；不重算损失/力学。"""
    state = stage_state or {}
    st = str(state.get("status") or "state_not_requested")
    if st in ("state_not_requested", "state_no_section", "not_requested"):
        return {"status": "not_requested", "source": STATE_SOURCE, "rows": []}
    if st != "state_ok":
        return {"status": "no_state", "source": STATE_SOURCE, "rows": [],
                "reason": st + (": " + str(state.get("reason"))
                                if state.get("reason") else "")}
    final: dict[tuple[int, int], dict[str, Any]] = {}
    for r in state.get("rows") or []:
        key = (int(r["tension_stage"]), int(r["id"]))
        old = final.get(key)
        if old is None or int(r["stage"]) > int(old["stage"]):
            final[key] = r
    if not final:
        return {"status": "no_state", "source": STATE_SOURCE, "rows": [],
                "reason": "state_ok 但无数据行"}
    force_rows = [
        {"stage": key[0], "id": key[1], "P": r["P"], "PE": r["PE"]}
        for key, r in sorted(final.items())
    ]
    final_active = {key: bool(r.get("active", True))
                    for key, r in final.items()}
    state_lifecycle = any(not v for v in final_active.values())
    res = evaluate(
        spec, {"status": "force_ok", "rows": force_rows},
        state_active=final_active, lifecycle_used=state_lifecycle)
    if res.get("status") == "ok":
        wanted = {f"{sid} / {idx}" for sid, idx in final}
        res["rows"] = [row for row in res.get("rows") or [] if row[0] in wanted]
        if not res["rows"]:
            return {"status": "no_state", "source": STATE_SOURCE, "rows": [],
                    "reason": "最后阶段状态没有可匹配的模型阶段束"}
        res["source"] = STATE_SOURCE
        res["basis"] = "last_stage_evolved_state"
    return res


def state_status_text(d: dict[str, Any] | None) -> str:
    d = d or {}
    st = str(d.get("status") or "not_requested")
    text = STATE_STATUS_TEXT.get(st, "2D 最终状态 PSC 信息表状态未知，不出表、不补零。")
    if st == "ok":
        return text.format(n=len(d.get("rows") or []))
    reason = d.get("reason")
    return text + (" 信息：" + str(reason)[-160:] if reason else "")


def table(d: dict[str, Any] | None) -> dict[str, Any] | None:
    """信息表字典；状态非 ok 返回 None，不摆空表。"""
    if not d or d.get("status") != "ok" or not d.get("rows"):
        return None
    note = BOUNDARY_NOTE + " 来源：" + SOURCE + "。"
    if d.get("lifecycle_used"):
        note += (" 模型含阶段束放张/重新激活：最终已放张束在状态列标为"
                 "不评估，不参与 σpe ≤ 0.75fpk 比较；动作审计见阶段预应力"
                 "生命周期表。")
    return {
        "title": "2D 阶段 PSC 应力/伸长量辅助表（信息性）",
        "headers": ["阶段 / 束", "Ap (mm²)", "P (kN)", "Pe (kN)",
                    "σpe (MPa)", "0.75fpk (MPa)", "束线 L (m)",
                    "弹性伸长量 (mm)", "状态"],
        "rows": d["rows"],
        "note": note,
    }


def state_table(d: dict[str, Any] | None) -> dict[str, Any] | None:
    """STAGEEVOL 最后阶段当前状态 PSC 表；状态非 ok 返回 None。"""
    if not d or d.get("status") != "ok" or not d.get("rows"):
        return None
    note = STATE_BOUNDARY_NOTE + " 来源：" + STATE_SOURCE + "。"
    if d.get("lifecycle_used"):
        note += (" 模型含阶段束放张/重新激活：最终已放张束不参与 "
                 "σpe ≤ 0.75fpk 比较。")
    return {
        "title": "2D 阶段 PSC 应力/伸长量辅助表（STAGEEVOL 最终状态，信息性）",
        "headers": ["阶段 / 束", "Ap (mm²)", "P (kN)", "Pe (kN)",
                    "σpe (MPa)", "0.75fpk (MPa)", "束线 L (m)",
                    "弹性伸长量 (mm)", "状态"],
        "rows": d["rows"],
        "note": note,
    }
