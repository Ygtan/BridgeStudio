"""B-6a：PSC 施工阶段逐阶段损失、张拉/放张历史与截面形成时间轴（只读消费）。

评审要求「张拉历史、逐阶段损失、次内力、协同、截面形成」形成可追溯闭环。
本模块**不重算任何力学**，也不虚构缺失的混凝土阶段应力或次内力：它把
``SolveResult`` 中内核已经算出的三类证据串成一条逐阶段审计链：

* ``stage_prestress_loss``：``stage prestress loss`` 段的 σcon、σl1..σl6、
  σpe、RATIO（键 ``(张拉阶段, 束号)``）；逐项做「分项之和 = σpe」、
  「σpe/σcon = RATIO」、「P·RATIO = Pe」同源互核；
* ``stage_prestress_state``：``STAGEEVOL=1`` 的逐阶段龄期演化状态；按稳定
  束键 ``(T<t0阶段>, P<束号>)`` 检查龄期/T/有效系数/SL6 单调性，并与张拉
  阶段的分项损失明细做 SPE/LOSS/SL6 交叉核对；
* ``model.stages``：单元激活/钝化（截面形成）与 ``PRESTRESS_OFF/ON``
  （张拉生命周期）事件。

**诚实边界**：3D 内核目前是等效预加力路径，尚无独立 TENDON 筋单元与混凝土
协同，因此次内力 ``M_p2 = M_r − M_1``（JTG 3362-2018 §6.1.6 条文说明）
与混凝土阶段应力标为未分离/未追溯，进 ``unverified``；调用方只有显式提供
``secondary_moment`` / ``concrete_stress`` 时才能把这两项从缺口移出。
绝不拿等效荷载或应力比近似冒充协同分离，也不把「未校核」写成通过。
"""
from __future__ import annotations

import math
from typing import Any, Mapping

SOURCE = "bridgestudio.psc_stage_timeline"
SCHEMA = "bridgestudio.psc_stage_timeline"
VERSION = 1
CODE_VERSION = "JTG 3362-2018"
LOSS_TAGS = ("SL1", "SL2", "SL3", "SL4", "SL5", "SL6")
LOSS_KEYS = ("l1", "l2", "l3", "l4", "l5", "l6")
REQUIRED_LOSS_FIELDS = ("SIGMA_CON", "SPE", "RATIO", *LOSS_TAGS)
SECONDARY_BASIS = "JTG 3362-2018 §6.1.6 条文说明（M_p2 = M_r − M_1，M_1 = N_p·e_pn）"
_REL_TOL = 1e-6


def _f(v: Any) -> float | None:
    if isinstance(v, bool) or v is None:
        return None
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if math.isfinite(x) else None


def _key(k: Any) -> tuple[int, int] | None:
    if isinstance(k, (tuple, list)) and len(k) >= 2:
        a, b = _int(k[0]), _int(k[1])
        return (a, b) if a is not None and b is not None else None
    if isinstance(k, str) and "." in k:
        parts = k.split(".")
        a, b = _int(parts[0]), _int(parts[1])
        return (a, b) if a is not None and b is not None else None
    return None


def _int(v: Any) -> int | None:
    if isinstance(v, bool) or v is None:
        return None
    try:
        x = int(v)
    except (TypeError, ValueError):
        return None
    return x if x > 0 else None


def _close(a: float, b: float, scale: float, tol: float = _REL_TOL) -> bool:
    return abs(a - b) <= max(1e-6, tol * max(abs(scale), 1.0))


def _empty(status: str, note: str = "") -> dict[str, Any]:
    return {
        "schema": SCHEMA, "schema_version": VERSION, "source": SOURCE,
        "status": status, "code_version": CODE_VERSION,
        "basis": "kernel_stage_prestress_loss_and_state",
        "tendons": [], "stage_formation": [], "lifecycle": [],
        "loss_components": {}, "concrete_stress": {}, "secondary_moment": {},
        "secondary_status": "not_separated", "secondary_basis": SECONDARY_BASIS,
        "unverified": [], "counts": {"tendons_ok": 0, "tendons_rejected": 0,
                                     "stages": 0, "lifecycle_events": 0},
        "note": note,
    }


def _loss_row(stage: int, pid: int, raw: Mapping[str, Any],
              force: Mapping[str, Any] | None) -> dict[str, Any]:
    """逐字段核对一行分项损失；任何缺口/矛盾返回 rejected，不补零。"""
    base: dict[str, Any] = {"stage": stage, "pid": pid}
    missing = [k for k in REQUIRED_LOSS_FIELDS if _f(raw.get(k)) is None]
    if missing:
        return {**base, "status": "rejected",
                "reason": f"分项损失缺字段或非有限数：{', '.join(missing)}"}
    vals = {k: _f(raw.get(k)) for k in REQUIRED_LOSS_FIELDS}
    sig_con = vals["SIGMA_CON"]
    spe = vals["SPE"]
    ratio = vals["RATIO"]
    if sig_con <= 0.0 or spe < 0.0 or not (0.0 < ratio <= 1.0):
        return {**base, "status": "rejected",
                "reason": "σcon / SPE / RATIO 越界"}
    if any(vals[k] < -1e-9 * max(sig_con, 1.0) for k in LOSS_TAGS):
        return {**base, "status": "rejected",
                "reason": "σl1..σl6 含负损失"}
    total_loss = sum(vals[k] for k in LOSS_TAGS)
    if not _close(sig_con - total_loss, spe, sig_con):
        return {**base, "status": "rejected",
                "reason": f"σcon−Σσli={sig_con - total_loss:.6g} 与 SPE={spe:.6g} 不符"}
    if not _close(spe / sig_con, ratio, 1.0):
        return {**base, "status": "rejected",
                "reason": f"σpe/σcon={spe / sig_con:.9g} 与 RATIO={ratio:.9g} 不符"}
    out: dict[str, Any] = {
        **base, "status": "ok", "sigma_con": sig_con,
        "sigma_pe": spe, "ratio": ratio, "total_loss": total_loss,
        "loss": {LOSS_KEYS[i]: vals[tag] for i, tag in enumerate(LOSS_TAGS)},
        "source": "stage_prestress_loss",
    }
    if force is not None:
        p = _f(force.get("P"))
        pe = _f(force.get("Pe"))
        if p is None or pe is None:
            return {**base, "status": "rejected",
                    "reason": "stage_prestress 段缺 P/Pe，无法同源互核"}
        if p <= 0.0 or pe <= 0.0 or not _close(p * ratio, pe, pe):
            return {**base, "status": "rejected",
                    "reason": f"P·RATIO={p * ratio:.6g} 与 Pe={pe:.6g} 不符"}
        out["P"] = p
        out["Pe"] = pe
    return out


def _age_evolution_checks(state: Mapping[str, Any],
                          loss_by_key: Mapping[tuple[int, int], dict[str, Any]],
                          unverified: list[str]) -> dict[str, Any]:
    """按稳定束键核对龄期演化单调性，并与张拉时刻分项明细交叉核对。"""
    st = str(state.get("status") or "state_no_section")
    if st == "state_not_requested":
        unverified.append("未启用 STAGEEVOL=1，跨阶段龄期损失演化未追溯")
        return {"status": st, "groups": 0, "cross_checked": 0, "violations": []}
    if st != "state_ok":
        unverified.append(f"阶段预应力龄期演化状态不可用（{st}）："
                          f"{str(state.get('reason') or '')}")
        return {"status": st, "groups": 0, "cross_checked": 0, "violations": []}
    by_tendon: dict[tuple[int, int], list[Mapping[str, Any]]] = {}
    for row in state.get("rows") or []:
        if not isinstance(row, Mapping):
            continue
        t0, pid = _int(row.get("tension_stage")), _int(row.get("id"))
        if t0 is not None and pid is not None:
            by_tendon.setdefault((t0, pid), []).append(row)
    violations: list[str] = []
    cross = 0
    for key, rows in sorted(by_tendon.items()):
        rows = sorted(rows, key=lambda r: int(r.get("stage") or 0))
        for prev, cur in zip(rows, rows[1:]):
            if float(cur.get("T") or 0) < float(prev.get("T") or 0) - 1e-9:
                violations.append(f"T{t0} P{pid} 龄期 T 倒退")
            if float(cur.get("LOSS") or 0) > float(prev.get("LOSS") or 0) + 1e-8:
                violations.append(f"T{t0} P{pid} 有效系数 LOSS 反增")
            if float(cur.get("SPE") or 0) > float(prev.get("SPE") or 0) + 1e-3:
                violations.append(f"T{t0} P{pid} σpe 反增")
            if float(cur.get("SL6") or 0) < float(prev.get("SL6") or 0) - 1e-3:
                violations.append(f"T{t0} P{pid} σl6 反降")
        detail = loss_by_key.get(key)
        if detail is not None and detail.get("status") == "ok":
            first = rows[0]
            if int(first.get("stage") or 0) == key[0]:
                sc = float(detail["sigma_con"])
                if not _close(float(first.get("SPE") or 0), detail["sigma_pe"], sc):
                    violations.append(f"T{t0} P{pid} 张拉阶段 SPE 与分项明细不符")
                if not _close(float(first.get("LOSS") or 0), detail["ratio"], 1.0):
                    violations.append(f"T{t0} P{pid} 张拉阶段 LOSS 与 RATIO 不符")
                if not _close(float(first.get("SL6") or 0),
                              detail["loss"]["l6"], sc):
                    violations.append(f"T{t0} P{pid} 张拉阶段 SL6 与分项明细不符")
                cross += 1
    for v in violations:
        unverified.append(f"龄期演化互核失败：{v}")
    return {"status": "ok", "groups": len(by_tendon),
            "cross_checked": cross, "violations": violations}


def _stage_formation(model: Any, unverified: list[str]) -> tuple[
        list[dict[str, Any]], list[dict[str, Any]]]:
    """从模型阶段重建截面激活/钝化与预应力放张/重新激活事件。"""
    stages = getattr(model, "stages", None) or []
    if not stages:
        unverified.append("缺少模型阶段激活/钝化记录，截面形成未追溯")
        return [], []
    active: set[int] = set()
    formation: list[dict[str, Any]] = []
    lifecycle: list[dict[str, Any]] = []
    for st in sorted(stages, key=lambda s: int(getattr(s, "id", 0) or 0)):
        sid = int(getattr(st, "id", 0) or 0)
        act = [int(x) for x in (getattr(st, "activate", None) or [])]
        deact = [int(x) for x in (getattr(st, "deactivate", None) or [])]
        active.update(act)
        active.difference_update(deact)
        formation.append({
            "stage": sid, "time": _f(getattr(st, "time", 0.0)),
            "activate": act, "deactivate": deact,
            "active_elements": len(active),
            "activated_this_stage": len(act),
            "deactivated_this_stage": len(deact),
        })
        rel = [tuple(int(x) for x in p) for p in
               (getattr(st, "prestress_release", None) or [])]
        rea = [tuple(int(x) for x in p) for p in
               (getattr(st, "prestress_reactivate", None) or [])]
        if rel or rea:
            lifecycle.append({"stage": sid, "release": rel, "reactivate": rea})
    return formation, lifecycle


def evaluate(res: Any, model: Any = None, *,
             code_version: str = CODE_VERSION,
             concrete_stress: Mapping[Any, Any] | None = None,
             secondary_moment: Mapping[Any, Any] | None = None) -> dict[str, Any]:
    """消费真实求解结果，产出逐阶段损失/张拉历史/截面形成审计包。"""
    loss_raw = getattr(res, "stage_prestress_loss", None) or {}
    force_raw = getattr(res, "stage_prestress", None) or {}
    state = getattr(res, "stage_prestress_state", None) or {}
    if not isinstance(loss_raw, Mapping):
        loss_raw = {}
    if not isinstance(force_raw, Mapping):
        force_raw = {}
    if not isinstance(state, Mapping):
        state = {}
    if not loss_raw and not force_raw:
        return _empty("not_applicable", "结果中没有阶段预应力分项损失/有效预加力段。")

    out = _empty("incomplete")
    out["code_version"] = code_version
    force_map: dict[tuple[int, int], dict[str, Any]] = {}
    for k, v in force_raw.items():
        nk = _key(k)
        if nk is not None and isinstance(v, Mapping):
            force_map[nk] = dict(v)
    # 内核 stage_prestress 段只写 Pe；张拉控制力 P 在 STAGEEVOL 状态行的
    # 首次张拉阶段 (stage == tension_stage) 给出。按稳定束键补齐，不做反造。
    p_at_tension: dict[tuple[int, int], float] = {}
    if state.get("status") == "state_ok":
        for row in state.get("rows") or []:
            if not isinstance(row, Mapping):
                continue
            t0, pid = _int(row.get("tension_stage")), _int(row.get("id"))
            pval = _f(row.get("P"))
            if (t0 is not None and pid is not None and pval is not None
                    and int(row.get("stage") or 0) == t0):
                p_at_tension[(t0, pid)] = pval
    for nk, pval in p_at_tension.items():
        if nk in force_map and "P" not in force_map[nk]:
            force_map[nk]["P"] = pval
            force_map[nk]["P_source"] = "stage_prestress_state"

    by_key: dict[tuple[int, int], dict[str, Any]] = {}
    loss_components: dict[tuple[int, int], dict[str, float]] = {}
    for k, raw in sorted(loss_raw.items(), key=lambda kv: str(kv[0])):
        nk = _key(k)
        if nk is None or not isinstance(raw, Mapping):
            out["unverified"].append(f"分项损失键无法解析：{k!r}")
            continue
        row = _loss_row(nk[0], nk[1], raw, force_map.get(nk))
        by_key[nk] = row
        if row["status"] == "ok":
            loss_components[nk] = dict(row["loss"])
            out["tendons"].append(row)
        else:
            out["unverified"].append(
                f"STAGE{nk[0]} P{nk[1]} 分项损失拒绝：{row['reason']}")

    # 只有 LOSS= 而无 LOSSREF 的束：没有分项明细，不把固定损失伪造成 σl1..σl6。
    for nk in sorted(set(force_map) - set(by_key)):
        out["unverified"].append(
            f"STAGE{nk[0]} P{nk[1]} 仅有有效预加力段，无 σl1..σl6 分项损失明细")
    out["loss_components"] = loss_components

    age = _age_evolution_checks(state, by_key, out["unverified"])
    out["age_evolution"] = age

    formation, lifecycle = _stage_formation(model, out["unverified"])
    out["stage_formation"] = formation
    out["lifecycle"] = lifecycle
    if state.get("status") == "state_ok":
        for row in state.get("rows") or []:
            if isinstance(row, Mapping) and row.get("active") is False:
                out["unverified"].append(
                    f"STAGE{row.get('stage')} T{row.get('tension_stage')} "
                    f"P{row.get('id')} 处于放张状态，理论龄期状态保留但结构已卸载")

    if isinstance(concrete_stress, Mapping) and concrete_stress:
        out["concrete_stress"] = dict(concrete_stress)
    else:
        out["unverified"].append("混凝土阶段应力未追溯")

    if isinstance(secondary_moment, Mapping) and secondary_moment:
        out["secondary_moment"] = dict(secondary_moment)
        out["secondary_status"] = "provided_externally"
    else:
        out["unverified"].append("钢束—混凝土协同次内力未分离追溯")

    out["counts"] = {
        "tendons_ok": len(out["tendons"]),
        "tendons_rejected": sum(1 for r in by_key.values()
                                if r["status"] != "ok"),
        "stages": len(formation),
        "lifecycle_events": len(lifecycle),
    }
    if not out["tendons"]:
        out["unverified"].append("无通过同源互核的分项损失记录")
    elif not out["unverified"]:
        out["status"] = "complete"
    return out


def loss_components_map(timeline: Mapping[str, Any]) -> dict[tuple[int, int], dict[str, float]]:
    """提供 B-8 ``psc_stage_traces`` 所需的 ``(stage, pid) → σl1..σl6`` 映射。"""
    raw = timeline.get("loss_components") or {}
    return {_key(k): dict(v) for k, v in raw.items() if _key(k) and isinstance(v, Mapping)
            }  # type: ignore[misc]


def concrete_stress_map(timeline: Mapping[str, Any]) -> dict[tuple[int, int], float]:
    """返回显式提供的混凝土阶段应力（未提供则为空，不补零）。"""
    out: dict[tuple[int, int], float] = {}
    for k, v in (timeline.get("concrete_stress") or {}).items():
        nk = _key(k)
        fv = _f(v)
        if nk is not None and fv is not None:
            out[nk] = fv
    return out


def secondary_moment_map(timeline: Mapping[str, Any]) -> dict[tuple[int, int], float]:
    """返回显式提供的次内力分离结果（未提供则为空，不造 M_p2）。"""
    out: dict[tuple[int, int], float] = {}
    for k, v in (timeline.get("secondary_moment") or {}).items():
        nk = _key(k)
        fv = _f(v)
        if nk is not None and fv is not None:
            out[nk] = fv
    return out


def table(timeline: Mapping[str, Any]) -> dict[str, Any] | None:
    """逐阶段分项损失审计表物料；无通过互核的记录返回 None。"""
    rows = timeline.get("tendons") or []
    if not rows:
        return None
    fmt = lambda v: f"{float(v) / 1e6:.4f}"
    body = [
        [str(r["stage"]), f"P{r['pid']}", fmt(r["sigma_con"]),
         *[fmt(r["loss"][k]) for k in LOSS_KEYS],
         fmt(r["sigma_pe"]), f"{float(r['ratio']):.6f}",
         fmt(r.get("Pe")) if r.get("Pe") is not None else "—"]
        for r in rows
    ]
    return {
        "title": "PSC 施工阶段逐阶段预应力损失审计（σl1..σl6）",
        "headers": ["张拉阶段", "束", "σcon (MPa)", "σl1", "σl2", "σl3",
                    "σl4", "σl5", "σl6", "σpe (MPa)", "有效比", "Pe (MN)"],
        "rows": body,
        "note": ("只读消费内核 stage prestress loss / stage prestress force / "
                 "STAGEEVOL=1 状态，逐项核对 σcon−Σσli=σpe、σpe/σcon=RATIO、"
                 "P·RATIO=Pe。单位：损失列均为 MPa。"
                 + (" 截面形成与放张历史见 model.stages。"
                    if timeline.get("stage_formation") else "")
                 + (" 钢束—混凝土协同次内力未分离，不构成规范签章校核结论。"
                    if timeline.get("secondary_status") != "provided_externally" else "")),
    }


def formation_table(timeline: Mapping[str, Any]) -> dict[str, Any] | None:
    """截面形成（激活/钝化）与预应力生命周期事件表物料。"""
    rows = timeline.get("stage_formation") or []
    if not rows:
        return None
    life = {(int(r["stage"]), tuple(r.get("release") or ()),
             tuple(r.get("reactivate") or ())) for r in timeline.get("lifecycle") or []}
    body: list[list[Any]] = []
    for r in rows:
        sid = int(r["stage"])
        ev = [f"放张 {list(x)}" for x in life if x[0] == sid and x[1]]
        ev += [f"重新激活 {list(x)}" for x in life if x[0] == sid and x[2]]
        body.append([
            str(sid),
            f"{r['time']:.6g}" if r.get("time") is not None else "—",
            str(r["activated_this_stage"]), str(r["deactivated_this_stage"]),
            str(r["active_elements"]), "；".join(ev) or "—",
        ])
    return {
        "title": "施工阶段截面形成与预应力张拉生命周期",
        "headers": ["阶段", "龄期 t (d)", "激活单元", "钝化单元",
                    "累计有效单元", "预应力放张/重新激活"],
        "rows": body,
        "note": "由模型阶段激活/钝化与 PRESTRESS_OFF/ON 记录重建；不重算力学。",
    }


__all__ = [
    "SCHEMA", "VERSION", "SOURCE", "CODE_VERSION", "LOSS_TAGS", "LOSS_KEYS",
    "SECONDARY_BASIS", "evaluate", "loss_components_map", "concrete_stress_map",
    "secondary_moment_map", "table", "formation_table",
]
