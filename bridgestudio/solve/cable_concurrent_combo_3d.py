"""B-7b：索承体系成桥态切线刚度全并发活载状态与统一组合。

评审要求「通用移动荷载（线/面车道、多车道轮迹、并发响应进统一组合）」；
B-7a 已把梁格与面道多车道同位置并发接入组合，但索承体系（斜拉/悬索/协作）
在默认路径上仍被 ``concurrent_3d.solve_concurrent_3d`` 显式拒绝，内核
``cable_solver.exe`` 只输出逐车道独立的 ``[GIRDER_LIVE]`` N/My/Vz 极值包络，
把不同车位的分量极值拼成角点，不是并发设计值。

本模块消费内核 opt-in（``*CABLE_BRIDGE LIVE_STATE=1``）的
``[GIRDER_LIVE_STATE]`` 段：逐车道 × 逐主梁端在**成桥态一致切线刚度**上的
单位荷载影响线数组。对每个梁端、每个加载区模式（max/min 影响区），把重车
集中荷载 p 置于同一全局车头位置 x、各车道 UDL q 固定，逐分量在同一位置
求和，得到 N/My/Vz 真正并发的完整状态向量；再与 ``[GIRDEREND]`` 成桥恒载
按 JTG D60-2015 规则经 ``concurrent_3d.iter_concurrent_vectors`` 组合，
逐向量 ``state_id`` 绑定车头 x 与各车道节点/横向位置，供 B-8 血缘审计。

**纪律**：纵横向车道网格不一致、权重/影响线长度不符、并发极值突破逐车道
独立包络上下界时一律拒绝；不把不同车位的分量极值拼成并发值，不补出内核
未输出的 Vy/T/Mz 恒载分量。默认 ``LIVE_STATE=0`` 时全链路不执行。
"""
from __future__ import annotations

import math
from typing import Any, Mapping, Sequence

SOURCE = "bridgestudio.cable_concurrent_combo_3d"
SCHEMA = "bridgestudio.cable_live_state_influence"
VERSION = 1
CODE_VERSION = "JTG D60-2015"
BASIS = "completion_state_tangent_stiffness_linearized_live_load"
COMPONENTS = ("N", "My", "Vz")
_BOUND_TOL = 1e-7
_GRID_TOL = 1e-9
_SECTION = "[GIRDER_LIVE_STATE]"


def _f(v: Any) -> float | None:
    if isinstance(v, bool) or v is None:
        return None
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if math.isfinite(x) else None


def _csv_f(raw: str) -> list[float]:
    vals: list[float] = []
    for tok in str(raw).split(","):
        v = _f(tok)
        if v is None:
            raise ValueError(f"影响线数组含非有限分项：{tok!r}")
        vals.append(v)
    return vals


def _csv_i(raw: str) -> list[int]:
    out: list[int] = []
    for tok in str(raw).split(","):
        out.append(int(tok))
    return out


def parse_live_state_section(lines: Sequence[str] | None) -> dict[str, Any]:
    """只读解析内核 ``[GIRDER_LIVE_STATE]`` 段；缺段如实返回原因。"""
    rows = list(lines or [])
    if not rows:
        return {"status": "no_live_state_section", "source": SOURCE,
                "schema": SCHEMA, "schema_version": VERSION,
                "reason": "内核未输出 [GIRDER_LIVE_STATE] 段（需 *CABLE_BRIDGE LIVE_STATE=1）"}
    meta: dict[str, str] = {}
    lanes: dict[int, dict[str, Any]] = {}
    arrays: dict[tuple[int, int, int], dict[str, list[float]]] = {}
    for raw in rows:
        line = str(raw).strip()
        if not line:
            continue
        if line.startswith("L") and " npos=" in line:
            head, _, rest = line.partition(" ")
            try:
                li = int(head[1:])
            except ValueError as exc:
                return _fail(str(exc))
            kv = dict(token.split("=", 1) for token in rest.split()
                      if "=" in token)
            try:
                npos = int(kv["npos"])
                lane_count = int(kv["lane_count"])
                weights = _csv_f(kv["weights"])
                nodes = _csv_i(kv["nodes"])
                vals = {k: _f(kv[k]) for k in
                        ("q", "p", "impact", "reduction", "eccentricity", "factor")}
            except (KeyError, ValueError) as exc:
                return _fail(f"车道 L{li} 元数据非法：{exc}")
            if any(v is None for v in vals.values()):
                return _fail(f"车道 L{li} 元数据含非有限数值")
            if npos < 2 or len(weights) != npos or len(nodes) != npos:
                return _fail(f"车道 L{li} 的 npos/weights/nodes 长度不一致")
            if any(w <= 0.0 for w in weights):
                return _fail(f"车道 L{li} 的积分权重非正")
            factor = (vals["impact"] * vals["reduction"]
                      * lane_count * vals["eccentricity"])
            if not math.isclose(factor, vals["factor"],
                                rel_tol=1e-8, abs_tol=1e-12):
                return _fail(f"车道 L{li} 的 factor 与显式乘子不一致")
            lanes[li] = {"lane": li, "npos": npos, "q": vals["q"],
                         "p": vals["p"], "impact": vals["impact"],
                         "reduction": vals["reduction"],
                         "lane_count": lane_count,
                         "eccentricity": vals["eccentricity"],
                         "factor": vals["factor"], "weights": weights,
                         "nodes": nodes}
            continue
        if line.startswith("T "):
            toks = line.split()
            if len(toks) < 3:
                return _fail(f"影响线行字段不足：{line}")
            try:
                li = int(toks[1])
                elem_tok = toks[2]
                if not elem_tok.startswith("E") or len(elem_tok) < 3:
                    raise ValueError("单元端标记格式非法")
                eid = int(elem_tok[1:-1])
                end = int(elem_tok[-1])
            except ValueError as exc:
                return _fail(f"影响线行标识非法：{exc}")
            kv = dict(token.split("=", 1) for token in toks[3:] if "=" in token)
            try:
                comp_arrays = {c: _csv_f(kv[c]) for c in COMPONENTS}
            except (KeyError, ValueError) as exc:
                return _fail(f"T {li} E{eid}{end} 影响线非法：{exc}")
            if end not in (1, 2):
                return _fail(f"T {li} E{eid}{end} 端号非法")
            arrays[(li, eid, end)] = comp_arrays
            continue
        if "=" in line:
            k, v = line.split("=", 1)
            meta[k.strip()] = v.strip()
    if meta.get("schema") != SCHEMA or meta.get("schema_version") != "1":
        return _fail("段头 schema/schema_version 不匹配")
    if meta.get("basis") != BASIS:
        return _fail(f"basis 非 {BASIS}（不得用线弹性影响线冒充成桥态切线刚度）")
    if not lanes:
        return _fail("车道元数据为空")
    if sorted(lanes) != list(range(len(lanes))):
        return _fail("车道编号不连续")
    npos = lanes[0]["npos"]
    if any(l["npos"] != npos for l in lanes.values()):
        return _fail("多车道加载点数不一致")
    all_sections = {(eid, end) for _, eid, end in arrays}
    if not all_sections:
        return _fail("影响线行为空")
    for li in lanes:
        sec_li = {(eid, end) for k, eid, end in arrays if k == li}
        if sec_li != all_sections:
            return _fail(f"车道 L{li} 的梁端影响线不完整")
    for (li, eid, end), comp_arrays in arrays.items():
        if li not in lanes:
            return _fail(f"影响线引用了未定义车道 L{li}")
        for comp, arr in comp_arrays.items():
            if len(arr) != npos:
                return _fail(f"T {li} E{eid}{end} {comp} 数组长度与 npos 不一致")
    return {"status": "ok", "source": SOURCE, "schema": SCHEMA,
            "schema_version": VERSION, "meta": meta,
            "lane_count": len(lanes), "npos": npos,
            "lanes": lanes, "arrays": arrays}


def _fail(reason: str) -> dict[str, Any]:
    return {"status": "failed", "source": SOURCE,
            "schema": SCHEMA, "schema_version": VERSION, "reason": reason}


def lane_position_response(
    lane: Mapping[str, Any],
    arrays: Mapping[str, Sequence[float]],
    pattern: str,
) -> dict[str, list[float]]:
    """单车道在指定加载区模式下的逐位置并发响应。

    ``pattern='max'`` 取 q 同向最大影响区（q>=0 用正区、q<0 用负区），
    ``pattern='min'`` 取相反影响区；重车 p 于位置 k 移动，q 的加载区固定，
    因此同一 k 上 N/My/Vz 来自同一车队布置。
    """
    if pattern not in ("max", "min"):
        raise ValueError("pattern 只允许 max / min")
    w = lane["weights"]
    q, p, factor = lane["q"], lane["p"], lane["factor"]
    out: dict[str, list[float]] = {}
    for comp in COMPONENTS:
        eta = arrays[comp]
        pos = sum(e * wi for e, wi in zip(eta, w) if e > 0.0)
        neg = sum(e * wi for e, wi in zip(eta, w) if e < 0.0)
        if pattern == "max":
            q_area = pos if q >= 0.0 else neg
        else:
            q_area = neg if q >= 0.0 else pos
        out[comp] = [factor * (q * q_area + p * e) for e in eta]
    return out


def _lane_x(lane: Mapping[str, Any], model: Any) -> list[float] | None:
    nodes = {int(n.id): n for n in (getattr(model, "nodes", None) or [])}
    xs: list[float] = []
    for nid in lane["nodes"]:
        n = nodes.get(int(nid))
        if n is None:
            return None
        x = _f(getattr(n, "x", None))
        if x is None:
            return None
        xs.append(x)
    return xs


def _lane_y(lane: Mapping[str, Any], model: Any) -> float | None:
    nodes = {int(n.id): n for n in (getattr(model, "nodes", None) or [])}
    ys = [_f(getattr(nodes.get(int(nid)), "y", None)) for nid in lane["nodes"]]
    if any(y is None for y in ys):
        return None
    return ys[0]


def concurrent_state_bundle(
    live_state: Mapping[str, Any],
    model: Any,
    *,
    girder_live: Mapping[tuple[int, int], Mapping[str, float]] | None = None,
) -> dict[str, Any]:
    """把逐车道影响线重构为同车头位置 x 的多车道并发完整状态。"""
    if str(live_state.get("status") or "") != "ok":
        return {"status": "not_concurrent",
                "reason": str(live_state.get("reason") or "缺少有效活载状态段")}
    lanes = live_state["lanes"]
    arrays = live_state["arrays"]
    npos = live_state["npos"]
    sections = sorted({(eid, end) for _, eid, end in arrays})
    if not sections:
        return {"status": "not_concurrent", "reason": "没有可组合的主梁端"}

    lane_xs: dict[int, list[float]] = {}
    lane_ys: dict[int, float | None] = {}
    xs: list[float] | None = None
    for li, lane in lanes.items():
        cur = _lane_x(lane, model)
        if cur is None or len(cur) != npos:
            return {"status": "not_concurrent",
                    "reason": f"车道 L{li} 的节点在模型中缺失或无有效 x 坐标"}
        if any(b <= a for a, b in zip(cur, cur[1:])):
            return {"status": "not_concurrent",
                    "reason": f"车道 L{li} 纵向节点 x 非严格递增"}
        if xs is None:
            xs = cur
        elif len(cur) != len(xs) or any(
                not math.isclose(a, b, rel_tol=0.0, abs_tol=_GRID_TOL)
                for a, b in zip(cur, xs)):
            return {"status": "not_concurrent",
                    "reason": (f"车道 L{li} 与 L0 的纵向扫描网格不一致，"
                               "不能拼成同一车头位置的并发状态")}
        lane_xs[li] = cur
        lane_ys[li] = _lane_y(lane, model)
    assert xs is not None

    positions: dict[str, dict[str, Any]] = {}
    states: dict[tuple[int, int], dict[str, list[dict[str, Any]]]] = {}
    per_lane_extremes: dict[tuple[int, int], dict[str, list[float]]] = {}
    for pattern in ("max", "min"):
        resp = {(li, sec): lane_position_response(lanes[li], arrays[(li, sec[0], sec[1])],
                                                  pattern)
                for li in lanes for sec in sections}
        for sec in sections:
            vecs = states.setdefault(sec, {}).setdefault(pattern, [])
            for k, x in enumerate(xs):
                vals = {c: sum(resp[(li, sec)][c][k] for li in lanes)
                        for c in COMPONENTS}
                if not all(math.isfinite(v) for v in vals.values()):
                    return {"status": "failed",
                            "reason": f"E{sec[0]}/{sec[1]} 位置 x={x:g} 含非有限分量"}
                sid = f"{pattern}#x={x:.9g}"
                vecs.append({"state_id": sid, **vals})
                positions[sid] = {
                    "pattern": pattern, "x": x,
                    "lane_count": len(lanes),
                    "lanes": [{
                        "lane": li, "node": lanes[li]["nodes"][k],
                        "x": x, "y": lane_ys[li],
                        "q": lanes[li]["q"], "p": lanes[li]["p"],
                        "impact": lanes[li]["impact"],
                        "reduction": lanes[li]["reduction"],
                        "lane_factor": lanes[li]["lane_count"],
                        "eccentricity": lanes[li]["eccentricity"],
                    } for li in sorted(lanes)],
                    "source": SOURCE,
                }
            if pattern in ("max", "min"):
                ext = per_lane_extremes.setdefault(sec, {})
                for c in COMPONENTS:
                    ext.setdefault(c + "_hi" if pattern == "max" else c + "_lo",
                                   []).extend(
                        max(resp[(li, sec)][c]) if pattern == "max"
                        else min(resp[(li, sec)][c]) for li in lanes)

    # 同源互核：并发极值必须落在逐车道独立包络 Σmax/Σmin 上下界内；
    # 若内核给出 [GIRDER_LIVE]，再核对单车道时逐分量精确命中其包络。
    checks: list[dict[str, Any]] = []
    for sec in sections:
        hi_bound = {c: sum(per_lane_extremes[sec][c + "_hi"])
                    for c in COMPONENTS}
        lo_bound = {c: sum(per_lane_extremes[sec][c + "_lo"])
                    for c in COMPONENTS}
        for c in COMPONENTS:
            got_hi = max(v[c] for v in states[sec]["max"])
            got_lo = min(v[c] for v in states[sec]["min"])
            scale = max(1.0, abs(hi_bound[c]), abs(lo_bound[c]))
            ok = (got_hi <= hi_bound[c] + _BOUND_TOL * scale
                  and got_lo >= lo_bound[c] - _BOUND_TOL * scale)
            checks.append({"elem": sec[0], "end": sec[1], "component": c,
                           "max": got_hi, "max_bound": hi_bound[c],
                           "min": got_lo, "min_bound": lo_bound[c], "ok": ok})
            if not ok:
                return {"status": "failed",
                        "reason": f"E{sec[0]}/{sec[1]} {c} 并发极值突破独立车道包络上下界"}
        if girder_live and len(lanes) == 1 and (sec[0], sec[1]) in girder_live:
            ref = girder_live[(sec[0], sec[1])]
            for c, hi_k, lo_k in (("N", "NMax", "NMin"),
                                  ("My", "MyMax", "MyMin"),
                                  ("Vz", "VzMax", "VzMin")):
                got_hi = max(v[c] for v in states[sec]["max"])
                got_lo = min(v[c] for v in states[sec]["min"])
                for got, want in ((got_hi, ref[hi_k]), (got_lo, ref[lo_k])):
                    if abs(got - want) > 1e-7 * max(1.0, abs(want)):
                        return {"status": "failed",
                                "reason": (f"E{sec[0]}/{sec[1]} {c} 并发包络与内核 "
                                           "[GIRDER_LIVE] 不一致")}
    return {"status": "ok", "source": SOURCE, "basis": BASIS,
            "x_positions": xs, "section_count": len(sections),
            "lane_count": len(lanes), "pattern_count": 2,
            "states": states, "vehicle_positions": positions,
            "envelope_check": checks}


def evaluate(
    live_state: Mapping[str, Any],
    model: Any,
    *,
    girder_ends: Mapping[tuple[int, int], Mapping[str, float]] | None = None,
    girder_live: Mapping[tuple[int, int], Mapping[str, float]] | None = None,
    rules: Sequence[Any] | None = None,
    permanent_key: str = "G",
    variable_action: str = "Q",
    max_states: int = 200_000,
    code_version: str = CODE_VERSION,
) -> dict[str, Any]:
    """把索承体系同位置并发状态接入统一完整状态组合并绑定车头位置。"""
    base = {"schema": SCHEMA, "schema_version": VERSION, "source": SOURCE,
            "basis": "concurrent_state", "code_version": code_version,
            "sections": {}, "vehicle_positions": {}, "governing": {},
            "counts": {"sections": 0, "states": 0, "rules": 0}}
    bundle = concurrent_state_bundle(live_state, model,
                                     girder_live=girder_live)
    if bundle.get("status") != "ok":
        return {**base, "status": bundle["status"],
                "reason": bundle.get("reason", "")}
    positions = bundle["vehicle_positions"]
    states = bundle["states"]
    out = {**base, "status": "ok",
           "vehicle_positions": positions,
           "envelope_check": bundle["envelope_check"],
           "x_positions": bundle["x_positions"],
           "counts": {"sections": bundle["section_count"],
                      "states": sum(len(v["max"]) + len(v["min"])
                                    for v in states.values()),
                      "rules": 0}}
    if not rules:
        return {**out, "note": ("已生成索承体系成桥态切线刚度同位置并发状态；"
                                "未提供组合规则，未做组合计算。")}
    from load_combination import EffectState
    from bridgestudio.solve.concurrent_3d import iter_concurrent_vectors

    ends = girder_ends or {}
    sections_out: dict[tuple[int, int], dict[str, list[dict[str, Any]]]] = {}
    governing: dict[str, dict[str, dict[str, Any]]] = {}
    for sec, by_pattern in states.items():
        if sec not in ends:
            return {**out, "status": "failed",
                    "reason": f"梁端 {sec} 缺少 [GIRDEREND] 恒载标准值，不予补零"}
        g = ends[sec]
        perm = EffectState(permanent_key, {c: float(g[c]) for c in COMPONENTS})
        var: list[EffectState] = []
        sids: list[str] = []
        for pattern in ("max", "min"):
            for row in by_pattern[pattern]:
                var.append(EffectState(row["state_id"],
                                       {c: row[c] for c in COMPONENTS}))
                sids.append(row["state_id"])
        if len(var) * 2 > max_states:
            return {**out, "status": "failed",
                    "reason": f"并发状态数 {len(var) * 2} 超过 max_states={max_states}"}
        by_rule: dict[str, list[dict[str, Any]]] = {}
        for rule in rules:
            key = str(rule.key)
            vecs: list[dict[str, Any]] = []
            idx = 0
            for vals in iter_concurrent_vectors(
                    {permanent_key: [perm]}, {variable_action: var},
                    rule, max_states=max_states):
                vecs.append({**vals, "state_id": sids[(idx // 2) % len(sids)]})
                idx += 1
            if not vecs:
                return {**out, "status": "failed",
                        "reason": f"规则 {key} 未生成完整并发状态向量"}
            by_rule[key] = vecs
            for comp in COMPONENTS:
                gov = max(vecs, key=lambda v: abs(float(v.get(comp) or 0.0)))
                slot = governing.setdefault(key, {}).setdefault(comp, {
                    "state_id": gov["state_id"],
                    "value": float(gov.get(comp) or 0.0),
                    "vehicle_position": positions.get(str(gov["state_id"])),
                    "element": sec[0], "end": sec[1],
                })
                if abs(float(gov.get(comp) or 0.0)) > abs(slot["value"]):
                    slot.update({"state_id": gov["state_id"],
                                 "value": float(gov.get(comp) or 0.0),
                                 "vehicle_position": positions.get(
                                     str(gov["state_id"])),
                                 "element": sec[0], "end": sec[1]})
        sections_out[sec] = by_rule
    return {**out, "sections": sections_out, "governing": governing,
            "counts": {"sections": bundle["section_count"],
                       "states": out["counts"]["states"],
                       "rules": len(rules)},
            "note": ("全部规则向量来自成桥态一致切线刚度上同一车头位置的"
                     "多车道并发完整状态；state_id 绑定车头 x 与车道节点/横向位置，"
                     "不拼逐车道 N/My/Vz 分量极值角点；不含几何非线性活载重解"
                     "与车桥耦合。")}


__all__ = ["SOURCE", "SCHEMA", "VERSION", "CODE_VERSION", "BASIS",
           "COMPONENTS", "parse_live_state_section", "lane_position_response",
           "concurrent_state_bundle", "evaluate"]
