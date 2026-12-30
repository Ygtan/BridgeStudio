"""B-7a：多车道面道同位置并发状态扫描与统一完整状态组合。

评审要求「线道和面道、多车道横向布置、实际轮位、影响面与并发响应」；
现有 ``surface_load_3d.independent_lane_effects`` 把各车道**各自纵向最不利**
位置线性叠加（Σmax/Σmin），它只是包络，不能冒充同一车队位置下的并发响应；
而 ``surface_load_3d.surface_state_effects_from_effects`` 只接受固定横向的
单车辆/同步并排车队。

本模块补齐两者之间的缺口：

* 对 ``SurfaceLaneGroup`` 多车道独立纵向包络，若各车道共享同一纵向扫描
  网格且横向位置固定，则在同一全局车头位置 ``x`` 上逐车道同时求和，得到
  **同步多车道并发状态**（``simultaneous_positions=True``）；各车道仍保留
  自己的固定横向 ``y_fixed_m``、轴距与实际轮位，不乘横向分布系数；
* 对已有固定横向并发状态（``state_scans``）一并接入；
* 用 ``load_combination.CombinationRule`` + ``concurrent_3d.iter_concurrent_vectors``
  与 3D 梁格并发设计值**同一套组合引擎**生成逐规则完整并发状态向量，并把
  ``state_id`` 绑定到车辆位置（车头 x、各车道 y 与轴列），供 B-8 血缘消费。

**纪律**：车道扫描网格不一致、横向扫描（scan_y=True）、包络上下界被突破时
一律拒绝并写明原因；绝不把不同纵向车头位置的边际极值拼成并发状态，也不把
独立包络 Σmax/Σmin 当成并发值。默认不改动任何既有求解路径与冻结归档。
"""
from __future__ import annotations

import math
from typing import Any, Mapping, Sequence

SOURCE = "bridgestudio.surface_concurrent_combo_3d"
SCHEMA = "bridgestudio.surface_concurrent_combo_3d"
VERSION = 1
CODE_VERSION = "JTG D60-2015"
_GRID_TOL = 1e-9
_BOUND_TOL = 1e-6


def _f(v: Any) -> float | None:
    if isinstance(v, bool) or v is None:
        return None
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if math.isfinite(x) else None


def synchronize_lane_group(
    target_results: Sequence[Mapping[str, Any]],
    case_index: int,
    *,
    target_meta: Sequence[Mapping[str, Any]] | None = None,
    case: str = "MULTI_LANE",
) -> dict[str, Any]:
    """把多车道独立纵向包络改造成同车头位置 x 的同步多车道并发状态。

    ``target_results`` 为 ``res.surface_vehicle['targets']``；每项取
    ``results[case_index]['effects']``。要求所有目标、所有车道共享完全相同的
    纵向扫描位置网格与横向位置，否则返回 ``status='not_concurrent'``。
    """
    seq = list(target_results)
    if len(seq) < 2:
        return {"status": "not_concurrent", "case": case,
                "case_index": case_index,
                "reason": "并发状态至少需要两个响应目标"}
    if target_meta is not None and len(target_meta) != len(seq):
        return {"status": "not_concurrent", "case": case,
                "case_index": case_index,
                "reason": "target_meta 数量与响应目标不一致"}
    effects: list[dict[str, Any]] = []
    for i, tr in enumerate(seq):
        recs = tr.get("results") or []
        if case_index < 0 or case_index >= len(recs):
            return {"status": "not_concurrent", "case": case,
                    "case_index": case_index,
                    "reason": f"目标 {i + 1} 缺少 case_index={case_index} 的结果"}
        rec = recs[case_index]
        if rec.get("status") != "ok":
            return {"status": "not_concurrent", "case": case,
                    "case_index": case_index,
                    "reason": f"目标 {i + 1} 扫描未成功：{rec.get('error') or rec.get('status')}"}
        eff = rec.get("effects")
        if not isinstance(eff, Mapping) or eff.get("mode") != "independent_longitudinal_lanes":
            return {"status": "not_concurrent", "case": case,
                    "case_index": case_index,
                    "reason": f"目标 {i + 1} 不是多车道独立纵向包络结果"}
        effects.append(dict(eff))

    n_lanes = len(effects[0].get("lanes") or [])
    if n_lanes < 1:
        return {"status": "not_concurrent", "case": case,
                "case_index": case_index, "reason": "车道列表为空"}
    lane_names = [str(l.get("name") or f"L{j + 1}")
                  for j, l in enumerate(effects[0]["lanes"])]
    lane_ys = [_f(l.get("y_fixed_m")) for l in effects[0]["lanes"]]
    if any(y is None for y in lane_ys):
        return {"status": "not_concurrent", "case": case,
                "case_index": case_index, "reason": "车道缺少显式固定横向 y_fixed_m"}
    for i, eff in enumerate(effects[1:], start=2):
        lanes = eff.get("lanes") or []
        if len(lanes) != n_lanes:
            return {"status": "not_concurrent", "case": case,
                    "case_index": case_index,
                    "reason": f"目标 {i} 车道数与首个目标不一致"}
        for j, l in enumerate(lanes):
            if str(l.get("name") or f"L{j + 1}") != lane_names[j]:
                return {"status": "not_concurrent", "case": case,
                        "case_index": case_index,
                        "reason": f"目标 {i} 车道 {j + 1} 名称/顺序不一致"}
            if not math.isclose(_f(l.get("y_fixed_m")) or 0.0, lane_ys[j],
                                rel_tol=0.0, abs_tol=_GRID_TOL):
                return {"status": "not_concurrent", "case": case,
                        "case_index": case_index,
                        "reason": f"目标 {i} 车道 {lane_names[j]} 横向位置不一致"}

    xs: list[float] | None = None
    lane_tracers: list[list[list[float]]] = []
    for i, eff in enumerate(effects):
        for j, l in enumerate(eff["lanes"]):
            tr = list(l.get("tracer") or [])
            if len(tr) < 2:
                return {"status": "not_concurrent", "case": case,
                        "case_index": case_index,
                        "reason": f"目标 {i + 1} 车道 {lane_names[j]} Tracer 点数不足 2"}
            cur_x = [float(r[0]) for r in tr]
            if any(b <= a for a, b in zip(cur_x, cur_x[1:])):
                return {"status": "not_concurrent", "case": case,
                        "case_index": case_index,
                        "reason": f"目标 {i + 1} 车道 {lane_names[j]} 纵向位置非递增"}
            cur_y = [float(r[1]) for r in tr]
            if any(not math.isclose(y, cur_y[0], rel_tol=0.0, abs_tol=_GRID_TOL)
                   for y in cur_y[1:]):
                return {"status": "not_concurrent", "case": case,
                        "case_index": case_index,
                        "reason": f"目标 {i + 1} 车道 {lane_names[j]} 横向扫描未固定"}
            if not math.isclose(cur_y[0], lane_ys[j], rel_tol=0.0, abs_tol=_GRID_TOL):
                return {"status": "not_concurrent", "case": case,
                        "case_index": case_index,
                        "reason": f"目标 {i + 1} 车道 {lane_names[j]} Tracer 横向与定义不符"}
            if xs is None:
                xs = cur_x
            elif len(cur_x) != len(xs) or any(
                    not math.isclose(a, b, rel_tol=1e-12, abs_tol=1e-12)
                    for a, b in zip(cur_x, xs)):
                return {"status": "not_concurrent", "case": case,
                        "case_index": case_index,
                        "reason": (f"目标 {i + 1} 车道 {lane_names[j]} 纵向扫描网格"
                                   "与其他车道不一致，不能拼成同位置并发状态")}
            lane_tracers.append([[x, float(r[2])] for x, r in zip(cur_x, tr)])
    assert xs is not None

    if target_meta is None:
        target_meta = [{"label": str(tr.get("label") or f"target_{i + 1}"),
                        "node": tr.get("node"), "dof": tr.get("dof")}
                       for i, tr in enumerate(seq)]
    from surface_load_3d import _unique_state_components
    comps, comp_map = _unique_state_components(target_meta)
    cols: list[list[float]] = []
    k = 0
    for _ in effects:
        vals = [0.0] * len(xs)
        for _j in range(n_lanes):
            tr = lane_tracers[k]
            k += 1
            for i in range(len(xs)):
                vals[i] += tr[i][1]
        cols.append(vals)
    tracer = [[xs[i]] + [cols[t][i] for t in range(len(seq))]
              for i in range(len(xs))]
    extremes: dict[str, dict[str, float]] = {}
    for t, comp in enumerate(comps):
        vals = cols[t]
        imin = min(range(len(vals)), key=lambda i: vals[i])
        imax = max(range(len(vals)), key=lambda i: vals[i])
        et = extremes[comp] = {
            "min": vals[imin], "min_x": xs[imin],
            "max": vals[imax], "max_x": xs[imax],
        }
        bound_hi = sum(_f(l.get("max_N")) or 0.0
                       for l in effects[t]["lanes"])
        bound_lo = sum(_f(l.get("min_N")) or 0.0
                       for l in effects[t]["lanes"])
        scale = max(1.0, abs(bound_hi), abs(bound_lo))
        if (et["max"] > bound_hi + _BOUND_TOL * scale
                or et["min"] < bound_lo - _BOUND_TOL * scale):
            return {"status": "not_concurrent", "case": case,
                    "case_index": case_index,
                    "reason": (f"目标 {comp} 同步并发极值突破独立纵向车道包络"
                               f" [{bound_lo:.6g}, {bound_hi:.6g}]")}

    lane_defs = [{
        "name": lane_names[j], "y_fixed_m": lane_ys[j],
        "axles": int(effects[0]["lanes"][j].get("axles") or 0),
        "total_load_N": float(effects[0]["lanes"][j].get("total_load_N") or 0.0),
        "step_x_m": float(effects[0]["lanes"][j].get("step_x_m") or 0.0),
        "direction": str(effects[0]["lanes"][j].get("direction") or ""),
    } for j in range(n_lanes)]
    return {
        "status": "ok", "case": case, "case_index": case_index,
        "mode": "synchronous_independent_lanes_state",
        "simultaneous_positions": True,
        "direction": str(effects[0].get("direction") or lane_defs[0]["direction"]),
        "x_positions": xs,
        "components": comps,
        "component_map": {m["component"]: m for m in comp_map},
        "target_count": len(seq), "component_count": len(comps),
        "extremes": extremes, "tracer": tracer,
        "lanes": lane_defs,
        "bound_check": "ok",
        "interpolation": "bilinear_on_3d_lane_surface_eta",
        "note": ("同一全局车头纵向位置 x、各车道固定横向位置 y 下同时求和，"
                 "得到多车道同步并发响应；不是各车道独立纵向最不利位置的 Σmax/Σmin。"
                 "不乘隐藏横向分布系数，不含车桥耦合。"),
    }


def build_state_scans(surface_vehicle: Mapping[str, Any] | None) -> dict[str, Any]:
    """从 ``res.surface_vehicle`` 收集全部可用的并发状态扫描及拒绝诊断。"""
    sv = surface_vehicle or {}
    scans: list[dict[str, Any]] = []
    rejected: list[dict[str, Any]] = []
    if str(sv.get("status") or "") not in ("ok", "partial"):
        return {"scans": scans, "rejected": rejected,
                "reason": f"surface_vehicle 状态为 {sv.get('status') or 'missing'}"}
    targets = list(sv.get("targets") or [])
    case_meta = list(sv.get("cases") or [])
    for s in sv.get("state_scans") or []:
        if isinstance(s, Mapping) and s.get("status") == "ok":
            scans.append(dict(s))
        elif isinstance(s, Mapping):
            rejected.append({"case": s.get("case"),
                             "reason": str(s.get("error") or "既有并发状态失败")})
    for i, meta in enumerate(case_meta):
        if meta.get("status") != "ok" or meta.get("kind") != "independent_lanes":
            continue
        got = synchronize_lane_group(
            targets, i, case=str(meta.get("name") or f"#{i + 1}"))
        if got.get("status") == "ok":
            scans.append(got)
        else:
            rejected.append({"case": got.get("case", meta.get("name")),
                             "case_index": i, "reason": got.get("reason", "")})
    return {"scans": scans, "rejected": rejected, "reason": ""}


def evaluate(
    surface_vehicle: Mapping[str, Any] | None,
    *,
    permanent: Mapping[str, Sequence[Any]] | None = None,
    rules: Sequence[Any] | None = None,
    variable_action: str = "Q",
    max_states: int = 200_000,
    code_version: str = CODE_VERSION,
) -> dict[str, Any]:
    """把面道并发状态接入统一完整状态组合并绑定车辆位置。"""
    base = {"schema": SCHEMA, "schema_version": VERSION, "source": SOURCE,
            "basis": "concurrent_state", "code_version": code_version,
            "state_scans": [], "vehicle_positions": {}, "rules": {},
            "governing": {}, "rejected": [], "counts": {"scans": 0, "states": 0,
                                                        "rules": 0}}
    built = build_state_scans(surface_vehicle)
    base["rejected"] = built["rejected"]
    scans = built["scans"]
    if not scans:
        return {**base, "status": "not_concurrent",
                "note": built["reason"] or "没有可用的同位置并发状态扫描；"
                        "未用独立车道包络冒充并发值。"}

    import surface_load_3d

    positions: dict[str, dict[str, Any]] = {}
    var_states: list[Any] = []
    scan_sids: list[str] = []
    seen: set[str] = set()
    for scan in scans:
        case = str(scan.get("case") or "VEHICLE")
        lanes = list(scan.get("lanes") or (
            [{"name": case, "y_fixed_m": scan.get("y_fixed_m")}]
            if "y_fixed_m" in scan else []))
        states = surface_load_3d.surface_state_effect_states(scan)
        rows = list(scan.get("tracer") or [])
        if len(states) != len(rows):
            return {**base, "status": "failed",
                    "note": "并发状态 Tracer 与 EffectState 数量不一致，拒绝组合"}
        for st, row in zip(states, rows):
            orig_sid = str(st.state_id)
            sid = orig_sid
            if sid in seen:
                sid = f"{sid}#{len(seen)}"
            seen.add(sid)
            var_states.append(st)
            positions[sid] = {
                "case": case, "x": float(row[0]),
                "lane": case,
                "lanes": [{**l, "head_x": float(row[0])} for l in lanes],
                "simultaneous_positions": True,
                "source": SOURCE,
                "mode": scan.get("mode"),
                "state_id": orig_sid,
            }
            scan_sids.append(sid)

    out = {**base, "state_scans": scans, "vehicle_positions": positions,
           "counts": {"scans": len(scans), "states": len(var_states), "rules": 0}}
    if not rules:
        return {**out, "status": "ok",
                "note": "已生成面道同位置并发状态与车辆位置映射；未提供组合规则，未做组合计算。"}

    from bridgestudio.solve.concurrent_3d import iter_concurrent_vectors
    perm = dict(permanent or {})
    var = {variable_action: var_states}
    comps = list(var_states[0].components)
    if perm:
        p0 = next(iter(perm.values()))
        if list(p0[0].components) != comps:
            return {**out, "status": "failed",
                    "note": f"永久作用分量 {list(p0[0].components)} 与面道并发状态 {comps} 不一致"}
    rules_out: dict[str, list[dict[str, Any]]] = {}
    governing: dict[str, dict[str, Any]] = {}
    for rule in rules:
        key = str(rule.key)
        vecs: list[dict[str, Any]] = []
        idx = 0
        for vals in iter_concurrent_vectors(perm, var, rule, max_states=max_states):
            # 与 iter_concurrent_vectors 同序：p_combo → v_combo → 永久不利/有利模式
            st_sid = scan_sids[(idx // 2) % len(scan_sids)]
            vecs.append({**vals, "state_id": st_sid})
            idx += 1
        if not vecs:
            return {**out, "status": "failed",
                    "note": f"规则 {key} 未生成完整并发状态向量"}
        rules_out[key] = vecs
        gov: dict[str, Any] = {}
        for comp in comps:
            g = max(vecs, key=lambda v: abs(float(v.get(comp) or 0.0)))
            gov[comp] = {"state_id": g.get("state_id"),
                         "value": float(g.get(comp) or 0.0),
                         "vehicle_position": positions.get(str(g.get("state_id")))}
        governing[key] = gov
    return {**out, "status": "ok", "rules": rules_out,
            "governing": governing,
            "counts": {"scans": len(scans), "states": len(var_states),
                       "rules": len(rules_out)},
            "note": ("全部规则向量来自同一面道车头位置的完整并发状态；"
                     "state_id 绑定车头 x 与各车道固定横向 y/轴列，"
                     "可经 ControlTrace 审计；不混用独立纵向车道 Σmax/Σmin 包络。")}


__all__ = ["SOURCE", "SCHEMA", "VERSION", "CODE_VERSION",
           "synchronize_lane_group", "build_state_scans", "evaluate"]
