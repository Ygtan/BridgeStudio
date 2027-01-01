"""JTG D60-2015 §4.3.7 疲劳荷载物理通道与 RC 受拉钢筋应力幅（2D，opt-in）。

规范依据与边界（先核清，不虚构条文）：

* **JTG D60-2015 §4.3.7** 给出三种疲劳荷载计算模型：
  - 模型 I：等效车道荷载，集中荷载 ``0.7 P_k``、均布荷载 ``0.3 q_k``，
    按 §4.3.1 取 ``P_k``、``q_k`` 与横向车道布载系数；对应无限寿命设计。
  - 模型 II：双车模型，两辆 6 轴模型车轴重 ``40/60/105/80/80/80 kN``、
    轴距 ``2.0/2.5/7.0/1.4/1.4 m``，两车中心距不小于 40 m；模型 I 不满足
    时按模型 II 验算。
  - 模型 III：单车模型，4 轴各 120 kN，轴距 ``1.2/6.0/1.2 m``；桥面系构件
    疲劳验算采用模型 III。
* **JTG D60-2015 §4.1.7**：钢结构构件抗疲劳设计时各作用取标准值、分项系数
  1.0；本模块对车道影响线去除冲击系数（``impact→1.0``），不叠加冲击。
* **JTG 3362-2018 全文未设混凝土构件疲劳验算专章**（目录第 6 章仅
  §6.1~§6.5、第 7 章 §7.1~§7.2）。因此本模块**只输出真实疲劳荷载效应
  包络与 RC 受拉纵筋应力幅**：
  ``Δσ_s = ΔM / (0.87 A_s h0)``（与 JTG 3362 §6.4.4-2 开裂截面应力同口径，
  线性差分），**默认不设规范合格判据、不按应力比替代**。只有显式传入
  ``allowable_MPa``（例如专项评定或外部规范给出的限值）时才给出定量对照。

数据来源全部是同批 ``solve_2d`` 已算出的 ``_live_state.txt`` 与
``_influence_lane<id>.txt``：模型 I 复用
``live_state_concurrent.generate_linear_response_states``，模型 II/III 复用
``vehicle_load_2d.moving_load_state_response``。纯 Python，**不写 .dat、不重解
K·ΔU=R、不改 diagnostics、不污染默认并发组合与默认作用清单**；PSC 与缺配筋
契约整章中文拒绝、不补零、不按 RC 公式替代。
"""
from __future__ import annotations

from dataclasses import replace
from typing import Any, Mapping, Sequence

SOURCE = "bridgestudio.fatigue_d60"
BASIS = ("JTG D60-2015 §4.3.7（疲劳荷载计算模型 I/II/III）、§4.1.7；"
         "JTG 3362-2018 §6.4.4-2 开裂截面受拉钢筋应力同口径（仅应力幅差分）")
MODEL_I_Q_RATIO = 0.3
MODEL_I_P_RATIO = 0.7
MODEL_II_AXLES_KN = (40.0, 60.0, 105.0, 80.0, 80.0, 80.0)
MODEL_II_SPACINGS_M = (2.0, 2.5, 7.0, 1.4, 1.4)
MODEL_II_MIN_CENTER_GAP_M = 40.0
MODEL_III_AXLES_KN = (120.0, 120.0, 120.0, 120.0)
MODEL_III_SPACINGS_M = (1.2, 6.0, 1.2)
MODELS = ("I", "II", "III")


def _f(v: Any) -> float | None:
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if x == x and abs(x) != float("inf") else None


def _fmt(v: float | None, nd: int = 2) -> str:
    return "—" if v is None else f"{v:.{nd}f}"


def axle_offsets(spacings_m: Sequence[float]) -> tuple[float, ...]:
    """由相邻轴距累加出各轴相对车头的距离（m）。"""
    out = [0.0]
    for s in spacings_m:
        x = _f(s)
        if x is None or x <= 0.0:
            raise ValueError(f"轴距必须为正有限数：{s!r}")
        out.append(out[-1] + x)
    return tuple(out)


def fatigue_model_I_data(data: Any) -> Any:
    """把标准车道影响线按 JTG D60 §4.3.7-1 转为疲劳模型 I（0.3q / 0.7p，不计冲击）。

    ``LaneInfluence`` 为 frozen dataclass，用 ``replace`` 生成独立副本，
    原影响线对象逐位不变；新 ``factor`` 仍满足
    ``impact·reduction·lane_count·eccentricity`` 校验（impact 取 1.0）。
    """
    from live_state_concurrent import LiveStateData

    lanes = {}
    for idx, lane in (data.lanes or {}).items():
        impact = _f(lane.impact)
        if impact is None or impact <= 0.0:
            raise ValueError(f"车道 {idx} 冲击系数非法，无法去除冲击")
        lanes[idx] = replace(
            lane,
            q=float(lane.q) * MODEL_I_Q_RATIO,
            p=float(lane.p) * MODEL_I_P_RATIO,
            impact=1.0,
            factor=float(lane.factor) / impact,
        )
    return LiveStateData(lanes=lanes, targets=data.targets,
                         basis="fatigue_model_I_JTG_D60_2015_4_3_7")


def fatigue_cases(
    model: str,
    *,
    label: str = "E1_M1",
    lane: int = 1,
    step_m: float = 0.5,
    direction: str = "FORWARD",
    min_center_gap_m: float = MODEL_II_MIN_CENTER_GAP_M,
) -> list[Any]:
    """构造 JTG D60 §4.3.7 模型 II / III 的 ``MovingLoadCase2D`` 轴载列阵。

    模型 I 是等效车道荷载而非车辆轴列，返回空列表（走 ``fatigue_model_I_data``）。
    模型 II 两车中心距取 ``min_center_gap_m``（默认 40 m），换算为车头距
    ``40 + 单车总长 14.3 = 54.3 m``；模型 II/III 只按单车道加载，
    多车道效应不在本模块虚构（§4.3.7 条文说明指向钢结构规范）。
    """
    from vehicle_load_2d import Axle2D, MovingLoadCase2D

    m = str(model).strip().upper()
    if m not in MODELS:
        raise ValueError(f"未知疲劳荷载模型 {model!r}（仅 I/II/III）")
    if m == "I":
        return []
    step = _f(step_m)
    if step is None or step <= 0.0:
        raise ValueError("step_m 必须为正有限数")
    if str(direction).strip().upper() not in ("FORWARD", "BACKWARD"):
        raise ValueError("direction 必须为 FORWARD/BACKWARD")
    if int(lane) < 1:
        raise ValueError("lane 必须为正整数")

    def _axles(loads: Sequence[float], offsets: Sequence[float]) -> list[Axle2D]:
        return [Axle2D(load=float(w) * 1000.0, offset=float(off))
                for w, off in zip(loads, offsets)]

    if m == "III":
        return [MovingLoadCase2D(
            name="FATIGUE_III", label=label, lane=int(lane), step_m=step,
            direction=str(direction).strip().upper(),
            axles=_axles(MODEL_III_AXLES_KN, axle_offsets(MODEL_III_SPACINGS_M)))]

    off1 = axle_offsets(MODEL_II_SPACINGS_M)
    length = off1[-1]
    gap = _f(min_center_gap_m)
    if gap is None or gap < MODEL_II_MIN_CENTER_GAP_M:
        raise ValueError(
            f"模型 II 两车中心距不得小于 {MODEL_II_MIN_CENTER_GAP_M:g} m")
    head_gap = gap + length  # 中心距 = 车头距 − 单车长
    off2 = tuple(x + head_gap for x in off1)
    return [MovingLoadCase2D(
        name="FATIGUE_II", label=label, lane=int(lane), step_m=step,
        direction=str(direction).strip().upper(),
        axles=_axles(MODEL_II_AXLES_KN + MODEL_II_AXLES_KN, off1 + off2))]


def _rc_rebar_params(spec: Any) -> dict[int, dict[str, float]]:
    """从 ElemTypeDef.rebar 取 RC 受拉纵筋 As/h0；缺项跳过并由整章拒绝说明。"""
    out: dict[int, dict[str, float]] = {}
    for t in getattr(spec, "elem_types", []) or []:
        rb = getattr(t, "rebar", None)
        if rb is None:
            continue
        As = _f(getattr(rb, "As", None))
        h = _f(getattr(rb, "h", None))
        as_ = _f(getattr(rb, "as_", None))
        if As is None or As <= 0.0 or h is None or as_ is None or h - as_ <= 0.0:
            continue
        out[int(getattr(t, "id"))] = {"As": As, "h0": h - as_}
    return out


def _has_prestress(spec: Any) -> bool:
    if getattr(spec, "prestresses", None) or getattr(spec, "tendons", None):
        return True
    for st in getattr(spec, "stages", None) or []:
        if getattr(st, "prestresses", None):
            return True
    return False


def _extremes_from_states(states: Sequence[Any], lanes: Sequence[int] | None,
                          functional: str) -> dict[str, float] | None:
    """真实加载位置集合上取同一截面各分量 max/min（不拼伪并发）。"""
    chosen: list[Any] = []
    for st in states:
        sid = str(getattr(st, "state_id", ""))
        if lanes is not None:
            try:
                lidx = int(sid.split(":", 1)[0][1:])
            except (IndexError, ValueError):
                continue
            if lidx not in lanes:
                continue
        chosen.append(st)
    if not chosen:
        return None
    comps = ("N", "My", "Vz")
    out: dict[str, float] = {}
    for c in comps:
        vals = [_f((st.components or {}).get(c)) for st in chosen]
        vals = [v for v in vals if v is not None]
        if not vals:
            return None
        out[c] = max(vals) - min(vals)
    # 确认 functional 确实参与状态生成（默认 My）
    if functional not in ("My", "N", "Vz"):
        raise ValueError(f"functional 仅支持 My/N/Vz：{functional!r}")
    return out


def _evaluate_model_I(res: Any, spec: Any, *, lanes: Sequence[int] | None,
                      functional: str) -> dict[tuple[int, str], dict[str, float]]:
    from live_state_concurrent import (
        generate_linear_response_states, parse_live_state_file)

    ls = getattr(res, "live_state", None) or {}
    if str(ls.get("status")) != "ok" or not ls.get("file"):
        raise ValueError("缺少同批 _live_state.txt 完整状态影响线，模型 I 无法真跑")
    data = parse_live_state_file(ls["file"])
    fdata = fatigue_model_I_data(data)
    final = getattr(res, "final_beam", None) or {}
    out: dict[tuple[int, str], dict[str, float]] = {}
    for key in sorted(final):
        eid, end = key
        states = generate_linear_response_states(
            fdata, int(eid), str(end), {functional: (0.0, 1.0, 0.0)})
        delta = _extremes_from_states(states, lanes, functional)
        if delta is not None:
            out[(int(eid), str(end))] = delta
    if not out:
        raise ValueError("疲劳模型 I 未产出任何梁端完整状态")
    return out


def _evaluate_vehicle_model(
    res: Any, model: str, *, lanes: Sequence[int] | None,
    step_m: float, direction: str, with_histories: bool = False,
) -> Any:
    from vehicle_load_2d import force_state_group, moving_load_state_response

    infl = getattr(res, "influence", None) or {}
    curves_by_lane = infl.get("lanes") or {}
    if infl.get("status") != "ok" or not curves_by_lane:
        raise ValueError("缺少同批 influence_lane<id>.txt 影响线曲线，模型 II/III 无法真跑")
    out: dict[tuple[int, str], dict[str, float]] = {}
    histories: dict[tuple[int, str], dict[str, Any]] = {}
    for lid, curves in sorted(curves_by_lane.items(), key=lambda kv: int(kv[0])):
        if lanes is not None and int(lid) not in lanes:
            continue
        for label in sorted(curves):
            if force_state_group(curves, label) is None:
                continue
            case = fatigue_cases(model, label=label, lane=int(lid),
                                 step_m=step_m, direction=direction)[0]
            scan = moving_load_state_response(curves, case)
            if scan is None or scan.get("status") != "ok":
                continue
            grp = scan["group"]
            key = (int(grp["elem"]), "i" if int(grp["end"]) == 1 else "j")
            ext = scan["extremes"]
            out[key] = {c: float(ext[c]["max"]) - float(ext[c]["min"])
                        for c in ("N", "My", "Vz")}
            if with_histories:
                tracer = scan.get("tracer") or []
                histories[key] = {
                    "lane": int(lid), "label": str(label),
                    "my": [float(row[2]) for row in tracer],
                }
    if not out:
        raise ValueError(f"疲劳模型 {model} 未产出任何梁端完整状态")
    if with_histories:
        return out, histories
    return out


def evaluate(
    res: Any,
    spec: Any,
    *,
    model: str = "I",
    lanes: Sequence[int] | None = None,
    allowable_MPa: float | None = None,
    step_m: float = 0.5,
    direction: str = "FORWARD",
    functional: str = "My",
    sn_curve: Mapping[str, Any] | Any | None = None,
    traffic: Mapping[str, Any] | None = None,
    damage_limit: float = 1.0,
    spectrum: bool = False,
) -> dict[str, Any]:
    """产出 JTG D60 §4.3.7 疲劳效应与 RC 受拉钢筋应力幅字典。

    ``allowable_MPa`` 缺省时只输出应力幅（``status='stress_range_only'``），
    明确不作合格判定；显式给出正有限限值时才逐梁端对照（``ok`` / ``fail``）。
    显式给出 ``sn_curve``（S-N 曲线参数，来源必填）与 ``traffic``（通过次数
    数据源）时，追加 Palmgren-Miner 线性累积损伤（``miner`` 键与
    ``fatigue_miner_table`` 表）；缺任一数据源不补默认值，如实拒绝。
    ``spectrum=True`` 时对模型 II/III 逐车头位置应力时程做 ASTM E1049-85
    雨流计数，产出单次通过变幅应力谱（``spectrum`` 键与
    ``fatigue_pass_spectrum_table`` 表），并让 Miner 按变幅谱累积而非等幅
    近似；模型 I 是等效车道荷载、无逐位置时程，显式拒绝变幅谱。
    """
    m = str(model).strip().upper()
    out: dict[str, Any] = {
        "source": SOURCE, "status": "not_requested", "basis": BASIS,
        "model": m, "reasons": [], "rows": [], "checks": [], "unverified": [],
        "tables": {}, "note": "",
    }
    if m not in MODELS:
        out["status"] = "refused"
        out["note"] = f"未知疲劳荷载模型 {model!r}（仅 I/II/III）"
        return out
    if not isinstance(spectrum, bool):
        out["status"] = "refused"
        out["note"] = "spectrum 仅接受 bool（True 启用逐位置变幅雨流谱）"
        return out
    lim = None if allowable_MPa is None else _f(allowable_MPa)
    if allowable_MPa is not None and (lim is None or lim <= 0.0):
        out["status"] = "refused"
        out["note"] = "allowable_MPa 必须为正有限数；不设限值请传 None（仅算应力幅）"
        return out

    if _has_prestress(spec):
        out["status"] = "refused"
        out["note"] = (
            "本通道仅计算 RC 受拉纵筋应力幅；JTG 3362-2018 未设 PSC 疲劳验算专章，"
            "预应力筋应力幅需 σpe/Ap/Ep 与开裂截面换算惯性矩，整章拒绝、不按 RC 公式替代。")
        return out
    rb_map = _rc_rebar_params(spec)
    if not rb_map:
        out["status"] = "refused"
        out["note"] = "模型未挂含 As/h/as_ 的 RebarSpec2D 配筋契约，整章拒绝、不补零。"
        return out

    lane_set = None if lanes is None else {int(x) for x in lanes}
    if lane_set is not None and (not lane_set or any(x < 1 for x in lane_set)):
        out["status"] = "refused"
        out["note"] = "lanes 必须为空（全部车道）或正整数车道号集合"
        return out

    histories: dict[tuple[int, str], dict[str, Any]] | None = None
    try:
        if m == "I":
            deltas = _evaluate_model_I(res, spec, lanes=lane_set,
                                       functional=functional)
        else:
            if spectrum:
                deltas, histories = _evaluate_vehicle_model(
                    res, m, lanes=lane_set, step_m=step_m,
                    direction=direction, with_histories=True)
            else:
                deltas = _evaluate_vehicle_model(res, m, lanes=lane_set,
                                                 step_m=step_m,
                                                 direction=direction)
    except Exception as exc:  # noqa: BLE001  显式拒绝，不静默补零
        out["status"] = "refused"
        out["note"] = f"疲劳模型 {m} 求解失败：{type(exc).__name__}: {exc}"
        return out

    elem_by_id = {int(e.id): e for e in (getattr(spec, "elements", []) or [])}
    type_by_id = {int(t.id): t for t in (getattr(spec, "elem_types", []) or [])}
    rows: list[dict[str, Any]] = []
    reasons: list[str] = []
    for key, delta in sorted(deltas.items()):
        eid, end = key
        e = elem_by_id.get(eid)
        if e is None:
            continue
        t = type_by_id.get(int(getattr(e, "type_id", -1)))
        if t is None:
            continue
        kind = getattr(t, "kind", "")
        if str(getattr(kind, "value", kind)).upper() != "BEAM":
            continue
        rb = rb_map.get(int(getattr(t, "id")))
        if rb is None:
            reasons.append(f"单元 {eid} 的单元类型 {t.id} 缺 As/h/as_ 配筋参数")
            continue
        dM = abs(float(delta["My"]))
        sigma = dM / (0.87 * rb["As"] * rb["h0"])
        rows.append({
            "elem": eid, "end": end, "model": m,
            "dN_kN": float(delta["N"]) / 1e3,
            "dMy_kNm": dM / 1e6,
            "dVz_kN": float(delta["Vz"]) / 1e3,
            "sigma_delta_MPa": sigma,
            "allowable_MPa": lim,
            "ok": None if lim is None else (sigma <= lim),
        })
    if not rows:
        out["status"] = "refused"
        out["note"] = ("；".join(dict.fromkeys(reasons))
                       or "没有可计算 RC 受拉纵筋应力幅的 BEAM 梁端")
        return out
    worst = max(rows, key=lambda r: r["sigma_delta_MPa"])
    out["rows"] = rows
    if lim is None:
        out["status"] = "stress_range_only"
        out["note"] = (
            f"按 JTG D60-2015 §4.3.7 模型 {m} 真跑疲劳荷载效应，"
            "Δσs=ΔM/(0.87 As h0) 与 JTG 3362 §6.4.4-2 开裂截面同口径；"
            "JTG 3362-2018 未设混凝土疲劳验算专章，未给许用应力幅，"
            "仅输出应力幅，不作规范合格判定。")
    else:
        all_ok = all(r["ok"] for r in rows)
        out["status"] = "ok" if all_ok else "fail"
        out["checks"] = [{
            "name": f"JTG D60 §4.3.7 疲劳模型 {m} 受拉钢筋应力幅（显式限值）",
            "status": "ok" if all_ok else "fail",
            "basis": BASIS,
            "detail": (f"最不利 E{worst['elem']}.{worst['end']} "
                       f"Δσs={worst['sigma_delta_MPa']:.2f} MPa ≤ "
                       f"显式限值 {lim:g} MPa（{len(rows)} 个梁端）" if all_ok else
                       f"最不利 E{worst['elem']}.{worst['end']} "
                       f"Δσs={worst['sigma_delta_MPa']:.2f} MPa > "
                       f"显式限值 {lim:g} MPa"),
        }]
        out["note"] = (
            f"按 JTG D60-2015 §4.3.7 模型 {m} 真跑疲劳荷载效应；"
            f"应力幅 Δσs=ΔM/(0.87 As h0)，与用户显式限值 {lim:g} MPa 对照"
            "（该限值非 JTG 3362-2018 条文规定，来源须由使用方说明）。")
    out["tables"] = {
        "fatigue_stress_range_table": {
            "title": f"JTG D60-2015 §4.3.7 疲劳荷载模型 {m} 应力幅（RC 受拉纵筋）",
            "headers": ["单元", "端", "模型", "ΔN (kN)", "ΔMy (kN·m)",
                        "ΔVz (kN)", "Δσs (MPa)", "限值 (MPa)", "结论"],
            "rows": [[r["elem"], r["end"], r["model"],
                      _fmt(r["dN_kN"], 1), _fmt(r["dMy_kNm"], 2),
                      _fmt(r["dVz_kN"], 1), _fmt(r["sigma_delta_MPa"], 2),
                      _fmt(r["allowable_MPa"], 1),
                      ("—" if r["ok"] is None else ("满足" if r["ok"] else "不满足"))]
                     for r in rows],
            "note": out["note"] + " 仅受弯 RC 构件；不含 PSC、钢筋连接细节与 S-N 累积损伤。",
        },
    }
    # 逐位置变幅雨流谱（opt-in）：只有模型 II/III 才有逐车头位置应力时程。
    if spectrum:
        import fatigue_sn as _fsn

        if m == "I":
            out["spectrum"] = {
                "source": SOURCE, "status": "refused", "rows": [],
                "method": "rainflow_astm_e1049_85_4",
                "note": ("模型 I 为等效车道荷载（0.3q 满布同号区 + 0.7P 置于最不利"
                         "位置），没有逐车头位置应力时程，无法做雨流计数；变幅谱请"
                         "改用模型 II/III，或对实测/仿真时程用 "
                         "fatigue_sn.evaluate_history。"),
            }
        else:
            spec_rows: list[dict[str, Any]] = []
            problems: list[str] = []
            for r in rows:
                eid, end = int(r["elem"]), str(r["end"])
                info = (histories or {}).get((eid, end))
                if not info or not info.get("my"):
                    problems.append(f"E{eid}.{end} 缺逐位置弯矩时程")
                    continue
                tt = type_by_id.get(int(getattr(elem_by_id[eid], "type_id", -1)))
                rb = rb_map.get(int(getattr(tt, "id"))) if tt is not None else None
                if rb is None:
                    problems.append(f"E{eid}.{end} 缺配筋参数，无法换算应力时程")
                    continue
                denom = 0.87 * rb["As"] * rb["h0"]
                stress = [float(v) / denom for v in info["my"]]
                lo, hi = min(stress), max(stress)
                if hi - lo <= 0.0:
                    bins: list[dict[str, float]] = []
                else:
                    try:
                        bins = _fsn.rainflow_bins(stress)
                    except Exception as exc:  # noqa: BLE001  显式拒绝，不补零
                        problems.append(f"E{eid}.{end} 雨流计数失败：{exc}")
                        continue
                spec_rows.append({
                    "elem": eid, "end": end,
                    "lane": info.get("lane"), "label": info.get("label"),
                    "samples": len(stress), "range_MPa": hi - lo,
                    "cycles_per_pass": sum(float(b["n"]) for b in bins),
                    "bins": bins,
                })
            if problems:
                out["spectrum"] = {
                    "source": SOURCE, "status": "refused", "rows": [],
                    "method": "rainflow_astm_e1049_85_4",
                    "note": "；".join(dict.fromkeys(problems)),
                }
            elif not spec_rows:
                out["spectrum"] = {
                    "source": SOURCE, "status": "refused", "rows": [],
                    "method": "rainflow_astm_e1049_85_4",
                    "note": "没有任何梁端产出变幅应力谱（不补零）",
                }
            else:
                out["spectrum"] = {
                    "source": SOURCE, "status": "ok", "rows": spec_rows,
                    "method": "rainflow_astm_e1049_85_4",
                    "basis": ("ASTM E1049-85 §4.4 四点雨流计数；JTG D60-2015 §4.3.7 "
                              f"模型 {m} 逐车头位置应力时程（每通过一次）"),
                    "note": (f"按 JTG D60-2015 §4.3.7 模型 {m} 逐车头位置应力时程做 "
                             "ASTM E1049-85 雨流计数，得到单次通过变幅应力谱；谱只描述"
                             "一次通过，设计期累积损伤须另配通过次数与显式 S-N 曲线。"),
                }
                out["tables"]["fatigue_pass_spectrum_table"] = {
                    "title": (f"JTG D60-2015 §4.3.7 疲劳荷载模型 {m} "
                              "单次通过变幅应力谱（逐位置雨流计数）"),
                    "headers": ["单元", "端", "Δσ (MPa)", "均值 (MPa)",
                                "n（单次通过）"],
                    "rows": [[r["elem"], r["end"],
                              _fmt(float(b["delta_sigma_MPa"]), 2),
                              _fmt(float(b["mean_MPa"]), 2),
                              f"{float(b['n']):g}"]
                             for r in spec_rows for b in r["bins"]],
                    "note": out["spectrum"]["note"],
                }
        if out["spectrum"]["status"] == "refused":
            out["note"] = (str(out.get("note") or "")
                           + " 变幅谱未产出：" + str(out["spectrum"]["note"]))
    out["unverified"] = [{
        "key": "concrete_fatigue_code_limit",
        "name": "混凝土构件疲劳规范限值与累积损伤",
        "status": "not_supported",
        "reason": "JTG 3362-2018 未设混凝土疲劳验算专章；未开展 S-N/Miner 累积损伤验算。",
    }]
    # 显式 S-N 曲线 + 通过次数数据源 → Palmgren-Miner 线性累积损伤（opt-in）。
    # 两个都不给时不进此分支，输出与旧版逐位一致。
    if sn_curve is not None or traffic is not None:
        import fatigue_sn as _fsn

        out = _fsn.attach_traffic_damage(
            out, sn_curve=sn_curve, traffic=traffic, damage_limit=damage_limit)
        miner = out.get("miner") or {}
        if miner.get("status") in ("ok", "fail"):
            out["note"] = (
                f"按 JTG D60-2015 §4.3.7 模型 {m} 真跑疲劳荷载效应；"
                f"应力幅 Δσs=ΔM/(0.87 As h0)；" + str(miner.get("note") or ""))
        elif miner.get("status") == "refused":
            out["note"] = (str(out.get("note") or "")
                           + " Miner 未计算：" + str(miner.get("note") or ""))
    return out


def status_text(state: Mapping[str, Any]) -> str:
    """给 solve_2d.diagnostics 的一句话中文状态。"""
    st = str(state.get("status") or "not_requested")
    model = str(state.get("model") or "I")
    if st in ("ok", "fail"):
        head = f"JTG D60 §4.3.7 疲劳模型 {model}：" + str(
            (state.get("checks") or [{}])[0].get("detail") or "")
        mn = state.get("miner") or {}
        if len(state.get("checks") or []) > 1 and mn.get("damage") is not None:
            if mn.get("method") == "rainflow_spectrum":
                head += (f"；Miner 累积损伤 D={mn['damage']:.4g}"
                         f"（限值 {mn['damage_limit']:g}，变幅雨流谱）")
            else:
                head += (f"；Miner 累积损伤 D={mn['damage']:.4g}"
                         f"（限值 {mn['damage_limit']:g}）")
        return head
    if st == "stress_range_only":
        rows = state.get("rows") or []
        worst = max(rows, key=lambda r: r["sigma_delta_MPa"]) if rows else None
        txt = (f"JTG D60 §4.3.7 疲劳模型 {model} 应力幅（不作合格判定）："
               + (f"最不利 E{worst['elem']}.{worst['end']} "
                  f"Δσs={worst['sigma_delta_MPa']:.2f} MPa"
                  if worst else "无有效梁端"))
        sp = state.get("spectrum") or {}
        if sp.get("status") == "ok":
            n_bins = sum(len(r.get("bins") or []) for r in sp.get("rows") or [])
            txt += f"；单次通过变幅雨流谱 {n_bins} 档"
        return txt
    if st == "refused":
        return "JTG D60 §4.3.7 疲劳通道整章拒绝：" + str(state.get("note") or "")
    return "JTG D60 §4.3.7 疲劳通道：" + str(state.get("note") or "未请求")
