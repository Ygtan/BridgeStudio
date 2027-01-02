"""JTG D60-2015 §4.3.7 疲劳荷载物理通道与 RC / PSC 应力幅（2D，opt-in）。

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
  下的应力幅**：
  - RC 受弯构件：``Δσ_s = ΔM / (0.87 A_s h0)``（与 JTG 3362 §6.4.4-2
    开裂截面应力同口径，线性差分）。
  - 全预应力 / A 类 PSC 受弯构件（``crack_class`` 为 ``full`` / ``A``）：
    **未裂截面线弹性平截面假定**，预应力筋应力幅
    ``Δσ_p = (E_p/E_c)·ΔM·|e_p0|/I_0``，混凝土上/下缘应力幅
    ``Δσ_c = ΔM/W_0``（W_0 取同批 ``ElemTypeDef.WT/WB``，不做孔道换算
    折减）；需 ``psc_crack`` 显式给 ``Ep``/``Ec``/``I0_mm4``/``e_p0_mm``，
    缺任一项整章拒绝。主判量是预应力筋应力幅 Δσ_p，显式限值对照对象也是
    Δσ_p；混凝土边缘应力幅只作信息列，不另设判据。
  - B 类 PSC 受弯构件（``crack_class`` 为 ``B`` 或缺省）：``Δσ = ΔM /
    [(A_p + A_s) z]``（与 JTG 3362 §6.4.4-11 开裂截面纵向受拉钢筋
    （预应力筋+普通钢筋）应力表达式对荷载弯矩的线性差分；``z`` 按
    §6.4.4-12 / §6.4.4-5 取成桥恒载弯矩与同向次弯矩 ``|M_p2|`` 状态的
    内力臂且不大于 ``0.87 h0``）。需 ``RebarSpec2D`` 的 ``As/h/as_`` 与
    ``psc_crack`` 契约（``Ap>0``、``Np0>0``、``ep``，可选 ``gamma_f``/
    ``Mp2``）；``Mp2`` 取 ``psc_crack.Mp2`` 或同批 ``psc_secondary`` 真跑
    分离值，两者皆无整章拒绝，不按 0 计算、不按 RC 公式替代。
  **默认不设规范合格判据、不按应力比替代**。只有显式传入
  ``allowable_MPa``（例如专项评定或外部规范给出的限值）时才给出定量对照。

数据来源全部是同批 ``solve_2d`` 已算出的 ``_live_state.txt`` 与
``_influence_lane<id>.txt``：模型 I 复用
``live_state_concurrent.generate_linear_response_states``，模型 II/III 复用
``vehicle_load_2d.moving_load_state_response``。

**车队混合谱（opt-in，``fleet=[{name, share, axles_kN, spacings_m}, ...]``）**：
仅车辆模型 II/III 可用（模型 I 为等效车道荷载、无车辆轴列，显式拒绝）。每个
车型按自身显式轴载/轴距构造影响线扫描工况，逐端取最不利车道/标签的弯矩时程
→ 按同一应力换算口径（RC / B 类 / 全预应力·A 类）→ ASTM E1049-85 雨流计数
得单次通过谱；占比之和必须为 1（容差 1e-6，不自动归一化），缺参 / 未知键 /
占比不闭合整章拒绝。挂接 ``sn_curve`` + ``traffic`` 时 Miner 按
``n = 占比 · 总通过次数 · n_pass`` 逐车型逐档叠加（``method='fleet_spectrum'``，
优先于单次通过谱）；未请求时输出与旧版逐位一致。

**平均应力修正（opt-in，``goodman={"ultimate_MPa": σ_u, "mean_offset_MPa": ...}``）**：
仅作用于 S-N 曲线反查（须同时给 ``sn_curve`` + ``traffic``，否则整章拒绝）；逐档
``Δσ_eq = Δσ·σ_u/(σ_u − max(σ_m,0))``，``σ_m`` 为该档均值 + 显式常值平均应力
（标量或按 ``"<单元>.<端>"`` 映射、缺端拒绝），``σ_u`` 必填不内置材料强度；
``σ_m ≤ 0`` 不折减（保守），``σ_m ≥ σ_u`` 拒绝；默认不启用、零污染。

纯 Python，**不写 .dat、不重解
K·ΔU=R、不改 diagnostics、不污染默认并发组合与默认作用清单**；RC / PSC 缺
对应契约整章中文拒绝、不补零、不互相按对方公式替代。
"""
from __future__ import annotations

from dataclasses import replace
from typing import Any, Mapping, Sequence

SOURCE = "bridgestudio.fatigue_d60"
BASIS = ("JTG D60-2015 §4.3.7（疲劳荷载计算模型 I/II/III）、§4.1.7；"
         "JTG 3362-2018 §6.4.4-2 开裂截面受拉钢筋应力同口径（仅应力幅差分）")
BASIS_PSC = ("JTG D60-2015 §4.3.7（疲劳荷载计算模型 I/II/III）、§4.1.7；"
             "JTG 3362-2018 §6.4.4-11 开裂截面受拉钢筋（预应力筋+普通钢筋）"
             "应力同口径（仅应力幅差分）、§6.4.4-12 / §6.4.4-5 内力臂 z")
BASIS_PSC_UNC = ("JTG D60-2015 §4.3.7（疲劳荷载计算模型 I/II/III）、§4.1.7；"
                 "JTG 3362-2018 §6.3.2（未裂截面边缘应力 σ=M/W_0 的线弹性"
                 "同口径）与平截面假定：预应力筋 Δσp=(Ep/Ec)·ΔM·e_p0/I0、"
                 "混凝土边缘 Δσc=ΔM/W0（仅应力幅差分）")
UNC_CLASS_LABEL = {"full": "全预应力", "a": "A 类"}
MODEL_I_Q_RATIO = 0.3
MODEL_I_P_RATIO = 0.7
MODEL_II_AXLES_KN = (40.0, 60.0, 105.0, 80.0, 80.0, 80.0)
MODEL_II_SPACINGS_M = (2.0, 2.5, 7.0, 1.4, 1.4)
MODEL_II_MIN_CENTER_GAP_M = 40.0
MODEL_III_AXLES_KN = (120.0, 120.0, 120.0, 120.0)
MODEL_III_SPACINGS_M = (1.2, 6.0, 1.2)
MODELS = ("I", "II", "III")
FLEET_KEYS = ("name", "share", "axles_kN", "spacings_m")
_FLEET_SHARE_TOL = 1e-6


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


def _psc_fatigue_params(spec: Any) -> tuple[dict[int, dict[str, Any]],
                                            dict[int, str]]:
    """取 PSC 疲劳所需的 ``psc_crack`` 契约，按 ``crack_class`` 分流。

    * ``crack_class`` 为 ``full`` / ``A``（全预应力 / A 类）：未裂截面线弹性
      应力幅，需 ``Ep``（MPa）/ ``Ec``（MPa）/ ``I0_mm4``（mm⁴）/
      ``e_p0_mm``（mm，向下缘为正，取绝对值）；截面模量 WT/WB 由调用方从
      同批 ``ElemTypeDef`` 取。
    * ``crack_class`` 为 ``B`` 或缺省（历史行为）：B 类开裂截面
      ``Δσ=ΔM/[(Ap+As) z]``，需 ``Ap``/``Np0``/``ep``（可选 ``gamma_f``/
      ``Mp2``）。契约与 ``crack_width_3362`` 共用同一 ``RebarSpec2D.
      psc_crack``，但疲劳不需要 d/c/牌号/束种与 Ep。

    返回 (可用参数, 单元类型 id → 中文缺参原因)；缺项不补零、不互相按另一类
    公式替代，由调用方整章拒绝。
    """
    out: dict[int, dict[str, Any]] = {}
    why_map: dict[int, str] = {}
    for t in getattr(spec, "elem_types", []) or []:
        tid = int(getattr(t, "id"))
        rb = getattr(t, "rebar", None)
        if rb is None:
            continue
        psc = getattr(rb, "psc_crack", None)
        if not isinstance(psc, Mapping):
            why_map[tid] = ("缺 PSC 疲劳契约 psc_crack（B 类需 Ap>0 / Np0>0 / ep，"
                            "全预应力/A 类需 Ep/Ec/I0_mm4/e_p0_mm）")
            continue
        raw_cls = psc.get("crack_class")
        cls = ("b" if raw_cls is None or str(raw_cls).strip() == ""
               else str(raw_cls).strip().lower())
        if cls in ("full", "a"):
            missing: list[str] = []
            ep_v = _f(psc.get("Ep"))
            ec_v = _f(psc.get("Ec"))
            i0 = _f(psc.get("I0_mm4"))
            ep0 = _f(psc.get("e_p0_mm"))
            if ep_v is None or ep_v <= 0.0:
                missing.append("预应力筋弹性模量 Ep（MPa，>0）")
            if ec_v is None or ec_v <= 0.0:
                missing.append("混凝土弹性模量 Ec（MPa，>0）")
            if i0 is None or i0 <= 0.0:
                missing.append("换算截面惯性矩 I0_mm4（mm⁴，>0）")
            if ep0 is None:
                missing.append("预应力筋合力点偏心距 e_p0_mm（mm，向下缘为正）")
            if missing:
                why_map[tid] = ("缺全预应力/A 类未裂截面疲劳契约 "
                                + "、".join(missing))
                continue
            out[tid] = {"class": cls, "Ep": ep_v, "Ec": ec_v,
                        "I0_mm4": i0, "e_p0_mm": ep0}
            continue
        if cls != "b":
            why_map[tid] = (f"crack_class 取值 {raw_cls!r} 未登记"
                            "（仅 full 全预应力 / A 类 / B 类）")
            continue
        missing = []
        ap = _f(psc.get("Ap"))
        np0 = _f(psc.get("Np0"))
        ep = _f(psc.get("ep"))
        if ap is None or ap <= 0.0:
            missing.append("受拉区预应力筋面积 Ap")
        if np0 is None or np0 <= 0.0:
            missing.append("消压合力 Np0（压为正）")
        if ep is None:
            missing.append("Np0 至受拉筋合力点距离 ep")
        gf = _f(psc.get("gamma_f", 0.0))
        if gf is None or gf < 0.0 or gf > 1.0:
            missing.append("受压翼缘比 gamma_f（[0,1]，矩形为 0）")
        mp2 = psc.get("Mp2")
        if mp2 is not None and _f(mp2) is None:
            missing.append("次弯矩 Mp2（N·m）")
        if missing:
            why_map[tid] = "缺 " + "、".join(missing)
            continue
        out[tid] = {"class": "b", "Ap": ap, "Np0": np0, "ep": ep,
                    "gamma_f": gf, "Mp2_Nm": _f(mp2)}
    return out, why_map


def _psc_mp2_for(res: Any, key: tuple[int, str],
                 p: Mapping[str, Any]) -> tuple[float | None, str]:
    """B 类 PSC 次弯矩 M_p2（N·m）：显式契约优先，其次同批 TENDON 协同分离。"""
    if p.get("Mp2_Nm") is not None:
        return float(p["Mp2_Nm"]), "显式契约 Mp2"
    sec = getattr(res, "psc_secondary", None) or {}
    if str(sec.get("status") or "") == "ok":
        for row in sec.get("rows") or []:
            if (int(row.get("elem", -1)), str(row.get("end", ""))) == key:
                val = _f(row.get("Mp2_Nm"))
                if val is not None:
                    return val, "同批 psc_secondary 分离"
    return None, "缺后张超静定次弯矩 M_p2"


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


def _fleet_params(fleet: Any) -> list[dict[str, Any]]:
    """校验车队混合谱车型清单（显式轴载/轴距/占比，缺参或占比不闭合即拒绝）。"""
    if isinstance(fleet, (str, bytes, Mapping)) or not isinstance(fleet, (list, tuple)):
        raise ValueError("fleet 必须为车型字典列表（name/share/axles_kN/spacings_m）")
    if not fleet:
        raise ValueError("fleet 不能为空列表：至少给一个车型，不补默认车")
    out: list[dict[str, Any]] = []
    seen: set[str] = set()
    total = 0.0
    for i, item in enumerate(fleet, start=1):
        if not isinstance(item, Mapping):
            raise ValueError(f"fleet 第 {i} 项必须为 dict：{type(item).__name__}")
        unknown = sorted(set(item) - set(FLEET_KEYS))
        if unknown:
            raise ValueError(f"fleet 第 {i} 项含未知键：{unknown}")
        for k in FLEET_KEYS:
            if k not in item:
                raise ValueError(f"fleet 第 {i} 项缺必填参数：{k}")
        name = str(item.get("name") or "").strip()
        if not name:
            raise ValueError(f"fleet 第 {i} 项车型名不能为空")
        if name in seen:
            raise ValueError(f"fleet 车型名重复：{name}")
        seen.add(name)
        share = _f(item.get("share"))
        if share is None or share <= 0.0 or share > 1.0:
            raise ValueError(
                f"车型「{name}」占比 share 必须在 (0,1]：{item.get('share')!r}")
        ax_raw = item.get("axles_kN")
        if (isinstance(ax_raw, (str, bytes))
                or not isinstance(ax_raw, (list, tuple)) or not ax_raw):
            raise ValueError(f"车型「{name}」axles_kN 必须为非空轴载列表（kN）")
        axles: list[float] = []
        for w in ax_raw:
            wv = _f(w)
            if wv is None or wv <= 0.0:
                raise ValueError(f"车型「{name}」轴载必须为正有限数（kN）：{w!r}")
            axles.append(wv)
        sp_raw = item.get("spacings_m")
        if isinstance(sp_raw, (str, bytes)) or not isinstance(sp_raw, (list, tuple)):
            raise ValueError(
                f"车型「{name}」spacings_m 必须为轴距列表（m，数量=轴数-1）")
        if len(sp_raw) != len(axles) - 1:
            raise ValueError(
                f"车型「{name}」轴距数量 {len(sp_raw)} 与轴数 {len(axles)} 不匹配"
                "（应为轴数-1）")
        spacings: list[float] = []
        for sp in sp_raw:
            sv = _f(sp)
            if sv is None or sv <= 0.0:
                raise ValueError(f"车型「{name}」轴距必须为正有限数（m）：{sp!r}")
            spacings.append(sv)
        axle_offsets(spacings)  # 复用统一轴距合法性检查
        total += share
        out.append({"name": name, "share": share,
                    "axles_kN": axles, "spacings_m": spacings})
    if abs(total - 1.0) > _FLEET_SHARE_TOL:
        raise ValueError(
            f"各车型占比之和为 {total:.9g}，必须为 1（容差 {_FLEET_SHARE_TOL:g}），"
            "不自动归一化")
    return out


def _fleet_case(t: Mapping[str, Any], *, label: str, lane: int,
                step_m: float, direction: str) -> Any:
    """按车型显式轴载/轴距构造影响线扫描工况（``MovingLoadCase2D``）。"""
    from vehicle_load_2d import Axle2D, MovingLoadCase2D

    offs = axle_offsets(t["spacings_m"])
    axles = [Axle2D(load=float(w) * 1000.0, offset=float(o))
             for w, o in zip(t["axles_kN"], offs)]
    return MovingLoadCase2D(
        name=f"FLEET_{t['name']}", label=label, lane=int(lane),
        step_m=float(step_m), direction=str(direction).strip().upper(),
        axles=axles)


def _evaluate_fleet_scans(
    res: Any, types: Sequence[Mapping[str, Any]], *,
    lanes: Sequence[int] | None, step_m: float, direction: str,
) -> list[dict[str, Any]]:
    """逐车型真跑影响线扫描，逐端取最不利车道/标签的弯矩时程（N·mm）。"""
    from vehicle_load_2d import force_state_group, moving_load_state_response

    infl = getattr(res, "influence", None) or {}
    curves_by_lane = infl.get("lanes") or {}
    if infl.get("status") != "ok" or not curves_by_lane:
        raise ValueError(
            "缺少同批 influence_lane<id>.txt 影响线曲线，车队混合谱无法真跑")
    out: list[dict[str, Any]] = []
    for t in types:
        best: dict[tuple[int, str], tuple[float, dict[str, Any]]] = {}
        for lid, curves in sorted(curves_by_lane.items(),
                                  key=lambda kv: int(kv[0])):
            if lanes is not None and int(lid) not in lanes:
                continue
            for label in sorted(curves):
                if force_state_group(curves, label) is None:
                    continue
                case = _fleet_case(t, label=label, lane=int(lid),
                                   step_m=step_m, direction=direction)
                scan = moving_load_state_response(curves, case)
                if scan is None or scan.get("status") != "ok":
                    continue
                grp = scan["group"]
                key = (int(grp["elem"]),
                       "i" if int(grp["end"]) == 1 else "j")
                ext = scan["extremes"]
                rng = float(ext["My"]["max"]) - float(ext["My"]["min"])
                if key not in best or rng > best[key][0]:
                    best[key] = (rng, {
                        "lane": int(lid), "label": str(label),
                        "my": [float(row[2])
                               for row in (scan.get("tracer") or [])],
                    })
        if not best:
            raise ValueError(f"车型「{t['name']}」未产出任何梁端完整状态")
        out.append({"name": t["name"], "share": t["share"],
                    "axles_kN": list(t["axles_kN"]),
                    "spacings_m": list(t["spacings_m"]),
                    "scans": {k: v[1] for k, v in best.items()}})
    return out


def _stress_history(r: Mapping[str, Any], my: Sequence[float],
                    type_by_id: Mapping[int, Any],
                    elem_by_id: Mapping[int, Any],
                    rb_map: Mapping[int, Mapping[str, float]]) -> list[float]:
    """弯矩时程（N·mm）→ 钢筋/预应力筋应力时程（MPa）；缺配筋参数显式拒绝。

    全预应力 / A 类未裂截面乘 ``stress_scale``（Δσp=(Ep/Ec)·ΔM·e_p0/I0）；
    B 类用 ``stress_denom_mm3``=(Ap+As)·z；RC 用 0.87·As·h0。
    """
    scale = _f(r.get("stress_scale"))
    if scale is not None:
        return [float(v) * scale for v in my]
    eid, end = int(r["elem"]), str(r["end"])
    tt = type_by_id.get(int(getattr(elem_by_id[eid], "type_id", -1)))
    rb = rb_map.get(int(getattr(tt, "id"))) if tt is not None else None
    if rb is None:
        raise ValueError(f"E{eid}.{end} 缺配筋参数，无法换算应力时程")
    denom = _f(r.get("stress_denom_mm3")) or 0.87 * rb["As"] * rb["h0"]
    return [float(v) / denom for v in my]


def _fleet_spectrum(
    res: Any, rows: Sequence[Mapping[str, Any]],
    types: Sequence[Mapping[str, Any]], *, model: str,
    lanes: Sequence[int] | None, step_m: float, direction: str,
    type_by_id: Mapping[int, Any], elem_by_id: Mapping[int, Any],
    rb_map: Mapping[int, Mapping[str, float]],
) -> dict[str, Any]:
    """车队混合谱：逐车型逐车头位置雨流计数（单次通过谱，按占比叠加）。"""
    import fatigue_sn as _fsn

    out: dict[str, Any] = {
        "source": SOURCE, "status": "refused",
        "method": "rainflow_astm_e1049_85_4", "types": [],
        "shares_sum": None, "note": "",
    }
    rows_by_key = {(int(r["elem"]), str(r["end"])): r for r in rows}
    try:
        scans = _evaluate_fleet_scans(res, types, lanes=lanes, step_m=step_m,
                                      direction=direction)
    except Exception as exc:  # noqa: BLE001  显式拒绝，不补零
        out["note"] = f"车队混合谱扫描失败：{type(exc).__name__}: {exc}"
        return out
    out_types: list[dict[str, Any]] = []
    for t, sc in zip(types, scans):
        trows: list[dict[str, Any]] = []
        for key in sorted(rows_by_key):
            info = sc["scans"].get(key)
            if info is None:
                out["note"] = (
                    f"车型「{t['name']}」缺 E{key[0]}.{key[1]} 的逐位置弯矩"
                    "时程（与标准模型梁端不对齐，不补零）")
                return out
            r = rows_by_key[key]
            try:
                stress = _stress_history(r, info["my"], type_by_id,
                                         elem_by_id, rb_map)
            except ValueError as exc:
                out["note"] = f"车型「{t['name']}」{exc}"
                return out
            lo, hi = min(stress), max(stress)
            if hi - lo <= 0.0:
                bins: list[dict[str, float]] = []
            else:
                try:
                    bins = _fsn.rainflow_bins(stress)
                except Exception as exc:  # noqa: BLE001  显式拒绝，不补零
                    out["note"] = (
                        f"车型「{t['name']}」E{key[0]}.{key[1]} 雨流计数失败："
                        f"{exc}")
                    return out
            trows.append({
                "elem": key[0], "end": key[1],
                "lane": info["lane"], "label": info["label"],
                "samples": len(stress), "range_MPa": hi - lo,
                "cycles_per_pass": sum(float(b["n"]) for b in bins),
                "bins": bins,
            })
        out_types.append({"name": t["name"], "share": t["share"],
                          "axles_kN": list(t["axles_kN"]),
                          "spacings_m": list(t["spacings_m"]),
                          "rows": trows})
    shares_txt = "、".join(f"{t['name']} {t['share']:g}" for t in types)
    shares_sum = sum(float(t["share"]) for t in types)
    out["status"] = "ok"
    out["types"] = out_types
    out["shares_sum"] = shares_sum
    out["note"] = (
        f"车队混合谱：{len(types)} 车型按占比叠加（{shares_txt}；占比合计 "
        f"{shares_sum:.6g}），各车型按自身显式轴载/轴距逐车头位置扫描"
        f"（模型 {model}，逐端取最不利车道/标签），单次通过变幅谱做 "
        "ASTM E1049-85 雨流计数；设计期按 n = 占比 × 总通过次数 × n_pass "
        "累计（Miner 见疲劳 Miner 表）；不含平均应力修正、应力比 ρ、顺序"
        "效应与裂纹扩展，不构成规范合格判定。")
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
    fleet: Sequence[Mapping[str, Any]] | None = None,
    goodman: Mapping[str, Any] | None = None,
) -> dict[str, Any]:
    """产出 JTG D60 §4.3.7 疲劳效应与 RC / PSC 应力幅字典。

    ``allowable_MPa`` 缺省时只输出应力幅（``status='stress_range_only'``），
    明确不作合格判定；显式给出正有限限值时才逐梁端对照（``ok`` / ``fail``）。
    RC 受弯构件按 ``Δσs=ΔM/(0.87 As h0)``；模型含预应力束时按
    ``psc_crack["crack_class"]`` 分流：全预应力 / A 类走未裂截面线弹性
    ``Δσp=(Ep/Ec)·ΔM·|e_p0|/I_0``（另列混凝土边缘 Δσc=ΔM/W0 信息列）；
    B 类（或缺省）走开裂截面 ``Δσ=ΔM/[(Ap+As) z]``（``z`` 取成桥恒载 +
    同向 ``Mp2`` 状态内力臂，``psc_crack`` 契约与同批 ``psc_secondary``
    分离值取参）；缺参整章中文拒绝。
    显式给出 ``sn_curve``（S-N 曲线参数，来源必填）与 ``traffic``（通过次数
    数据源）时，追加 Palmgren-Miner 线性累积损伤（``miner`` 键与
    ``fatigue_miner_table`` 表）；缺任一数据源不补默认值，如实拒绝。
    ``spectrum=True`` 时对模型 II/III 逐车头位置应力时程做 ASTM E1049-85
    雨流计数，产出单次通过变幅应力谱（``spectrum`` 键与
    ``fatigue_pass_spectrum_table`` 表），并让 Miner 按变幅谱累积而非等幅
    近似；模型 I 是等效车道荷载、无逐位置时程，显式拒绝变幅谱。
    ``fleet`` 给车队混合谱（车型清单 ``{name, share, axles_kN, spacings_m}``，
    占比之和必须为 1）：仅车辆模型 II/III 可用，逐车型按自身轴载/轴距扫描并
    雨流计数，产出 ``fleet`` 键与 ``fatigue_fleet_spectrum_table``；挂接
    ``sn_curve`` + ``traffic`` 时 Miner 按占比叠加（``method='fleet_spectrum'``,
    优先于单次通过谱）。缺参 / 未知键 / 占比不闭合整章拒绝、不补零。
    ``goodman`` 给平均应力修正（``{"ultimate_MPa": σ_u, "mean_offset_MPa": ...}``，
    σ_u 必填、常值可标量或按 ``"<单元>.<端>"`` 映射）：仅作用于 S-N 曲线反查
    （须与 ``sn_curve`` + ``traffic`` 同时给出，否则整章拒绝），逐档
    ``Δσ_eq=Δσ·σ_u/(σ_u−max(σ_m,0))``；未给时输出与旧版逐位一致。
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
    fleet_types: list[dict[str, Any]] | None = None
    if fleet is not None:
        if m == "I":
            out["status"] = "refused"
            out["note"] = (
                "车队混合谱需逐车型车头位置影响线扫描（模型 II/III）；模型 I 为"
                "等效车道荷载、无车辆轴列，请改用模型 II/III 或对显式时程用 "
                "fatigue_sn.evaluate_history。")
            return out
        try:
            fleet_types = _fleet_params(fleet)
        except ValueError as exc:
            out["status"] = "refused"
            out["note"] = f"车队混合谱契约无效：{exc}（整章拒绝、不补零）"
            return out
    if goodman is not None:
        if sn_curve is None or traffic is None:
            out["status"] = "refused"
            out["note"] = (
                "goodman 平均应力修正须与 sn_curve + traffic 同时给出：修正作用于 "
                "S-N 曲线反查的应力幅（缺 S-N 曲线或通过次数时无可修正对象），"
                "不单独生效、不补默认值。")
            return out
        import fatigue_sn as _fsn_gm

        try:
            _fsn_gm.goodman_contract(goodman)
        except (ValueError, TypeError) as exc:
            out["status"] = "refused"
            out["note"] = f"goodman 平均应力修正契约无效：{exc}（整章拒绝、不补零）"
            return out

    psc_model = _has_prestress(spec)
    rb_map = _rc_rebar_params(spec)
    psc_map, psc_why = _psc_fatigue_params(spec) if psc_model else ({}, {})
    has_unc_types = any(p.get("class") in ("full", "a") for p in psc_map.values())
    if not rb_map and not has_unc_types:
        out["status"] = "refused"
        out["note"] = (
            "模型含预应力束：B 类 PSC 疲劳需 RebarSpec2D（As/h/as_）与 "
            "psc_crack（Ap/Np0/ep，可选 gamma_f/Mp2）契约，整章拒绝、不补零。"
            if psc_model else
            "模型未挂含 As/h/as_ 的 RebarSpec2D 配筋契约，整章拒绝、不补零。")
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
        dM = abs(float(delta["My"]))
        if psc_model:
            p = psc_map.get(int(getattr(t, "id")))
            if p is None:
                reasons.append(
                    f"单元类型 {t.id}：{psc_why.get(int(getattr(t, 'id')), '缺 psc_crack 契约')}")
                continue
            if p["class"] in ("full", "a"):
                # 全预应力 / A 类：未裂截面线弹性，Δσp=(Ep/Ec)·ΔM·|e_p0|/I0；
                # 混凝土边缘 Δσc=ΔM/W0（W0 取同批 ElemTypeDef WT/WB，不反推）。
                wt = _f(getattr(t, "WT", None))
                wb = _f(getattr(t, "WB", None))
                if wt is None or wt <= 0.0 or wb is None or wb <= 0.0:
                    reasons.append(
                        f"单元类型 {t.id} 缺上/下缘截面模量 WT、WB（m³，"
                        "Δσc=ΔM/W0 分母），不按毛截面矩反推")
                    continue
                alpha = p["Ep"] / p["Ec"]
                sigma_p = alpha * dM * abs(p["e_p0_mm"]) / p["I0_mm4"]
                wt_mm3, wb_mm3 = wt * 1e9, wb * 1e9
                rows.append({
                    "elem": eid, "end": end, "model": m,
                    "dN_kN": float(delta["N"]) / 1e3,
                    "dMy_kNm": dM / 1e6,
                    "dVz_kN": float(delta["Vz"]) / 1e3,
                    "sigma_delta_MPa": sigma_p,
                    "allowable_MPa": lim,
                    "ok": None if lim is None else (sigma_p <= lim),
                    "section_type": "PSC",
                    "psc_class": p["class"],
                    "psc": {
                        "class": p["class"], "Ep_MPa": p["Ep"],
                        "Ec_MPa": p["Ec"], "alpha_Ep": alpha,
                        "I0_mm4": p["I0_mm4"], "e_p0_mm": p["e_p0_mm"],
                        "WT_mm3": wt_mm3, "WB_mm3": wb_mm3,
                        "sigma_c_top_MPa": dM / wt_mm3,
                        "sigma_c_bot_MPa": dM / wb_mm3,
                    },
                    "stress_scale": alpha * abs(p["e_p0_mm"]) / p["I0_mm4"],
                })
                continue
            # B 类 PSC：Δσ = ΔM / [(Ap+As) z]；z 取成桥恒载 + 同向 |Mp2| 状态
            # 的内力臂（§6.4.4-12 / §6.4.4-5，且 z ≤ 0.87 h0）。
            rb = rb_map.get(int(getattr(t, "id")))
            if rb is None:
                reasons.append(f"单元 {eid} 的单元类型 {t.id} 缺 As/h/as_ 配筋参数")
                continue
            g = (getattr(res, "final_beam", None) or {}).get((int(eid), str(end)))
            m0_nm = _f(g.get("My")) if isinstance(g, Mapping) else None
            if m0_nm is None:
                reasons.append(
                    f"E{eid}.{end} 缺成桥态弯矩 M_G（final_beam），不按 M_G=0 计算")
                continue
            mp2_nm, _mp2_src = _psc_mp2_for(res, (int(eid), str(end)), p)
            if mp2_nm is None:
                reasons.append(
                    f"E{eid}.{end} 缺后张次弯矩 Mp2：需 psc_secondary=True"
                    "（METHOD=TENDON 真跑分离）或在 psc_crack 显式给出 Mp2，不按 0 计算")
                continue
            m0 = abs(m0_nm) * 1e3                       # N·mm
            m_eff = m0 + abs(mp2_nm) * 1e3              # §6.4.4 注：同向不利叠加
            e_mm = p["ep"] + m_eff / p["Np0"]
            if e_mm <= 0.0:
                reasons.append(
                    f"E{eid}.{end}：式(6.4.4-12) 计算 e={e_mm:.3f} mm ≤ 0，"
                    "不满足开裂截面内力臂模式")
                continue
            h0 = rb["h0"]
            z = (0.87 - 0.12 * (1.0 - p["gamma_f"]) * (h0 / e_mm) ** 2) * h0
            z = min(0.87 * h0, z)
            if z <= 0.0:
                reasons.append(
                    f"E{eid}.{end}：式(6.4.4-5) 计算 z={z:.3f} mm ≤ 0")
                continue
            denom = (p["Ap"] + rb["As"]) * z
            sigma = dM / denom
            rows.append({
                "elem": eid, "end": end, "model": m,
                "dN_kN": float(delta["N"]) / 1e3,
                "dMy_kNm": dM / 1e6,
                "dVz_kN": float(delta["Vz"]) / 1e3,
                "sigma_delta_MPa": sigma,
                "allowable_MPa": lim,
                "ok": None if lim is None else (sigma <= lim),
                "section_type": "PSC",
                "psc": {
                    "M0_kNm": m0 / 1e6, "Mp2_kNm": abs(mp2_nm) / 1e3,
                    "e_mm": e_mm, "z_mm": z,
                    "Ap_mm2": p["Ap"], "As_mm2": rb["As"],
                    "gamma_f": p["gamma_f"], "mp2_source": _mp2_src,
                },
                "stress_denom_mm3": denom,
            })
            continue
        rb = rb_map.get(int(getattr(t, "id")))
        if rb is None:
            reasons.append(f"单元 {eid} 的单元类型 {t.id} 缺 As/h/as_ 配筋参数")
            continue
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
        if psc_model and reasons:
            out["reasons"] = list(dict.fromkeys(reasons))
        out["note"] = ("；".join(dict.fromkeys(reasons))
                       or ("没有可计算 B 类 PSC 受拉钢筋应力幅的 BEAM 梁端"
                           if psc_model and not has_unc_types else
                           "没有可计算 PSC 受拉预应力筋应力幅的 BEAM 梁端"
                           if psc_model else
                           "没有可计算 RC 受拉纵筋应力幅的 BEAM 梁端"))
        return out
    worst = max(rows, key=lambda r: r["sigma_delta_MPa"])
    out["rows"] = rows
    is_psc = bool(psc_model)
    unc_rows = [r for r in rows if str(r.get("psc_class") or "") in ("full", "a")]
    b_rows = [r for r in rows if r.get("section_type") == "PSC"
              and r.get("psc_class") not in ("full", "a")]
    skipped_txt = ""
    if is_psc and reasons:
        uniq = list(dict.fromkeys(reasons))
        skipped_txt = (f" 另有 {len(uniq)} 类梁端未算：" + "；".join(uniq[:2]))
    if unc_rows:
        # 全预应力 / A 类未裂截面支路（可与 B 类行同时存在，各自按本类公式）。
        unc_cls = {str(r["psc_class"]) for r in unc_rows}
        if unc_cls == {"full"}:
            unc_label = UNC_CLASS_LABEL["full"]
        elif unc_cls == {"a"}:
            unc_label = UNC_CLASS_LABEL["a"]
        else:
            unc_label = "全预应力/A 类"
        has_b = bool(b_rows)
        out["basis"] = (BASIS_PSC_UNC if not has_b
                        else BASIS_PSC_UNC + "；" + BASIS_PSC)
        sym = "Δσ" if has_b else "Δσp"
        unc_txt = (
            "未裂截面（全预应力/A 类）平截面假定：预应力筋 "
            "Δσp=α_Ep·ΔM·e_p0/I0、混凝土边缘 Δσc=ΔM/W0"
            "（W0 以 ElemTypeDef WT/WB 代替、不做孔道换算折减）")
        b_txt = ("B 类开裂截面 Δσ=ΔM/[(Ap+As) z]（JTG 3362 §6.4.4-11，"
                 "z 按 §6.4.4-12/§6.4.4-5 取成桥恒载+同向 Mp2 状态内力臂 "
                 "且 ≤0.87h0）")
        formula_txt = unc_txt if not has_b else unc_txt + "；" + b_txt
        if lim is None:
            out["status"] = "stress_range_only"
            out["note"] = (
                f"按 JTG D60-2015 §4.3.7 模型 {m} 真跑疲劳荷载效应；"
                + formula_txt
                + "；JTG 3362-2018 未设混凝土疲劳验算专章，未给许用应力幅，"
                "仅输出应力幅，不作规范合格判定（不含平均应力修正与应力比 ρ；"
                "全预应力/A 类未裂截面与 B 类开裂截面口径不同，不互相替代）。"
                + skipped_txt)
        else:
            all_ok = all(r["ok"] for r in rows)
            out["status"] = "ok" if all_ok else "fail"
            if has_b:
                chk_name = (
                    f"JTG D60 §4.3.7 疲劳模型 {m} {unc_label} 未裂截面 / "
                    "B 类开裂截面 PSC 应力幅（显式限值）")
            else:
                chk_name = (
                    f"JTG D60 §4.3.7 疲劳模型 {m} {unc_label} PSC "
                    "未裂截面预应力筋应力幅（显式限值）")
            out["checks"] = [{
                "name": chk_name,
                "status": "ok" if all_ok else "fail",
                "basis": out["basis"],
                "detail": (
                    f"最不利 E{worst['elem']}.{worst['end']} {sym}="
                    f"{worst['sigma_delta_MPa']:.2f} MPa ≤ "
                    f"显式限值 {lim:g} MPa（{len(rows)} 个梁端）" if all_ok else
                    f"最不利 E{worst['elem']}.{worst['end']} {sym}="
                    f"{worst['sigma_delta_MPa']:.2f} MPa > "
                    f"显式限值 {lim:g} MPa"),
            }]
            if has_b:
                out["note"] = (
                    f"按 JTG D60-2015 §4.3.7 模型 {m} 真跑疲劳荷载效应；"
                    + formula_txt
                    + f"，与用户显式限值 {lim:g} MPa 对照（未裂截面行对照 "
                    "Δσp，B 类行对照 Δσ；该限值非 JTG 3362-2018 条文规定，"
                    "来源须由使用方说明）。" + skipped_txt)
            else:
                out["note"] = (
                    f"按 JTG D60-2015 §4.3.7 模型 {m} 真跑疲劳荷载效应；"
                    + formula_txt
                    + f"，与用户显式限值 {lim:g} MPa 对照（对照对象为预应力筋"
                    "应力幅 Δσp；该限值非 JTG 3362-2018 条文规定，来源须由"
                    "使用方说明）。" + skipped_txt)
        tables: dict[str, Any] = {}
        if b_rows:
            tables["fatigue_stress_range_table"] = {
                "title": (f"JTG D60-2015 §4.3.7 疲劳荷载模型 {m} 应力幅"
                          "（B 类 PSC 受拉预应力筋+普通钢筋）"),
                "headers": ["单元", "端", "模型", "ΔN (kN)", "ΔMy (kN·m)",
                            "ΔVz (kN)", "M0 (kN·m)", "Mp2 (kN·m)", "z (mm)",
                            "Ap+As (mm²)", "Δσ (MPa)", "限值 (MPa)", "结论"],
                "rows": [[r["elem"], r["end"], r["model"],
                          _fmt(r["dN_kN"], 1), _fmt(r["dMy_kNm"], 2),
                          _fmt(r["dVz_kN"], 1),
                          _fmt(r["psc"]["M0_kNm"], 1),
                          _fmt(r["psc"]["Mp2_kNm"], 1),
                          _fmt(r["psc"]["z_mm"], 1),
                          f"{r['psc']['Ap_mm2'] + r['psc']['As_mm2']:.0f}",
                          _fmt(r["sigma_delta_MPa"], 2),
                          _fmt(r["allowable_MPa"], 1),
                          ("—" if r["ok"] is None
                           else ("满足" if r["ok"] else "不满足"))]
                         for r in b_rows],
                "note": (out["note"]
                         + " 仅受弯 B 类 PSC 构件（受拉预应力筋+普通钢筋）；"
                         "z 取成桥恒载+同向 Mp2 状态内力臂（≤0.87h0）；"
                         "不含钢筋连接细节与 S-N 累积损伤（A 类/全预应力正截面"
                         "抗裂见 crack_resistance_3362 §6.3）。"),
            }
        if unc_rows:
            key_unc = ("fatigue_stress_range_table" if not b_rows
                       else "fatigue_stress_range_uncracked_table")
            tables[key_unc] = {
                "title": (f"JTG D60-2015 §4.3.7 疲劳荷载模型 {m} 应力幅"
                          f"（{unc_label} PSC 未裂截面）"),
                "headers": ["单元", "端", "模型", "ΔN (kN)", "ΔMy (kN·m)",
                            "ΔVz (kN)", "e_p0 (mm)", "I0 (mm⁴)", "α_Ep",
                            "Δσp (MPa)", "Δσc上 (MPa)", "Δσc下 (MPa)",
                            "限值 (MPa)", "结论"],
                "rows": [[r["elem"], r["end"], r["model"],
                          _fmt(r["dN_kN"], 1), _fmt(r["dMy_kNm"], 2),
                          _fmt(r["dVz_kN"], 1),
                          _fmt(r["psc"]["e_p0_mm"], 1),
                          f"{r['psc']['I0_mm4']:.4g}",
                          f"{r['psc']['alpha_Ep']:.3f}",
                          _fmt(r["sigma_delta_MPa"], 2),
                          _fmt(r["psc"]["sigma_c_top_MPa"], 2),
                          _fmt(r["psc"]["sigma_c_bot_MPa"], 2),
                          _fmt(r["allowable_MPa"], 1),
                          ("—" if r["ok"] is None
                           else ("满足" if r["ok"] else "不满足"))]
                         for r in unc_rows],
                "note": (out["note"]
                         + " 仅受弯全预应力 / A 类 PSC 未裂截面（平截面假定、"
                         "线弹性）；α_Ep=Ep/Ec；W0 以 ElemTypeDef WT/WB 代替、"
                         "不做孔道换算折减；显式限值对照对象为预应力筋应力幅 "
                         "Δσp；不含平均应力修正与应力比 ρ、钢筋连接细节与 "
                         "S-N 累积损伤（B 类开裂截面见 §6.4.4-11 支路，正截面"
                         "抗裂见 crack_resistance_3362 §6.3）。"),
            }
        out["tables"] = tables
    else:
        if is_psc:
            out["basis"] = BASIS_PSC
        sym = "Δσ" if is_psc else "Δσs"
        if lim is None:
            out["status"] = "stress_range_only"
            if is_psc:
                out["note"] = (
                    f"按 JTG D60-2015 §4.3.7 模型 {m} 真跑疲劳荷载效应；"
                    "Δσ=ΔM/[(Ap+As) z]（JTG 3362 §6.4.4-11 开裂截面受拉钢筋应力"
                    "对荷载弯矩的差分；z 按 §6.4.4-12/§6.4.4-5 取成桥恒载+同向 Mp2 "
                    "状态内力臂，且 z≤0.87h0）；JTG 3362-2018 未设混凝土疲劳验算"
                    "专章，未给许用应力幅，仅输出应力幅，不作规范合格判定"
                    "（不含平均应力修正；A 类/全预应力正截面抗裂见 crack_resistance_3362 §6.3）。" + skipped_txt)
            else:
                out["note"] = (
                    f"按 JTG D60-2015 §4.3.7 模型 {m} 真跑疲劳荷载效应，"
                    "Δσs=ΔM/(0.87 As h0) 与 JTG 3362 §6.4.4-2 开裂截面同口径；"
                    "JTG 3362-2018 未设混凝土疲劳验算专章，未给许用应力幅，"
                    "仅输出应力幅，不作规范合格判定。")
        else:
            all_ok = all(r["ok"] for r in rows)
            out["status"] = "ok" if all_ok else "fail"
            out["checks"] = [{
                "name": (f"JTG D60 §4.3.7 疲劳模型 {m} B 类 PSC 受拉预应力筋"
                         "+普通钢筋应力幅（显式限值）"
                         if is_psc else
                         f"JTG D60 §4.3.7 疲劳模型 {m} 受拉钢筋应力幅（显式限值）"),
                "status": "ok" if all_ok else "fail",
                "basis": BASIS_PSC if is_psc else BASIS,
                "detail": (f"最不利 E{worst['elem']}.{worst['end']} "
                           f"{sym}={worst['sigma_delta_MPa']:.2f} MPa ≤ "
                           f"显式限值 {lim:g} MPa（{len(rows)} 个梁端）" if all_ok else
                           f"最不利 E{worst['elem']}.{worst['end']} "
                           f"{sym}={worst['sigma_delta_MPa']:.2f} MPa > "
                           f"显式限值 {lim:g} MPa"),
            }]
            if is_psc:
                out["note"] = (
                    f"按 JTG D60-2015 §4.3.7 模型 {m} 真跑疲劳荷载效应；"
                    "应力幅 Δσ=ΔM/[(Ap+As) z]（z 取成桥恒载+同向 Mp2 状态内力臂，"
                    f"≤0.87h0），与用户显式限值 {lim:g} MPa 对照"
                    "（该限值非 JTG 3362-2018 条文规定，来源须由使用方说明）。"
                    + skipped_txt)
            else:
                out["note"] = (
                    f"按 JTG D60-2015 §4.3.7 模型 {m} 真跑疲劳荷载效应；"
                    f"应力幅 Δσs=ΔM/(0.87 As h0)，与用户显式限值 {lim:g} MPa 对照"
                    "（该限值非 JTG 3362-2018 条文规定，来源须由使用方说明）。")
        if is_psc:
            psc_table = {
                "title": (f"JTG D60-2015 §4.3.7 疲劳荷载模型 {m} 应力幅"
                          "（B 类 PSC 受拉预应力筋+普通钢筋）"),
                "headers": ["单元", "端", "模型", "ΔN (kN)", "ΔMy (kN·m)",
                            "ΔVz (kN)", "M0 (kN·m)", "Mp2 (kN·m)", "z (mm)",
                            "Ap+As (mm²)", "Δσ (MPa)", "限值 (MPa)", "结论"],
                "rows": [[r["elem"], r["end"], r["model"],
                          _fmt(r["dN_kN"], 1), _fmt(r["dMy_kNm"], 2),
                          _fmt(r["dVz_kN"], 1),
                          _fmt(r["psc"]["M0_kNm"], 1), _fmt(r["psc"]["Mp2_kNm"], 1),
                          _fmt(r["psc"]["z_mm"], 1),
                          f"{r['psc']['Ap_mm2'] + r['psc']['As_mm2']:.0f}",
                          _fmt(r["sigma_delta_MPa"], 2),
                          _fmt(r["allowable_MPa"], 1),
                          ("—" if r["ok"] is None else ("满足" if r["ok"] else "不满足"))]
                         for r in rows],
                "note": (out["note"]
                         + " 仅受弯 B 类 PSC 构件（受拉预应力筋+普通钢筋）；"
                         "z 取成桥恒载+同向 Mp2 状态内力臂（≤0.87h0）；"
                         "不含钢筋连接细节与 S-N 累积损伤（A 类/全预应力正截面抗裂见 crack_resistance_3362 §6.3）。"),
            }
        else:
            psc_table = {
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
            }
        out["tables"] = {"fatigue_stress_range_table": psc_table}
    # 车队混合谱（opt-in）：多车型各自真跑逐车头位置时程 → 雨流谱 → 占比叠加。
    # 未请求时不出现 fleet 键与表（零污染）。
    if fleet_types is not None:
        fst = _fleet_spectrum(
            res, rows, fleet_types, model=m, lanes=lane_set, step_m=step_m,
            direction=direction, type_by_id=type_by_id, elem_by_id=elem_by_id,
            rb_map=rb_map)
        out["fleet"] = fst
        if fst["status"] == "ok":
            out["tables"]["fatigue_fleet_spectrum_table"] = {
                "title": ("车队混合谱单次通过变幅应力谱（逐车型雨流计数，"
                          "按占比叠加）"),
                "headers": ["车型", "占比", "单元", "端", "Δσ (MPa)",
                            "均值 (MPa)", "n（单次通过）"],
                "rows": [[t["name"], f"{float(t['share']):g}", r["elem"],
                          r["end"],
                          _fmt(float(b["delta_sigma_MPa"]), 2),
                          _fmt(float(b["mean_MPa"]), 2),
                          f"{float(b['n']):g}"]
                         for t in fst["types"] for r in t["rows"]
                         for b in r["bins"]],
                "note": fst["note"],
            }
        else:
            out["note"] = (str(out.get("note") or "")
                           + " 车队混合谱未产出：" + str(fst["note"]))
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
                try:
                    stress = _stress_history(r, info["my"], type_by_id,
                                             elem_by_id, rb_map)
                except ValueError as exc:
                    problems.append(str(exc))
                    continue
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
            out, sn_curve=sn_curve, traffic=traffic, damage_limit=damage_limit,
            goodman=goodman)
        miner = out.get("miner") or {}
        if miner.get("status") in ("ok", "fail"):
            if is_psc:
                out["note"] = (
                    f"按 JTG D60-2015 §4.3.7 模型 {m} 真跑疲劳荷载效应；"
                    "应力幅 Δσ=ΔM/[(Ap+As) z]；" + str(miner.get("note") or ""))
            else:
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
            if mn.get("method") == "fleet_spectrum":
                head += (f"；Miner 累积损伤 D={mn['damage']:.4g}"
                         f"（限值 {mn['damage_limit']:g}，车队混合谱）")
            elif mn.get("method") == "rainflow_spectrum":
                head += (f"；Miner 累积损伤 D={mn['damage']:.4g}"
                         f"（限值 {mn['damage_limit']:g}，变幅雨流谱）")
            else:
                head += (f"；Miner 累积损伤 D={mn['damage']:.4g}"
                         f"（限值 {mn['damage_limit']:g}）")
            if mn.get("goodman"):
                head += "，Goodman 平均应力修正"
        return head
    if st == "stress_range_only":
        rows = state.get("rows") or []
        worst = max(rows, key=lambda r: r["sigma_delta_MPa"]) if rows else None
        psc_rows = [r for r in rows if r.get("section_type") == "PSC"]
        if psc_rows:
            classes = {str(r.get("psc_class") or "b") for r in psc_rows}
            if classes <= {"full", "a"}:
                labels = [UNC_CLASS_LABEL[c] for c in ("full", "a")
                          if c in classes]
                psc_txt = "/".join(labels) + " PSC 未裂截面 "
                sym = "Δσp"
            elif classes == {"b"}:
                psc_txt = "B 类 PSC "
                sym = "Δσ"
            else:
                psc_txt = "PSC "
                sym = "Δσ"
        else:
            psc_txt = ""
            sym = "Δσs"
        txt = (f"JTG D60 §4.3.7 疲劳模型 {model} " + psc_txt
               + "应力幅（不作合格判定）："
               + (f"最不利 E{worst['elem']}.{worst['end']} "
                  f"{sym}={worst['sigma_delta_MPa']:.2f} MPa"
                  if worst else "无有效梁端"))
        sp = state.get("spectrum") or {}
        if sp.get("status") == "ok":
            n_bins = sum(len(r.get("bins") or []) for r in sp.get("rows") or [])
            txt += f"；单次通过变幅雨流谱 {n_bins} 档"
        fl = state.get("fleet") or {}
        if fl.get("status") == "ok":
            txt += f"；车队混合谱 {len(fl.get('types') or [])} 车型"
        return txt
    if st == "refused":
        return "JTG D60 §4.3.7 疲劳通道整章拒绝：" + str(state.get("note") or "")
    return "JTG D60 §4.3.7 疲劳通道：" + str(state.get("note") or "未请求")
