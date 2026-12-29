"""seismic_combination.py —— 3D 地震等效静力物理通道与 JTG 抗震组合（opt-in）。

为什么需要这一层
----------------
``dynamic_3d.py`` 已给出反应谱 / 线性时程的峰值位移与基底剪力，但那是**后处理
统计量**，既没有节点级等效惯性力，也没有进入设计组合。本模块把模态结果变成
可进入 3D 完整状态组合链的等效静力地震作用，按 JTG/T 2231-01—2020 组合：

1. 内核在 ``*SEISMIC_EQUIV`` opt-in 下于模态段追加 ``Q`` 行输出每阶每节点 6
   自由度的 ``Mφ``。对质量归一振型有 Kφ = ω²Mφ，故等效静力恢复力
   ``p = ω²·q·Mφ`` 解 ``K u = p`` 复现 ``u = q·φ``，与内核 K/M 完全同源。
   - 反应谱：``q_i = Γ_i·Sa_i/ω_i²`` ⇒ ``p_i = Γ_i·Sa_i·Mφ_i``，各阶按
     SRSS/CQC 逐 (node, dof) 组合幅值；
   - 线性时程：``q_i(t) = Γ_i·q̄_i(t)``（``q̄`` 为 ``dynamic_3d._newmark_mode``
     的 Γ=1 响应）⇒ ``p(t) = Σ_i ω_i²·q_i(t)·Mφ_i``，逐分量取全时程 ``max|p|``。
2. 每个动力工况的等效静力荷载作为 ``LoadDeltaAction3D(key="E", category="seismic")``
   送入 ``action_combinations_3d.solve_action_combinations_3d``，在真实 3D 模型
   上逐梁端求六分量完整状态（N/Vy/Vz/T/My/Mz），与永久 G 同位置同时积分。
3. 按 JTG/T 2231-01—2020 §5.1.3 对 X/Y/Z 三向效应逐分量平方和开方
   ``E = sqrt(E_X² + E_Y² + E_Z²)``；按 §3.6.1/3.6.2 与永久作用标准值组合
   （组合系数 1.0，不考虑汽车活载；支座等墩梁连接构件验算可另计 50% 均匀
   温度效应）。JTG D60-2015 §4.1.5-3 规定地震组合按 JTG B02 执行。
4. 结果中 ``combination_result`` 是唯一的最终组合结果（三向 SRSS 后的
   G±(E_srss+T_50) 包络，兼容 ``action_combination_3d`` 的 sections/规则结构）；
   逐方向线性组合中间结果只保留在 ``directional_audit`` 中供审计，不再作为
   第二套最终结果输出。

诚实边界
--------
- 只有显式 ``seismic_equiv=True`` 且模态段含 Q 行时才生成地震组合；否则显式
  拒绝，不退化成集中质量近似或"应力比替代"。
- 内核有效参与质量为非负，Γ 取正幅值；CQC 交叉项不抵消负相关振型，结果偏保守。
- 反应谱逐阶荷载幅值按 SRSS/CQC 组合、时程取逐分量全时程峰值，均不保留
  同一时刻的荷载正负相关；三向 E 按 §5.1.3 的 SRSS 组合。
- 设计谱 Sa 由用户提供，本模块不查 JTG 设计反应谱表、不做 E1/E2 重要性系数
  与承载力抗震调整系数 γ_RE、不做支座/墩柱延性与能力保护验算，不能替代
  完整抗震设计或 Midas 抗震计算书。
- 无多点激励、行波、土-结构相互作用、动水压力、P-Δ 与塑性铰。
"""
from __future__ import annotations

import copy
import math
from pathlib import Path
from typing import Any, Mapping, Sequence

from load_combination import CombinedEnvelope, CombinationRule

SOURCE = "bridgestudio.seismic_combination"
SEISMIC_RESULT_SCHEMA = "bridgestudio.seismic_combination"
SEISMIC_RESULT_VERSION = 2
SEISMIC_BASIS = (
    "JTG/T 2231-01—2020 §3.6.1/3.6.2（永久+地震，支座等连接构件可计 50% "
    "均匀温度，组合系数 1.0，不计汽车活载）、§5.1.3（三向效应 SRSS）；"
    "JTG D60-2015 §4.1.5-3、§4.5.1（地震组合按 JTG B02 执行）"
)
COMPONENTS_3D = ("N", "Vy", "Vz", "T", "My", "Mz")
COMPONENT_CN = {
    "N": "轴力 N", "Vy": "剪力 Vy", "Vz": "剪力 Vz",
    "T": "扭矩 T", "My": "弯矩 My", "Mz": "弯矩 Mz",
}
DIRECTION_DOF = {"X": 1, "Y": 2, "Z": 3}


class SeismicCombinationError(ValueError):
    """地震物理通道输入缺项或口径不自洽；不静默补零、不虚构地震作用。"""


def seismic_combination_rules(
    *,
    seismic_key: str = "E",
    temperature_key: str | None = None,
    temperature_factor: float = 0.5,
    permanent_unfavorable: float = 1.0,
    permanent_favorable: float = 1.0,
) -> tuple[CombinationRule, ...]:
    """按 JTG/T 2231-01—2020 §3.6.1/3.6.2 构造地震设计状况组合规则。

    默认永久作用与地震作用均取标准值（组合系数 1.0），**不含汽车活载**；
    仅当 ``temperature_key`` 明确给出（支座等墩梁连接构件验算）时计入 50%
    均匀温度效应。规则保持 ``CombinationRule`` 契约，可直接送入
    ``action_combinations_3d.solve_action_combinations_3d``。
    """
    for label, val in (("permanent_unfavorable", permanent_unfavorable),
                       ("permanent_favorable", permanent_favorable),
                       ("temperature_factor", temperature_factor)):
        x = float(val)
        if not math.isfinite(x) or x < 0.0:
            raise SeismicCombinationError(f"{label} 必须为有限非负数")
    coeffs = {seismic_key: 1.0}
    note = ("组合系数 1.0，永久作用取标准值；不考虑汽车活载"
            "（JTG/T 2231-01—2020 §3.6.1 条文说明）")
    if temperature_key:
        coeffs[str(temperature_key)] = float(temperature_factor)
        note += (f"；支座等墩梁连接构件验算计入 {float(temperature_factor):g}×"
                 f"均匀温度 {temperature_key}")
    return (CombinationRule(
        key="JTG_2231_2020_SEISMIC",
        name="JTG/T 2231-01—2020 地震组合",
        permanent_unfavorable=float(permanent_unfavorable),
        permanent_favorable=float(permanent_favorable),
        variable_coefficients=coeffs,
        basis=SEISMIC_BASIS + "；" + note,
        use="地震设计状况承载能力验算（需另行按抗震规范做构件层面的强度/位移验算）",
    ),)


def _usable_modes(modal: Mapping[str, Any], direction: str) -> list[dict[str, Any]]:
    key = "m" + direction.lower()
    return [
        m for m in (modal.get("modes") or [])
        if float(m.get("f") or 0.0) > 0.0
        and float(m.get(key) or 0.0) > 1e-12
        and float(m.get("mnorm") or 0.0) > 0.0
        and (m.get("mphi") or {})
    ]


def _combine(values: Sequence[float], freqs: Sequence[float],
             damping: float, method: str) -> float:
    from dynamic_3d import _combine as dyn_combine

    return dyn_combine(values, freqs, damping, method)


def _gamma(mode: Mapping[str, Any], direction: str) -> float:
    from dynamic_3d import _gamma as dyn_gamma

    return dyn_gamma(mode, direction)


def _mphi_components(mode: Mapping[str, Any], node: int) -> tuple[float, ...]:
    return tuple(float(x) for x in (mode.get("mphi") or {}).get(node, (0.0,) * 6))


def spectrum_equivalent_load(modal: Mapping[str, Any], case: Any) -> dict[tuple[int, int], float]:
    """反应谱等效静力恢复力：逐阶 ``p_i = Γ_i·Sa_i·Mφ_i`` 后按 SRSS/CQC 组合。"""
    modes = _usable_modes(modal, case.direction)
    if not modes:
        raise SeismicCombinationError(
            f"反应谱 {case.name}：{case.direction} 方向没有带 Mφ 的可用模态；"
            "请设置 seismic_equiv=True 重跑内核")
    idx = DIRECTION_DOF[case.direction]
    keys = sorted({(int(n), d) for m in modes for n in (m.get("mphi") or {})
                   for d in range(1, 7)})
    per_mode: list[dict[tuple[int, int], float]] = []
    freqs: list[float] = []
    for m in modes:
        w = 2.0 * math.pi * float(m["f"])
        sa = case.sa_at(float(m["T"]))
        gamma = _gamma(m, case.direction)
        # q_i = Γ_i·Sa_i/ω_i² ⇒ p_i = ω_i²·q_i·Mφ_i = Γ_i·Sa_i·Mφ_i
        coef = gamma * sa
        per_mode.append({
            (n, d): coef * _mphi_components(m, n)[d - 1]
            for n, d in keys
        })
        freqs.append(float(m["f"]))
    out = {
        k: _combine([pm.get(k, 0.0) for pm in per_mode],
                    freqs, case.damping, case.combination)
        for k in keys
    }
    return {k: v for k, v in out.items() if abs(v) > 1e-12}


def timehistory_equivalent_load(modal: Mapping[str, Any], case: Any) -> dict[tuple[int, int], float]:
    """线性时程等效静力恢复力：``p(t)=Σ ω_i²·Γ_i·q̄_i(t)·Mφ_i`` 逐分量取 ``max|p|``。"""
    from dynamic_3d import _newmark_mode

    modes = _usable_modes(modal, case.direction)
    if not modes:
        raise SeismicCombinationError(
            f"时程 {case.name}：{case.direction} 方向没有带 Mφ 的可用模态；"
            "请设置 seismic_equiv=True 重跑内核")
    ag = [case.scale * float(x) for x in case.accelerations]
    keys = sorted({(int(n), d) for m in modes for n in (m.get("mphi") or {})
                   for d in range(1, 7)})
    series: list[dict[tuple[int, int], list[float]]] = []
    for m in modes:
        w = 2.0 * math.pi * float(m["f"])
        q_bar, _, _ = _newmark_mode(float(m["f"]), case.damping, ag, case.dt)
        coef = w * w * _gamma(m, case.direction)
        series.append({
            k: [coef * q * _mphi_components(m, k[0])[k[1] - 1] for q in q_bar]
            for k in keys
        })
    out: dict[tuple[int, int], float] = {}
    for k in keys:
        peak = max(abs(s.get(k, [0.0])[i]) for s in series for i in range(len(ag)))
        if peak > 1e-12:
            out[k] = peak
    return out


def equivalent_static_loads(
    modal: Mapping[str, Any],
    dynamic: Mapping[str, Any],
    spectrum_cases: Sequence[Any] = (),
    time_history_cases: Sequence[Any] = (),
) -> list[dict[str, Any]]:
    """把 ``res.dynamic`` 各工况转成等效静力荷载工况描述。

    原始设计谱点与加速度时程只存在于 ``ModelSpec3D`` 的工况对象中，
    ``res.dynamic`` 只保存统计结果；因此必须传入原始工况并按 name 逐一对齐，
    不从汇总统计量反推谱/时程，避免口径漂移。
    """
    if str(dynamic.get("status") or "") != "ok":
        raise SeismicCombinationError(
            "动力结果状态不是 ok，无法构造地震等效静力荷载；"
            + str(dynamic.get("detail") or dynamic.get("reason") or ""))
    cases = dynamic.get("cases") or []
    if not cases:
        raise SeismicCombinationError("动力结果无工况，不能构造地震等效静力荷载")
    sc_map = {str(c.name): c for c in spectrum_cases}
    tc_map = {str(c.name): c for c in time_history_cases}
    out: list[dict[str, Any]] = []
    for c in cases:
        kind = c.get("kind")
        direction = str(c.get("direction") or "").upper()
        name = str(c.get("name") or f"{kind}_{len(out) + 1}")
        if direction not in DIRECTION_DOF:
            raise SeismicCombinationError(f"地震工况 {name} 方向非法：{direction!r}")
        if kind == "spectrum":
            sc = sc_map.get(name)
            if sc is None or str(sc.direction).upper() != direction:
                raise SeismicCombinationError(
                    f"模型未声明与动力结果同源的反应谱工况 {name}/{direction}")
            if abs(float(sc.scale) - float(c.get("scale", 1.0))) > 1e-12:
                raise SeismicCombinationError(f"反应谱工况 {name} 的 scale 与动力结果不一致")
            loads = spectrum_equivalent_load(modal, sc)
            method = sc.combination
        elif kind == "timehistory":
            tc = tc_map.get(name)
            if tc is None or str(tc.direction).upper() != direction:
                raise SeismicCombinationError(
                    f"模型未声明与动力结果同源的时程工况 {name}/{direction}")
            if abs(float(tc.scale) - float(c.get("scale", 1.0))) > 1e-12:
                raise SeismicCombinationError(f"时程工况 {name} 的 scale 与动力结果不一致")
            loads = timehistory_equivalent_load(modal, tc)
            method = tc.combination
        else:
            raise SeismicCombinationError(f"未知动力工况类型：{kind!r}")
        if not loads:
            raise SeismicCombinationError(
                f"地震工况 {name} 的等效静力荷载全为零，拒绝生成空地震作用")
        out.append({
            "name": name, "kind": kind, "direction": direction,
            "combination": method, "loads": loads,
            "peak_base_shear_N": float(c.get("peak_base_shear_N") or 0.0),
            "participation_ratio": float(c.get("participation_ratio") or 0.0),
            "note": str(c.get("note") or ""),
        })
    return out


def seismic_summary_table(result: Mapping[str, Any]) -> dict[str, Any]:
    """地震等效静力工况汇总表。"""
    rows = []
    for c in result.get("cases") or []:
        loads = c["loads"]
        fx = sum(v for (n, d), v in loads.items() if d == 1)
        fy = sum(v for (n, d), v in loads.items() if d == 2)
        fz = sum(v for (n, d), v in loads.items() if d == 3)
        rows.append([
            c["name"], "反应谱" if c["kind"] == "spectrum" else "线性时程",
            c["direction"], c["combination"], len(loads),
            f"{fx / 1e3:,.1f}", f"{fy / 1e3:,.1f}", f"{fz / 1e3:,.1f}",
            f"{c['peak_base_shear_N'] / 1e3:,.1f}",
            c["note"] or "—",
        ])
    return {
        "title": "地震等效静力工况汇总（与内核 K/M 同源的 Mφ 恢复力）",
        "headers": ["工况", "类型", "方向", "组合", "荷载项数",
                    "ΣFx (kN)", "ΣFy (kN)", "ΣFz (kN)",
                    "基底剪力峰值 (kN)", "说明"],
        "rows": rows,
        "note": ("JTG/T 2231-01—2020 §3.6/§5.1.3；反应谱逐阶 SRSS/CQC，"
                 "时程逐分量峰值；三向效应按平方和开方组合，不计汽车活载。"),
    }


def _split_section_key(sec: Any) -> tuple[str, str]:
    """解析 ``E<单元>_<端>`` 或旧版 ``<单元>:<端>`` 截面键。"""
    s = str(sec)
    if s.startswith("E") and "_" in s:
        return s[1:].rsplit("_", 1)
    if ":" in s:
        return s.split(":", 1)
    return s, ""


def _final_sections(result: Mapping[str, Any]) -> tuple[Mapping[str, Any], Mapping[str, Any] | None]:
    """只从最终组合结果取截面；旧版顶层 sections 仅作只读兼容回退。"""
    final = result.get("combination_result")
    if isinstance(final, Mapping) and isinstance(final.get("sections"), Mapping):
        return final["sections"], final
    legacy = result.get("sections")
    return (legacy if isinstance(legacy, Mapping) else {}), None


def _section_rows(sec: str, data: Mapping[str, Any],
                  final: Mapping[str, Any] | None) -> list[list[str]]:
    eid, end = _split_section_key(sec)
    rows: list[list[str]] = []
    if final is not None and "G" not in data and "E_srss" not in data:
        # 新版 action_combination_3d 兼容结构：{规则键: CombinedEnvelope.to_dict()}
        rule_keys = list(final.get("rules") or [])
        env = data.get(rule_keys[0]) if rule_keys and rule_keys[0] in data else None
        if env is None:
            env = next((v for v in data.values() if isinstance(v, Mapping)), None)
        if not isinstance(env, Mapping):
            return rows
        seis = env.get("seismic") if isinstance(env.get("seismic"), Mapping) else {}
        mins = env.get("min_values") if isinstance(env.get("min_values"), Mapping) else {}
        maxs = env.get("max_values") if isinstance(env.get("max_values"), Mapping) else {}
        g_map = seis.get("G") if isinstance(seis.get("G"), Mapping) else {}
        e_map = seis.get("E_srss") if isinstance(seis.get("E_srss"), Mapping) else {}
        dominant = str(seis.get("controlling_direction") or "—")
        for comp in COMPONENTS_3D:
            if comp not in mins or comp not in maxs:
                continue
            lo, hi = float(mins[comp]), float(maxs[comp])
            g = float(g_map[comp]) if comp in g_map else 0.5 * (lo + hi)
            e = float(e_map[comp]) if comp in e_map else abs(hi - lo) * 0.5
            rows.append([eid, end, COMPONENT_CN[comp],
                         f"{g:,.3f}", f"{e:,.3f}",
                         f"{lo:,.3f}", f"{hi:,.3f}", dominant])
        return rows
    # 旧版 / 测试锚点结构：G、E_srss、combined、controlling_direction 直接给出
    for comp in COMPONENTS_3D:
        e = data["E_srss"][comp]
        g = data["G"][comp]
        lo, hi = data["combined"][comp]
        rows.append([eid, end, COMPONENT_CN[comp],
                     f"{g:,.3f}", f"{e:,.3f}",
                     f"{lo:,.3f}", f"{hi:,.3f}",
                     data["controlling_direction"]])
    return rows


def seismic_section_table(result: Mapping[str, Any]) -> dict[str, Any]:
    """逐梁端地震组合与三向 SRSS 效应表（读取唯一最终组合结果）。"""
    rows: list[list[str]] = []
    sections, final = _final_sections(result)
    for sec, data in sorted(sections.items()):
        if isinstance(data, Mapping):
            rows.extend(_section_rows(sec, data, final))
    return {
        "title": "逐梁端地震组合六分量效应（JTG/T 2231-01—2020）",
        "headers": ["单元", "端", "分量", "永久 G 标准值", "地震 E 三向 SRSS",
                    "组合最小值", "组合最大值", "控制方向"],
        "rows": rows,
        "note": ("单位：力 N / 力矩 N·m；地震组合按系数 1.0 取 G±E，"
                 "逐梁端同位置同时积分的六分量完整状态，不拼不同状态角点；"
                 "表格只消费 combination_result 最终包络。"),
    }


def solve_seismic_combination_3d(
    model: Any,
    solve_result: Any,
    out_dir: str | Path,
    *,
    include_temperature_50: bool = False,
    temperature_key: str = "T",
    seismic_key: str = "E",
    min_participation: float = 0.90,
    timeout: float = 120.0,
) -> dict[str, Any]:
    """真实 3D 地震等效静力组合：解内核 + 三向 SRSS + JTG 2231 组合。

    ``solve_result`` 须为 ``solver_3d.solve`` 的结果（含 ``modal`` 与 ``dynamic``），
    且模型 ``seismic_equiv=True``。不满足时显式 raises，不静默降级。

    返回结构中 ``combination_result`` 是唯一最终地震组合结果（三向 SRSS 后的
    G±(E_srss+T_50) 包络，兼容 ``action_combination_3d`` 的 sections/规则结构）；
    逐方向线性组合中间结果只保存在 ``directional_audit``，不得作为最终包络消费。
    """
    from action_combinations_3d import (
        ACTION_COMBINATION_SCHEMA, ACTION_COMBINATION_VERSION,
        LoadDeltaAction3D, NodalLoadCase3D, solve_action_combinations_3d)
    from model_spec_3d import NodalLoad3D

    modal = solve_result.modal or {}
    dynamic = solve_result.dynamic or {}
    if not (modal.get("modes") or []):
        raise SeismicCombinationError("模态结果不可用，无法建立地震等效静力荷载")
    if not any((m.get("mphi") or {}) for m in modal["modes"]):
        raise SeismicCombinationError(
            "模态段缺少 Mφ 惯性力向量（Q 行）：请设 ModelSpec3D.seismic_equiv=True "
            "重跑内核；不得以集中质量近似或应力比替代地震作用")
    cases = equivalent_static_loads(
        modal, dynamic,
        spectrum_cases=getattr(model, "spectrum_cases", ()) or (),
        time_history_cases=getattr(model, "time_history_cases", ()) or ())

    rules = seismic_combination_rules(
        seismic_key=seismic_key,
        temperature_key=(temperature_key if include_temperature_50 else None))
    actions: list[Any] = [
        LoadDeltaAction3D(
            key=seismic_key,
            cases=tuple(
                NodalLoadCase3D(
                    state_id=f"{seismic_key}:{c['direction']}:{c['name']}",
                    nodal_loads=tuple(
                        NodalLoad3D(node=int(n), dof=int(d), value=float(v))
                        for (n, d), v in sorted(c["loads"].items())),
                )
                for c in cases
            ),
            description="反应谱/时程等效静力恢复力 p=ω²q·Mφ（内核 K/M 同源）",
            category="seismic",
        )
    ]
    if include_temperature_50:
        from action_combinations_3d import (
            TemperatureAction3D, TemperatureProfileCase3D)

        ut = float(getattr(model, "uniform_temperature", 0.0) or 0.0)
        if abs(ut) <= 1e-12:
            raise SeismicCombinationError(
                "include_temperature_50=True 要求模型定义非零 uniform_temperature")
        actions.append(TemperatureAction3D(
            key=temperature_key,
            cases=(TemperatureProfileCase3D(
                state_id=f"{temperature_key}:uniform",
                values={"T1": ut, "T2": ut, "A": 0.0, "B": 0.0, "H": 0.0}),),
            description="支座等墩梁连接构件验算的 50% 均匀温度效应",
            category="temperature",
        ))

    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    combo = solve_action_combinations_3d(
        model, actions, rules, out / "seismic_action_combo", timeout=timeout)

    # 按方向取该方向各工况的逐分量最大幅值作为代表，再按 §5.1.3 三向 SRSS。
    by_dir: dict[str, dict[tuple[tuple[int, str], str], float]] = {}
    data = combo.data
    action_states = combo.action_states.get(seismic_key) or {}
    for c in cases:
        d = c["direction"]
        rep = by_dir.setdefault(d, {})
        prefix = f"{seismic_key}:{d}:{c['name']}"
        for sec, states in action_states.items():
            st = next((s for s in states if s.state_id == prefix), None)
            if st is None:
                continue
            for comp, val in st.components.items():
                key = (sec, comp)
                if abs(val) > abs(rep.get(key, 0.0)):
                    rep[key] = val

    dirs = sorted(by_dir)
    t_coef = (float(rules[0].variable_coefficients.get(temperature_key, 0.5))
              if include_temperature_50 else 0.0)
    final_sections: dict[str, dict[str, Any]] = {}
    direction_components: dict[str, dict[str, Any]] = {}
    for sec, g_states in combo.permanent_states.items():
        g_state = g_states[0]
        g = dict(g_state.components)
        e_srss = {}
        for comp in COMPONENTS_3D:
            e_srss[comp] = math.sqrt(sum(
                by_dir[d].get((sec, comp), 0.0) ** 2 for d in dirs))
        t_srss: dict[str, float] = {}
        t_state_id: str | None = None
        if include_temperature_50:
            t_states = (combo.action_states.get(temperature_key) or {}).get(sec) or []
            if t_states:
                t_state_id = t_states[0].state_id
            for comp in COMPONENTS_3D:
                t_srss[comp] = t_coef * max(
                    (abs(s.components.get(comp, 0.0)) for s in t_states), default=0.0)
        combined = {}
        for comp in COMPONENTS_3D:
            amp = e_srss[comp] + t_srss.get(comp, 0.0)
            combined[comp] = [g[comp] - amp, g[comp] + amp]
        energy = {
            d: sum(by_dir[d].get((sec, comp), 0.0) ** 2 for comp in COMPONENTS_3D)
            for d in dirs
        }
        dominant = (max(dirs, key=lambda d: energy[d])
                    if energy and max(energy.values()) > 0.0 else "—")
        comp_dirs: dict[str, str] = {}
        for comp in COMPONENTS_3D:
            best_d, best_v = "—", 0.0
            for d in dirs:
                v = abs(by_dir[d].get((sec, comp), 0.0))
                if v > best_v:
                    best_v, best_d = v, d
            comp_dirs[comp] = best_d

        def _state_ids(side: str, comp_name_: str) -> dict[str, str]:
            ids = {"G": g_state.state_id,
                   "E": f"E_SRSS:{comp_dirs[comp_name_]}:{side}"}
            if t_state_id is not None:
                ids["T"] = t_state_id
            return ids

        env = CombinedEnvelope(
            rule=rules[0],
            components=tuple(COMPONENTS_3D),
            min_values={comp: combined[comp][0] for comp in COMPONENTS_3D},
            max_values={comp: combined[comp][1] for comp in COMPONENTS_3D},
            min_states={comp: _state_ids("minus", comp) for comp in COMPONENTS_3D},
            max_states={comp: _state_ids("plus", comp) for comp in COMPONENTS_3D},
            permanent_factor_min={comp: 1.0 for comp in COMPONENTS_3D},
            permanent_factor_max={comp: 1.0 for comp in COMPONENTS_3D},
            evaluated_states=2,
            permanent_mode_min={comp: "standard" for comp in COMPONENTS_3D},
            permanent_mode_max={comp: "standard" for comp in COMPONENTS_3D},
            permanent_action_factors_min={
                comp: {"G": 1.0} for comp in COMPONENTS_3D},
            permanent_action_factors_max={
                comp: {"G": 1.0} for comp in COMPONENTS_3D},
        )
        env_dict = env.to_dict()
        env_dict["seismic"] = {
            "G": {comp: float(g[comp]) for comp in COMPONENTS_3D},
            "E_srss": e_srss,
            "T_50": t_srss,
            "combined": combined,
            "controlling_direction": dominant,
            "component_controlling_direction": comp_dirs,
        }
        key = f"E{sec[0]}_{sec[1]}"
        final_sections[key] = {rules[0].key: env_dict}
        direction_components[key] = {
            "by_direction": {
                d: {comp: float(by_dir[d].get((sec, comp), 0.0))
                    for comp in COMPONENTS_3D}
                for d in dirs
            },
            "E_srss": dict(e_srss),
            "T_50": dict(t_srss),
            "controlling_direction": dominant,
            "component_controlling_direction": comp_dirs,
        }

    final_combination = copy.deepcopy(data)
    final_combination["schema"] = ACTION_COMBINATION_SCHEMA
    final_combination["schema_version"] = ACTION_COMBINATION_VERSION
    final_combination["sections"] = final_sections
    final_combination["combination_method"] = (
        "JTG/T 2231-01—2020 §5.1.3 三向效应 SRSS")
    final_combination["synthesis"] = {
        "method": "three_direction_srss",
        "formula": "combined = G ± (E_srss + T_50)",
        "directions": list(dirs),
        "include_temperature_50": bool(include_temperature_50),
        "temperature_factor": t_coef,
        "note": ("combination_result.sections 是唯一最终地震组合包络；"
                 "逐方向原始线性组合仅保存在 directional_audit，"
                 "不得作为最终设计结果消费。"),
        "state_id_traceability": {
            "synthetic_prefix": "E_SRSS:",
            "real_seismic_state_ids": [
                f"{seismic_key}:{c['direction']}:{c['name']}" for c in cases
            ],
            "note": (
                "min_states/max_states 中的 E=E_SRSS:<分量控制方向>:<minus|plus> "
                "是三向 SRSS 合成追溯标签，不对应 actions 中任何单个地震状态 ID，"
                "也不在 directional_audit.linear_combination.sections 的控制状态"
                "集合中；minus/plus 仅表示 G∓(E_srss+T_50) / G±(E_srss+T_50) 的"
                "包络侧，不表示单一方向惯性力正负。真实逐方向地震状态 ID 见 "
                "real_seismic_state_ids 与 cases；三向分量来源见 "
                "directional_audit.direction_components。当某分量三向地震幅值"
                "均为 0 时控制方向记为「—」，同样不对应任何方向工况。禁止把"
                "该合成标签直接送入通用状态响应重算（recompute_state_response）。"),
        },
    }
    boundaries = list(final_combination.get("boundaries") or [])
    boundaries.append(
        "combination_result.sections 是唯一最终地震组合结果；"
        "directional_audit 仅保留逐方向线性组合审计，不得作为最终设计包络。")
    boundaries.append(
        "min_states/max_states 中的 E=E_SRSS:<控制方向>:<minus|plus> 为三向 "
        "SRSS 合成追溯标签，不是单个原始地震状态 ID；逐方向真实状态 ID 见 "
        "cases 与 directional_audit，禁止把它直接送入通用状态响应重算"
        "（recompute_state_response）。")
    final_combination["boundaries"] = boundaries

    directional_audit = {
        "role": "audit_only",
        "note": ("逐方向地震工况的线性组合中间结果（原 combination_result 内容）"
                 "与方向分量，仅用于审计/追溯；最终结果以 combination_result 为准。"),
        "linear_combination": copy.deepcopy(data),
        "direction_components": direction_components,
    }

    low_ratio = [c for c in cases if min_participation > 0
                 and c["participation_ratio"] and c["participation_ratio"] < min_participation]
    return {
        "status": "ok",
        "schema": SEISMIC_RESULT_SCHEMA,
        "schema_version": SEISMIC_RESULT_VERSION,
        "source": SOURCE,
        "basis": SEISMIC_BASIS,
        "rules": [r.key for r in rules],
        "directions": dirs,
        "cases": cases,
        "combination_result": final_combination,
        "directional_audit": directional_audit,
        "participation_warning": (
            "有动力工况累计参与质量低于 " f"{min_participation * 100:.0f}%，"
            "不宜据此做抗震设计" if low_ratio else ""),
        "note": (
            "等效静力恢复力 p=ω²q·Mφ 来自内核 K/M；三向效应按 §5.1.3 SRSS；"
            "组合系数 1.0、不计汽车活载；不含 γ_RE、E1/E2 重要性系数、"
            "支座/墩柱延性与能力保护验算。最终包络位于 combination_result，"
            "逐方向审计位于 directional_audit。"),
    }


def seismic_tables(result: Mapping[str, Any]) -> dict[str, dict[str, Any]]:
    if not result or result.get("status") != "ok":
        return {}
    return {
        "seismic_summary_table": seismic_summary_table(result),
        "seismic_section_table": seismic_section_table(result),
    }
