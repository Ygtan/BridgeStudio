"""dynamic_3d.py —— 桥梁主链 opt-in 动力后处理（反应谱 / 模态叠加线性时程）。

定位
----
**这里不求解特征值，也不做逐自由度直接积分。** Kφ=λMφ 由 FEM-Eigen 内核
完成，本模块只消费 ``modal_3d.parse_modal_section`` 解析出来的模态结果：

- 反应谱：用户给 T–Sa 设计谱（Sa 单位 m/s²），逐阶取谱加速度 → 伪静力位移
  Sa/ω²，再按 SRSS / CQC 组合；
- 线性时程：用户给地面加速度时程，逐阶在模态坐标上做平均加速度 Newmark
  （β=1/4、γ=1/2）积分，再叠加回节点位移。

为什么不改内核
--------------
零污染是本项目的硬约束。既有算例的 .dat、位移/内力、报告章节与黄金哈希
都不能因为加入动力工况而变化。因此动力工况只作为 ``ModelSpec3D`` 上的
opt-in 数据位存在，**不写进 .dat**；求解后由 :func:`apply_dynamic_cases`
单独挂在 ``SolveResult.dynamic`` 上。没有动力工况时全链路行为逐位不变。

诚实边界
--------
1. 内核只给出**非负**有效参与质量 m_d = Γ_d²/(φᵀMφ)，没有 Γ 的符号。
   本模块取 Γ=+√(m_d·mnorm)，即振型参与系数取正幅值；因此 CQC 的负相关
   交叉项不会被正确抵消，结果是**偏保守**的，不是严格的符号相关组合。
2. 反应谱的 Sa 由用户提供，本模块不查 JTG 规范表、不替代抗震设计。
3. 模态叠加是线性、经典阻尼假定；不含多点激励、行波效应、直接积分、
   任一白噪声/风振、几何或材料非线性。
4. Midas 动力端点当前未接通；动力结果不与 Midas 对拍，不能写成已验证。
"""

from __future__ import annotations

import math
from typing import Any, Iterable

from pydantic import BaseModel, Field, field_validator

from modal_3d import cumulative_ratio, validate as validate_modal

DIRECTION_INDEX = {"X": 0, "Y": 1, "Z": 2}
_BETA = 0.25
_GAMMA = 0.5

DYNAMIC_SCOPE_NOTE = (
    "动力结果为 opt-in 模态后处理：反应谱按用户给定 T–Sa 谱取各阶 Sa，"
    "Sd=Sa/ω²，按 SRSS/CQC 组合；线性时程在模态坐标上做平均加速度 "
    "Newmark（β=1/4、γ=1/2）后叠加。内核只给非负有效参与质量，Γ 取正幅值，"
    "CQC 交叉项不抵消负相关振型，结果偏保守。不含多点激励、行波、风振、"
    "直接积分与非线性；Midas 动力对拍尚未接通。"
)


# ---------------------------------------------------------------- 工况数据


class SpectrumPoint(BaseModel):
    """设计谱一点。``T`` 单位 s，``sa`` 为谱加速度 m/s²（不是 g）。"""

    T: float = Field(gt=0.0)
    sa: float = Field(ge=0.0)


class SpectrumCase(BaseModel):
    """一个方向的反应谱工况。``points`` 之间按 T 线性插值，两端平台外推。"""

    name: str
    direction: str
    damping: float = Field(default=0.05, ge=0.0, le=1.0)
    combination: str = "SRSS"
    scale: float = Field(default=1.0, ge=0.0)
    points: list[SpectrumPoint] = Field(min_length=1)

    @field_validator("direction")
    @classmethod
    def _dir(cls, v: str) -> str:
        d = str(v).strip().upper()
        if d not in DIRECTION_INDEX:
            raise ValueError(f"反应谱方向必须是 X/Y/Z，收到 {v!r}")
        return d

    @field_validator("combination")
    @classmethod
    def _comb(cls, v: str) -> str:
        c = str(v).strip().upper()
        if c not in ("SRSS", "CQC"):
            raise ValueError(f"组合方式必须是 SRSS/CQC，收到 {v!r}")
        return c

    def sa_at(self, period: float) -> float:
        pts = sorted(self.points, key=lambda p: p.T)
        if len(pts) == 1 or period <= pts[0].T:
            return self.scale * pts[0].sa
        if period >= pts[-1].T:
            return self.scale * pts[-1].sa
        for a, b in zip(pts[:-1], pts[1:]):
            if a.T <= period <= b.T:
                r = (period - a.T) / (b.T - a.T)
                return self.scale * (a.sa + r * (b.sa - a.sa))
        raise AssertionError("unreachable")  # pragma: no cover


class TimeHistoryCase(BaseModel):
    """一个方向的地面加速度时程。``accelerations`` 单位 m/s²。"""

    name: str
    direction: str
    dt: float = Field(gt=0.0)
    accelerations: list[float] = Field(min_length=2)
    damping: float = Field(default=0.05, ge=0.0, le=1.0)
    scale: float = Field(default=1.0, ge=0.0)
    combination: str = "SRSS"
    output_node: int | None = None

    @field_validator("direction")
    @classmethod
    def _dir(cls, v: str) -> str:
        d = str(v).strip().upper()
        if d not in DIRECTION_INDEX:
            raise ValueError(f"时程方向必须是 X/Y/Z，收到 {v!r}")
        return d

    @field_validator("combination")
    @classmethod
    def _comb(cls, v: str) -> str:
        c = str(v).strip().upper()
        if c not in ("SRSS", "CQC"):
            raise ValueError(f"组合方式必须是 SRSS/CQC，收到 {v!r}")
        return c

    @field_validator("accelerations")
    @classmethod
    def _finite(cls, v: list[float]) -> list[float]:
        out = [float(x) for x in v]
        if not all(math.isfinite(x) for x in out):
            raise ValueError("加速度时程含非有限值")
        return out


# ---------------------------------------------------------------- 数值内核


def _usable_modes(modal: dict[str, Any], direction: str) -> list[dict[str, Any]]:
    key = "m" + direction.lower()
    modes = [
        m for m in (modal.get("modes") or [])
        if float(m.get("f") or 0.0) > 0.0
        and float(m.get(key) or 0.0) > 1e-12
        and float(m.get("mnorm") or 0.0) > 0.0
    ]
    if not modes:
        raise ValueError(
            f"{direction} 方向没有可用模态（频率非正或有效参与质量为零）")
    return modes


def _gamma(mode: dict[str, Any], direction: str) -> float:
    """Γ 的正幅值。内核只给 m_d=Γ²/mnorm，不给符号，见模块说明。"""
    m_eff = float(mode["m" + direction.lower()])
    mnorm = float(mode.get("mnorm") or 0.0)
    return math.sqrt(max(m_eff * mnorm, 0.0))


def cqc_rho(fi: float, fj: float, zi: float, zj: float) -> float:
    """经典阻尼 CQC 相关系数。同阻尼时退化为常用 8√ζζ(1+r)r^1.5/… 式。"""
    if fi <= 0.0 or fj <= 0.0:
        return 0.0
    r = fi / fj
    if zi < 0.0 or zj < 0.0:
        raise ValueError("阻尼比不能为负")
    num = 8.0 * math.sqrt(zi * zj) * (zi + r * zj) * r ** 1.5
    den = ((1.0 - r * r) ** 2
           + 4.0 * zi * zj * r * (1.0 + r * r)
           + 4.0 * (zi * zi + zj * zj) * r * r)
    return num / den if den > 0.0 else 0.0


def _combine(values: Iterable[float], freqs: Iterable[float],
             damping: float, method: str) -> float:
    vals = [float(v) for v in values]
    if method == "SRSS":
        return math.sqrt(sum(v * v for v in vals))
    fs = list(freqs)
    acc = 0.0
    for i, vi in enumerate(vals):
        for j, vj in enumerate(vals):
            acc += cqc_rho(fs[i], fs[j], damping, damping) * vi * vj
    return math.sqrt(max(acc, 0.0))


def _node_ids(modal: dict[str, Any]) -> list[int]:
    ids: set[int] = set()
    for m in modal.get("modes") or []:
        ids.update(int(n) for n in (m.get("shape") or {}))
    return sorted(ids)


# ---------------------------------------------------------------- 反应谱


def spectrum_response(modal: dict[str, Any], case: SpectrumCase) -> dict[str, Any]:
    """逐阶谱响应 + SRSS/CQC 组合。返回可直接放进 ``SolveResult.dynamic``。"""
    modes = _usable_modes(modal, case.direction)
    idx = DIRECTION_INDEX[case.direction]
    ratios = cumulative_ratio(modal, case.direction)
    rows: list[dict[str, Any]] = []
    for m in modes:
        w = 2.0 * math.pi * float(m["f"])
        sa = case.sa_at(float(m["T"]))
        sd = sa / (w * w)
        gamma = _gamma(m, case.direction)
        m_eff = float(m["m" + case.direction.lower()])
        rows.append({
            "order": int(m["order"]), "f": float(m["f"]), "T": float(m["T"]),
            "m_eff": m_eff, "gamma": gamma, "sa": sa, "sd": sd,
            "base_shear": m_eff * sa,
            "u": {int(n): gamma * sd * float(vec[idx])
                  for n, vec in (m.get("shape") or {}).items()},
        })

    disp: dict[int, float] = {}
    for n in _node_ids(modal):
        vals = [r["u"].get(n, 0.0) for r in rows]
        disp[n] = _combine(vals, [r["f"] for r in rows],
                           case.damping, case.combination)
    shear = _combine([r["base_shear"] for r in rows],
                     [r["f"] for r in rows], case.damping, case.combination)
    peak_node = max(disp, key=lambda n: abs(disp[n])) if disp else None
    total = float((modal.get("mass") or {}).get(case.direction, 0.0) or 0.0)
    ratio = ratios[-1] if ratios else 0.0
    note = (f"前 {len(rows)} 阶累计 {case.direction} 向参与质量 "
            f"{ratio * 100:.1f}% / 总质量 {total / 1000.0:,.1f} t")
    if ratio < 0.90:
        note += "；低于 90%，截断阶数不足，结果不可直接用于抗震设计"
    return {
        "name": case.name, "kind": "spectrum", "direction": case.direction,
        "damping": case.damping, "combination": case.combination,
        "scale": case.scale, "modes": rows,
        "peak_base_shear_N": shear, "peak_disp_m": disp,
        "peak_node": peak_node, "participation_ratio": ratio, "note": note,
    }


# ---------------------------------------------------------------- 线性时程


def _newmark_mode(f: float, damping: float, ag: list[float], dt: float
                  ) -> tuple[list[float], list[float], list[float]]:
    """单阶模态方程 q¨+2ζωq˙+ω²q = −Γ·ag 的无量纲响应（取 Γ=1）。"""
    w = 2.0 * math.pi * f
    k = w * w
    c = 2.0 * damping * w
    kh = k + _GAMMA / (_BETA * dt) * c + 1.0 / (_BETA * dt * dt)
    q = v = a = 0.0
    qs, vs, accs = [q], [v], [a]
    for i in range(1, len(ag)):
        p1 = -ag[i]
        p_hat = (p1
                 + (1.0 / (_BETA * dt * dt)) * q
                 + (1.0 / (_BETA * dt)) * v
                 + (1.0 / (2.0 * _BETA) - 1.0) * a
                 + c * ((_GAMMA / (_BETA * dt)) * q
                        + (_GAMMA / _BETA - 1.0) * v
                        + dt * (_GAMMA / (2.0 * _BETA) - 1.0) * a))
        qn = p_hat / kh
        an = ((qn - q) / (_BETA * dt * dt)
              - v / (_BETA * dt) - (1.0 / (2.0 * _BETA) - 1.0) * a)
        vn = v + dt * ((1.0 - _GAMMA) * a + _GAMMA * an)
        q, v, a = qn, vn, an
        qs.append(q)
        vs.append(v)
        accs.append(a)
    return qs, vs, accs


def timehistory_response(modal: dict[str, Any],
                         case: TimeHistoryCase) -> dict[str, Any]:
    """模态叠加线性时程。位移叠加用 SRSS/CQC 的**峰值**，不是逐时刻组合。"""
    modes = _usable_modes(modal, case.direction)
    idx = DIRECTION_INDEX[case.direction]
    ag = [case.scale * float(x) for x in case.accelerations]
    t_min = min(float(m["T"]) for m in modes)
    ratio_steps = t_min / case.dt
    modal_series = []
    for m in modes:
        q, v, a = _newmark_mode(float(m["f"]), case.damping, ag, case.dt)
        gamma = _gamma(m, case.direction)
        modal_series.append({
            "order": int(m["order"]), "f": float(m["f"]), "T": float(m["T"]),
            "m_eff": float(m["m" + case.direction.lower()]),
            "gamma": gamma, "q": q, "v": v, "a": a,
            "u": {int(n): [gamma * float(vec[idx]) * x for x in q]
                  for n, vec in (m.get("shape") or {}).items()},
        })

    nodes = _node_ids(modal)
    disp_series: dict[int, list[float]] = {
        n: _combine_series([ms["u"].get(n, [0.0] * len(ag))
                            for ms in modal_series],
                           [ms["f"] for ms in modal_series],
                           case.damping, case.combination)
        for n in nodes
    }
    peak_disp = {n: max(abs(x) for x in seq) for n, seq in disp_series.items()}
    # 基底剪力 V(t)=Σ m_eff_i·q̈_i(t)（量纲 N）。_newmark_mode 解取 Γ=1，
    # q̈ 是 m/s²；Γ 正幅值=√(m_eff·mnorm)，mnorm=1/M_n，故 Γ²/mnorm=m_eff，
    # 与反应谱分支的 base_shear=m_eff·sa 同源。早期版本只用 Σ Γ_i·q̈_i，
    # 少了有效质量因子，量纲是 m/s² 却命名为 N（可差 1e6 倍）。
    base_series = [
        sum(ms["m_eff"] * ms["a"][i] for ms in modal_series)
        for i in range(len(ag))
    ]
    t_of_peak = [i * case.dt for i in range(len(ag))]
    peak_node = max(peak_disp, key=lambda n: peak_disp[n]) if peak_disp else None
    out_node = case.output_node if case.output_node in disp_series else peak_node
    note = (f"dt={case.dt:g} s，T_min={t_min:.4f} s，T_min/dt={ratio_steps:.1f}")
    if ratio_steps < 10.0:
        note += "；低于 10，平均加速度 Newmark 的高频精度不足"
    ratios = cumulative_ratio(modal, case.direction)
    if ratios and ratios[-1] < 0.90:
        note += f"；累计参与质量仅 {ratios[-1] * 100:.1f}%"
    return {
        "name": case.name, "kind": "timehistory", "direction": case.direction,
        "damping": case.damping, "combination": case.combination,
        "scale": case.scale, "dt": case.dt, "n_steps": len(ag),
        "t_min": t_min, "t_min_over_dt": ratio_steps,
        "modes": [{k: ms[k] for k in ("order", "f", "T", "m_eff", "gamma")}
                  for ms in modal_series],
        "peak_base_shear_N": max(abs(x) for x in base_series),
        "peak_disp_m": peak_disp, "peak_node": peak_node,
        "output_node": out_node,
        "output_disp_series": disp_series.get(out_node, []) if out_node else [],
        "base_shear_series": base_series,
        "time": t_of_peak, "note": note,
    }


def _combine_series(values: list[list[float]], freqs: list[float],
                    damping: float, method: str) -> list[float]:
    """逐时刻按 SRSS/CQC 组合各阶位移（组合的是幅值，不保留正负号）。"""
    n = len(values[0]) if values else 0
    out = []
    for i in range(n):
        out.append(_combine([v[i] for v in values], freqs, damping, method))
    return out


# ---------------------------------------------------------------- 统一入口


def apply_dynamic_cases(model: Any, res: Any) -> Any:
    """把模型上的 opt-in 动力工况算完挂到 ``res.dynamic``；无工况直接返回。

    不改 .dat、不改静力/模态/屈曲结果。模态不可用时写 status=skipped 与
    diagnostic，不摆一张空表冒充"已算过"。
    """
    scases = list(getattr(model, "spectrum_cases", []) or [])
    tcases = list(getattr(model, "time_history_cases", []) or [])
    if not scases and not tcases:
        return res
    md = res.modal or {}
    issues = validate_modal(md, float((res.meta or {}).get("f1_vertical") or 0.0) or None)
    if issues or not md.get("modes"):
        res.dynamic = {
            "status": "skipped", "reason": "modal_unavailable",
            "detail": "；".join(issues) or "内核未输出模态段",
        }
        res.diagnostics.append(
            "动力工况已声明，但模态结果不可用："
            + res.dynamic["detail"] + "。未生成反应谱/时程结果。")
        return res
    cases: list[dict[str, Any]] = []
    for c in scases:
        cases.append(spectrum_response(md, c))
    for c in tcases:
        cases.append(timehistory_response(md, c))
    res.dynamic = {"status": "ok", "cases": cases}
    res.diagnostics.append(DYNAMIC_SCOPE_NOTE)
    return res


def validate_dynamic(dynamic: dict[str, Any]) -> list[str]:
    """动力结果自检。返回问题列表；空 = 数据自洽（不代表设计合格）。"""
    if not dynamic:
        return []
    if dynamic.get("status") == "skipped":
        return ["动力工况已声明但未计算：" + str(dynamic.get("detail") or "模态不可用")]
    cases = dynamic.get("cases") or []
    out: list[str] = []
    for c in cases:
        name = str(c.get("name") or "未命名")
        if not math.isfinite(float(c.get("peak_base_shear_N") or 0.0)):
            out.append(f"工况 {name} 的基底剪力非有限值")
        for n, u in (c.get("peak_disp_m") or {}).items():
            if not math.isfinite(float(u)):
                out.append(f"工况 {name} 节点 {n} 位移非有限值")
                break
        if float(c.get("participation_ratio") or 1.0) < 0.90 and c.get("kind") == "spectrum":
            out.append(f"工况 {name} 累计参与质量不足 90%，不宜据此做抗震设计")
    return out


# ---------------------------------------------------------------- 报告表


def _fmt(v: float, n: int = 2) -> str:
    try:
        return f"{float(v):,.{n}f}"
    except (TypeError, ValueError):
        return "—"


def dynamic_tables(dynamic: dict[str, Any]) -> dict[str, dict[str, Any]]:
    """只在真有动力结果时给表；空 dict 不摆空表。"""
    cases = [c for c in (dynamic.get("cases") or [])
             if c.get("kind") in ("spectrum", "timehistory")]
    if not cases:
        return {}
    summary_rows: list[list[Any]] = []
    mode_rows: list[list[Any]] = []
    for c in cases:
        disp = c.get("peak_disp_m") or {}
        peak_node = c.get("peak_node")
        max_u = abs(disp.get(peak_node, 0.0)) if peak_node else 0.0
        if c["kind"] == "spectrum":
            summary_rows.append([
                c["name"], "反应谱", c["direction"], c["combination"],
                _fmt(c["damping"], 3), _fmt(float(c.get("participation_ratio") or 0) * 100, 1) + "%",
                _fmt(c["peak_base_shear_N"] / 1e3, 1), peak_node or "—",
                _fmt(max_u * 1e3, 3), c["note"],
            ])
            for m in c["modes"]:
                mode_rows.append([
                    c["name"], m["order"], _fmt(m["T"], 4), _fmt(m["f"], 4),
                    _fmt(m["m_eff"] / 1e3, 2), _fmt(m["sa"], 3),
                    _fmt(m["sd"] * 1e3, 3), _fmt(m["base_shear"] / 1e3, 1),
                ])
        else:
            summary_rows.append([
                c["name"], "线性时程", c["direction"], c["combination"],
                _fmt(c["damping"], 3), f"Tmin/dt={c['t_min_over_dt']:.1f}",
                _fmt(c["peak_base_shear_N"] / 1e3, 1), peak_node or "—",
                _fmt(max_u * 1e3, 3), c["note"],
            ])
    out: dict[str, dict[str, Any]] = {
        "dynamic_summary_table": {
            "title": "动力工况峰值汇总",
            "headers": ["工况", "类型", "方向", "组合", "阻尼比", "覆盖",
                        "基底剪力峰值 (kN)", "控制节点", "位移峰值 (mm)", "说明"],
            "rows": summary_rows,
        }
    }
    if mode_rows:
        out["spectrum_mode_table"] = {
            "title": "反应谱逐阶响应",
            "headers": ["工况", "阶次", "T (s)", "f (Hz)", "有效质量 (t)",
                        "Sa (m/s²)", "Sd (mm)", "模态基底剪力 (kN)"],
            "rows": mode_rows,
        }
    return out
