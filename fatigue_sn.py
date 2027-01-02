#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""疲劳 S-N 曲线、雨流计数与 Palmgren-Miner 线性累积损伤（opt-in，纯 Python）。

数据源边界（先核清，不虚构）：

* **S-N 曲线（材料 / 构造抗力数据）**：``SNCurve`` 的 ``delta_sigma_C_MPa``、
  ``m`` 与 ``source`` 必须由使用方显式给出（可选折点 ``delta_sigma_D_MPa`` /
  ``N_D`` / ``m_beyond``、截止限 ``delta_sigma_L_MPa``）。本模块**不内置任何
  规范细节类别或默认曲线**：JTG D64-2015、GB 50017、EN 1993-1-9 等的细节
  类别要靠构造细节与检验类别选定，程序不能替使用方认领类别；缺 ``source``
  或参数不自洽（``N_D ≠ N_C·(Δσ_C/Δσ_D)^m``）一律中文拒绝，不补默认值。
* **应力谱（荷载 / 响应数据）**：三条入口，各归其主——
  - ``rainflow_bins(history)``：实测或仿真应力时程 → 峰谷压缩 + ASTM E1049-85
    §4.4 四步雨流计数（栈实现）→ 直方图；残余段默认按半循环 0.5 次计
    （``residual='half'``），``residual='discard'`` 可显式丢弃。不做平均应力
    修正（Goodman 等）、不做次序效应修正。
  - ``traffic_cycles`` / ``spectrum_from_traffic``：交通调查数据（日均通过量、
    设计基准期年数、年增长率、车道系数）→ 设计期内标准疲劳车总通过次数 →
    等幅应力谱（显式近似：每次通过产生该梁端疲劳荷载模型的一个应力循环）。
  - ``miner(curve, bins)``：直接喂外部雨流计数直方图。
  - **车队混合谱叠加**（opt-in，``fatigue_d60.evaluate(..., fleet=[...])``）：
    多车型各自按自身轴载/轴距真跑逐车头位置时程 → 各自雨流谱；设计期按
    ``n = 占比 · 总通过次数 · n_pass`` 逐车型逐档累计
    ``D = Σ_车型 占比 · N · Σ_i n_i / N_i``，占比之和必须为 1（不自动归一化）。
* **平均应力修正（opt-in，``goodman={"ultimate_MPa": σ_u, "mean_offset_MPa": ...}``）**：
  仅 Goodman 线性修正 ``Δσ_eq = Δσ·σ_u / (σ_u − max(σ_m, 0))``，其中 ``σ_m`` 为该档
  均值 + 使用方显式给出的常值平均应力（恒载 / 预应力静应力基准，可标量或按
  ``"<单元>.<端>"`` 映射、缺端拒绝）；``σ_u`` 必须由使用方显式给出（不内置材料
  强度）。压 / 零平均应力不折减（保守取 ``Δσ``）；``σ_m ≥ σ_u`` 时 Goodman 线
  失效、中文拒绝。默认不启用，未给时输出与旧版逐位一致。
* **累积损伤**：Palmgren-Miner 线性准则 ``D = Σ n_i / N_i``，``N_i`` 由 S-N
  曲线反算；判据 ``D ≤ damage_limit``（默认 1.0，专项评定可显式改写）。低于
  截止限 ``delta_sigma_L_MPa`` 的循环落在无限寿命区、不计损伤，但如实记行。

本模块是纯函数层：不写 .dat、不求解 K·ΔU=R、不改 diagnostics 与既有组合；
接入 ``fatigue_d60.evaluate`` 时只有显式给出 ``sn_curve`` + ``traffic`` 才计算，
不给则输出与旧版逐位一致。
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping, Sequence

SOURCE = "bridgestudio.fatigue_sn"
SCHEMA = "bridgestudio.fatigue_sn.v1"
BASIS = ("ASTM E1049-85 §4.4 四点雨流计数；Palmgren-Miner 线性累积损伤 D=Σn/N；"
         "S-N 曲线参数由使用方显式给出，本模块不内置规范细节类别")
DEFAULT_DAMAGE_LIMIT = 1.0
_CURVE_KEYS = ("delta_sigma_C_MPa", "m", "N_C", "delta_sigma_D_MPa", "N_D",
               "m_beyond", "delta_sigma_L_MPa", "source")


def _finite(v: Any, name: str) -> float:
    try:
        x = float(v)
    except (TypeError, ValueError):
        raise ValueError(f"{name} 必须为有限数：{v!r}") from None
    if x != x or abs(x) == float("inf"):
        raise ValueError(f"{name} 必须为有限数：{v!r}")
    return x


def _positive(v: Any, name: str) -> float:
    x = _finite(v, name)
    if x <= 0.0:
        raise ValueError(f"{name} 必须为正有限数：{v!r}")
    return x


GOODMAN_KEYS = ("ultimate_MPa", "mean_offset_MPa")
GOODMAN_FORMULA = "Δσ_eq = Δσ·σ_u / (σ_u − max(σ_m, 0))"


def goodman_equivalent(delta_sigma_MPa: Any, mean_MPa: Any,
                       ultimate_MPa: Any) -> float:
    """Goodman 平均应力修正：``Δσ_eq = Δσ·σ_u/(σ_u − max(σ_m, 0))``。

    ``σ_u``（材料 / 构造疲劳极限强度，MPa）必须由使用方显式给出，本模块不内置
    任何材料强度；``σ_m ≤ 0``（压 / 零平均应力）不折减、保守取 ``Δσ``；
    ``σ_m ≥ σ_u`` 时 Goodman 线失效，中文拒绝（不输出负寿命 / 无穷寿命）。
    """
    ds = _positive(delta_sigma_MPa, "delta_sigma_MPa")
    su = _positive(ultimate_MPa, "ultimate_MPa")
    sm = _finite(mean_MPa, "mean_MPa")
    if sm >= su:
        raise ValueError(
            f"平均拉应力 σ_m={sm:g} MPa ≥ σ_u={su:g} MPa，Goodman 线失效（不修正、不补零）")
    if sm <= 0.0:
        return ds
    return ds * su / (su - sm)


def goodman_contract(goodman: Any) -> dict[str, Any]:
    """校验并归一化平均应力修正契约（未知键 / 缺 σ_u / 非法值一律拒绝）。"""
    if not isinstance(goodman, Mapping):
        raise ValueError(
            "goodman 必须为 dict：{'ultimate_MPa': σ_u, 'mean_offset_MPa': 常值平均应力}")
    unknown = sorted(set(goodman) - set(GOODMAN_KEYS))
    if unknown:
        raise ValueError(f"goodman 含未知键：{unknown}")
    if "ultimate_MPa" not in goodman:
        raise ValueError(
            "goodman 缺必填参数：ultimate_MPa（σ_u 须由使用方显式给出，不内置默认值）")
    su = _positive(goodman["ultimate_MPa"], "goodman.ultimate_MPa")
    off = goodman.get("mean_offset_MPa", 0.0)
    if isinstance(off, Mapping):
        parsed: dict[tuple[int, str], float] = {}
        for k, v in off.items():
            s = str(k).strip()
            if "." not in s:
                raise ValueError(
                    f"goodman.mean_offset_MPa 键须为 '<单元>.<端>'（如 '1.i'）：{k!r}")
            a, b = s.split(".", 1)
            try:
                eid = int(a)
            except ValueError:
                raise ValueError(
                    f"goodman.mean_offset_MPa 键单元号非整数：{k!r}") from None
            if not b.strip():
                raise ValueError(f"goodman.mean_offset_MPa 键缺端号：{k!r}")
            parsed[(eid, b.strip())] = _finite(
                v, f"goodman.mean_offset_MPa[{k}]")
        if not parsed:
            raise ValueError("goodman.mean_offset_MPa 映射为空（不补零；缺省传 0.0）")
        return {"ultimate_MPa": su, "scalar": False, "offset_map": parsed,
                "offset_value": 0.0}
    return {"ultimate_MPa": su, "scalar": True,
            "offset_value": _finite(off, "goodman.mean_offset_MPa"),
            "offset_map": {}}


def _goodman_offset(gm: Mapping[str, Any], key: tuple[int, str]) -> float:
    if gm["scalar"]:
        return float(gm["offset_value"])
    m = gm["offset_map"]
    if key not in m:
        raise ValueError(
            f"goodman.mean_offset_MPa 缺 E{key[0]}.{key[1]} 的常值平均应力"
            "（不补零、不自动取 0）")
    return float(m[key])


def _goodman_bins(gm: Mapping[str, Any] | None, key: tuple[int, str],
                  ds: float, mean: float) -> tuple[float, float | None]:
    """单档 Goodman：返回 (Δσ_eq, σ_m 合计)；未启用时原样返回。"""
    if gm is None:
        return ds, None
    sm = mean + _goodman_offset(gm, key)
    return goodman_equivalent(ds, sm, gm["ultimate_MPa"]), sm


# ---------------------------------------------------------------- S-N 曲线


@dataclass(frozen=True)
class SNCurve:
    """显式 S-N 曲线（两段折线 + 可选截止限），参数全部来自使用方声明。

    ``N(Δσ) = N_C·(Δσ_C/Δσ)^m``（Δσ ≥ Δσ_D）；
    ``N(Δσ) = N_D·(Δσ_D/Δσ)^m_beyond``（Δσ_L ≤ Δσ < Δσ_D）；
    Δσ < Δσ_L 落在无限寿命区，``cycles_to_failure`` 返回 ``None``。
    ``N_C`` 默认 ``2×10^6``（细节类别 Δσ_C 的通用定义，不是曲线取值）；
    ``m`` 与 ``source`` 无默认值。
    """

    delta_sigma_C_MPa: float
    m: float
    source: str
    N_C: float = 2.0e6
    delta_sigma_D_MPa: float | None = None
    N_D: float | None = None
    m_beyond: float | None = None
    delta_sigma_L_MPa: float | None = None

    def __post_init__(self) -> None:
        C = _positive(self.delta_sigma_C_MPa, "delta_sigma_C_MPa")
        _positive(self.m, "m")
        _positive(self.N_C, "N_C")
        if not str(self.source or "").strip():
            raise ValueError(
                "SNCurve.source 必须给出曲线来源（规范 / 试验 / 厂家报告名称）；"
                "本模块不内置默认 S-N 曲线，不替使用方认领细节类别")
        D = self.delta_sigma_D_MPa
        if D is None:
            if self.N_D is not None or self.m_beyond is not None:
                raise ValueError("给了 N_D / m_beyond 但缺 delta_sigma_D_MPa 折点")
        else:
            Dv = _positive(D, "delta_sigma_D_MPa")
            if Dv > C:
                raise ValueError("delta_sigma_D_MPa 不得大于 delta_sigma_C_MPa")
            if self.N_D is None or self.m_beyond is None:
                raise ValueError("给 delta_sigma_D_MPa 时必须同时给 N_D 与 m_beyond")
            ND = _positive(self.N_D, "N_D")
            _positive(self.m_beyond, "m_beyond")
            expect = float(self.N_C) * (C / Dv) ** float(self.m)
            if abs(ND - expect) > 1e-3 * expect:
                raise ValueError(
                    f"N_D={ND:g} 与 N_C·(Δσ_C/Δσ_D)^m={expect:g} 不自洽")
        L = self.delta_sigma_L_MPa
        if L is not None:
            Lv = _positive(L, "delta_sigma_L_MPa")
            upper = float(D) if D is not None else C
            if Lv > upper:
                raise ValueError("delta_sigma_L_MPa 不得大于折点 / Δσ_C")

    @classmethod
    def from_dict(cls, d: Any) -> "SNCurve":
        """由字典构造；未知键 / 缺必填键显式拒绝。"""
        if isinstance(d, cls):
            return d
        if not isinstance(d, Mapping):
            raise ValueError(f"S-N 曲线必须为 dict 或 SNCurve：{type(d).__name__}")
        unknown = sorted(set(d) - set(_CURVE_KEYS))
        if unknown:
            raise ValueError(f"S-N 曲线参数含未知键：{unknown}")
        for k in ("delta_sigma_C_MPa", "m", "source"):
            if k not in d:
                raise ValueError(f"S-N 曲线缺必填参数：{k}")
        return cls(**{k: d[k] for k in _CURVE_KEYS if k in d})

    def as_dict(self) -> dict[str, Any]:
        return {k: getattr(self, k) for k in _CURVE_KEYS}

    def cycles_to_failure(self, delta_sigma_MPa: float) -> float | None:
        """应力幅 Δσ（MPa）对应的破坏循环数 N；截止限以下返回 None。"""
        ds = _positive(delta_sigma_MPa, "delta_sigma_MPa")
        L = self.delta_sigma_L_MPa
        if L is not None and ds < float(L):
            return None
        D = self.delta_sigma_D_MPa
        try:
            if D is not None and ds < float(D):
                return float(self.N_D) * (float(D) / ds) ** float(self.m_beyond)
            return float(self.N_C) * (float(self.delta_sigma_C_MPa) / ds) ** float(self.m)
        except OverflowError:
            return float("inf")


# ---------------------------------------------------------------- 雨流计数


def reversals(history: Sequence[float]) -> list[float]:
    """峰谷压缩：去连续重复点，把单调段中间点压成端点。"""
    if isinstance(history, (str, bytes)):
        raise ValueError("应力时程必须是数值序列，不能是字符串")
    try:
        vals = [_finite(x, "应力时程点") for x in history]
    except TypeError:
        raise ValueError("应力时程必须是可迭代的数值序列") from None
    pts: list[float] = []
    for x in vals:
        if pts and x == pts[-1]:
            continue
        if len(pts) >= 2 and (pts[-1] - pts[-2]) * (x - pts[-1]) > 0.0:
            pts[-1] = x
        else:
            pts.append(x)
    return pts


def rainflow_bins(history: Sequence[float], *,
                  residual: str = "half") -> list[dict[str, float]]:
    """ASTM E1049-85 §4.4 雨流计数（栈实现）→ 应力幅直方图。

    返回按 ``delta_sigma_MPa`` 降序的 ``[{"delta_sigma_MPa", "mean_MPa", "n"}]``；
    ``n`` 可为半循环 0.5。``residual``: ``"half"``（残余段逐段按 0.5 次计）或
    ``"discard"``（显式丢弃残余段）。空 / 非有限 / 非数值时程中文拒绝。
    """
    mode = str(residual).strip().lower()
    if mode not in ("half", "discard"):
        raise ValueError(f"residual 仅支持 half / discard：{residual!r}")
    pts = reversals(history)
    if len(pts) < 2:
        raise ValueError("应力时程去重后少于 2 个转折点，无法计数")
    stack: list[float] = []
    acc: dict[tuple[float, float], float] = {}

    def _add(rng: float, mean: float, n: float) -> None:
        key = (round(rng, 9), round(mean, 9))
        acc[key] = acc.get(key, 0.0) + n

    for x in pts:
        stack.append(x)
        while (len(stack) >= 3
               and abs(stack[-1] - stack[-2]) >= abs(stack[-2] - stack[-3])):
            _add(abs(stack[-2] - stack[-3]), 0.5 * (stack[-2] + stack[-3]), 1.0)
            del stack[-3:-1]  # 移除构成该全循环的两点，保留当前末点
    if mode == "half":
        for a, b in zip(stack, stack[1:]):
            _add(abs(a - b), 0.5 * (a + b), 0.5)
    return [{"delta_sigma_MPa": k[0], "mean_MPa": k[1], "n": v}
            for k, v in sorted(acc.items(), key=lambda kv: (-kv[0][0], kv[0][1]))]


# ---------------------------------------------------------------- Miner


def _parse_bins(bins: Any) -> list[tuple[float, float, float]]:
    """接受 [{"delta_sigma_MPa","n", 可选 "mean_MPa"}] 或 [(Δσ, n)]；非法即拒绝。"""
    if bins is None:
        return []
    out: list[tuple[float, float, float]] = []
    for item in bins:
        mean = 0.0
        if isinstance(item, Mapping):
            if "delta_sigma_MPa" not in item or "n" not in item:
                raise ValueError("应力谱档需含 delta_sigma_MPa 与 n")
            ds = _positive(item["delta_sigma_MPa"], "delta_sigma_MPa")
            n = _finite(item["n"], "n")
            if n < 0.0:
                raise ValueError(f"循环次数不得为负：{n!r}")
            mean = _finite(item.get("mean_MPa", 0.0), "mean_MPa")
        elif isinstance(item, (tuple, list)) and len(item) == 2:
            ds = _positive(item[0], "delta_sigma_MPa")
            n = _finite(item[1], "n")
            if n < 0.0:
                raise ValueError(f"循环次数不得为负：{n!r}")
        else:
            raise ValueError(f"无法解析的应力谱档：{item!r}")
        out.append((ds, n, mean))
    return out


def miner(curve: Any, bins: Any, *,
          damage_limit: float = DEFAULT_DAMAGE_LIMIT,
          goodman: Any = None) -> dict[str, Any]:
    """Palmgren-Miner 线性累积损伤 D=Σn_i/N_i（N_i 由显式 S-N 曲线反算）。

    ``goodman`` 给定时逐档先作 Goodman 平均应力修正（``σ_m`` = 该档 ``mean_MPa``
    + ``mean_offset_MPa``），再用 ``Δσ_eq`` 反查 S-N 曲线；默认 ``None`` 不改口径。
    """
    c = curve if isinstance(curve, SNCurve) else SNCurve.from_dict(curve)
    lim = _positive(damage_limit, "damage_limit")
    out: dict[str, Any] = {
        "source": SOURCE, "schema": SCHEMA, "status": "refused", "basis": BASIS,
        "curve": c.as_dict(), "damage_limit": lim, "damage": None,
        "rows": [], "worst": None, "life_factor": None, "note": "",
    }
    parsed = _parse_bins(bins)
    if not parsed:
        out["note"] = "应力谱为空：没有可计数的应力循环，不补零、不判定。"
        return out
    gm: dict[str, Any] | None = None
    if goodman is not None:
        try:
            gm = goodman_contract(goodman)
            if not gm["scalar"]:
                raise ValueError(
                    "单独 miner 调用只接受标量 mean_offset_MPa；按端映射请走 "
                    "attach_traffic_damage / fatigue_d60.evaluate")
        except (ValueError, TypeError) as exc:
            out["note"] = f"平均应力修正（Goodman）契约无效：{exc}"
            return out
        out["goodman"] = {
            "ultimate_MPa": gm["ultimate_MPa"],
            "mean_offset_MPa": gm["offset_value"],
            "formula": GOODMAN_FORMULA,
            "note": ("σ_u 由使用方显式给出、非规范条文规定；σ_m≤0 不折减（保守）；"
                     "σ_m≥σ_u 拒绝"),
        }
    rows: list[dict[str, Any]] = []
    skipped = 0
    for ds, n, mean in parsed:
        if gm is None:
            ds_eq = ds
        else:
            try:
                ds_eq = goodman_equivalent(ds, mean + gm["offset_value"],
                                           gm["ultimate_MPa"])
            except ValueError as exc:
                out["note"] = (f"Goodman 修正失败（Δσ={ds:g} MPa、"
                               f"σ_m={mean + gm['offset_value']:g} MPa）：{exc}")
                return out
        Nf = c.cycles_to_failure(ds_eq)
        if Nf is None:
            skipped += 1
            d = 0.0
        elif Nf == float("inf"):
            d = 0.0
        else:
            d = n / Nf
        row = {"delta_sigma_MPa": ds, "n": n, "N_f": Nf, "damage": d}
        if gm is not None:
            row["delta_sigma_eq_MPa"] = ds_eq
        rows.append(row)
    D = sum(r["damage"] for r in rows)
    worst = max(rows, key=lambda r: r["damage"])
    out["rows"] = rows
    out["damage"] = D
    out["worst"] = worst
    out["status"] = "ok" if D <= lim else "fail"
    out["life_factor"] = (lim / D) if D > 0.0 else None
    tail = f"；{skipped} 档低于截止限（无限寿命区）不计损伤" if skipped else ""
    if gm is None:
        gtxt = "线弹性应力幅 + 线性损伤，不含平均应力 / 次序效应修正与裂纹扩展。"
    else:
        gtxt = (f"线弹性应力幅 + Goodman 平均应力修正（σ_u={gm['ultimate_MPa']:g} "
                "MPa）+ 线性损伤，不含次序效应修正与裂纹扩展。")
    out["note"] = (
        f"Palmgren-Miner 线性累积损伤 D={D:.6g}（限值 {lim:g}），"
        f"{len(rows)} 档应力幅；S-N 曲线来源：{c.source}{tail}。" + gtxt)
    return out


def evaluate_history(history: Sequence[float], curve: Any, *,
                     damage_limit: float = DEFAULT_DAMAGE_LIMIT,
                     residual: str = "half",
                     goodman: Any = None) -> dict[str, Any]:
    """实测 / 仿真应力时程 → 雨流计数 → Miner 累积损伤（一步式入口）。"""
    if isinstance(history, (str, bytes)):
        raise ValueError("应力时程必须是数值序列，不能是字符串")
    try:
        pts = list(history)
    except TypeError:
        raise ValueError("应力时程必须是可迭代的数值序列") from None
    bins = rainflow_bins(pts, residual=residual)
    out = miner(curve, bins, damage_limit=damage_limit, goodman=goodman)
    out["history_points"] = len(pts)
    out["bins"] = bins
    return out


# ---------------------------------------------------------------- 交通数据源


def traffic_cycles(*, daily_vehicles: float, years: float,
                   growth_rate: float = 0.0,
                   lane_factor: float = 1.0) -> float:
    """设计基准期内标准疲劳车总通过次数（辆次）。

    ``n = 365 · daily_vehicles · lane_factor · Σ_{k=0}^{years-1}(1+g)^k``，
    年增长率按几何级数累计（``g=0`` 时等于 ``365·daily·lane·years``）。
    这些量必须来自交通调查 / 任务书，本模块不设默认交通量。
    """
    dv = _finite(daily_vehicles, "daily_vehicles")
    if dv < 0.0:
        raise ValueError(f"daily_vehicles 不得为负：{daily_vehicles!r}")
    yr = _finite(years, "years")
    if yr <= 0.0:
        raise ValueError(f"years 必须为正：{years!r}")
    g = _finite(growth_rate, "growth_rate")
    if g <= -1.0:
        raise ValueError(f"growth_rate 必须大于 -1：{growth_rate!r}")
    lf = _finite(lane_factor, "lane_factor")
    if lf <= 0.0:
        raise ValueError(f"lane_factor 必须为正：{lane_factor!r}")
    factor = yr if g == 0.0 else ((1.0 + g) ** yr - 1.0) / g
    n = 365.0 * dv * lf * factor
    if n <= 0.0:
        raise ValueError("设计期总通过次数为 0：没有疲劳荷载数据源，不补零")
    return n


def spectrum_from_traffic(delta_sigma_MPa: float, *,
                          daily_vehicles: float, years: float,
                          growth_rate: float = 0.0,
                          lane_factor: float = 1.0) -> list[dict[str, float]]:
    """等幅近似应力谱：每次通过计一个 ``delta_sigma_MPa`` 循环。"""
    ds = _positive(delta_sigma_MPa, "delta_sigma_MPa")
    n = traffic_cycles(daily_vehicles=daily_vehicles, years=years,
                       growth_rate=growth_rate, lane_factor=lane_factor)
    return [{"delta_sigma_MPa": ds, "n": n}]


def _resolve_cycles(traffic: Any) -> tuple[float, dict[str, Any]]:
    """解析通过次数数据源：``{"cycles": N}`` 或交通量四参数。"""
    if not isinstance(traffic, Mapping):
        raise ValueError("traffic 必须为 dict：{'cycles': N} 或交通量参数")
    keys = set(traffic)
    if "cycles" in keys:
        if keys & {"daily_vehicles", "years", "growth_rate", "lane_factor"}:
            raise ValueError("traffic 的 cycles 与交通量参数不得混用")
        if keys != {"cycles"}:
            raise ValueError(f"traffic 含未知键：{sorted(keys - {'cycles'})}")
        n = _positive(traffic["cycles"], "traffic.cycles")
        return n, {"cycles": n}
    allowed = {"daily_vehicles", "years", "growth_rate", "lane_factor"}
    unknown = sorted(keys - allowed)
    if unknown:
        raise ValueError(f"traffic 含未知键：{unknown}")
    for k in ("daily_vehicles", "years"):
        if k not in traffic:
            raise ValueError(f"traffic 缺 {k}（或改用 {{'cycles': N}}）")
    n = traffic_cycles(
        daily_vehicles=traffic["daily_vehicles"], years=traffic["years"],
        growth_rate=traffic.get("growth_rate", 0.0),
        lane_factor=traffic.get("lane_factor", 1.0))
    return n, {k: float(traffic[k]) if k in traffic else None for k in allowed}


# ---------------------------------------------------------------- 与应力幅通道合成


def _spectrum_miner_rows(
    rows: Sequence[Mapping[str, Any]], spec_state: Mapping[str, Any],
    curve: SNCurve, n_total: float,
    gm: Mapping[str, Any] | None = None,
) -> tuple[list[dict[str, Any]], str | None]:
    """变幅雨流谱 × 设计期通过次数 → 逐端 Miner 结果（缺任一端谱档即拒绝）。

    每端按各档分别计 ``n_i = n_pass_i · n_total`` 与 ``D_i = n_i / N_i``，
    端损伤为逐档求和；那条路径**不退回等幅近似**（不静默改口径）。
    ``gm`` 启用时逐档以 ``Δσ_eq``（Goodman）反查 S-N 曲线。
    """
    spec_map: dict[tuple[int, str], Mapping[str, Any]] = {}
    for sr in spec_state.get("rows") or []:
        if isinstance(sr, Mapping) and "elem" in sr and "end" in sr:
            spec_map[(int(sr["elem"]), str(sr["end"]))] = sr
    out: list[dict[str, Any]] = []
    for r in rows:
        key = (int(r["elem"]), str(r["end"]))
        sr = spec_map.get(key)
        if sr is None:
            return [], f"变幅谱缺 E{key[0]}.{key[1]}，不混用等幅近似"
        detail: list[dict[str, Any]] = []
        for b in sr.get("bins") or []:
            ds = float(b["delta_sigma_MPa"])
            n_pass = float(b["n"])
            n = n_pass * n_total
            mean = float(b.get("mean_MPa", 0.0))
            try:
                ds_eq, sm = _goodman_bins(gm, key, ds, mean)
            except ValueError as exc:
                return [], f"E{key[0]}.{key[1]} Goodman 修正失败：{exc}"
            Nf = curve.cycles_to_failure(ds_eq) if ds_eq > 0.0 else None
            d = 0.0 if (Nf is None or Nf == float("inf") or Nf <= 0.0) else n / Nf
            entry: dict[str, Any] = {
                "delta_sigma_MPa": ds, "mean_MPa": mean,
                "n_per_pass": n_pass, "n": n, "N_f": Nf, "damage": d,
            }
            if gm is not None:
                entry["mean_total_MPa"] = sm
                entry["delta_sigma_eq_MPa"] = ds_eq
            detail.append(entry)
        D_end = sum(x["damage"] for x in detail)
        total_cycles = sum(x["n"] for x in detail)
        if detail:
            dom = max(detail, key=lambda x: (x["damage"], x["delta_sigma_MPa"]))
        else:
            dom = {"delta_sigma_MPa": 0.0, "N_f": None}
        mrow: dict[str, Any] = {
            "elem": key[0], "end": key[1],
            "delta_sigma_MPa": float(dom["delta_sigma_MPa"]),
            "n": total_cycles, "N_f": dom["N_f"], "damage": D_end,
            "method": "rainflow_spectrum",
            "range_MPa": float(sr.get("range_MPa", 0.0)),
            "cycles_per_pass": float(sr.get("cycles_per_pass", 0.0)),
            "bins": detail,
        }
        if gm is not None and detail:
            mrow["delta_sigma_eq_MPa"] = float(dom["delta_sigma_eq_MPa"])
        out.append(mrow)
    return out, None


def _fleet_miner_rows(
    rows: Sequence[Mapping[str, Any]], fleet_state: Mapping[str, Any],
    curve: SNCurve, n_total: float,
    gm: Mapping[str, Any] | None = None,
) -> tuple[list[dict[str, Any]], str | None]:
    """车队混合谱 × 设计期通过次数 → 逐端 Miner 结果（按车型占比叠加）。

    ``fleet_state['types']`` 为各车型（name/share/rows[bins]）；每端逐车型逐档
    ``n = share · n_total · n_pass``、``D_i = n / N_i``，端损伤为全部车型档位
    之和。缺任一车型任一端谱档即整表拒绝，不退回等幅近似、不补零。
    ``gm`` 启用时逐档以 ``Δσ_eq``（Goodman）反查 S-N 曲线。
    """
    types = fleet_state.get("types") or []
    if not types:
        return [], "车队混合谱缺车型数据，不补零"
    maps: list[tuple[str, float, dict[tuple[int, str], Mapping[str, Any]]]] = []
    for t in types:
        if not isinstance(t, Mapping) or not str(t.get("name") or "").strip():
            return [], "车队混合谱车型条目非法（缺车型名）"
        share = t.get("share")
        try:
            sh = float(share)
        except (TypeError, ValueError):
            return [], f"车队车型「{t.get('name')}」占比非数值：{share!r}"
        if not (sh > 0.0) or sh != sh or abs(sh) == float("inf"):
            return [], f"车队车型「{t.get('name')}」占比必须为正有限数：{share!r}"
        m: dict[tuple[int, str], Mapping[str, Any]] = {}
        for sr in t.get("rows") or []:
            if isinstance(sr, Mapping) and "elem" in sr and "end" in sr:
                m[(int(sr["elem"]), str(sr["end"]))] = sr
        maps.append((str(t["name"]), sh, m))
    out: list[dict[str, Any]] = []
    for r in rows:
        key = (int(r["elem"]), str(r["end"]))
        detail: list[dict[str, Any]] = []
        for name, share, m in maps:
            sr = m.get(key)
            if sr is None:
                return [], (f"车队混合谱缺车型「{name}」的 "
                            f"E{key[0]}.{key[1]}，不混用等幅近似")
            for b in sr.get("bins") or []:
                ds = float(b["delta_sigma_MPa"])
                n_pass = float(b["n"])
                n = n_pass * share * n_total
                mean = float(b.get("mean_MPa", 0.0))
                try:
                    ds_eq, sm = _goodman_bins(gm, key, ds, mean)
                except ValueError as exc:
                    return [], (f"车型「{name}」E{key[0]}.{key[1]} "
                                f"Goodman 修正失败：{exc}")
                Nf = curve.cycles_to_failure(ds_eq) if ds_eq > 0.0 else None
                d = (0.0 if (Nf is None or Nf == float("inf") or Nf <= 0.0)
                     else n / Nf)
                entry: dict[str, Any] = {
                    "delta_sigma_MPa": ds,
                    "mean_MPa": mean,
                    "vehicle": name, "share": share,
                    "n_per_pass": n_pass, "n": n, "N_f": Nf, "damage": d,
                }
                if gm is not None:
                    entry["mean_total_MPa"] = sm
                    entry["delta_sigma_eq_MPa"] = ds_eq
                detail.append(entry)
        D_end = sum(x["damage"] for x in detail)
        total_cycles = sum(x["n"] for x in detail)
        cpp = sum(x["n_per_pass"] * x["share"] for x in detail)
        rng = max(float(m[key].get("range_MPa", 0.0)) for _, _, m in maps)
        if detail:
            dom = max(detail, key=lambda x: (x["damage"], x["delta_sigma_MPa"]))
        else:
            dom = {"delta_sigma_MPa": 0.0, "N_f": None}
        mrow: dict[str, Any] = {
            "elem": key[0], "end": key[1],
            "delta_sigma_MPa": float(dom["delta_sigma_MPa"]),
            "n": total_cycles, "N_f": dom["N_f"], "damage": D_end,
            "method": "fleet_spectrum",
            "range_MPa": rng, "cycles_per_pass": cpp,
            "vehicles": len(maps), "bins": detail,
        }
        if gm is not None and detail:
            mrow["delta_sigma_eq_MPa"] = float(dom["delta_sigma_eq_MPa"])
        out.append(mrow)
    return out, None


def attach_traffic_damage(state: Mapping[str, Any], *, sn_curve: Any,
                          traffic: Any = None,
                          damage_limit: float = DEFAULT_DAMAGE_LIMIT,
                          goodman: Any = None) -> dict[str, Any]:
    """把「显式 S-N 曲线 + 通过次数」接到 ``fatigue_d60.evaluate`` 的结果上。

    默认等幅近似：每个梁端取疲劳荷载模型真跑得到的 ``sigma_delta_MPa``，
    ``n`` = 设计期总通过次数，``D_i = n / N(Δσ_i)``。若 ``state`` 带
    ``spectrum``（由 ``evaluate(..., spectrum=True)`` 产出）且 ``status='ok'``，
    改为按单次通过变幅雨流谱逐档 × 通过次数累计；``spectrum.status='refused'``
    时如实拒绝、不退回等幅近似。若 ``state`` 带 ``fleet``（由
    ``evaluate(..., fleet=[...])`` 产出）且 ``status='ok'``，则按车队混合谱
    逐车型占比叠加累计（``method='fleet_spectrum'``，优先于单次通过谱）；
    ``fleet.status='refused'`` 时如实拒绝、不改走其它近似。返回新的结果字典
    （不原地改入参）；数据源缺失 / 非法时原应力幅口径不变，
    ``miner.status=refused`` 并给中文原因，不补零、不伪造损伤。

    ``goodman`` 给出时（``{"ultimate_MPa": σ_u, "mean_offset_MPa": 常值}``）
    逐档先作 Goodman 平均应力修正（``σ_m`` = 档均值 + 常值，可标量或按
    ``"<单元>.<端>"`` 映射、缺端拒绝），再以 ``Δσ_eq`` 反查 S-N 曲线；
    等幅近似通道无逐档均值，``σ_m`` 只取常值。未给时输出与旧版逐位一致。
    """
    out: dict[str, Any] = dict(state)
    base = {
        "source": SOURCE, "schema": SCHEMA, "status": "refused", "basis": BASIS,
        "curve": None, "traffic": None, "cycles": None, "damage_limit": None,
        "damage": None, "rows": [], "worst": None, "life_factor": None,
        "note": "",
    }
    rows = list(state.get("rows") or [])
    if str(state.get("status")) not in ("ok", "fail", "stress_range_only") or not rows:
        base["note"] = ("基础疲劳应力幅未产出（status="
                        + str(state.get("status")) + "），不计算 Miner 累积损伤。")
        out["miner"] = base
        return out
    try:
        curve = sn_curve if isinstance(sn_curve, SNCurve) else SNCurve.from_dict(sn_curve)
        lim = _positive(damage_limit, "damage_limit")
        if traffic is None:
            raise ValueError(
                "缺通过次数数据源 traffic：请给 {'daily_vehicles','years',...} 或 "
                "{'cycles': N}；实测时程请用 evaluate_history(history, curve)")
        n_total, traffic_info = _resolve_cycles(traffic)
    except (ValueError, TypeError) as exc:
        base["note"] = f"疲劳数据源无效：{exc}"
        out["miner"] = base
        return out
    gm: dict[str, Any] | None = None
    if goodman is not None:
        try:
            gm = goodman_contract(goodman)
        except (ValueError, TypeError) as exc:
            base["note"] = f"平均应力修正（Goodman）契约无效：{exc}"
            out["miner"] = base
            return out

    fleet_state = state.get("fleet")
    use_fleet = isinstance(fleet_state, Mapping)
    if use_fleet and fleet_state.get("status") != "ok":
        base["note"] = "车队混合谱不可用：" + str(fleet_state.get("note") or "")
        out["miner"] = base
        return out
    spec_state = state.get("spectrum")
    if (not use_fleet and isinstance(spec_state, Mapping)
            and spec_state.get("status") == "refused"):
        base["note"] = "变幅谱不可用：" + str(spec_state.get("note") or "")
        out["miner"] = base
        return out
    use_spectrum = (not use_fleet and isinstance(spec_state, Mapping)
                    and spec_state.get("status") == "ok")

    mrows: list[dict[str, Any]] = []
    if use_fleet:
        mrows, fleet_err = _fleet_miner_rows(
            rows, fleet_state, curve, n_total, gm=gm)
        if fleet_err:
            base["note"] = fleet_err
            out["miner"] = base
            return out
    elif use_spectrum:
        mrows, spec_err = _spectrum_miner_rows(
            rows, spec_state, curve, n_total, gm=gm)
        if spec_err:
            base["note"] = spec_err
            out["miner"] = base
            return out
    else:
        for r in rows:
            ds = float(r["sigma_delta_MPa"])
            key = (int(r["elem"]), str(r["end"]))
            sm: float | None = None
            if gm is not None:
                try:
                    sm = _goodman_offset(gm, key)
                    ds_eq = (goodman_equivalent(ds, sm, gm["ultimate_MPa"])
                             if ds > 0.0 else ds)
                except ValueError as exc:
                    base["note"] = (
                        f"E{key[0]}.{key[1]} Goodman 修正失败：{exc}")
                    out["miner"] = base
                    return out
            else:
                ds_eq = ds
            Nf = None if ds_eq <= 0.0 else curve.cycles_to_failure(ds_eq)
            d = 0.0 if (Nf is None or Nf == float("inf") or Nf <= 0.0) else n_total / Nf
            mrow: dict[str, Any] = {
                "elem": r["elem"], "end": r["end"], "delta_sigma_MPa": ds,
                "n": n_total, "N_f": Nf, "damage": d,
            }
            if gm is not None:
                mrow["mean_MPa"] = 0.0
                mrow["mean_total_MPa"] = sm
                mrow["delta_sigma_eq_MPa"] = ds_eq
            mrows.append(mrow)
    D = sum(x["damage"] for x in mrows)
    worst = max(mrows, key=lambda x: x["damage"])
    ok = D <= lim
    w_nf = "—" if worst["N_f"] is None else f"{worst['N_f']:.3e} 次"
    if use_fleet:
        n_types = len(fleet_state.get("types") or [])
        n_bins = sum(len(x.get("bins") or []) for x in mrows)
        method_txt = (f"车队混合谱：{n_types} 车型按占比叠加，"
                      f"每端分档累计共 {n_bins} 档")
    elif use_spectrum:
        n_bins = sum(len(x.get("bins") or []) for x in mrows)
        method_txt = f"变幅雨流谱：每端分档累计共 {n_bins} 档"
    else:
        method_txt = "等幅近似"
    if gm is not None:
        method_txt += (f"；已作 Goodman 平均应力修正（σ_u={gm['ultimate_MPa']:g} "
                       "MPa，Δσ_eq=Δσ·σ_u/(σ_u−max(σ_m,0))）")
    if gm is None:
        tail_txt = "；线弹性应力幅 + 线性损伤，不含平均应力 / 次序效应修正与裂纹扩展，"
    else:
        tail_txt = ("；线弹性应力幅 + Goodman 平均应力修正 + 线性损伤，"
                    "不含次序效应修正与裂纹扩展，")
    miner_state: dict[str, Any] = {
        "source": SOURCE, "schema": SCHEMA, "status": "ok" if ok else "fail",
        "basis": BASIS, "curve": curve.as_dict(), "traffic": traffic_info,
        "cycles": n_total, "damage_limit": lim, "damage": D, "rows": mrows,
        "worst": worst, "life_factor": (lim / D) if D > 0.0 else None,
        "method": ("fleet_spectrum" if use_fleet else
                   ("rainflow_spectrum" if use_spectrum else "equal_amplitude")),
        "note": (
            f"Palmgren-Miner 线性累积损伤 D={D:.4g}（限值 {lim:g}）；最不利 "
            f"E{worst['elem']}.{worst['end']} Δσ={worst['delta_sigma_MPa']:.2f} MPa，"
            f"N_f={w_nf}，通过次数 n={n_total:.3e} 次（{method_txt}）；"
            f"S-N 曲线来源：{curve.source}；"
            + ("满足 D ≤ 限值" if ok else "超出 D > 限值")
            + tail_txt
            + "不构成规范验算通过。"),
    }
    if gm is not None:
        offset_repr = (gm["offset_value"] if gm["scalar"] else
                       {f"{e}.{end}": v for (e, end), v in
                        gm["offset_map"].items()})
        miner_state["goodman"] = {
            "ultimate_MPa": gm["ultimate_MPa"],
            "mean_offset_MPa": offset_repr,
            "formula": GOODMAN_FORMULA,
            "basis": ("Goodman 线性平均应力修正；σ_u 与常值平均应力由使用方显式"
                      "给出、非规范条文规定；σ_m≤0 不折减（保守），σ_m≥σ_u 拒绝"),
        }
    out["miner"] = miner_state

    checks = list(state.get("checks") or [])
    checks.append({
        "name": ("疲劳累积损伤 Palmgren-Miner（显式 S-N 曲线、通过次数与车队混合谱）"
                 if use_fleet else
                 "疲劳累积损伤 Palmgren-Miner（显式 S-N 曲线与通过次数）"),
        "status": miner_state["status"], "basis": BASIS,
        "detail": miner_state["note"],
    })
    out["checks"] = checks
    out["status"] = ("fail" if any(c.get("status") == "fail" for c in checks)
                     else "ok")

    tables = dict(state.get("tables") or {})
    for key, t in list(tables.items()):
        if not isinstance(t, dict):
            continue
        note_t = str(t.get("note", ""))
        if "不含 PSC、钢筋连接细节与 S-N 累积损伤" in note_t:
            tables[key] = {**t, "note": note_t.replace(
                "不含 PSC、钢筋连接细节与 S-N 累积损伤",
                "不含 PSC 与钢筋连接细节；累积损伤见疲劳 Miner 表")}
        elif "钢筋连接细节与 S-N 累积损伤" in note_t:
            # B 类 PSC 应力幅表注（已含 PSC，只去掉「不含…S-N 累积损伤」口径）
            tables[key] = {**t, "note": note_t.replace(
                "钢筋连接细节与 S-N 累积损伤",
                "钢筋连接细节；累积损伤见疲劳 Miner 表")}
        if gm is not None and "不含平均应力修正" in str(tables[key].get("note", "")):
            tables[key] = {**tables[key], "note": str(
                tables[key]["note"]).replace(
                    "不含平均应力修正",
                    "平均应力修正见疲劳 Goodman 修正表")}

    def _row_tag(r: Mapping[str, Any]) -> str:
        if r["damage"] > lim:
            return "过限值"
        if r.get("method") == "fleet_spectrum":
            return (f"{len(r['bins'])} 档（{r.get('vehicles', 0)} 车型）"
                    if r["bins"] else "无变幅循环")
        if "bins" in r:
            return (f"{len(r['bins'])} 档变幅" if r["bins"] else "无变幅循环")
        return "不计损伤" if r["N_f"] is None else "—"

    tables["fatigue_miner_table"] = {
        "title": "疲劳累积损伤 Palmgren-Miner（显式 S-N 曲线 + 通过次数数据源）",
        "headers": ["单元", "端", "Δσ (MPa)", "N_f (次)", "n (次)", "D_i", "说明"],
        "rows": [[
            r["elem"], r["end"], f"{r['delta_sigma_MPa']:.2f}",
            ("—" if r["N_f"] is None else f"{r['N_f']:.3e}"),
            f"{r['n']:.3e}", f"{r['damage']:.3e}", _row_tag(r),
        ] for r in mrows],
        "note": miner_state["note"],
    }
    if use_spectrum:
        tables["fatigue_spectrum_miner_table"] = {
            "title": "疲劳变幅雨流谱逐档 Miner 累积（单次通过谱 × 设计期通过次数）",
            "headers": ["单元", "端", "档", "Δσ (MPa)", "均值 (MPa)",
                        "每次通过 n_pass", "设计期 n", "N_f (次)", "D_i"],
            "rows": [[
                r["elem"], r["end"], i + 1,
                f"{b['delta_sigma_MPa']:.2f}", f"{b['mean_MPa']:.2f}",
                f"{b['n_per_pass']:g}", f"{b['n']:.3e}",
                ("—" if b["N_f"] is None else f"{b['N_f']:.3e}"),
                f"{b['damage']:.3e}",
            ] for r in mrows for i, b in enumerate(r.get("bins") or [])],
            "note": miner_state["note"],
        }
    if use_fleet:
        tables["fatigue_fleet_miner_table"] = {
            "title": ("疲劳累积损伤 Palmgren-Miner 车队混合谱逐车型逐档累计"
                      "（占比 × 设计期通过次数 × 单次通过谱）"),
            "headers": ["车型", "占比", "单元", "端", "Δσ (MPa)", "均值 (MPa)",
                        "每次通过 n_pass", "设计期 n", "N_f (次)", "D_i"],
            "rows": [[
                b.get("vehicle", ""), f"{float(b.get('share', 0.0)):g}",
                r["elem"], r["end"],
                f"{b['delta_sigma_MPa']:.2f}", f"{b['mean_MPa']:.2f}",
                f"{b['n_per_pass']:g}", f"{b['n']:.3e}",
                ("—" if b["N_f"] is None else f"{b['N_f']:.3e}"),
                f"{b['damage']:.3e}",
            ] for r in mrows for b in (r.get("bins") or [])],
            "note": miner_state["note"],
        }
    out["tables"] = tables

    if gm is not None:
        tables["fatigue_goodman_table"] = {
            "title": ("Goodman 平均应力修正逐档对照（σ_m = 档均值 + 常值平均应力）"),
            "headers": ["单元", "端", "Δσ (MPa)", "σ_m档均值 (MPa)",
                        "σ_m常值 (MPa)", "σ_m合计 (MPa)", "σ_u (MPa)",
                        "Δσ_eq (MPa)"],
            "rows": [[
                r["elem"], r["end"],
                f"{b['delta_sigma_MPa']:.2f}",
                f"{float(b.get('mean_MPa', 0.0)):.2f}",
                f"{float(b.get('mean_total_MPa', 0.0)) - float(b.get('mean_MPa', 0.0)):.2f}",
                f"{float(b.get('mean_total_MPa', 0.0)):.2f}",
                f"{gm['ultimate_MPa']:g}",
                f"{float(b['delta_sigma_eq_MPa']):.2f}",
            ] for r in mrows for b in (
                r.get("bins") or [r] if r.get("bins") is not None else [r])],
            "note": (
                f"Goodman 线性修正 {GOODMAN_FORMULA}；σ_u={gm['ultimate_MPa']:g} MPa "
                "与常值平均应力均由使用方显式给出，非规范条文规定；σ_m≤0 不折减"
                "（保守），σ_m≥σ_u 拒绝；等幅近似通道无逐档均值，σ_m 只取常值。"
                "Miner 表 N_f / D_i 由 Δσ_eq 反查 S-N 曲线。"),
        }

    unv = []
    for u in (state.get("unverified") or []):
        if isinstance(u, dict) and u.get("key") == "concrete_fatigue_code_limit":
            u = dict(u)
            u["reason"] = (
                "JTG 3362-2018 未设混凝土疲劳验算专章；已按显式 S-N 曲线"
                f"（{curve.source}）与通过次数作线性 Miner 累积损伤 D={D:.4g}，"
                "非规范条文判定，不作规范合格判定。")
        unv.append(u)
    if unv:
        out["unverified"] = unv
    return out
