"""vehicle_load_2d.py —— 2D 车辆列阵 / 移动荷载 Tracer（opt-in 后处理）。

定位
----
**这里不重算影响线。** 单位荷载影响线由 FEM-Eigen `example_influence.exe`
求出并写到 `<stem>_influence_lane<N>.txt`；本模块按工况 `lane`（默认 1）读取
对应车道曲线，把用户给出的轴重列阵沿里程逐位置扫过去，得到响应包络与
Tracer（位置–响应时程）。

为什么不是改内核
----------------
零污染：车队只作为 `BridgeSpec.moving_load_cases` 的数据位，**不写进 `.dat`**，
既有车道荷载（q/P 布载）与 JTG 组合链逐位不变。没有车队工况时，本模块不读
影响线、不产生结果。

诚实边界
--------
1. 影响线是 2D 逐车道纵向曲线，工况须显式给 `lane`（默认 1，对应内核
   `_influence_lane1.txt`）；横向偏载仍按既有 `Lane3D`/`Lane2D` 系数，
   不是 Midas 式二维影响面；真正的 2D 网格影响面只在内核探针里，未接主链。
2. 逐轴荷载按线性叠加；不考虑车–桥耦合、动力冲击、轴重随速度变化。
3. 响应峰值来自离散步长扫描，步长由用户给定；报告里必须写步长。
4. opt-in `contact_length_m` 为沿行驶方向的轴载接触长度，采用
   Gauss-Legendre 平均影响线（`contact_order` 1~5）；默认 0 仍为点轴载。
   二维线模型没有横向接触宽度，不能冒充三维轮迹面。
5. Midas 车辆/工况可由 ``midas_moving_load_transfer`` 转成线工况；本模块
   不调用 Midas API，数据口径转换不等于已与 Midas 结果逐值对拍。
6. 同一 ``(elem,end)`` 的 FORCE N/M/V 三曲线齐备时，额外输出同一车头位置
   完整状态与线弹性截面应力；单曲线路径不变，不构成规范合格判定。
"""

from __future__ import annotations

import math
import re
from pathlib import Path
from typing import Any, Iterable, Literal, Mapping, Sequence

from pydantic import BaseModel, Field, field_validator, model_validator

from influence_surface_2d import gauss_legendre_rule

SCOPE_NOTE = (
    "车辆列阵为 opt-in 后处理：单位荷载影响线仍由 FEM-Eigen 内核求出，"
    "这里只按用户给定轴重/轴距逐位置线性叠加，给出响应包络与 Tracer。"
    "响应峰值取决于扫描步长；不含车桥耦合、冲击与二维横向影响面，"
    "Midas 移动荷载端点未验证（仅支持数据口径转换，不能写成已与 Midas 对拍）；"
    "默认点轴载，"
    "可用 contact_length_m/contact_order 做沿程接触长度 Gauss-Legendre 平均；"
    "同 elem/end 的 FORCE N/M/V 三曲线齐备时另给同位置完整状态与线弹性应力，"
    "按 lane 读取对应 _influence_lane<N>.txt（默认 1），不构成规范承载力/裂缝合格判定。"
)

_RE_HEADER = re.compile(
    r"^#\s*(DISP|REACTION|FORCE|STRESS)\b(.*)$", re.IGNORECASE)
_RE_KV = re.compile(r"([A-Za-z]\w*)=(\S+)")
_RE_MAXMIN = re.compile(
    r"^#\s*max=(\S+)\s+@s=(\S+)\s+min=(\S+)\s+@s=(\S+)")

_STATE_COMPONENTS = ("N", "My", "Vz")
_FORCE_COMP_MAP = {"N": "N", "M": "My", "V": "Vz"}


class Axle2D(BaseModel):
    """一根轴。``load`` 为轴重 N（正值），``offset`` 为相对车头后方的距离 m。"""

    load: float = Field(gt=0.0)
    offset: float = Field(default=0.0, ge=0.0)


class MovingLoadCase2D(BaseModel):
    """一条车队工况。``label`` 为影响线块标签，如 ``E1_M1`` / ``D3_2``。"""

    name: str
    label: str
    lane: int = Field(default=1, ge=1)
    axles: list[Axle2D] = Field(min_length=1)
    step_m: float = Field(default=0.5, gt=0.0)
    speed_mps: float = Field(default=0.0, ge=0.0)
    direction: str = "FORWARD"
    contact_length_m: float = Field(default=0.0, ge=0.0)
    contact_order: int = Field(default=3, ge=1, le=5)

    @field_validator("direction")
    @classmethod
    def _dir(cls, v: str) -> str:
        d = str(v).strip().upper()
        if d not in ("FORWARD", "BACKWARD"):
            raise ValueError(f"移动方向必须是 FORWARD/BACKWARD，收到 {v!r}")
        return d

    @field_validator("lane", mode="before")
    @classmethod
    def _lane(cls, v: Any) -> Any:
        if isinstance(v, bool):
            raise ValueError("车道号 lane 必须是正整数")
        return v

    @field_validator("contact_length_m")
    @classmethod
    def _contact_len(cls, v: float) -> float:
        x = float(v)
        if not math.isfinite(x) or x < 0.0:
            raise ValueError("轴载接触长度 contact_length_m 必须为非负有限数")
        return x


class MovingLoadLaneGroup2D(BaseModel):
    """多条 2D 车道车辆工况的显式分组（不写 `.dat`）。

    ``mode='independent'`` 各车道独立取纵向最不利车头位置后线性叠加；
    ``mode='synchronous'`` 各车道共用同一车头位置 s、轴列方向/步长/速度一致，
    按完整状态向量线性叠加，不乘隐藏横向分布系数。
    """

    name: str
    label: str
    mode: Literal["independent", "synchronous"] = "independent"
    lanes: list[MovingLoadCase2D] = Field(min_length=2)

    @field_validator("name", "label")
    @classmethod
    def _text(cls, v: str, info):
        text = str(v).strip()
        if not text:
            raise ValueError(f"车道分组 {info.field_name} 不能为空")
        return text

    @model_validator(mode="after")
    def _check(self) -> "MovingLoadLaneGroup2D":
        names = [c.name for c in self.lanes]
        if len(names) != len(set(names)):
            raise ValueError("车道分组内 lane 工况名称重复")
        nums = [int(c.lane) for c in self.lanes]
        if len(nums) != len(set(nums)):
            raise ValueError("车道分组内 lane 车道号必须互不重复")
        if any(c.label != self.label for c in self.lanes):
            raise ValueError(
                f"车道分组各 lane 的影响线标签必须等于分组 label={self.label!r}")
        if self.mode == "synchronous":
            first = self.lanes[0]
            for c in self.lanes[1:]:
                if c.direction != first.direction:
                    raise ValueError("同步车道组各 lane direction 必须一致")
                if not math.isclose(c.step_m, first.step_m,
                                    rel_tol=1e-12, abs_tol=1e-12):
                    raise ValueError("同步车道组各 lane step_m 必须一致")
                if not math.isclose(c.speed_mps, first.speed_mps,
                                    rel_tol=1e-12, abs_tol=1e-12):
                    raise ValueError("同步车道组各 lane speed_mps 必须一致")
        return self


# ---------------------------------------------------------------- 影响线解析


def parse_influence_file(path: str | Path) -> dict[str, dict[str, Any]]:
    """解析 `<stem>_influence_lane1.txt`。

    返回 ``{label: {"kind","meta","s":[...],"eta":[...],"max","min","smax","smin"}}``。
    只认内核写出的 ``s<TAB>eta`` 数值行；注释、空行、表头一律跳过。
    """
    p = Path(path)
    text = p.read_text(encoding="utf-8", errors="replace")
    out: dict[str, dict[str, Any]] = {}
    cur: dict[str, Any] | None = None
    need_xy = False
    for raw in text.splitlines():
        line = raw.strip()
        if not line:
            continue
        m = _RE_HEADER.match(line)
        if m:
            meta = {k: v for k, v in _RE_KV.findall(m.group(2))}
            label = meta.pop("id", None)
            if not label:
                cur = None
                continue
            cur = {"kind": m.group(1).upper(), "meta": meta,
                   "s": [], "eta": [], "max": None, "min": None,
                   "smax": None, "smin": None}
            out[str(label)] = cur
            need_xy = False
            continue
        m = _RE_MAXMIN.match(line)
        if m and cur is not None:
            cur["max"], cur["smax"] = float(m.group(1)), float(m.group(2))
            cur["min"], cur["smin"] = float(m.group(3)), float(m.group(4))
            continue
        if line.lower().startswith("s\t") or line.lower().startswith("s "):
            need_xy = True
            continue
        parts = line.split()
        if len(parts) < 2:
            continue
        try:
            s, eta = float(parts[0]), float(parts[1])
        except ValueError:
            continue
        if cur is None or not need_xy or not math.isfinite(s) or not math.isfinite(eta):
            continue
        cur["s"].append(s)
        cur["eta"].append(eta)
    for label, curve in out.items():
        if not curve["s"]:
            raise ValueError(f"影响线标签 {label} 没有数值点")
        if len(curve["s"]) != len(curve["eta"]):
            raise ValueError(f"影响线标签 {label} 的 s/eta 点数不一致")
    return out


def eta_at(curve: dict[str, Any], s: float) -> float:
    """线性插值；里程以外按零（轮重不在桥上就不产生该响应）。"""
    xs, ys = curve["s"], curve["eta"]
    if s < xs[0] or s > xs[-1]:
        return 0.0
    for i in range(len(xs) - 1):
        if xs[i] <= s <= xs[i + 1]:
            dx = xs[i + 1] - xs[i]
            if dx <= 0.0:
                return ys[i]
            r = (s - xs[i]) / dx
            return ys[i] + r * (ys[i + 1] - ys[i])
    return ys[-1]


def line_patch_average(
    curve: dict[str, Any], s: float, length_m: float = 0.0, order: int = 3,
) -> float:
    """沿 2D 影响线的有限轴载接触长度平均。

    矩形接触区在纵向为 [s-length/2, s+length/2]；使用 order 点
    Gauss-Legendre 积分，里程外按零响应。length_m<=0 时退化为单点
    ``eta_at``，不改变既有移动荷载结果。
    """
    x = float(length_m)
    if not math.isfinite(x) or x < 0.0:
        raise ValueError("轴载接触长度必须为非负有限数")
    if x == 0.0:
        return eta_at(curve, float(s))
    nodes, weights = gauss_legendre_rule(order)
    total = 0.0
    for xi, wi in zip(nodes, weights):
        total += wi * eta_at(curve, float(s) + 0.5 * x * xi)
    return 0.5 * total


# ---------------------------------------------------------------- 车队扫描


def _scan_positions(case: MovingLoadCase2D, lo: float, hi: float) -> list[float]:
    if hi <= lo:
        raise ValueError("影响线里程区间为空")
    n = int(math.floor((hi - lo) / case.step_m)) + 1
    positions = [lo + i * case.step_m for i in range(n)]
    if positions[-1] < hi - 1e-12:
        positions.append(hi)
    return positions


def _curve_response_at(curve: dict[str, Any], case: MovingLoadCase2D,
                       s: float) -> float:
    active_patch = case.contact_length_m > 0.0
    total = 0.0
    for a in case.axles:
        pos = s - float(a.offset) if case.direction == "FORWARD" else s + float(a.offset)
        if active_patch:
            eta = line_patch_average(
                curve, pos, case.contact_length_m, case.contact_order)
        else:
            eta = eta_at(curve, pos)
        total += float(a.load) * eta
    return total


def moving_load_response(curve: dict[str, Any],
                         case: MovingLoadCase2D) -> dict[str, Any]:
    """逐位置扫描车队，返回包络与 Tracer（里程、时间、响应）。"""
    xs = curve["s"]
    lo, hi = xs[0], xs[-1]
    axles: list[tuple[float, float]] = [
        (float(a.load), float(a.offset)) for a in case.axles]
    active_patch = case.contact_length_m > 0.0
    positions = _scan_positions(case, lo, hi)
    tracer: list[list[float]] = []
    best = (0.0, lo)
    worst = (0.0, lo)
    for s in positions:
        total = _curve_response_at(curve, case, s)
        t = s / case.speed_mps if case.speed_mps > 0.0 else 0.0
        tracer.append([s, t, total])
        if total > best[0]:
            best = (total, s)
        if total < worst[0]:
            worst = (total, s)
    out = {
        "name": case.name, "label": case.label, "lane": int(case.lane),
        "direction": case.direction,
        "axles": len(axles), "total_load_N": sum(p for p, _ in axles),
        "step_m": case.step_m, "speed_mps": case.speed_mps,
        "s_lo": lo, "s_hi": hi,
        "max_N": best[0], "s_max": best[1],
        "min_N": worst[0], "s_min": worst[1],
        "tracer": tracer,
        "note": (f"车道 {int(case.lane)}；扫描 {len(tracer)} 个位置，"
                 f"步长 {case.step_m:g} m；"
                 + (f"速度 {case.speed_mps:g} m/s。"
                    if case.speed_mps > 0.0 else "未给速度，Tracer 时间列为 0。")
                 + (f"轴载接触长度 {case.contact_length_m:g} m，"
                    f"{case.contact_order} 点 Gauss-Legendre 平均，里程外零响应。"
                    if active_patch else "")),
    }
    if active_patch:
        out["contact_patch"] = {
            "active": True,
            "length_m": float(case.contact_length_m),
            "order": int(case.contact_order),
            "samples_per_axle": int(case.contact_order),
            "quadrature": "gauss_legendre",
            "outside_influence": "zero_response",
            "note": "沿 2D 影响线的一维接触长度平均，不含横向接触宽度。",
        }
        out["interpolation"] = "gauss_legendre_contact_length_average_on_influence_line"
    return out


def force_state_group(curves: Mapping[str, dict[str, Any]],
                      label: str) -> dict[str, Any] | None:
    """找 ``label`` 所在梁端的完整 FORCE ``N/M/V`` 同截面影响线组。

    只有同一 ``(elem, end)`` 的 N、M、V 三条曲线齐备且里程网格一致时才返回；
    单条曲线模型仍走原标量 Tracer，不因缺少分量而造零值。重复分量显式拒绝。
    """
    primary = curves.get(label)
    if not primary or str(primary.get("kind") or "").upper() != "FORCE":
        return None
    meta = primary.get("meta") or {}
    try:
        elem = int(meta["elem"])
        end = int(meta["end"])
    except (KeyError, TypeError, ValueError):
        return None
    if end not in (1, 2):
        return None
    found: dict[str, tuple[str, dict[str, Any]]] = {}
    for lab, curve in curves.items():
        if str(curve.get("kind") or "").upper() != "FORCE":
            continue
        m = curve.get("meta") or {}
        try:
            ce, cend = int(m["elem"]), int(m["end"])
        except (KeyError, TypeError, ValueError):
            continue
        if ce != elem or cend != end:
            continue
        comp = str(m.get("comp") or m.get("component") or "").upper()
        key = _FORCE_COMP_MAP.get(comp)
        if key is None:
            continue
        if key in found:
            raise ValueError(
                f"单元 {elem} 端 {end} 的 {comp} 影响线重复："
                f"{found[key][0]!r} 与 {lab!r}")
        found[key] = (str(lab), curve)
    if any(k not in found for k in _STATE_COMPONENTS):
        return None
    base_s = [float(x) for x in primary.get("s") or []]
    for key in _STATE_COMPONENTS:
        lab, curve = found[key]
        ss = [float(x) for x in curve.get("s") or []]
        if len(ss) != len(base_s) or any(
                abs(a - b) > 1e-12 * max(1.0, abs(a), abs(b))
                for a, b in zip(base_s, ss)):
            raise ValueError(
                f"单元 {elem} 端 {end} 的完整状态影响线里程网格不一致"
                f"（{lab!r} 与 {label!r}）")
    return {
        "kind": "FORCE", "elem": elem, "end": end,
        "labels": {k: found[k][0] for k in _STATE_COMPONENTS},
        "curves": {k: found[k][1] for k in _STATE_COMPONENTS},
    }


def _extremes(s_positions: list[float], values: list[float]) -> dict[str, float]:
    if not s_positions or len(s_positions) != len(values):
        raise ValueError("位置与响应序列长度不一致或为空")
    i_min = min(range(len(values)), key=lambda i: values[i])
    i_max = max(range(len(values)), key=lambda i: values[i])
    return {
        "min": float(values[i_min]), "min_s": float(s_positions[i_min]),
        "max": float(values[i_max]), "max_s": float(s_positions[i_max]),
    }


def _section_values(section: Any) -> dict[str, float] | None:
    if section is None:
        return None
    if isinstance(section, Mapping):
        getter = lambda key, default=None: section.get(key, default)
    else:
        getter = lambda key, default=None: getattr(section, key, default)
    try:
        A = float(getter("A"))
        WT = float(getter("WT", 0.0) or 0.0)
        WB = float(getter("WB", 0.0) or 0.0)
        AW = float(getter("AW", 0.0) or 0.0)
    except (TypeError, ValueError):
        return None
    vals = (A, WT, WB, AW)
    if not all(math.isfinite(v) for v in vals) or A <= 0.0 or min(WT, WB, AW) < 0.0:
        return None
    return {"A": A, "WT": WT, "WB": WB, "AW": AW}


def moving_load_state_response(
    curves: Mapping[str, dict[str, Any]],
    case: MovingLoadCase2D,
    *,
    section: Any = None,
) -> dict[str, Any] | None:
    """扫描同一梁端完整 N/My/Vz 状态，并可选派生并发线弹性应力。

    当 ``case.label`` 所在 ``(elem,end)`` 的 FORCE ``N/M/V`` 三条影响线齐备时，
    对每个车头位置用完全相同的轴列、方向与接触长度同时计算 N/My/Vz。返回
    ``None`` 表示该目标不是完整状态组，调用方保持原标量结果且不造零值。
    ``section`` 提供 A/WT/WB/AW 时复用 ``live_state_concurrent.to_stress_state``
    算线性应力；不作规范承载力/裂缝合格判定。
    """
    group = force_state_group(curves, case.label)
    if group is None:
        return None
    xs = [float(x) for x in group["curves"]["My"].get("s") or []]
    positions = _scan_positions(case, xs[0], xs[-1])
    arrays: dict[str, list[float]] = {}
    for comp in _STATE_COMPONENTS:
        curve = group["curves"][comp]
        arrays[comp] = [_curve_response_at(curve, case, s) for s in positions]
    tracer = [
        [float(s), arrays["N"][i], arrays["My"][i], arrays["Vz"][i]]
        for i, s in enumerate(positions)
    ]
    times = [s / case.speed_mps if case.speed_mps > 0.0 else 0.0
             for s in positions]
    out: dict[str, Any] = {
        "status": "ok", "components": list(_STATE_COMPONENTS),
        "group": {"kind": group["kind"], "elem": group["elem"],
                  "end": group["end"], "labels": dict(group["labels"])},
        "extremes": {
            comp: _extremes(positions, arrays[comp])
            for comp in _STATE_COMPONENTS
        },
        "tracer": tracer,
        "time_s": times,
        "note": (
            "同一车头位置 s 同时计算 N/My/Vz，不把不同位置的边际极值拼成并发"
            "状态；可按位置直接交给完整状态组合引擎，不构成规范合格判定。"),
    }
    sec = _section_values(section)
    if sec is None:
        out["stress"] = {
            "status": "unavailable", "reason": "no_valid_section",
            "note": "未提供有效 A/WT/WB/AW 截面参数，仅输出完整内力状态。",
        }
        return out
    from load_combination import EffectState
    from live_state_concurrent import to_stress_state
    from types import SimpleNamespace

    sec_obj = SimpleNamespace(**sec)
    stress_states = [
        to_stress_state(
            EffectState(f"{case.name}@s{s:.12g}", {
                "N": row[1], "My": row[2], "Vz": row[3],
            }), sec_obj)
        for s, row in zip(positions, tracer)
    ]
    stress_comps = list(stress_states[0].components)
    stress_arrays = {
        comp: [st.components[comp] for st in stress_states]
        for comp in stress_comps
    }
    out["stress"] = {
        "status": "ok", "source": "live_state_concurrent.to_stress_state",
        "section": sec, "components": stress_comps,
        "extremes": {
            comp: _extremes(positions, stress_arrays[comp])
            for comp in stress_comps
        },
        "tracer": [
            [float(s)] + [stress_arrays[comp][i] for comp in stress_comps]
            for i, s in enumerate(positions)
        ],
        "note": (
            "由同一位置完整 N/My/Vz 按线弹性截面换算上/下缘正应力与有符号"
            "剪应力；不含预应力、徐变、动力与规范承载力/裂缝合格判定。"),
    }
    return out


def moving_load_effect_states(case_result: dict[str, Any], *,
                              stress: bool = False) -> list[Any]:
    """把一条已算 ``state_scan`` 转为 ``load_combination.EffectState`` 列表。

    ``stress=False`` 取完整 ``N/My/Vz``；``stress=True`` 取并发线弹性应力分量，
    要求截面有效且已产出 stress。只读已算结果，不重新扫描或补零。
    """
    from load_combination import EffectState

    scan = case_result.get("state_scan") or {}
    if scan.get("status") != "ok":
        raise ValueError(f"工况 {case_result.get('name', '?')} 无完整状态扫描结果")
    source = scan.get("stress") if stress else scan
    if stress and (not isinstance(source, dict) or source.get("status") != "ok"):
        raise ValueError(f"工况 {case_result.get('name', '?')} 无并发应力结果")
    comps = list(source["components"])
    tracer = list(source["tracer"])
    out: list[Any] = []
    seen: set[str] = set()
    for i, row in enumerate(tracer):
        s = float(row[0])
        sid = f"{case_result['name']}@s{s:.12g}"
        if sid in seen:
            sid = f"{sid}#{i}"
        seen.add(sid)
        out.append(EffectState(sid, {
            comp: float(row[j + 1]) for j, comp in enumerate(comps)
        }))
    return out


def _section_for_element(spec: Any, elem_id: int) -> dict[str, Any] | None:
    """从 2D BridgeSpec 取单元实常数 A/WT/WB/AW，缺失则不猜截面。"""
    elems = getattr(spec, "elements", None) or []
    e = next((x for x in elems if int(getattr(x, "id", -1)) == int(elem_id)), None)
    if e is None:
        return None
    type_id = int(getattr(e, "type_id", -1))
    etypes = (getattr(spec, "elem_types", None)
              or getattr(spec, "etypes", None) or [])
    et = next((x for x in etypes if int(getattr(x, "id", -1)) == type_id), None)
    if et is None:
        return None
    vals = _section_values(et)
    if vals is None:
        return None
    return {**vals, "elem": int(elem_id), "type_id": type_id}


def _group_curve(curves_by_lane: Mapping[int, Mapping[str, dict[str, Any]]],
                 lane: int, label: str, group_name: str) -> dict[str, Any]:
    if int(lane) not in curves_by_lane:
        raise ValueError(f"车道分组 {group_name!r} 缺少 lane {lane} 的影响线")
    curve = curves_by_lane[int(lane)].get(label)
    if curve is None:
        raise ValueError(
            f"车道分组 {group_name!r} 的车道 {lane} 不存在影响线标签 {label!r}")
    return curve


def moving_load_group_response(
    curves_by_lane: Mapping[int, Mapping[str, dict[str, Any]]],
    group: MovingLoadLaneGroup2D | Mapping[str, Any],
    *, spec: Any = None,
) -> dict[str, Any]:
    """扫描 2D 多车道车辆分组：独立纵向包络或同一车头同步叠加。"""
    obj = (group if isinstance(group, MovingLoadLaneGroup2D)
           else MovingLoadLaneGroup2D.model_validate(group))
    lane_items: list[dict[str, Any]] = []
    for c in obj.lanes:
        curve = _group_curve(curves_by_lane, c.lane, c.label, obj.name)
        lane_items.append(moving_load_response(curve, c))
    total_load = sum(float(i["total_load_N"]) for i in lane_items)
    axles = sum(int(i["axles"]) for i in lane_items)
    lane_meta = []
    for c, item in zip(obj.lanes, lane_items):
        rec = {
            "name": c.name, "lane": int(c.lane),
            "direction": item["direction"], "axles": item["axles"],
            "total_load_N": item["total_load_N"],
            "step_m": item["step_m"], "speed_mps": item["speed_mps"],
            "max_N": item["max_N"], "s_max": item["s_max"],
            "min_N": item["min_N"], "s_min": item["s_min"],
            "tracer": item["tracer"],
        }
        if item.get("contact_patch"):
            rec["contact_patch"] = item["contact_patch"]
        lane_meta.append(rec)
    if obj.mode == "independent":
        max_total = sum(float(i["max_N"]) for i in lane_items)
        min_total = sum(float(i["min_N"]) for i in lane_items)
        return {
            "status": "ok", "name": obj.name, "label": obj.label,
            "mode": "independent_longitudinal_lanes",
            "simultaneous_positions": False, "n_lanes": len(lane_items),
            "axles": axles, "total_load_N": total_load,
            "max_N": max_total, "min_N": min_total,
            "lanes": lane_meta,
            "max_controls": [
                {"lane": c.lane, "case": c.name, "s": item["s_max"],
                 "value": item["max_N"]}
                for c, item in zip(obj.lanes, lane_items)],
            "min_controls": [
                {"lane": c.lane, "case": c.name, "s": item["s_min"],
                 "value": item["min_N"]}
                for c, item in zip(obj.lanes, lane_items)],
            "note": (
                "各车道在各自 2D 影响线上独立扫描取纵向最不利车头位置后线性相加；"
                "不是同一车头位置同步车队，也不保证不同响应分量并发；"
                "不乘隐藏横向分布系数。"),
        }
    # 同步：必须共用相同纵向车头位置；先校验曲线扫描位置一致。
    base = lane_items[0]
    positions = [float(r[0]) for r in base["tracer"]]
    for i, item in enumerate(lane_items[1:], start=1):
        tr = item["tracer"]
        if len(tr) != len(positions):
            raise ValueError(
                f"同步车道组 {obj.name!r} 第 {i + 1} 条车道纵向点数不一致")
        for a, b in zip(positions, [float(r[0]) for r in tr]):
            if not math.isclose(a, b, rel_tol=1e-12, abs_tol=1e-12):
                raise ValueError(
                    f"同步车道组 {obj.name!r} 第 {i + 1} 条车道纵向扫描位置"
                    "与首车道不一致")
    totals = [sum(float(item["tracer"][i][2]) for item in lane_items)
              for i in range(len(positions))]
    ext = _extremes(positions, totals)
    i_min = totals.index(ext["min"])
    i_max = totals.index(ext["max"])
    tracer = [
        [positions[i], float(base["tracer"][i][1]), totals[i]]
        for i in range(len(positions))
    ]
    out: dict[str, Any] = {
        "status": "ok", "name": obj.name, "label": obj.label,
        "mode": "synchronous_convoy", "simultaneous_positions": True,
        "n_lanes": len(lane_items), "axles": axles,
        "total_load_N": total_load,
        "direction": base["direction"], "step_m": base["step_m"],
        "speed_mps": base["speed_mps"], "s_lo": positions[0],
        "s_hi": positions[-1],
        "max_N": ext["max"], "s_max": ext["max_s"],
        "min_N": ext["min"], "s_min": ext["min_s"],
        "lanes": lane_meta, "tracer": tracer,
        "max_controls": [
            {"lane": c.lane, "case": c.name, "s": ext["max_s"],
             "value": float(item["tracer"][i_max][2])}
            for c, item in zip(obj.lanes, lane_items)],
        "min_controls": [
            {"lane": c.lane, "case": c.name, "s": ext["min_s"],
             "value": float(item["tracer"][i_min][2])}
            for c, item in zip(obj.lanes, lane_items)],
        "note": (
            "各车道共用同一纵向车头位置 s 叠加轴载响应，不乘隐藏横向分布"
            "系数；同步组不做独立纵向最不利叠加；不含车桥耦合或规范合格判定。"),
    }
    if any(item.get("contact_patch") for item in lane_items):
        out["contact_patch"] = {
            "active": True,
            "lanes": [item.get("contact_patch") for item in lane_items],
            "note": "逐车道接触长度口径见 lanes；各车道在同一 s 下分别积分。",
        }
    # 同步组内全部车道都有完整 N/My/Vz 时才输出跨车道并发状态。
    states: list[tuple[MovingLoadCase2D, dict[str, Any]]] = []
    for c in obj.lanes:
        curves = curves_by_lane[int(c.lane)]
        grp = force_state_group(curves, c.label)
        if grp is None:
            states = []
            break
        sec = _section_for_element(spec, grp["elem"]) if spec is not None else None
        st = moving_load_state_response(curves, c, section=sec)
        if st is None or len(st["tracer"]) != len(positions):
            states = []
            break
        aligned = all(
            math.isclose(a, float(row[0]), rel_tol=1e-12, abs_tol=1e-12)
            for a, row in zip(positions, st["tracer"]))
        if not aligned:
            states = []
            break
        states.append((c, st))
    if states and len(states) == len(obj.lanes):
        first_g = states[0][1]["group"]
        same_target = all(
            st["group"]["elem"] == first_g["elem"]
            and st["group"]["end"] == first_g["end"]
            for _, st in states)
        if same_target:
            arrays = {
                comp: [sum(float(st["tracer"][i][j + 1])
                           for _, st in states)
                       for i in range(len(positions))]
                for j, comp in enumerate(_STATE_COMPONENTS)
            }
            st_tracer = [
                [positions[i]] + [arrays[comp][i] for comp in _STATE_COMPONENTS]
                for i in range(len(positions))]
            out["state_scan"] = {
                "status": "ok", "components": list(_STATE_COMPONENTS),
                "group": {
                    "kind": "SYNCHRONOUS_LANES", "elem": first_g["elem"],
                    "end": first_g["end"],
                    "lanes": [int(c.lane) for c, _ in states],
                    "lane_groups": {str(c.lane): st["group"]
                                    for c, st in states},
                },
                "extremes": {
                    comp: _extremes(positions, arrays[comp])
                    for comp in _STATE_COMPONENTS},
                "tracer": st_tracer,
                "time_s": [float(row[1]) for row in tracer],
                "note": (
                    "同一车头 s 下各车道完整 N/My/Vz 状态向量相加，不把不同"
                    "位置或不同车道边际极值拼成角点；可交完整状态组合引擎。"),
            }
            s_states = [st.get("stress") for _, st in states]
            if all(isinstance(s, dict) and s.get("status") == "ok"
                   for s in s_states):
                comps = list(s_states[0]["components"])
                if all(list(s["components"]) == comps for s in s_states):
                    s_arrays = {
                        comp: [sum(float(s["tracer"][i][j + 1]) for s in s_states)
                               for i in range(len(positions))]
                        for j, comp in enumerate(comps)
                    }
                    out["state_scan"]["stress"] = {
                        "status": "ok",
                        "source": s_states[0].get("source", ""),
                        "section": dict(s_states[0].get("section") or {}),
                        "components": comps,
                        "extremes": {
                            comp: _extremes(positions, s_arrays[comp])
                            for comp in comps},
                        "tracer": [
                            [positions[i]] + [s_arrays[comp][i] for comp in comps]
                            for i in range(len(positions))],
                        "note": (
                            "各车道同一位置线弹性应力分量相加；适用前提为同截面/"
                            "同材料线性叠加，不含预应力、动力或规范合格判定。"),
                    }
                else:
                    out["state_scan"]["stress"] = {
                        "status": "unavailable",
                        "reason": "lane_stress_components_mismatch",
                    }
            else:
                out["state_scan"]["stress"] = {
                    "status": "unavailable", "reason": "lane_stress_not_all_ok",
                }
    return out


def _lane_mileage_nodes(spec: Any, lane_id: int) -> tuple[list[tuple[int, float]], str]:
    """返回 2D 车道节点按里程排序的 ``[(node_id, mileage_m)]`` 与加载方向。"""
    lanes = getattr(spec, "lanes", None) or []
    if not 1 <= int(lane_id) <= len(lanes):
        raise ValueError(
            f"模型没有 lane {lane_id} 的车道定义（共 {len(lanes)} 条）")
    lane = lanes[int(lane_id) - 1]
    ids = [int(n) for n in (getattr(lane, "nodes", None) or [])]
    if len(ids) < 2:
        raise ValueError(f"lane {lane_id} 至少需要两个节点才能分配静力荷载")
    node_xy: dict[int, tuple[float, float]] = {}
    for n in (getattr(spec, "nodes", None) or []):
        try:
            node_xy[int(n.id)] = (float(n.x), float(n.y))
        except (AttributeError, TypeError, ValueError):
            continue
    missing = [n for n in ids if n not in node_xy]
    if missing:
        raise ValueError(f"lane {lane_id} 引用了不存在的节点：{missing[:3]}")
    out: list[tuple[int, float]] = [(ids[0], 0.0)]
    for a, b in zip(ids, ids[1:]):
        xa, ya = node_xy[a]
        xb, yb = node_xy[b]
        seg = math.hypot(xb - xa, yb - ya)
        if not math.isfinite(seg) or seg <= 0.0:
            raise ValueError(f"lane {lane_id} 的节点 {a}→{b} 长度非正")
        out.append((b, out[-1][1] + seg))
    direction = str(getattr(lane, "dir", "GY") or "GY").upper()
    return out, direction


def _distribute_lane_point(
    lane_nodes: Sequence[tuple[int, float]], pos: float, load: float,
    dof: int, acc: dict[tuple[int, int], float],
) -> None:
    if not lane_nodes:
        return
    miles = [m for _, m in lane_nodes]
    if pos < miles[0] - 1e-9 or pos > miles[-1] + 1e-9:
        return
    pos = min(max(float(pos), miles[0]), miles[-1])
    i = 0
    while i < len(miles) - 2 and miles[i + 1] < pos:
        i += 1
    m0, m1 = miles[i], miles[i + 1]
    r = (pos - m0) / (m1 - m0) if m1 > m0 else 0.0
    n0, n1 = lane_nodes[i][0], lane_nodes[i + 1][0]
    acc[(n0, dof)] = acc.get((n0, dof), 0.0) + float(load) * (1.0 - r)
    acc[(n1, dof)] = acc.get((n1, dof), 0.0) + float(load) * r


def moving_load_nodal_loads(
    spec: Any, case: MovingLoadCase2D | Mapping[str, Any], *,
    head_s: float, dof: int | None = None,
) -> dict[str, Any]:
    """把 2D 控制车头位置的实际轴载分配到车道节点，作为静力接口荷载。

    沿车道节点里程用线性形函数分配；接触长度启用时按 Gauss-Legendre 积分点
    逐点分配，车道范围外轴载计为未分配。对分段线性 2D 影响线，节点荷载加权
    响应与原轴载扫描严格同值。
    """
    obj = (case if isinstance(case, MovingLoadCase2D)
           else MovingLoadCase2D.model_validate(case))
    if not math.isfinite(float(head_s)):
        raise ValueError("控制车头 head_s 必须为有限数")
    lane_nodes, lane_dir = _lane_mileage_nodes(spec, int(obj.lane))
    if dof is None:
        chosen_dof = {"GX": 1, "GY": 2}.get(lane_dir, 2)
    else:
        if isinstance(dof, bool) or not isinstance(dof, int) or dof not in (1, 2, 3):
            raise ValueError("2D 静力节点荷载 dof 必须是 1/2/3")
        chosen_dof = dof
    active_patch = obj.contact_length_m > 0.0
    nodes_q, weights_q = (gauss_legendre_rule(obj.contact_order)
                          if active_patch else ((0.0,), (2.0,)))
    acc: dict[tuple[int, int], float] = {}
    total = 0.0
    for axle in obj.axles:
        total += float(axle.load)
        base_s = (float(head_s) - float(axle.offset)
                  if obj.direction == "FORWARD"
                  else float(head_s) + float(axle.offset))
        if active_patch:
            for xi, wi in zip(nodes_q, weights_q):
                pos = base_s + 0.5 * obj.contact_length_m * xi
                _distribute_lane_point(
                    lane_nodes, pos, float(axle.load) * wi * 0.5,
                    chosen_dof, acc)
        else:
            _distribute_lane_point(
                lane_nodes, base_s, float(axle.load), chosen_dof, acc)
    loads = [[int(n), int(d), float(f)]
             for (n, d), f in sorted(acc.items()) if abs(f) > 1e-12]
    assigned = sum(row[2] for row in loads)
    out: dict[str, Any] = {
        "status": "ok", "case": obj.name, "lane": int(obj.lane),
        "direction": obj.direction, "head_s_m": float(head_s),
        "dof": int(chosen_dof), "axles": len(obj.axles),
        "total_wheel_load_N": total, "assigned_load_N": assigned,
        "outside_load_N": max(0.0, total - assigned),
        "nodes_loaded": len({row[0] for row in loads}), "loads": loads,
        "note": (
            "按 2D 车道节点里程线性形函数分配轴载；车道外轴载计为未分配。"
            "对分段线性 2D 影响线响应与原扫描同值；仅静力接口，不含规范判定。"),
    }
    if active_patch:
        out["contact_patch"] = {
            "active": True, "length_m": float(obj.contact_length_m),
            "order": int(obj.contact_order),
            "samples_per_axle": int(obj.contact_order),
            "quadrature": "gauss_legendre",
        }
    return out


def _merge_group_static_loads(
    records: Sequence[dict[str, Any]], *, name: str, head_s: float,
    lane_label: str,
) -> dict[str, Any]:
    acc: dict[tuple[int, int], float] = {}
    total = assigned = outside = 0.0
    dofs: set[int] = set()
    for rec in records:
        if rec.get("status") != "ok":
            return {"status": "error", "case": name,
                    "error": str(rec.get("error") or "分组内静力分配失败")}
        total += float(rec.get("total_wheel_load_N") or 0.0)
        assigned += float(rec.get("assigned_load_N") or 0.0)
        outside += float(rec.get("outside_load_N") or 0.0)
        for node, dof, force in rec.get("loads") or []:
            key = (int(node), int(dof))
            acc[key] = acc.get(key, 0.0) + float(force)
            dofs.add(int(dof))
    loads = [[n, d, float(f)] for (n, d), f in sorted(acc.items())
             if abs(f) > 1e-12]
    dof_val: Any = next(iter(dofs)) if len(dofs) == 1 else sorted(dofs)
    return {
        "status": "ok", "case": name, "lane_group": lane_label,
        "head_s_m": float(head_s), "dof": dof_val,
        "axles": sum(int(r.get("axles") or 0) for r in records),
        "total_wheel_load_N": total, "assigned_load_N": assigned,
        "outside_load_N": outside,
        "nodes_loaded": len({row[0] for row in loads}), "loads": loads,
        "note": (
            "同步多车道分组各车道按自身节点里程线性分配后叠加为静力接口荷载；"
            "对分段线性影响线，分组加权响应与原扫描同值。"),
    }


def apply_vehicle_cases(spec: Any, res: Any, out_dir: str | Path) -> Any:
    """模型声明了车队工况/车道分组时，按 ``lane`` 读取影响线并挂 ``res.moving_load``。

    每条工况默认读 ``<stem>_influence_lane1.txt``，``lane=N`` 读
    ``<stem>_influence_laneN.txt``。任一引用车道文件缺失 / 标签不存在时显式写
    status=skipped 与 diagnostic，
    不摆一张空表，也不冒充 Midas 移动荷载已验证。
    """
    cases = list(getattr(spec, "moving_load_cases", []) or [])
    raw_groups = list(getattr(spec, "moving_load_groups", []) or [])
    groups = [g if isinstance(g, MovingLoadLaneGroup2D)
              else MovingLoadLaneGroup2D.model_validate(g) for g in raw_groups]
    if not cases and not groups:
        return res
    stem = Path(getattr(res, "dat_path", "") or "").stem
    if not stem:
        stem = "model"
    needed_set = {int(getattr(c, "lane", 1)) for c in cases}
    for g in groups:
        needed_set.update(int(c.lane) for c in g.lanes)
    needed = sorted(needed_set)
    paths = {lane: Path(out_dir) / f"{stem}_influence_lane{lane}.txt"
             for lane in needed}
    missing = [lane for lane in needed if not paths[lane].is_file()]
    if missing:
        detail = str(paths[missing[0]])
        if len(needed) == 1 and not groups:
            res.moving_load = {
                "status": "skipped", "reason": "no_influence_file",
                "detail": detail, "lane": missing[0],
            }
            res.diagnostics.append(
                f"车辆列阵工况已声明，但未找到车道 {missing[0]} 的内核影响线文件 "
                + detail + "；未生成车队包络/Tracer。")
        else:
            res.moving_load = {
                "status": "skipped", "reason": "missing_lane_influence",
                "detail": detail, "missing_lanes": missing,
                "missing_files": [str(paths[l]) for l in missing],
            }
            res.diagnostics.append(
                "车辆列阵工况引用的车道影响线文件缺失："
                + "、".join(f"lane {l}（{paths[l]}）" for l in missing)
                + "；未生成部分车队包络/Tracer。")
        return res
    curves_by_lane = {lane: parse_influence_file(paths[lane])
                      for lane in needed}
    results: list[dict[str, Any]] = []
    for c in cases:
        lane = int(getattr(c, "lane", 1))
        curves = curves_by_lane[lane]
        curve = curves.get(c.label)
        if curve is None:
            raise ValueError(
                f"车队工况 {c.name!r}（车道 {lane}）引用了不存在的影响线标签 "
                f"{c.label!r}；可用标签：{', '.join(sorted(curves))}")
        item = moving_load_response(curve, c)
        group = force_state_group(curves, c.label)
        if group is not None:
            sec = _section_for_element(spec, group["elem"])
            state = moving_load_state_response(curves, c, section=sec)
            if state is not None:
                state["lane"] = lane
                if sec is not None:
                    state["section_ref"] = {
                        "elem": sec["elem"], "type_id": sec["type_id"],
                    }
                item["state_scan"] = state
        static: dict[str, Any] = {}
        for side, hs, ctrl in (
            ("max", item["s_max"], item["max_N"]),
            ("min", item["s_min"], item["min_N"]),
        ):
            try:
                static[side] = moving_load_nodal_loads(spec, c, head_s=hs)
            except Exception as exc:                   # noqa: BLE001
                static[side] = {"status": "error", "error": str(exc)}
            else:
                if static[side].get("status") == "ok":
                    static[side]["control_response_N"] = float(ctrl)
        item["equivalent_static_loads"] = static
        results.append(item)
    group_results: list[dict[str, Any]] = []
    for g in groups:
        item = moving_load_group_response(curves_by_lane, g, spec=spec)
        if g.mode == "synchronous":
            static_g: dict[str, Any] = {}
            lane_label = "+".join(str(c.lane) for c in g.lanes)
            for side, hs, ctrl in (
                ("max", item["s_max"], item["max_N"]),
                ("min", item["s_min"], item["min_N"]),
            ):
                recs: list[dict[str, Any]] = []
                for lc in g.lanes:
                    try:
                        recs.append(moving_load_nodal_loads(spec, lc, head_s=hs))
                    except Exception as exc:           # noqa: BLE001
                        recs.append({"status": "error", "error": str(exc)})
                static_g[side] = _merge_group_static_loads(
                    recs, name=g.name, head_s=hs, lane_label=lane_label)
                if static_g[side].get("status") == "ok":
                    static_g[side]["control_response_N"] = float(ctrl)
            item["equivalent_static_loads"] = static_g
        group_results.append(item)
    res.moving_load = {
        "status": "ok", "source": str(paths[needed[0]]),
        "sources": {str(lane): str(paths[lane]) for lane in needed},
        "lanes": needed, "cases": results,
    }
    if group_results:
        res.moving_load["groups"] = group_results
    res.diagnostics.append(SCOPE_NOTE)
    return res


def validate_moving_load(moving: dict[str, Any]) -> list[str]:
    """数据自检。空列表 = 数据自洽，不是移动荷载设计合格判定。"""
    if not moving:
        return []
    if moving.get("status") == "skipped":
        return ["车队工况已声明但未计算：" + str(moving.get("detail") or "影响线缺失")]
    out: list[str] = []
    for c in moving.get("cases") or []:
        name = str(c.get("name") or "未命名")
        lane = c.get("lane", 1)
        if isinstance(lane, bool) or not isinstance(lane, int) or lane < 1:
            out.append(f"工况 {name} 的车道号 lane 必须是正整数")
        for key in ("max_N", "min_N"):
            if not math.isfinite(float(c.get(key) or 0.0)):
                out.append(f"工况 {name} 的 {key} 非有限值")
        _validate_static_loads(
            f"工况 {name}", c.get("equivalent_static_loads"), out)
        tr = c.get("tracer") or []
        if len(tr) < 2:
            out.append(f"工况 {name} 的 Tracer 点数不足 2")
            continue
        if tr[-1][0] <= tr[0][0]:
            out.append(f"工况 {name} 的 Tracer 里程非递增")
        state = c.get("state_scan")
        if state is None:
            continue
        if not isinstance(state, dict) or state.get("status") != "ok":
            out.append(f"工况 {name} 的完整状态扫描结构无效")
            continue
        comps = state.get("components")
        if comps != list(_STATE_COMPONENTS):
            out.append(f"工况 {name} 的完整状态分量必须为 N/My/Vz")
            continue
        st_tr = state.get("tracer") or []
        if len(st_tr) != len(tr):
            out.append(f"工况 {name} 的完整状态 Tracer 点数与标量 Tracer 不一致")
            continue
        bad = False
        prev_s = -math.inf
        for row in st_tr:
            if (not isinstance(row, list) or len(row) != 4
                    or any(not isinstance(v, (int, float)) or not math.isfinite(float(v))
                           for v in row)
                    or float(row[0]) <= prev_s):
                bad = True
                break
            prev_s = float(row[0])
        if bad:
            out.append(f"工况 {name} 的完整状态 Tracer 含非有限值或里程非递增")
        ext = state.get("extremes") or {}
        for comp in _STATE_COMPONENTS:
            e = ext.get(comp) if isinstance(ext, dict) else None
            if not isinstance(e, dict) or any(
                    not isinstance(e.get(k), (int, float))
                    or not math.isfinite(float(e.get(k)))
                    for k in ("min", "min_s", "max", "max_s")):
                out.append(f"工况 {name} 的完整状态极值 {comp} 缺失或非有限")
        stress = state.get("stress")
        if isinstance(stress, dict) and stress.get("status") == "ok":
            scomps = stress.get("components") or []
            s_tr = stress.get("tracer") or []
            if not scomps or len(s_tr) != len(st_tr):
                out.append(f"工况 {name} 的并发应力分量/点数无效")
            elif any(
                    not isinstance(row, list) or len(row) != 1 + len(scomps)
                    or any(not isinstance(v, (int, float))
                           or not math.isfinite(float(v)) for v in row)
                    for row in s_tr):
                out.append(f"工况 {name} 的并发应力 Tracer 含非有限值")
            else:
                sx = stress.get("extremes") or {}
                for comp in scomps:
                    e = sx.get(comp) if isinstance(sx, dict) else None
                    if not isinstance(e, dict) or any(
                            not isinstance(e.get(k), (int, float))
                            or not math.isfinite(float(e.get(k)))
                            for k in ("min", "min_s", "max", "max_s")):
                        out.append(f"工况 {name} 的并发应力极值 {comp} 无效")
    for g in moving.get("groups") or []:
        name = str(g.get("name") or "未命名分组")
        for key in ("max_N", "min_N"):
            if not math.isfinite(float(g.get(key) or 0.0)):
                out.append(f"车道分组 {name} 的 {key} 非有限值")
        _validate_static_loads(
            f"车道分组 {name}", g.get("equivalent_static_loads"), out)
        mode = str(g.get("mode") or "")
        tr = g.get("tracer") or []
        if mode == "independent_longitudinal_lanes" and not tr:
            lane_trs = [l.get("tracer") or [] for l in (g.get("lanes") or [])]
            if len(lane_trs) < 2 or any(
                    len(lt) < 2 or any(lt[i + 1][0] <= lt[i][0]
                                       for i in range(len(lt) - 1))
                    for lt in lane_trs):
                out.append(f"车道分组 {name} 的逐车道 Tracer 无效")
        else:
            if len(tr) < 2 or any(
                    not isinstance(r, list) or len(r) < 3
                    or any(not math.isfinite(float(v)) for v in r[:3])
                    for r in tr):
                out.append(f"车道分组 {name} 的 Tracer 无效或点数不足 2")
                continue
            if any(tr[i + 1][0] <= tr[i][0] for i in range(len(tr) - 1)):
                out.append(f"车道分组 {name} 的 Tracer 里程非递增")
        if mode == "independent_longitudinal_lanes":
            if g.get("simultaneous_positions") is not False:
                out.append(f"车道分组 {name} 独立叠加必须标记 simultaneous_positions=False")
        elif mode == "synchronous_convoy":
            if g.get("simultaneous_positions") is not True:
                out.append(f"车道分组 {name} 同步车队必须标记 simultaneous_positions=True")
        else:
            out.append(f"车道分组 {name} 的模式 {mode!r} 非法")
        lanes = g.get("lanes") or []
        if len(lanes) < 2 or any(
                not math.isfinite(float(l.get("max_N") or 0.0)) or
                not math.isfinite(float(l.get("min_N") or 0.0)) for l in lanes):
            out.append(f"车道分组 {name} 的逐车道结果不足 2 条或含非有限值")
        state = g.get("state_scan")
        if state is None:
            continue
        if not isinstance(state, dict) or state.get("status") != "ok" \
                or state.get("components") != list(_STATE_COMPONENTS):
            out.append(f"车道分组 {name} 的完整状态扫描结构无效")
            continue
        st_tr = state.get("tracer") or []
        if len(st_tr) != len(tr) or any(
                not isinstance(row, list) or len(row) != 4
                or any(not isinstance(v, (int, float))
                       or not math.isfinite(float(v)) for v in row)
                for row in st_tr):
            out.append(f"车道分组 {name} 的完整状态 Tracer 无效")
            continue
        stress = state.get("stress")
        if isinstance(stress, dict) and stress.get("status") == "ok":
            sc = stress.get("components") or []
            sr = stress.get("tracer") or []
            if not sc or len(sr) != len(st_tr) or any(
                    not isinstance(row, list) or len(row) != 1 + len(sc)
                    or any(not isinstance(v, (int, float))
                           or not math.isfinite(float(v)) for v in row)
                    for row in sr):
                out.append(f"车道分组 {name} 的并发应力 Tracer 无效")
    return out


def _validate_static_loads(label: str, raw: Any, out: list[str]) -> None:
    if not isinstance(raw, dict):
        return
    for side in ("max", "min"):
        rec = raw.get(side)
        if rec is None:
            continue
        if not isinstance(rec, dict) or rec.get("status") != "ok":
            out.append(f"{label} 的 {side} 等效静力节点荷载无效")
            continue
        for key in ("head_s_m", "total_wheel_load_N", "assigned_load_N",
                    "outside_load_N"):
            if (not isinstance(rec.get(key), (int, float))
                    or not math.isfinite(float(rec.get(key)))):
                out.append(f"{label} 的 {side} 静力荷载字段 {key} 非有限")
        loads = rec.get("loads") or []
        if any(not isinstance(r, list) or len(r) != 3
               or any(not isinstance(v, (int, float)) or not math.isfinite(float(v))
                      for v in r) for r in loads):
            out.append(f"{label} 的 {side} 静力节点荷载明细含非有限值")
            continue
        if int(rec.get("nodes_loaded") or 0) != len({int(r[0]) for r in loads}):
            out.append(f"{label} 的 {side} 静力荷载 nodes_loaded 与明细不一致")


# ---------------------------------------------------------------- 报告表


def _fmt(v: float, n: int = 2) -> str:
    return f"{float(v):,.{n}f}"


def _append_state_rows(rows: list[list[Any]], name: str, lane_label: str,
                       st: dict[str, Any]) -> None:
    if st.get("status") != "ok":
        return
    grp = st.get("group") or {}
    loc = f"E{grp.get('elem', '?')}·端{grp.get('end', '?')}"
    for comp, label, unit, scale in (
        ("N", "轴力 N", "kN", 1e3),
        ("My", "弯矩 My", "kN·m", 1e3),
        ("Vz", "剪力 Vz", "kN", 1e3),
    ):
        e = (st.get("extremes") or {}).get(comp) or {}
        rows.append([
            name, lane_label, f"{label}（{loc}）", unit,
            _fmt(e["min"] / scale, 3), _fmt(e["min_s"], 2),
            _fmt(e["max"] / scale, 3), _fmt(e["max_s"], 2),
            "同一车头位置同时计算 N/My/Vz",
        ])
    stress = st.get("stress") or {}
    if stress.get("status") != "ok":
        return
    smap = {
        "sigma_top_pa": ("上缘正应力 σtop", 1e6, "MPa"),
        "sigma_bot_pa": ("下缘正应力 σbot", 1e6, "MPa"),
        "sigma_axial_pa": ("轴向正应力 σa", 1e6, "MPa"),
        "signed_shear_pa": ("有符号剪应力 τ", 1e6, "MPa"),
    }
    for comp in stress.get("components") or []:
        label, scale, unit = smap.get(comp, (comp, 1.0, "Pa"))
        e = (stress.get("extremes") or {}).get(comp) or {}
        rows.append([
            name, lane_label, f"{label}（{loc}）", unit,
            _fmt(e["min"] / scale, 4), _fmt(e["min_s"], 2),
            _fmt(e["max"] / scale, 4), _fmt(e["max_s"], 2),
            "由同位置 N/My/Vz 线弹性换算",
        ])


def moving_load_tables(moving: dict[str, Any]) -> dict[str, dict[str, Any]]:
    """只在真有车队结果时给表；缺影响线时不摆空表。"""
    cases = moving.get("cases") or []
    groups = moving.get("groups") or []
    if not cases and not groups:
        return {}
    summary: list[list[Any]] = []
    tracer: list[list[Any]] = []
    state_rows: list[list[Any]] = []
    group_rows: list[list[Any]] = []
    group_tracer: list[list[Any]] = []
    static_summary: list[list[Any]] = []
    static_detail: list[list[Any]] = []

    def _collect_static(name: str, lane_label: str, raw: Any) -> None:
        if not isinstance(raw, dict):
            return
        for side, side_label in (("max", "最大控制"), ("min", "最小控制")):
            rec = raw.get(side) or {}
            if not isinstance(rec, dict) or rec.get("status") != "ok":
                continue
            dof = rec.get("dof", "")
            dof_txt = (",".join(str(x) for x in dof)
                       if isinstance(dof, (list, tuple)) else str(dof))
            static_summary.append([
                name, lane_label, side_label, _fmt(rec.get("head_s_m", 0.0), 3),
                dof_txt, _fmt(rec.get("total_wheel_load_N", 0.0), 1),
                _fmt(rec.get("assigned_load_N", 0.0), 1),
                _fmt(rec.get("outside_load_N", 0.0), 1),
                int(rec.get("nodes_loaded") or 0),
            ])
            for node, d, force in rec.get("loads") or []:
                static_detail.append([
                    name, lane_label, side_label, int(node), int(d),
                    _fmt(force, 1),
                ])
    for c in cases:
        lane = int(c.get("lane", 1))
        summary.append([
            c["name"], c["label"], c["direction"], c["axles"],
            _fmt(c["total_load_N"] / 1e3, 1), _fmt(c["step_m"], 3),
            c["speed_mps"] or "—", _fmt(c["max_N"] / 1e3, 1),
            _fmt(c["s_max"], 2), _fmt(c["min_N"] / 1e3, 1),
            _fmt(c["s_min"], 2), c["note"],
        ])
        for s, t, r in c["tracer"]:
            tracer.append([c["name"], _fmt(s, 3),
                           _fmt(t, 3) if c["speed_mps"] > 0 else "—",
                           _fmt(r / 1e3, 3)])
        st = c.get("state_scan") or {}
        _append_state_rows(state_rows, c["name"], str(lane), st)
        _collect_static(c["name"], str(lane), c.get("equivalent_static_loads"))
    for g in groups:
        mode_label = ("同步并排" if g.get("mode") == "synchronous_convoy"
                      else "独立纵向叠加")
        sync = g.get("mode") == "synchronous_convoy"
        group_rows.append([
            g["name"], "合计", mode_label, g.get("n_lanes", len(g.get("lanes") or [])),
            _fmt(g["total_load_N"] / 1e3, 1), _fmt(g["max_N"] / 1e3, 1),
            _fmt(g["s_max"], 2) if sync else "独立",
            _fmt(g["min_N"] / 1e3, 1),
            _fmt(g["s_min"], 2) if sync else "独立", g.get("note", ""),
        ])
        for l in g.get("lanes") or []:
            group_rows.append([
                g["name"], f"L{l['lane']} {l['name']}", mode_label, 1,
                _fmt(l["total_load_N"] / 1e3, 1), _fmt(l["max_N"] / 1e3, 1),
                _fmt(l["s_max"], 2), _fmt(l["min_N"] / 1e3, 1),
                _fmt(l["s_min"], 2), "",
            ])
            spd = float(l.get("speed_mps") or 0.0)
            for s, t, r in l.get("tracer") or []:
                group_tracer.append([
                    g["name"], f"L{l['lane']} {l['name']}", mode_label,
                    _fmt(s, 3), _fmt(t, 3) if spd > 0 else "—",
                    _fmt(r / 1e3, 3),
                ])
        if sync:
            spd = float(g.get("speed_mps") or 0.0)
            for s, t, r in g.get("tracer") or []:
                group_tracer.append([
                    g["name"], "合计", mode_label, _fmt(s, 3),
                    _fmt(t, 3) if spd > 0 else "—", _fmt(r / 1e3, 3),
                ])
        _append_state_rows(
            state_rows, g["name"],
            "+".join(str(l["lane"]) for l in (g.get("lanes") or [])),
            g.get("state_scan") or {})
        _collect_static(
            g["name"], "+".join(str(l["lane"]) for l in (g.get("lanes") or [])),
            g.get("equivalent_static_loads"))
    out: dict[str, dict[str, Any]] = {}
    if summary:
        out["vehicle_envelope_table"] = {
            "title": "车辆列阵响应包络",
            "headers": ["工况", "影响线", "方向", "轴数", "总轴重 (kN)",
                        "步长 (m)", "速度 (m/s)", "最大 (kN)", "位置 s (m)",
                        "最小 (kN)", "位置 s (m)", "说明"],
            "rows": summary,
        }
    if tracer:
        out["vehicle_tracer_table"] = {
            "title": "移动荷载 Tracer（逐位置响应）",
            "headers": ["工况", "位置 s (m)", "时间 (s)", "响应 (kN)"],
            "rows": tracer,
        }
    if state_rows:
        out["vehicle_state_envelope_table"] = {
            "title": "2D 车辆列阵完整状态并发包络",
            "headers": ["工况", "车道", "响应分量 / 截面", "单位", "最小",
                        "位置 s (m)", "最大", "位置 s (m)", "并发口径"],
            "rows": state_rows,
            "note": (
                "内力 N/My/Vz 在同一车头位置同时扫描；应力由同位置完整内力按"
                "线弹性截面换算，未把不同位置边际极值拼成角点。本表只给效应包络，"
                "不含预应力、徐变、动力与规范承载力/裂缝合格判定。"),
        }
    if group_rows:
        out["vehicle_group_envelope_table"] = {
            "title": "2D 多车道车辆分组响应包络",
            "headers": ["分组", "车道/合计", "模式", "车道数", "总轴重 (kN)",
                        "最大 (kN)", "位置 s (m)", "最小 (kN)",
                        "位置 s (m)", "说明"],
            "rows": group_rows,
            "note": (
                "独立纵向叠加逐车道取各自最不利 s 后求和；同步并排各车道共用"
                "同一 s 求和。均不乘隐藏横向分布系数，不含车桥耦合或规范合格判定。"),
        }
    if group_tracer:
        out["vehicle_group_tracer_table"] = {
            "title": "2D 多车道车辆分组 Tracer（逐位置响应）",
            "headers": ["分组", "曲线", "模式", "位置 s (m)",
                        "时间 (s)", "响应 (kN)"],
            "rows": group_tracer,
            "note": (
                "同步并排含合计与逐车道曲线（同 s 相加）；独立纵向叠加只列"
                "逐车道曲线，不伪造同步合计曲线。表只读已算响应。"),
        }
    if static_summary:
        out["vehicle_static_load_summary_table"] = {
            "title": "2D 移动荷载控制位置 → 等效静力节点荷载（汇总）",
            "headers": ["工况/分组", "车道", "控制侧", "车头 s (m)", "DOF",
                        "轮载合计 (N)", "已分配节点荷载 (N)", "面外轮载 (N)",
                        "加载节点数"],
            "rows": static_summary,
            "note": (
                "按 2D 车道节点里程线性形函数分配控制位置实际轴载；面外轴载"
                "计为未分配。对分段线性 2D 影响线响应与原扫描同值，仅作静力接口。"),
        }
    if static_detail:
        out["vehicle_static_load_table"] = {
            "title": "2D 移动荷载控制位置 → 等效静力节点荷载（明细）",
            "headers": ["工况/分组", "车道", "控制侧", "节点", "DOF",
                        "荷载 (N)"],
            "rows": static_detail,
            "note": (
                "节点荷载由车道轴载按线性形函数分配；接触长度启用时按"
                "Gauss-Legendre 积分点逐点分配，不含规范合格判定。"),
        }
    return out
