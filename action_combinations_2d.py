"""2D 命名作用工况与完整状态组合（线性静力，opt-in）。

本模块把“结构 + 永久作用”基准和若干命名可变作用（活载、日照折线温度、支座
沉降、附加节点/单元荷载）分别送入 FEM-Eigen 求解，再利用线性叠加隔离每个
可变作用，最后调用 ``load_combination.combine_rules`` 在同一组完整响应状态上
做组合。每个状态同时包含 N / My / Vz 以及由同一截面属性换算的线性应力分量，
不会把不同加载位置的分量极值拼成伪并发工况。

已算出的 2D 实际车辆列阵完整状态可经 ``vehicle_action_states_2d()`` 接入对应
``LiveLoadAction2D``（``vehicle_action_states=``），此时不重算活载影响线，组合
截面收敛到车辆状态覆盖的 BEAM 梁端，未覆盖截面不补零。

边界：仅支持非施工阶段、``analysis='LINEAR'``、且不含 CABLE/STRUT 活动集的
二维模型；规范组合系数由调用方以 ``CombinationRule`` 显式给出并写 basis，
本模块不猜系数。
"""
from __future__ import annotations

import copy
import json
import math
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping, Sequence, Union

from artifact_lineage import atomic_write_text
from load_combination import CombinationRule, CombinedEnvelope, EffectState, combine_rules

ACTION_COMBINATION_SCHEMA = "bridgestudio.action_combination_2d"
ACTION_COMBINATION_VERSION = 1
ACTION_BASIS = "linear_elastic_2d_action_superposition"
ACTION_PROJECT_SCHEMA = "bridgestudio.action_cases_2d"
ACTION_PROJECT_VERSION = 1
_SECTION_KEY_RE = re.compile(r"^E(\d+)_([ij])$")


class ActionCombinationError(ValueError):
    """命名作用定义、模型前提或解结果不自洽；不做静默补零/近似。"""


@dataclass(frozen=True)
class TemperatureProfileCase2D:
    """同一温度作用下的一个完整状态（如正温差/反温差）。"""

    state_id: str
    values: Mapping[str, Any]
    elements: str = "ALL"


@dataclass(frozen=True)
class TemperatureAction2D:
    key: str
    cases: tuple[TemperatureProfileCase2D, ...]
    description: str = ""
    category: str = "temperature"


@dataclass(frozen=True)
class SettlementCase2D:
    """一个支座沉降布置；键为 (node, dof)，值为相对基准的位移增量。"""

    state_id: str
    boundary_values: Mapping[tuple[int, int], float]


@dataclass(frozen=True)
class SettlementAction2D:
    key: str
    cases: tuple[SettlementCase2D, ...]
    description: str = ""
    category: str = "settlement_concrete"


@dataclass(frozen=True)
class LoadDeltaCase2D:
    """在永久作用基准上追加的节点/单元荷载状态。"""

    state_id: str
    nodal_loads: tuple[Any, ...] = ()
    elem_loads: tuple[Any, ...] = ()


@dataclass(frozen=True)
class LoadDeltaAction2D:
    key: str
    cases: tuple[LoadDeltaCase2D, ...]
    description: str = ""
    category: str = "other"


@dataclass(frozen=True)
class LiveLoadAction2D:
    """把模型车道荷载作为完整状态活载作用；空 lanes 使用基准模型车道。"""

    key: str = "Q"
    lanes: tuple[Any, ...] = ()
    description: str = ""
    category: str = "vehicle"
    impact_mode: str = "include"  # include（当前活载含冲击）| exclude（原始车道力，供 SLS）


VariableAction2D = Union[
    TemperatureAction2D, SettlementAction2D, LoadDeltaAction2D, LiveLoadAction2D
]

JTG_D60_SAFETY_FACTORS: dict[str, float] = {
    "I": 1.1, "II": 1.0, "III": 0.9,
    "一级": 1.1, "二级": 1.0, "三级": 0.9,
}
JTG_BASIC_ACTION_CATEGORIES = frozenset({
    "vehicle", "temperature", "crowd", "wind", "other",
    "settlement_concrete", "settlement_steel",
})
LIVE_IMPACT_MODES = frozenset({"include", "exclude"})


@dataclass(frozen=True)
class JtgRuleBook:
    """JTG D60-2015 自动规则集及系数来源审计。"""

    standard: str
    limit_state: str
    safety_class: str
    safety_factor: float
    leading_actions: tuple[str | None, ...]
    rules: tuple[CombinationRule, ...]
    categories: Mapping[str, str]
    coefficient_overrides: Mapping[str, float]
    vehicle_impact_factor: float = 1.0


def jtg_d60_2015_basic_rules(
    categories: Mapping[str, str],
    *,
    safety_class: str = "II",
    safety_factor: float | None = None,
    leading_actions: Sequence[str] | None = None,
    coefficient_overrides: Mapping[str, float] | None = None,
    vehicle_impact_factor: float = 1.0,
) -> JtgRuleBook:
    """生成 JTG D60-2015 §4.1.5 承载能力基本组合规则（2D 线性命名作用）。

    ``categories`` 把每个可变作用 key 映射到 vehicle / temperature / crowd /
    wind / other / settlement_concrete / settlement_steel。规则系数严格按 4.1.5
    的通用式给出：安全等级、永久作用、主导可变作用、伴随作用 ψc、风荷载与
    支座变位表 4.1.5-2 分别计算；``coefficient_overrides`` 可按最终系数覆盖，
    覆盖记录写入每条规则的 ``basis``。

    永久作用在基准模型中聚合为一个 G 状态，模板默认按常见重力/预加力取
    1.2/1.0；钢桥面板结构重力 1.1、土侧压力 1.4、水浮力 1.0 等专用组成必须由
    调用方通过 ``coefficient_overrides`` 覆盖。

    本函数生成承载能力基本组合。频遇/准永久组合见
    ``jtg_d60_2015_frequent_rules`` / ``jtg_d60_2015_quasi_rules``；这两类组合
    要求活载完整状态已通过 ``impact_mode='exclude'`` 去除汽车冲击。
    """
    if not isinstance(categories, Mapping) or not categories:
        raise ActionCombinationError("JTG 规则生成至少需要一个可变作用类别")
    cat: dict[str, str] = {}
    for raw_key, raw_cat in categories.items():
        key = str(raw_key).strip()
        if not key:
            raise ActionCombinationError("作用类别映射含空 key")
        kind = str(raw_cat).strip().lower()
        if kind not in JTG_BASIC_ACTION_CATEGORIES:
            raise ActionCombinationError(
                f"作用 {key} 的类别 {raw_cat!r} 不受支持；可选："
                + "/".join(sorted(JTG_BASIC_ACTION_CATEGORIES)))
        cat[key] = kind

    sc = str(safety_class or "II").strip()
    if safety_factor is None:
        if sc not in JTG_D60_SAFETY_FACTORS:
            raise ActionCombinationError(
                f"未知结构安全等级 {safety_class!r}；可选 I/II/III 或 一级/二级/三级")
        g0 = JTG_D60_SAFETY_FACTORS[sc]
    else:
        try:
            g0 = float(safety_factor)
        except (TypeError, ValueError) as exc:
            raise ActionCombinationError("safety_factor 必须为数值") from exc
        if not math.isfinite(g0) or g0 <= 0.0:
            raise ActionCombinationError("safety_factor 必须为正的有限数")
    try:
        impact = float(vehicle_impact_factor)
    except (TypeError, ValueError) as exc:
        raise ActionCombinationError("vehicle_impact_factor 必须为数值") from exc
    if not math.isfinite(impact) or impact <= 0.0:
        raise ActionCombinationError("vehicle_impact_factor 必须为正的有限数")

    candidates = [k for k, c in cat.items()
                  if c not in ("settlement_concrete", "settlement_steel")]
    if leading_actions is None:
        leads: list[str | None] = list(candidates) if candidates else [None]
    else:
        wanted = [str(x).strip() for x in leading_actions]
        if not wanted:
            raise ActionCombinationError("leading_actions 不能为空数组；无主导作用时留 None")
        for key in wanted:
            if key not in cat:
                raise ActionCombinationError(f"主导作用 {key!r} 不在 categories 中")
            if cat[key] in ("settlement_concrete", "settlement_steel"):
                raise ActionCombinationError(f"支座变位作用 {key} 不能作为基本组合主导可变作用")
        leads = wanted

    overrides: dict[str, float] = {}
    for raw_key, raw_val in dict(coefficient_overrides or {}).items():
        key = str(raw_key).strip()
        if key not in ("permanent_unfavorable", "permanent_favorable", *cat.keys()):
            raise ActionCombinationError(f"系数覆盖引用了未知项：{key!r}")
        try:
            val = float(raw_val)
        except (TypeError, ValueError) as exc:
            raise ActionCombinationError(f"系数覆盖 {key} 必须为数值") from exc
        if not math.isfinite(val) or val < 0.0:
            raise ActionCombinationError(f"系数覆盖 {key} 必须为有限非负数")
        overrides[key] = val

    rules: list[CombinationRule] = []
    for lead in leads:
        perm_unfav = 1.2 * g0
        perm_fav = 1.0 * g0
        if "permanent_unfavorable" in overrides:
            perm_unfav = overrides["permanent_unfavorable"]
        if "permanent_favorable" in overrides:
            perm_fav = overrides["permanent_favorable"]
        coeffs: dict[str, float] = {}
        for key, kind in cat.items():
            if kind == "settlement_concrete":
                val = 0.5 * g0
            elif kind == "settlement_steel":
                val = 1.0 * g0
            elif key == lead:
                val = 1.4 * g0
            elif kind == "wind":
                val = 1.1 * 0.75 * g0
            else:
                val = 1.4 * 0.75 * g0
            if kind == "vehicle":
                val *= impact
            if key in overrides:
                val = overrides[key]
            coeffs[key] = val

        ov_text = "无" if not overrides else "；".join(
            f"{k}={v:g}" for k, v in overrides.items())
        basis = (
            f"JTG D60-2015 §4.1.5-1/2 基本组合：γ0={g0:g}（安全等级 {sc}）；"
            f"永久作用 γG={perm_unfav:g}/{perm_fav:g}；主导作用 {lead or '无'} "
            "γQ1=1.4；伴随可变作用 ψc=0.75（一般 γQ=1.4，风 γQ=1.1），γLj=1.0；"
            "车道荷载 γQ1=1.4（非车辆荷载 1.8）；支座变位按表 4.1.5-2 "
            "混凝土 0.5 / 钢结构 1.0；聚合永久作用默认按重力/预加力 1.2/1.0，"
            f"钢桥面板/土侧压力/浮力等专用组成须覆盖；车辆冲击系数={impact:g}"
            "（vehicle 类别乘以该系数；状态已含冲击时保持 1.0）；"
            f"系数覆盖：{ov_text}。")
        key_name = ("JTG_D60_2015_ULS" if lead is None
                    else f"JTG_D60_2015_ULS__{lead}")
        rules.append(CombinationRule(
            key=key_name,
            name="JTG D60-2015 基本组合" + (f"（主导：{lead}）" if lead else ""),
            permanent_unfavorable=perm_unfav,
            permanent_favorable=perm_fav,
            variable_coefficients=coeffs,
            basis=basis,
            use="承载能力极限状态基本组合（自动生成规则；覆盖值须工程师复核）"))
    return JtgRuleBook(
        standard="JTG D60-2015", limit_state="basic", safety_class=sc,
        safety_factor=g0, leading_actions=tuple(leads), rules=tuple(rules),
        categories=copy.deepcopy(cat), coefficient_overrides=copy.deepcopy(overrides),
        vehicle_impact_factor=impact)


def _action_category(action: VariableAction2D) -> str:
    raw = getattr(action, "category", "")
    return str(raw or "").strip().lower()


def categories_from_actions(actions: Sequence[VariableAction2D]) -> dict[str, str]:
    """读取命名作用声明的 JTG 类别；缺省类别按作用类型给出。"""
    return {str(a.key): _action_category(a) for a in actions}


def _jtg_sls_rulebook(
    categories: Mapping[str, str],
    *,
    limit_state: str,
    coefficient_overrides: Mapping[str, float] | None = None,
) -> JtgRuleBook:
    if not isinstance(categories, Mapping) or not categories:
        raise ActionCombinationError("JTG 规则生成至少需要一个可变作用类别")
    cat: dict[str, str] = {}
    for raw_key, raw_cat in categories.items():
        key = str(raw_key).strip()
        if not key:
            raise ActionCombinationError("作用类别映射含空 key")
        kind = str(raw_cat).strip().lower()
        if kind not in JTG_BASIC_ACTION_CATEGORIES:
            raise ActionCombinationError(
                f"作用 {key} 的类别 {raw_cat!r} 不受支持；可选："
                + "/".join(sorted(JTG_BASIC_ACTION_CATEGORIES)))
        cat[key] = kind
    vehicles = [k for k, c in cat.items() if c == "vehicle"]
    if len(vehicles) > 1:
        raise ActionCombinationError(
            f"{limit_state} 组合只允许一个 vehicle 类别作用；当前 {vehicles}")

    overrides: dict[str, float] = {}
    for raw_key, raw_val in dict(coefficient_overrides or {}).items():
        key = str(raw_key).strip()
        if key not in ("permanent_unfavorable", "permanent_favorable", *cat.keys()):
            raise ActionCombinationError(f"系数覆盖引用了未知项：{key!r}")
        try:
            val = float(raw_val)
        except (TypeError, ValueError) as exc:
            raise ActionCombinationError(f"系数覆盖 {key} 必须为数值") from exc
        if not math.isfinite(val) or val < 0.0:
            raise ActionCombinationError(f"系数覆盖 {key} 必须为有限非负数")
        overrides[key] = val

    # JTG D60-2015 §4.1.6：汽车频遇 ψf1=0.7、准永久 ψq=0.4；其他可变作用取
    # 准永久值系数（人群 0.4、风 0.75、温度梯度 0.8、其他 1.0）。
    quasi = {
        "vehicle": 0.4, "crowd": 0.4, "wind": 0.75,
        "temperature": 0.8, "other": 1.0,
        "settlement_concrete": 1.0, "settlement_steel": 1.0,
    }
    coeffs: dict[str, float] = {}
    for key, kind in cat.items():
        if limit_state == "frequent" and kind == "vehicle":
            val = 0.7
        else:
            val = quasi[kind]
        if key in overrides:
            val = overrides[key]
        coeffs[key] = val
    perm_unfav = overrides.get("permanent_unfavorable", 1.0)
    perm_fav = overrides.get("permanent_favorable", 1.0)
    ov_text = "无" if not overrides else "；".join(
        f"{k}={v:g}" for k, v in overrides.items())
    if limit_state == "frequent":
        key_name = "JTG_D60_2015_SL_FREQUENT"
        name = "JTG D60-2015 频遇组合"
        basis = (
            "JTG D60-2015 §4.1.6-1 频遇组合：永久作用标准值 1.0；汽车荷载"
            "频遇值系数 ψf1=0.7（不计冲击）；其他可变作用准永久值系数："
            "汽车/人群 0.4、风 0.75、温度梯度 0.8、其他 1.0；支座变位 1.0；"
            f"γLj=1.0；系数覆盖：{ov_text}。要求活载 impact_mode='exclude'。")
    else:
        key_name = "JTG_D60_2015_SL_QUASI"
        name = "JTG D60-2015 准永久组合"
        basis = (
            "JTG D60-2015 §4.1.6-2 准永久组合：永久作用标准值 1.0；"
            "汽车/人群 0.4、风 0.75、温度梯度 0.8、其他 1.0；支座变位 1.0；"
            f"γLj=1.0；系数覆盖：{ov_text}。要求活载 impact_mode='exclude'。")
    rule = CombinationRule(
        key=key_name, name=name, permanent_unfavorable=perm_unfav,
        permanent_favorable=perm_fav, variable_coefficients=coeffs,
        basis=basis, use="正常使用极限状态组合（自动生成；不计汽车冲击）")
    lead = vehicles[0] if vehicles else None
    return JtgRuleBook(
        standard="JTG D60-2015", limit_state=limit_state, safety_class="N/A",
        safety_factor=1.0, leading_actions=(lead,), rules=(rule,),
        categories=copy.deepcopy(cat), coefficient_overrides=copy.deepcopy(overrides),
        vehicle_impact_factor=1.0)


def jtg_d60_2015_frequent_rules(
    categories: Mapping[str, str], *,
    coefficient_overrides: Mapping[str, float] | None = None,
) -> JtgRuleBook:
    """生成频遇组合规则；要求活载完整状态已用 ``impact_mode='exclude'`` 去除冲击。"""
    return _jtg_sls_rulebook(
        categories, limit_state="frequent",
        coefficient_overrides=coefficient_overrides)


def jtg_d60_2015_quasi_rules(
    categories: Mapping[str, str], *,
    coefficient_overrides: Mapping[str, float] | None = None,
) -> JtgRuleBook:
    """生成准永久组合规则；要求活载完整状态已用 ``impact_mode='exclude'`` 去除冲击。"""
    return _jtg_sls_rulebook(
        categories, limit_state="quasi",
        coefficient_overrides=coefficient_overrides)


@dataclass
class ActionCombinationResult:
    """组合结果容器；``data`` 可直接 JSON 序列化。"""

    data: dict[str, Any]
    envelopes: dict[tuple[int, str], dict[str, CombinedEnvelope]] = field(default_factory=dict)
    permanent_states: dict[tuple[int, str], list[EffectState]] = field(default_factory=dict)
    action_states: dict[str, dict[tuple[int, str], list[EffectState]]] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return copy.deepcopy(self.data)


def _kind_value(kind: Any) -> str:
    return str(getattr(kind, "value", kind)).upper()


def _elem_kind_map(spec: Any) -> dict[int, str]:
    return {int(t.id): _kind_value(t.kind) for t in getattr(spec, "elem_types", []) or []}


def _section_for_elem(spec: Any, elem_id: int) -> Any:
    by_id = {int(t.id): t for t in getattr(spec, "elem_types", []) or []}
    for e in getattr(spec, "elements", []) or []:
        if int(e.id) == elem_id:
            t = by_id.get(int(e.type_id))
            if t is not None:
                return t
            break
    raise ActionCombinationError(f"找不到单元 {elem_id} 的截面类型")


def _section_values(section: Any) -> tuple[float, float, float, float]:
    A = float(getattr(section, "A", 0.0) or 0.0)
    WT = float(getattr(section, "WT", 0.0) or 0.0)
    WB = float(getattr(section, "WB", 0.0) or 0.0)
    AW = float(getattr(section, "AW", 0.0) or 0.0)
    if not (A > 0.0 and math.isfinite(A)):
        raise ActionCombinationError("截面面积 A 必须为正的有限数")
    if WT < 0.0 or WB < 0.0 or AW < 0.0 or not all(
            math.isfinite(v) for v in (WT, WB, AW)):
        raise ActionCombinationError("WT/WB/AW 必须是非负有限数")
    return A, WT, WB, AW


def _section_functionals(section: Any) -> dict[str, tuple[float, float, float]]:
    """影响线法生成候选状态所需的线性泛函（N, My, Vz 顺序）。"""
    A, WT, WB, AW = _section_values(section)
    out: dict[str, tuple[float, float, float]] = {
        "N": (1.0, 0.0, 0.0),
        "My": (0.0, 1.0, 0.0),
        "Vz": (0.0, 0.0, 1.0),
    }
    if WT > 0.0 or WB > 0.0:
        wt = WT if WT > 0.0 else WB
        wb = WB if WB > 0.0 else WT
        out["sigma_top"] = (1.0 / A, -1.0 / wt, 0.0)
        out["sigma_bot"] = (1.0 / A, 1.0 / wb, 0.0)
    else:
        out["sigma_axial"] = (1.0 / A, 0.0, 0.0)
    if AW > 0.0:
        out["signed_shear"] = (0.0, 0.0, 1.0 / AW)
    return out


def _effect_state(section: Any, raw: Mapping[str, float], state_id: str) -> EffectState:
    A, WT, WB, AW = _section_values(section)
    try:
        N = float(raw["N"])
        My = float(raw["My"])
        Vz = float(raw["Vz"])
    except (KeyError, TypeError, ValueError) as exc:
        raise ActionCombinationError(f"状态 {state_id} 缺 N/My/Vz 完整向量") from exc
    if not all(math.isfinite(v) for v in (N, My, Vz)):
        raise ActionCombinationError(f"状态 {state_id} 的 N/My/Vz 含非有限值")
    comps: dict[str, float] = {"N": N, "My": My, "Vz": Vz}
    if WT > 0.0 or WB > 0.0:
        wt = WT if WT > 0.0 else WB
        wb = WB if WB > 0.0 else WT
        comps["sigma_top_pa"] = N / A - My / wt
        comps["sigma_bot_pa"] = N / A + My / wb
    else:
        comps["sigma_axial_pa"] = N / A
    if AW > 0.0:
        comps["signed_shear_pa"] = Vz / AW
    return EffectState(state_id, comps)


def _normalize_section_key(raw: Any) -> tuple[int, str]:
    if isinstance(raw, (tuple, list)) and len(raw) == 2:
        if isinstance(raw[0], bool) or isinstance(raw[1], bool):
            raise ActionCombinationError(f"非法截面键：{raw!r}")
        try:
            elem = int(raw[0])
        except (TypeError, ValueError) as exc:
            raise ActionCombinationError(f"非法截面单元号：{raw!r}") from exc
        end_raw = raw[1]
        if end_raw in (1, "1", "i", "I"):
            return (elem, "i")
        if end_raw in (2, "2", "j", "J"):
            return (elem, "j")
    raise ActionCombinationError(
        f"截面键必须是 (单元号, 'i'|'j') 或 (单元号, 1|2)，收到 {raw!r}")


def vehicle_action_states_2d(
    spec: Any,
    vehicle_result: Any,
    *,
    names: Sequence[str] | None = None,
    include_groups: bool = True,
    action_key: str | None = None,
) -> dict[str, dict[tuple[int, str], list[EffectState]]]:
    """把已算出的 2D 车辆完整状态扫描转为组合用 ``EffectState``。

    只消费 ``vehicle_result.moving_load`` 中带 ``state_scan.status='ok'``
    的单车工况或同步并排分组（同一 ``(elem,end)`` 必须有 FORCE N/M/V 三曲线）。
    状态 ID 保留工况/分组名与车头位置（如 ``CAR@s2``），并与该截面的
    A/WT/WB/AW 线性应力分量一起交给 ``solve_action_combinations_2d``。

    - ``names=None``：收集所有可用的完整状态工况/分组；标量包络项不进入组合，
      若一项完整状态都没有则显式拒绝；
    - ``names`` 指定：每一项都必须存在且具备完整 ``state_scan``，缺一项即报错；
    - ``include_groups=False``：忽略多车道分组，只收单车工况；
    - ``action_key`` 给出时把所选工况合并到同一组合作用 key 下（默认每个工况/
      分组各作为一个作用 key）。

    车辆轴载按 ``MovingLoadCase2D`` 原值扫描，本函数不自动叠加冲击；基本组合
    可通过 ``jtg_d60_2015_basic_rules(..., vehicle_impact_factor=1+μ)`` 计入。
    """
    from vehicle_load_2d import moving_load_effect_states

    moving = getattr(vehicle_result, "moving_load", None)
    if not isinstance(moving, Mapping) or moving.get("status") != "ok":
        reason = (moving.get("detail") if isinstance(moving, Mapping) else None)
        raise ActionCombinationError(
            "车辆列阵结果不可用，无法提取完整状态："
            + str(reason or "需先完成 2D 移动荷载求解且影响线文件存在"))
    if not isinstance(include_groups, bool):
        raise ActionCombinationError("include_groups 必须为布尔值")
    if action_key is not None:
        action_key = str(action_key).strip()
        if not action_key or action_key == "G":
            raise ActionCombinationError("action_key 不能为空或保留名 G")

    entries: list[tuple[str, dict[str, Any]]] = []
    for raw in moving.get("cases") or []:
        if isinstance(raw, Mapping):
            entries.append(("case", dict(raw)))
    if include_groups:
        for raw in moving.get("groups") or []:
            if isinstance(raw, Mapping):
                entries.append(("group", dict(raw)))

    by_name: dict[str, tuple[str, dict[str, Any]]] = {}
    for kind, item in entries:
        name = str(item.get("name") or "").strip()
        if not name:
            raise ActionCombinationError("车辆工况/分组缺少非空 name")
        if name in by_name:
            raise ActionCombinationError(f"车辆工况/分组 name 重复：{name!r}")
        by_name[name] = (kind, item)

    available = sorted(by_name)
    selected: list[tuple[str, str, dict[str, Any]]] = []
    if names is None:
        for name in available:
            kind, item = by_name[name]
            scan = item.get("state_scan") or {}
            if isinstance(scan, Mapping) and scan.get("status") == "ok":
                selected.append((name, kind, item))
        if not selected:
            raise ActionCombinationError(
                "车辆列阵结果中没有可用的完整状态扫描（需要同一 elem/end 的 "
                "FORCE N/M/V 三曲线）；可用名称："
                + (", ".join(available) if available else "无"))
    else:
        if isinstance(names, (str, bytes)):
            raise ActionCombinationError("names 必须是名称数组，不能是单个字符串")
        requested: list[str] = []
        for raw in names:
            name = str(raw).strip()
            if not name:
                raise ActionCombinationError("names 不能含空名称")
            if name in requested:
                raise ActionCombinationError(f"names 含重复名称：{name!r}")
            requested.append(name)
        if not requested:
            raise ActionCombinationError("names 不能为空数组")
        for name in requested:
            if name not in by_name:
                raise ActionCombinationError(
                    f"车辆结果中找不到 {name!r}；可用名称："
                    + (", ".join(available) if available else "无"))
            kind, item = by_name[name]
            scan = item.get("state_scan") or {}
            if not isinstance(scan, Mapping) or scan.get("status") != "ok":
                reason = (scan.get("reason") if isinstance(scan, Mapping) else None)
                raise ActionCombinationError(
                    f"车辆工况/分组 {name!r} 没有可用的完整状态扫描"
                    + (f"（{reason}）" if reason else "") +
                    "；标量包络不能直接进入完整状态组合")
            selected.append((name, kind, item))

    out: dict[str, dict[tuple[int, str], list[EffectState]]] = {}
    for name, _kind, item in selected:
        scan = item["state_scan"]
        group = scan.get("group") or {}
        try:
            elem = int(group["elem"])
            end = int(group["end"])
        except (KeyError, TypeError, ValueError) as exc:
            raise ActionCombinationError(
                f"车辆工况/分组 {name!r} 的 state_scan 缺少有效 elem/end") from exc
        if end not in (1, 2):
            raise ActionCombinationError(
                f"车辆工况/分组 {name!r} 的 state_scan 端号 {end} 非法")
        section = (elem, "i" if end == 1 else "j")
        sec_obj = _section_for_elem(spec, elem)
        raw_states = moving_load_effect_states(item)
        if not raw_states:
            raise ActionCombinationError(
                f"车辆工况/分组 {name!r} 的 state_scan 不含任何状态")
        converted = [
            _effect_state(sec_obj, st.components, st.state_id)
            for st in raw_states
        ]
        _validate_case_ids(converted, f"车辆状态 {name}")
        target_key = action_key or name
        bucket = out.setdefault(target_key, {})
        bucket.setdefault(section, []).extend(converted)

    for key, by_section in out.items():
        for sec, states in by_section.items():
            _validate_case_ids(states, f"车辆作用 {key} 截面 {sec}")
    return out


def _validate_case_ids(cases: Sequence[Any], label: str) -> None:
    if not cases:
        raise ActionCombinationError(f"{label} 至少需要一个完整状态")
    ids = [str(getattr(c, "state_id", "")).strip() for c in cases]
    if any(not sid for sid in ids):
        raise ActionCombinationError(f"{label} 的 state_id 不能为空")
    if len(ids) != len(set(ids)):
        raise ActionCombinationError(f"{label} 的 state_id 重复")


def _validate_base_spec(spec: Any) -> None:
    if str(getattr(spec, "analysis", "")).upper() != "LINEAR":
        raise ActionCombinationError(
            "2D 命名作用编排目前只支持 analysis='LINEAR'；非线性不按线性叠加隔离作用")
    if list(getattr(spec, "stages", []) or []):
        raise ActionCombinationError(
            "2D 命名作用编排目前只支持无施工阶段的线性静力模型；阶段模型请用既有阶段链")
    kinds = {int(t.id): _kind_value(t.kind) for t in getattr(spec, "elem_types", []) or []}
    bad = sorted({k for k in kinds.values() if k in ("CABLE", "STRUT")})
    if bad:
        raise ActionCombinationError(
            "2D 命名作用编排只支持固定线性系统（BEAM/TRUSS）；"
            f"当前含活动集单元 {bad}，请先改用无活动集的模型")
    if getattr(spec, "temp_profiles", None) or \
            getattr(spec, "uniform_temperature", None) is not None or \
            getattr(spec, "element_temperatures", None):
        raise ActionCombinationError(
            "基准模型含温度荷载；请把温度放入 TemperatureAction2D，避免与永久基准重复计入")
    for b in getattr(spec, "boundaries", []) or []:
        if float(getattr(b, "value", 0.0) or 0.0) != 0.0:
            raise ActionCombinationError(
                "基准模型已有非零支座位移；请把支座沉降放入 SettlementAction2D，"
                "以保证每个可变作用由零基准相对求解")


def _clean_base(spec: Any) -> Any:
    """只保留结构与永久作用；清空基准中不应参与单作用求解的可变输入。"""
    base = copy.deepcopy(spec)
    base.lanes = []
    base.influences = []
    base.moving_load_cases = []
    if hasattr(base, "moving_load_groups"):
        base.moving_load_groups = []
    base.temp_profiles = []
    base.uniform_temperature = None
    base.element_temperatures = []
    return base


def _solve_variant(spec: Any, out_dir: Path, stem: str, timeout: float) -> Any:
    from solve_2d import solve_2d
    return solve_2d(spec, out_dir=out_dir, dat_name=f"{stem}.dat", timeout=timeout)


def _delta_from_base(base_res: Any, variant_res: Any, section: tuple[int, str]) -> dict[str, float]:
    if section not in variant_res.final_beam:
        raise ActionCombinationError(f"作用求解结果缺少截面 {section}")
    a = base_res.final_beam[section]
    b = variant_res.final_beam[section]
    return {c: float(b[c]) - float(a[c]) for c in ("N", "My", "Vz")}


def _set_boundary_delta(spec: Any, node: int, dof: int, delta: float) -> None:
    from bridge_spec import _dof_set
    hits = []
    for b in spec.boundaries:
        if int(b.node) == int(node) and int(dof) in _dof_set(b.dofs):
            hits.append(b)
    if len(hits) != 1:
        raise ActionCombinationError(
            f"支座沉降 ({node}, dof={dof}) 必须唯一对应一条现有 *BOUNDARY，"
            f"当前命中 {len(hits)} 条")
    hits[0].value = float(hits[0].value or 0.0) + float(delta)


def _combine_section(
    section: tuple[int, str],
    permanent: Sequence[EffectState],
    variable: Mapping[str, Sequence[EffectState]],
    rules: Sequence[CombinationRule],
    max_states: int,
) -> dict[str, CombinedEnvelope]:
    envs = combine_rules(
        {"G": list(permanent)}, {k: list(v) for k, v in variable.items()},
        rules, max_states=max_states)
    return {env.rule.key: env for env in envs}


def combine_section_action_states(
    section: tuple[int, str],
    permanent: Sequence[EffectState],
    variable: Mapping[str, Sequence[EffectState]],
    rules: Sequence[CombinationRule],
    *,
    max_states: int = 200_000,
) -> dict[str, CombinedEnvelope]:
    """纯组合函数：给一个截面的完整作用状态与规则，返回各组合完整包络。"""
    del section  # 截面标签由调用方/外层结果记录；组合数学与标签无关。
    return _combine_section((0, "i"), permanent, variable, rules, max_states)


def solve_action_combinations_2d(
    permanent_spec: Any,
    actions: Sequence[VariableAction2D],
    rules: Sequence[CombinationRule],
    out_dir: str | Path,
    *,
    timeout: float = 120.0,
    max_states: int = 200_000,
    vehicle_action_states: Mapping[
        str, Mapping[tuple[int, str], Sequence[EffectState]]
    ] | None = None,
) -> ActionCombinationResult:
    """求解永久基准与各可变作用，返回逐截面的完整状态组合结果。

    ``vehicle_action_states`` 可把 ``vehicle_action_states_2d()`` 从已算车辆
    结果提取的完整状态直接交给对应的 ``LiveLoadAction2D``，无需重做活载影响线
    求解。此时组合截面范围收敛到这些车辆状态覆盖的 BEAM 梁端，未覆盖截面不会
    被补零；多个覆盖作用必须给出相同的截面集合。
    """
    from solve_2d import solve_2d
    import live_state_concurrent as lsc
    from temperature_gradient import apply_profile_to_bridge_spec

    _validate_base_spec(permanent_spec)
    if not actions:
        raise ActionCombinationError("至少需要一个可变作用（如 LiveLoadAction2D）")
    if not rules:
        raise ActionCombinationError("至少需要一个 CombinationRule")
    keys = []
    for a in actions:
        key = str(getattr(a, "key", "")).strip()
        if not key:
            raise ActionCombinationError("可变作用 key 不能为空")
        if key == "G":
            raise ActionCombinationError("可变作用 key 不能使用保留名 G")
        keys.append(key)
    if len(keys) != len(set(keys)):
        raise ActionCombinationError("可变作用 key 重复")

    vehicle_overrides: dict[str, dict[tuple[int, str], list[EffectState]]] = {}
    if vehicle_action_states is not None:
        if not isinstance(vehicle_action_states, Mapping):
            raise ActionCombinationError(
                "vehicle_action_states 必须是 {作用key: {截面: EffectState 列表}} 对象")
        live_keys = {str(a.key) for a in actions if isinstance(a, LiveLoadAction2D)}
        for raw_key, raw_map in vehicle_action_states.items():
            key = str(raw_key).strip()
            if key not in live_keys:
                raise ActionCombinationError(
                    f"vehicle_action_states 的 {key!r} 没有对应的 LiveLoadAction2D")
            if not isinstance(raw_map, Mapping) or not raw_map:
                raise ActionCombinationError(
                    f"预计算车辆作用 {key} 的截面状态映射不能为空")
            norm_map: dict[tuple[int, str], list[EffectState]] = {}
            for raw_sec, raw_states in raw_map.items():
                sec = _normalize_section_key(raw_sec)
                if isinstance(raw_states, (str, bytes)):
                    raise ActionCombinationError(
                        f"预计算车辆作用 {key} 截面 {sec} 的状态必须是 EffectState 数组")
                states = list(raw_states)
                if not states or any(not isinstance(st, EffectState) for st in states):
                    raise ActionCombinationError(
                        f"预计算车辆作用 {key} 截面 {sec} 至少需要一个 EffectState")
                _validate_case_ids(states, f"预计算车辆作用 {key} 截面 {sec}")
                if sec in norm_map:
                    raise ActionCombinationError(
                        f"预计算车辆作用 {key} 重复定义截面 {sec}")
                norm_map[sec] = states
            vehicle_overrides[key] = norm_map

    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    kinds = _elem_kind_map(permanent_spec)
    beam_ids = {int(e.id) for e in permanent_spec.elements
                if kinds.get(int(e.type_id)) == "BEAM"}
    model_sections = {(eid, end) for eid in beam_ids for end in ("i", "j")}
    if vehicle_overrides:
        scopes = [set(m) for m in vehicle_overrides.values()]
        scope = scopes[0]
        if any(other != scope for other in scopes[1:]):
            raise ActionCombinationError(
                "多个预计算车辆作用覆盖的截面集合必须一致，"
                "否则部分截面会缺少某个可变作用")
        missing = sorted(scope - model_sections)
        if missing:
            raise ActionCombinationError(
                f"预计算车辆状态含基准模型中没有的 BEAM 梁端截面：{missing}")
    base_spec = _clean_base(permanent_spec)
    base_res = _solve_variant(base_spec, out / "permanent", "permanent", timeout)

    sections = sorted(k for k in base_res.final_beam if int(k[0]) in beam_ids)
    if not sections:
        raise ActionCombinationError("模型中没有任何可组合的 BEAM 单元")
    if vehicle_overrides:
        missing_in_result = sorted(scope - set(sections))
        if missing_in_result:
            raise ActionCombinationError(
                f"静力结果缺少预计算车辆状态要求的 BEAM 梁端截面：{missing_in_result}")
        sections = sorted(s for s in sections if s in scope)
        if not sections:
            raise ActionCombinationError("预计算车辆状态未覆盖任何可组合的 BEAM 梁端")
    section_obj = {eid: _section_for_elem(permanent_spec, eid)
                   for eid in sorted({int(s[0]) for s in sections})}

    permanent_states: dict[tuple[int, str], list[EffectState]] = {}
    for sec in sections:
        sec_obj = section_obj[int(sec[0])]
        permanent_states[sec] = [
            _effect_state(sec_obj, base_res.final_beam[sec], "G:base")
        ]

    action_states: dict[str, dict[tuple[int, str], list[EffectState]]] = {}
    action_meta: list[dict[str, Any]] = []
    for ai, action in enumerate(actions):
        key = str(action.key)
        action_dir = out / key
        action_dir.mkdir(parents=True, exist_ok=True)
        by_section: dict[tuple[int, str], list[EffectState]] = {
            sec: [] for sec in sections
        }
        if isinstance(action, LiveLoadAction2D):
            impact_mode = str(action.impact_mode or "include").strip().lower()
            if impact_mode not in LIVE_IMPACT_MODES:
                raise ActionCombinationError(
                    f"活载作用 {key} 的 impact_mode 只能是 include/exclude")
            if key in vehicle_overrides:
                supplied = vehicle_overrides[key]
                for sec in sections:
                    if sec not in supplied:
                        raise ActionCombinationError(
                            f"预计算车辆作用 {key} 缺少截面 {sec} 的完整状态")
                    by_section[sec] = list(supplied[sec])
                action_meta.append({
                    "key": key, "kind": "vehicle_scan",
                    "source": "precomputed_vehicle_state_scan",
                    "description": action.description,
                    "category": _action_category(action),
                    "impact_mode": impact_mode,
                    "state_count": len(by_section[sections[0]]),
                    "section_count": len(sections),
                })
            else:
                lanes = list(action.lanes) if action.lanes else list(permanent_spec.lanes)
                if not lanes:
                    raise ActionCombinationError(
                        f"活载作用 {key} 未给 lanes，且基准模型没有 *LANE_LOAD")
                spec = copy.deepcopy(base_spec)
                spec.lanes = lanes
                res = solve_2d(spec, out_dir=action_dir, dat_name=f"{key}.dat",
                               timeout=timeout, live_state_influence=True)
                data = res.live_state_data()
                if data is None:
                    raise ActionCombinationError(f"活载作用 {key} 未产出完整状态影响线")
                for sec in sections:
                    eid, end = sec
                    sec_obj = section_obj[int(eid)]
                    raw_states = lsc.generate_linear_response_states(
                        data, int(eid), str(end), _section_functionals(sec_obj),
                        include_impact=(impact_mode != "exclude"))
                    by_section[sec] = [
                        _effect_state(sec_obj, st.components, st.state_id)
                        for st in raw_states
                    ]
                action_meta.append({"key": key, "kind": "live", "description": action.description,
                                    "lane_count": len(lanes),
                                    "category": _action_category(action),
                                    "impact_mode": impact_mode,
                                    "state_count": len(by_section[sections[0]])})
        elif isinstance(action, TemperatureAction2D):
            _validate_case_ids(action.cases, f"温度作用 {key}")
            for ci, case in enumerate(action.cases):
                spec = copy.deepcopy(base_spec)
                apply_profile_to_bridge_spec(spec, dict(case.values),
                                             elements=case.elements, target="final")
                variant = _solve_variant(spec, action_dir / f"case_{ci}",
                                         f"{key}_{ci}", timeout)
                for sec in sections:
                    sec_obj = section_obj[int(sec[0])]
                    delta = _delta_from_base(base_res, variant, sec)
                    by_section[sec].append(_effect_state(
                        sec_obj, delta, f"{case.state_id}"))
            action_meta.append({"key": key, "kind": "temperature",
                                "description": action.description,
                                "category": _action_category(action),
                                "state_count": len(action.cases)})
        elif isinstance(action, SettlementAction2D):
            _validate_case_ids(action.cases, f"沉降作用 {key}")
            for ci, case in enumerate(action.cases):
                if not case.boundary_values:
                    raise ActionCombinationError(
                        f"沉降状态 {case.state_id} 的 boundary_values 不能为空")
                spec = copy.deepcopy(base_spec)
                for (node, dof), delta in case.boundary_values.items():
                    val = float(delta)
                    if not math.isfinite(val):
                        raise ActionCombinationError(
                            f"沉降状态 {case.state_id} 含非有限值")
                    _set_boundary_delta(spec, int(node), int(dof), val)
                variant = _solve_variant(spec, action_dir / f"case_{ci}",
                                         f"{key}_{ci}", timeout)
                for sec in sections:
                    sec_obj = section_obj[int(sec[0])]
                    delta = _delta_from_base(base_res, variant, sec)
                    by_section[sec].append(_effect_state(
                        sec_obj, delta, case.state_id))
            action_meta.append({"key": key, "kind": "settlement",
                                "description": action.description,
                                "category": _action_category(action),
                                "state_count": len(action.cases)})
        elif isinstance(action, LoadDeltaAction2D):
            _validate_case_ids(action.cases, f"附加荷载作用 {key}")
            for ci, case in enumerate(action.cases):
                if not case.nodal_loads and not case.elem_loads:
                    raise ActionCombinationError(
                        f"荷载状态 {case.state_id} 至少需要节点荷载或单元荷载")
                spec = copy.deepcopy(base_spec)
                spec.nodal_loads.extend(list(case.nodal_loads))
                spec.elem_loads.extend(list(case.elem_loads))
                variant = _solve_variant(spec, action_dir / f"case_{ci}",
                                         f"{key}_{ci}", timeout)
                for sec in sections:
                    sec_obj = section_obj[int(sec[0])]
                    delta = _delta_from_base(base_res, variant, sec)
                    by_section[sec].append(_effect_state(
                        sec_obj, delta, case.state_id))
            action_meta.append({"key": key, "kind": "load_delta",
                                "description": action.description,
                                "category": _action_category(action),
                                "state_count": len(action.cases)})
        else:
            raise ActionCombinationError(
                f"不支持的可变作用类型：{type(action).__name__}")
        if any(not by_section[sec] for sec in sections):
            raise ActionCombinationError(f"可变作用 {key} 未生成完整状态")
        action_states[key] = by_section

    section_results: dict[str, dict[str, Any]] = {}
    envelopes: dict[tuple[int, str], dict[str, CombinedEnvelope]] = {}
    for sec in sections:
        var_map = {k: action_states[k][sec] for k in keys}
        # 同一截面各作用必须具有完全相同的完整状态分量模式。
        comp = set(permanent_states[sec][0].components)
        if any(set(st.components) != comp for states in var_map.values() for st in states):
            raise ActionCombinationError(f"截面 {sec} 各作用的分量模式不一致")
        envs = _combine_section(sec, permanent_states[sec], var_map, rules, max_states)
        envelopes[sec] = envs
        section_results[f"E{sec[0]}_{sec[1]}"] = {
            rk: env.to_dict() for rk, env in envs.items()
        }

    data = {
        "schema": ACTION_COMBINATION_SCHEMA,
        "schema_version": ACTION_COMBINATION_VERSION,
        "basis": ACTION_BASIS,
        "concurrent_states": True,
        "marginal_component_corners": False,
        "sections": section_results,
        "actions": action_meta,
        "permanent_key": "G",
        "rules": [r.key for r in rules],
    }
    return ActionCombinationResult(
        data=data, envelopes=envelopes,
        permanent_states=permanent_states, action_states=action_states)


def write_action_combination_json(path: str | Path, result: ActionCombinationResult) -> Path:
    p = Path(path)
    atomic_write_text(p, json.dumps(result.to_dict(), ensure_ascii=False,
                                    indent=2, allow_nan=False) + "\n")
    return p


def _exact_keys(obj: Any, required: set[str], optional: set[str], label: str) -> None:
    if not isinstance(obj, dict):
        raise ActionCombinationError(f"{label} 必须是对象")
    missing = sorted(required - set(obj))
    unknown = sorted(set(obj) - required - optional)
    if missing:
        raise ActionCombinationError(f"{label} 缺少字段：{missing}")
    if unknown:
        raise ActionCombinationError(f"{label} 含未知字段：{unknown}")


def _dump_model_or_dict(x: Any) -> dict[str, Any]:
    if hasattr(x, "model_dump"):
        return x.model_dump(mode="json")
    if isinstance(x, Mapping):
        return copy.deepcopy(dict(x))
    raise ActionCombinationError(f"无法序列化对象：{type(x).__name__}")


def serialize_vehicle_action_states_2d(
    states: Mapping[str, Mapping[tuple[int, str], Sequence[EffectState]]],
) -> dict[str, dict[str, list[dict[str, Any]]]]:
    """把 ``vehicle_action_states_2d()`` 的结果转为可写入工程 JSON 的结构。

    截面键以 ``E<单元>_<i|j>`` 字符串保存，状态保留 ``state_id`` 与完整
    ``components``；返回对象可直接作为 ``vehicle_action_states`` 字段写入
    ``bridgestudio.action_cases_2d`` v1 工程。
    """
    if not isinstance(states, Mapping) or not states:
        raise ActionCombinationError(
            "vehicle_action_states 必须是非空的 {作用key: {截面: EffectState 列表}} 对象")
    out: dict[str, dict[str, list[dict[str, Any]]]] = {}
    for raw_key in sorted(states, key=lambda x: str(x)):
        key = str(raw_key).strip()
        if not key or key == "G":
            raise ActionCombinationError("车辆状态作用 key 不能为空或保留名 G")
        by_section = states[raw_key]
        if not isinstance(by_section, Mapping) or not by_section:
            raise ActionCombinationError(f"车辆作用 {key} 的截面状态映射不能为空")
        norm_sections: dict[str, list[dict[str, Any]]] = {}
        for raw_sec in sorted(by_section, key=lambda x: repr(x)):
            sec = _normalize_section_key(raw_sec)
            sec_text = f"E{sec[0]}_{sec[1]}"
            if sec_text in norm_sections:
                raise ActionCombinationError(
                    f"车辆作用 {key} 重复定义截面 {sec}")
            raw_states = by_section[raw_sec]
            if isinstance(raw_states, (str, bytes, Mapping)):
                raise ActionCombinationError(
                    f"车辆作用 {key} 截面 {sec_text} 的状态必须是 EffectState 数组")
            try:
                items = list(raw_states)
            except TypeError as exc:
                raise ActionCombinationError(
                    f"车辆作用 {key} 截面 {sec_text} 的状态必须是 EffectState 数组") from exc
            if not items:
                raise ActionCombinationError(
                    f"车辆作用 {key} 截面 {sec_text} 至少需要一个 EffectState")
            rows: list[dict[str, Any]] = []
            seen_ids: set[str] = set()
            for i, st in enumerate(items):
                if not isinstance(st, EffectState):
                    raise ActionCombinationError(
                        f"车辆作用 {key} 截面 {sec_text} 的第 {i + 1} 个状态不是 EffectState")
                try:
                    clean = EffectState(st.state_id, dict(st.components))
                except (TypeError, ValueError) as exc:
                    raise ActionCombinationError(
                        f"车辆作用 {key} 截面 {sec_text} 的状态非法：{exc}") from exc
                if clean.state_id in seen_ids:
                    raise ActionCombinationError(
                        f"车辆作用 {key} 截面 {sec_text} 的状态 ID 重复：{clean.state_id!r}")
                seen_ids.add(clean.state_id)
                rows.append({
                    "state_id": clean.state_id,
                    "components": dict(clean.components),
                })
            norm_sections[sec_text] = rows
        out[key] = norm_sections
    return out


def parse_vehicle_action_states_2d(
    raw: Any,
) -> dict[str, dict[tuple[int, str], list[EffectState]]]:
    """严格解析工程 JSON 中的 ``vehicle_action_states`` 字段。"""
    if not isinstance(raw, Mapping) or not raw:
        raise ActionCombinationError("vehicle_action_states 必须是非空对象")
    out: dict[str, dict[tuple[int, str], list[EffectState]]] = {}
    for raw_key, by_section in raw.items():
        if not isinstance(raw_key, str):
            raise ActionCombinationError("vehicle_action_states 的作用 key 必须是字符串")
        key = raw_key.strip()
        if not key or key == "G":
            raise ActionCombinationError("车辆状态作用 key 不能为空或保留名 G")
        if key in out:
            raise ActionCombinationError(f"车辆状态作用 key 重复：{key!r}")
        if not isinstance(by_section, Mapping) or not by_section:
            raise ActionCombinationError(f"车辆作用 {key} 的截面状态映射不能为空")
        sections: dict[tuple[int, str], list[EffectState]] = {}
        for raw_sec, rows in by_section.items():
            if not isinstance(raw_sec, str):
                raise ActionCombinationError(
                    f"车辆作用 {key} 的截面键必须是 'E<单元>_<i|j>' 字符串")
            m = _SECTION_KEY_RE.fullmatch(raw_sec.strip())
            if m is None:
                raise ActionCombinationError(
                    f"车辆作用 {key} 的截面键 {raw_sec!r} 非法（应为 E<单元>_<i|j>）")
            sec = (int(m.group(1)), m.group(2))
            if sec[0] <= 0:
                raise ActionCombinationError(
                    f"车辆作用 {key} 的截面单元号必须为正：{raw_sec!r}")
            if sec in sections:
                raise ActionCombinationError(
                    f"车辆作用 {key} 重复定义截面 {raw_sec!r}")
            if not isinstance(rows, list) or not rows:
                raise ActionCombinationError(
                    f"车辆作用 {key} 截面 {raw_sec} 的状态必须是非空数组")
            parsed: list[EffectState] = []
            seen_ids: set[str] = set()
            for i, row in enumerate(rows):
                loc = f"vehicle_action_states.{key}.{raw_sec}[{i}]"
                _exact_keys(row, {"state_id", "components"}, set(), loc)
                sid = row["state_id"]
                if not isinstance(sid, str) or not sid.strip():
                    raise ActionCombinationError(f"{loc}.state_id 必须是非空字符串")
                if sid in seen_ids:
                    raise ActionCombinationError(
                        f"车辆作用 {key} 截面 {raw_sec} 的状态 ID 重复：{sid!r}")
                comps = row["components"]
                if not isinstance(comps, Mapping) or not comps:
                    raise ActionCombinationError(f"{loc}.components 必须是非空对象")
                try:
                    st = EffectState(sid, dict(comps))
                except (TypeError, ValueError) as exc:
                    raise ActionCombinationError(f"{loc} 状态非法：{exc}") from exc
                seen_ids.add(st.state_id)
                parsed.append(st)
            sections[sec] = parsed
        out[key] = sections
    return out


def action_project_to_dict(
    permanent_spec: Any,
    actions: Sequence[VariableAction2D],
    rules: Sequence[CombinationRule] | None = None,
    *,
    rule_template: Mapping[str, Any] | None = None,
    vehicle_action_states: Mapping[
        str, Mapping[tuple[int, str], Sequence[EffectState]]
    ] | None = None,
) -> dict[str, Any]:
    """把基准模型、命名作用和组合规则序列化为可审计 JSON 工程。

    可选 ``vehicle_action_states`` 将已算车辆完整状态写入工程，运行工程时
    对应 ``LiveLoadAction2D`` 不再重算活载影响线。
    """
    from bridge_spec import BridgeSpec
    if not isinstance(permanent_spec, BridgeSpec):
        raise ActionCombinationError("permanent_spec 必须是 BridgeSpec")
    if (rules is None) == (rule_template is None):
        raise ActionCombinationError("必须且只能给 rules 或 rule_template 之一")
    acts: list[dict[str, Any]] = []
    for action in actions:
        if isinstance(action, TemperatureAction2D):
            acts.append({
                "kind": "temperature", "key": action.key,
                "description": action.description,
                "category": action.category,
                "cases": [{"state_id": c.state_id, "elements": c.elements,
                           "values": copy.deepcopy(dict(c.values))}
                          for c in action.cases],
            })
        elif isinstance(action, SettlementAction2D):
            acts.append({
                "kind": "settlement", "key": action.key,
                "description": action.description,
                "category": action.category,
                "cases": [{"state_id": c.state_id,
                           "boundary_values": [
                               {"node": int(nd), "dof": int(dof), "value": float(val)}
                               for (nd, dof), val in c.boundary_values.items()]}
                          for c in action.cases],
            })
        elif isinstance(action, LoadDeltaAction2D):
            acts.append({
                "kind": "load_delta", "key": action.key,
                "description": action.description,
                "category": action.category,
                "cases": [{
                    "state_id": c.state_id,
                    "nodal_loads": [_dump_model_or_dict(x) for x in c.nodal_loads],
                    "elem_loads": [_dump_model_or_dict(x) for x in c.elem_loads],
                } for c in action.cases],
            })
        elif isinstance(action, LiveLoadAction2D):
            acts.append({
                "kind": "live", "key": action.key,
                "description": action.description,
                "category": action.category,
                "impact_mode": action.impact_mode,
                "lanes": [_dump_model_or_dict(x) for x in action.lanes],
            })
        else:
            raise ActionCombinationError(
                f"无法序列化作用类型：{type(action).__name__}")
    out: dict[str, Any] = {
        "schema": ACTION_PROJECT_SCHEMA,
        "schema_version": ACTION_PROJECT_VERSION,
        "permanent_spec": permanent_spec.model_dump(mode="json"),
        "actions": acts,
    }
    if vehicle_action_states is not None:
        live_keys = {str(a.key) for a in actions if isinstance(a, LiveLoadAction2D)}
        serialized = serialize_vehicle_action_states_2d(vehicle_action_states)
        extra = sorted(set(serialized) - live_keys)
        if extra:
            raise ActionCombinationError(
                f"vehicle_action_states 的作用 key 没有对应 LiveLoadAction2D：{extra}")
        out["vehicle_action_states"] = serialized
    if rules is not None:
        out["rules"] = [{
            "key": r.key, "name": r.name,
            "permanent_unfavorable": float(r.permanent_unfavorable),
            "permanent_favorable": float(r.permanent_favorable),
            "variable_coefficients": {str(k): float(v)
                                      for k, v in r.variable_coefficients.items()},
            "basis": r.basis, "use": r.use,
        } for r in rules]
    else:
        out["rule_template"] = copy.deepcopy(dict(rule_template or {}))
    return out


def _load_temperature_case(obj: Any, label: str) -> TemperatureProfileCase2D:
    _exact_keys(obj, {"state_id", "values"}, {"elements"}, label)
    sid = str(obj["state_id"]).strip()
    if not sid:
        raise ActionCombinationError(f"{label} 的 state_id 不能为空")
    vals = obj["values"]
    if not isinstance(vals, dict):
        raise ActionCombinationError(f"{label} 的 values 必须是对象")
    req = ("T1", "T2", "A", "B", "H")
    miss = [k for k in req if k not in vals]
    if miss:
        raise ActionCombinationError(f"{label} 的温度 values 缺少 {miss}")
    try:
        nums = {k: float(vals[k]) for k in req}
    except (TypeError, ValueError) as exc:
        raise ActionCombinationError(f"{label} 的温度 values 必须为数值") from exc
    if not all(math.isfinite(v) for v in nums.values()):
        raise ActionCombinationError(f"{label} 的温度 values 含非有限值")
    if nums["A"] <= 0.0 or nums["H"] <= 0.0:
        raise ActionCombinationError(f"{label} 需要 A>0 且 H>0")
    if nums["B"] > 0.0 and nums["B"] < nums["A"]:
        raise ActionCombinationError(f"{label} 的 B 不能小于 A")
    return TemperatureProfileCase2D(
        state_id=sid, values=copy.deepcopy(vals),
        elements=str(obj.get("elements", "ALL")))


def _load_settlement_case(obj: Any, label: str) -> SettlementCase2D:
    _exact_keys(obj, {"state_id", "boundary_values"}, set(), label)
    sid = str(obj["state_id"]).strip()
    if not sid:
        raise ActionCombinationError(f"{label} 的 state_id 不能为空")
    raw = obj["boundary_values"]
    if not isinstance(raw, list) or not raw:
        raise ActionCombinationError(f"{label} 的 boundary_values 必须是非空数组")
    vals: dict[tuple[int, int], float] = {}
    for i, item in enumerate(raw):
        ilab = f"{label}.boundary_values[{i}]"
        _exact_keys(item, {"node", "dof", "value"}, set(), ilab)
        try:
            nd, dof = int(item["node"]), int(item["dof"])
            val = float(item["value"])
        except (TypeError, ValueError) as exc:
            raise ActionCombinationError(f"{ilab} 的 node/dof/value 非法") from exc
        if dof not in (1, 2, 3) or not math.isfinite(val):
            raise ActionCombinationError(f"{ilab} 的 dof/value 非法")
        if (nd, dof) in vals:
            raise ActionCombinationError(f"{label} 重复定义 ({nd}, dof={dof})")
        vals[(nd, dof)] = val
    return SettlementCase2D(sid, vals)


def _parse_action_category(a: Mapping[str, Any], default: str, label: str) -> str:
    cat = str(a.get("category", default)).strip().lower()
    if cat not in JTG_BASIC_ACTION_CATEGORIES:
        raise ActionCombinationError(
            f"{label} 的 category {cat!r} 不受支持；可选："
            + "/".join(sorted(JTG_BASIC_ACTION_CATEGORIES)))
    return cat


def _load_action_project_obj(obj: Any) -> tuple[
        Any, list[VariableAction2D], list[CombinationRule],
        dict[str, dict[tuple[int, str], list[EffectState]]] | None]:
    from bridge_spec import (BridgeSpec, ElemLoadDef, Lane2D, NodalLoadDef)
    _exact_keys(obj, {"schema", "schema_version", "permanent_spec", "actions"},
                {"rules", "rule_template", "vehicle_action_states"},
                "作用组合工程")
    if obj["schema"] != ACTION_PROJECT_SCHEMA:
        raise ActionCombinationError(
            f"不是 {ACTION_PROJECT_SCHEMA} 工程：{obj['schema']!r}")
    if obj["schema_version"] != ACTION_PROJECT_VERSION:
        raise ActionCombinationError(
            f"不支持的作用组合工程版本：{obj['schema_version']!r}")
    try:
        spec = BridgeSpec.model_validate(obj["permanent_spec"])
    except ValueError as exc:
        raise ActionCombinationError(f"permanent_spec 校验失败：{exc}") from exc

    raw_actions = obj["actions"]
    if not isinstance(raw_actions, list) or not raw_actions:
        raise ActionCombinationError("actions 必须是非空数组")
    actions: list[VariableAction2D] = []
    seen_keys: set[str] = set()
    for i, a in enumerate(raw_actions):
        if not isinstance(a, dict):
            raise ActionCombinationError(f"actions[{i}] 必须是对象")
        kind = str(a.get("kind", "")).strip().lower()
        key = str(a.get("key", "")).strip()
        if not key:
            raise ActionCombinationError(f"actions[{i}] 缺少 key")
        if key in seen_keys:
            raise ActionCombinationError(f"作用 key 重复：{key}")
        seen_keys.add(key)
        desc = str(a.get("description", ""))
        label = f"作用 {key}"
        if kind == "temperature":
            _exact_keys(a, {"kind", "key", "cases"}, {"description", "category"}, label)
            cases = a["cases"]
            if not isinstance(cases, list) or not cases:
                raise ActionCombinationError(f"{label} 的 cases 必须是非空数组")
            parsed = tuple(_load_temperature_case(c, f"{label}.cases[{j}]")
                           for j, c in enumerate(cases))
            _validate_case_ids(parsed, label)
            cat = _parse_action_category(a, "temperature", label)
            actions.append(TemperatureAction2D(key, parsed, desc, cat))
        elif kind == "settlement":
            _exact_keys(a, {"kind", "key", "cases"}, {"description", "category"}, label)
            cases = a["cases"]
            if not isinstance(cases, list) or not cases:
                raise ActionCombinationError(f"{label} 的 cases 必须是非空数组")
            parsed_s = tuple(_load_settlement_case(c, f"{label}.cases[{j}]")
                             for j, c in enumerate(cases))
            _validate_case_ids(parsed_s, label)
            cat = _parse_action_category(a, "settlement_concrete", label)
            actions.append(SettlementAction2D(key, parsed_s, desc, cat))
        elif kind == "load_delta":
            _exact_keys(a, {"kind", "key", "cases"}, {"description", "category"}, label)
            cases = a["cases"]
            if not isinstance(cases, list) or not cases:
                raise ActionCombinationError(f"{label} 的 cases 必须是非空数组")
            parsed_l: list[LoadDeltaCase2D] = []
            for j, c in enumerate(cases):
                clab = f"{label}.cases[{j}]"
                _exact_keys(c, {"state_id"}, {"nodal_loads", "elem_loads"}, clab)
                sid = str(c["state_id"]).strip()
                if not sid:
                    raise ActionCombinationError(f"{clab} 的 state_id 不能为空")
                nl = c.get("nodal_loads", [])
                el = c.get("elem_loads", [])
                if not isinstance(nl, list) or not isinstance(el, list):
                    raise ActionCombinationError(f"{clab} 的荷载必须是数组")
                try:
                    nods = tuple(NodalLoadDef.model_validate(x) for x in nl)
                    elems = tuple(ElemLoadDef.model_validate(x) for x in el)
                except ValueError as exc:
                    raise ActionCombinationError(f"{clab} 的荷载格式非法：{exc}") from exc
                parsed_l.append(LoadDeltaCase2D(sid, nods, elems))
            _validate_case_ids(parsed_l, label)
            cat = _parse_action_category(a, "other", label)
            actions.append(LoadDeltaAction2D(key, tuple(parsed_l), desc, cat))
        elif kind == "live":
            _exact_keys(a, {"kind", "key"},
                        {"description", "lanes", "category", "impact_mode"}, label)
            raw_lanes = a.get("lanes", [])
            if not isinstance(raw_lanes, list):
                raise ActionCombinationError(f"{label} 的 lanes 必须是数组")
            try:
                lanes = tuple(Lane2D.model_validate(x) for x in raw_lanes)
            except ValueError as exc:
                raise ActionCombinationError(f"{label} 的 lanes 格式非法：{exc}") from exc
            cat = _parse_action_category(a, "vehicle", label)
            impact_mode = str(a.get("impact_mode", "include")).strip().lower()
            if impact_mode not in LIVE_IMPACT_MODES:
                raise ActionCombinationError(
                    f"{label} 的 impact_mode 只能是 include/exclude")
            actions.append(LiveLoadAction2D(key, lanes, desc, cat, impact_mode))
        else:
            raise ActionCombinationError(f"未知作用 kind：{kind!r}")

    rules: list[CombinationRule] = []
    has_rules, has_template = "rules" in obj, "rule_template" in obj
    if has_rules == has_template:
        raise ActionCombinationError(
            "作用组合工程必须且只能给 rules 或 rule_template 之一")
    if has_rules:
        raw_rules = obj["rules"]
        if not isinstance(raw_rules, list) or not raw_rules:
            raise ActionCombinationError("rules 必须是非空数组")
        seen_rules: set[str] = set()
        for i, r in enumerate(raw_rules):
            rlab = f"rules[{i}]"
            _exact_keys(r, {"key", "name", "permanent_unfavorable", "permanent_favorable",
                            "variable_coefficients", "basis"}, {"use"}, rlab)
            rk = str(r["key"]).strip()
            if not rk or rk in seen_rules:
                raise ActionCombinationError(f"{rlab} 的 key 为空或重复：{rk!r}")
            seen_rules.add(rk)
            vc = r["variable_coefficients"]
            if not isinstance(vc, dict):
                raise ActionCombinationError(f"{rlab} 的 variable_coefficients 必须是对象")
            try:
                rule = CombinationRule(
                    key=rk, name=str(r["name"]),
                    permanent_unfavorable=float(r["permanent_unfavorable"]),
                    permanent_favorable=float(r["permanent_favorable"]),
                    variable_coefficients={str(k): float(v) for k, v in vc.items()},
                    basis=str(r["basis"]), use=str(r.get("use", "")))
            except (TypeError, ValueError) as exc:
                raise ActionCombinationError(f"{rlab} 规则非法：{exc}") from exc
            rules.append(rule)
    else:
        tmpl = obj["rule_template"]
        _exact_keys(tmpl, {"standard", "limit_state"},
                    {"safety_class", "safety_factor", "leading_actions",
                     "coefficient_overrides", "vehicle_impact_factor"}, "rule_template")
        if str(tmpl["standard"]).strip() != "JTG D60-2015":
            raise ActionCombinationError(
                f"不支持的自动规则标准：{tmpl['standard']!r}（当前仅 JTG D60-2015）")
        limit_state = str(tmpl["limit_state"]).strip().lower()
        if limit_state not in ("basic", "frequent", "quasi", "all"):
            raise ActionCombinationError(
                "rule_template.limit_state 只能是 basic/frequent/quasi/all")
        if "leading_actions" in tmpl and tmpl["leading_actions"] is not None \
                and not isinstance(tmpl["leading_actions"], list):
            raise ActionCombinationError("rule_template.leading_actions 必须是数组或 null")
        if "coefficient_overrides" in tmpl \
                and not isinstance(tmpl["coefficient_overrides"], dict):
            raise ActionCombinationError("rule_template.coefficient_overrides 必须是对象")
        if limit_state in ("frequent", "quasi") \
                and tmpl.get("vehicle_impact_factor") is not None:
            raise ActionCombinationError(
                "频遇/准永久组合必须不计冲击，不能设置 vehicle_impact_factor")

        live_vehicle = [a for a in actions
                        if isinstance(a, LiveLoadAction2D)
                        and _action_category(a) == "vehicle"]
        need_sls = limit_state in ("frequent", "quasi", "all")
        if need_sls:
            bad_modes = [a.key for a in live_vehicle
                         if str(a.impact_mode).strip().lower() != "exclude"]
            if bad_modes:
                raise ActionCombinationError(
                    "频遇/准永久组合要求活载 impact_mode='exclude'（汽车不计冲击），"
                    f"当前作用 {bad_modes} 仍含冲击；请修改仍含冲击的 LiveLoadAction2D")

        categories = categories_from_actions(actions)
        if limit_state in ("basic", "all") and live_vehicle:
            modes = {str(a.impact_mode).strip().lower() for a in live_vehicle}
            if modes == {"include"}:
                if limit_state == "all":
                    raise ActionCombinationError(
                        "limit_state='all' 需要同一套活载状态同时满足含冲击基本组合"
                        "与不计冲击频遇/准永久组合；请用 impact_mode='exclude' 并提供 "
                        "vehicle_impact_factor")
                if tmpl.get("vehicle_impact_factor") not in (None, 1, 1.0):
                    raise ActionCombinationError(
                        "活载 impact_mode='include' 已含冲击，不能再设置 "
                        "vehicle_impact_factor")
                basic_impact = 1.0
            elif modes == {"exclude"}:
                if tmpl.get("vehicle_impact_factor") is not None:
                    try:
                        basic_impact = float(tmpl["vehicle_impact_factor"])
                    except (TypeError, ValueError) as exc:
                        raise ActionCombinationError(
                            "vehicle_impact_factor 必须为数值") from exc
                else:
                    factors: set[float] = set()
                    auto_seen = False
                    for a in live_vehicle:
                        lanes = list(a.lanes) if a.lanes else list(spec.lanes)
                        if not lanes:
                            raise ActionCombinationError(
                                f"活载作用 {a.key} 没有可推断冲击系数的车道")
                        for lane in lanes:
                            imp = float(getattr(lane, "impact", 1.0) or 1.0)
                            if not math.isfinite(imp) or imp <= 0.0:
                                raise ActionCombinationError(
                                    f"活载作用 {a.key} 的车道冲击系数非法")
                            if abs(imp - 1.0) <= 1e-12:
                                auto_seen = True
                                factors = set()
                                break
                            factors.add(round(imp, 12))
                        if auto_seen:
                            break
                    basic_impact = (next(iter(factors))
                                    if not auto_seen and len(factors) == 1 else None)
                if basic_impact is None:
                    raise ActionCombinationError(
                        "基本组合使用 impact_mode='exclude' 活载时必须给 "
                        "rule_template.vehicle_impact_factor（自动冲击系数须由内核计算后显式传入）")
            else:
                raise ActionCombinationError(
                    "同一工程中多个活载 vehicle 作用的 impact_mode 不一致，无法生成自动规则")
        else:
            basic_impact = 1.0

        generated: list[CombinationRule] = []
        if limit_state in ("basic", "all"):
            generated.extend(jtg_d60_2015_basic_rules(
                categories,
                safety_class=str(tmpl.get("safety_class", "II")),
                safety_factor=tmpl.get("safety_factor"),
                leading_actions=tmpl.get("leading_actions"),
                coefficient_overrides=tmpl.get("coefficient_overrides"),
                vehicle_impact_factor=basic_impact).rules)
        if limit_state in ("frequent", "all"):
            generated.extend(jtg_d60_2015_frequent_rules(
                categories,
                coefficient_overrides=tmpl.get("coefficient_overrides")).rules)
        if limit_state in ("quasi", "all"):
            generated.extend(jtg_d60_2015_quasi_rules(
                categories,
                coefficient_overrides=tmpl.get("coefficient_overrides")).rules)
        rules = generated
    vehicle_states = None
    if "vehicle_action_states" in obj:
        vehicle_states = parse_vehicle_action_states_2d(obj["vehicle_action_states"])
        live_keys = {str(a.key) for a in actions
                     if isinstance(a, LiveLoadAction2D)}
        extra = sorted(set(vehicle_states) - live_keys)
        if extra:
            raise ActionCombinationError(
                "vehicle_action_states 的作用 key 没有对应 LiveLoadAction2D："
                + str(extra))
    return spec, actions, rules, vehicle_states


def load_action_project_2d(
    source: str | Path | Mapping[str, Any],
) -> tuple[Any, list[VariableAction2D], list[CombinationRule]]:
    """读取 bridgestudio.action_cases_2d v1 JSON 或对象，返回 (基准模型, 作用, 规则)。"""
    spec, actions, rules, _vehicle = load_action_project_2d_full(source)
    return spec, actions, rules


def load_action_project_2d_full(
    source: str | Path | Mapping[str, Any],
) -> tuple[Any, list[VariableAction2D], list[CombinationRule],
           dict[str, dict[tuple[int, str], list[EffectState]]] | None]:
    """读取工程并额外返回可选 ``vehicle_action_states``（无则 None）。"""
    if isinstance(source, Mapping):
        obj = copy.deepcopy(dict(source))
    else:
        obj = json.loads(Path(source).read_text(encoding="utf-8"))
    return _load_action_project_obj(obj)


def run_action_project_2d(
    project: str | Path | Mapping[str, Any],
    out_dir: str | Path,
    output_path: str | Path | None = None,
    *,
    timeout: float = 120.0,
    max_states: int = 200_000,
) -> ActionCombinationResult:
    """一键运行命名作用工程；可选原子写审计 JSON。"""
    spec, actions, rules, vehicle_states = load_action_project_2d_full(project)
    result = solve_action_combinations_2d(
        spec, actions, rules, out_dir, timeout=timeout, max_states=max_states,
        vehicle_action_states=vehicle_states)
    if output_path is not None:
        write_action_combination_json(output_path, result)
    return result


def _cli(argv: Sequence[str] | None = None) -> int:
    import argparse
    ap = argparse.ArgumentParser(description="BridgeStudio 2D 命名作用与完整状态组合")
    ap.add_argument("project", help="bridgestudio.action_cases_2d v1 JSON")
    ap.add_argument("-o", "--output", required=True, help="输出组合包络审计 JSON")
    ap.add_argument("--work-dir", default=None, help="各作用求解工作目录（默认输出旁 _work）")
    ap.add_argument("--timeout", type=float, default=120.0)
    ap.add_argument("--max-states", type=int, default=200_000)
    ap.add_argument("--report-dir", default=None,
                    help="另写 HTML/DOCX/CSV 四出口计算书目录（默认不写）")
    ap.add_argument("--report-stem", default="action_combination")
    ap.add_argument("--report-pdf", action="store_true",
                    help="计算书额外生成 PDF（需要本机浏览器）")
    ap.add_argument("--report-max-rows", type=int, default=1000)
    args = ap.parse_args(argv)
    out = Path(args.output)
    work = (Path(args.work_dir) if args.work_dir else
            out.resolve().parent / (out.stem + "_work"))
    try:
        result = run_action_project_2d(
            args.project, work, out, timeout=args.timeout, max_states=args.max_states)
        if args.report_dir:
            from action_combination_report import write_action_combination_report
            paths = write_action_combination_report(
                result, args.report_dir, stem=args.report_stem,
                pdf=args.report_pdf, max_control_rows=args.report_max_rows)
            print("已写出计算书：" + "，".join(f"{k}={v}" for k, v in paths.items()))
    except (OSError, UnicodeError, json.JSONDecodeError, RuntimeError,
            ActionCombinationError, ValueError) as exc:
        print(f"失败：{type(exc).__name__}: {exc}")
        return 1
    print(f"OK：{len(result.data['sections'])} 个截面 × {len(result.data['rules'])} 条规则 -> {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(_cli())
