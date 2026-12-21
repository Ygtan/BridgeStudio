"""2D 命名作用工况与完整状态组合（线性静力，opt-in）。

本模块把“结构 + 永久作用”基准和若干命名可变作用（活载、日照折线温度、支座
沉降、附加节点/单元荷载）分别送入 FEM-Eigen 求解，再利用线性叠加隔离每个
可变作用，最后调用 ``load_combination.combine_rules`` 在同一组完整响应状态上
做组合。每个状态同时包含 N / My / Vz 以及由同一截面属性换算的线性应力分量，
不会把不同加载位置的分量极值拼成伪并发工况。

已算出的 2D 实际车辆列阵完整状态可经 ``vehicle_action_states_2d()`` 接入对应
``LiveLoadAction2D``（``vehicle_action_states=``），此时不重算活载影响线，组合
截面收敛到车辆状态覆盖的 BEAM 梁端，未覆盖截面不补零。

边界：仅支持 ``analysis='LINEAR'``、且不含 CABLE/STRUT 活动集的二维模型。
无阶段模型直接以基准永久荷载作 G；施工阶段模型可用固定线性阶段荷载、
固定有效系数或 ``STAGEEVOL=1`` 龄期演化的等效预张拉（含阶段放张/重新激活
``PRESTRESS_OFF/ON``），以及阶段级徐变/收缩或模型龄期曲线驱动的阶段时变，
阶段规范温度梯度、阶段支座增减（体系转换）与阶段卸荷（``*STAGE_UNLOAD``），
取最终阶段累计 ``final_beam`` 作为 G（已含徐变/收缩/阶段龄期、阶段温度梯度、
阶段支座变换与卸荷效应）。可变温度/
沉降/活载/附加荷载/追加永久分量在清除阶段温度与时变参数后的成桥线性结构上
瞬时增量求解，其中阶段支座增减后的成桥增量沿用最终阶段约束且约束值归零；
组合侧不重演时变，也不重算阶段温度、阶段支座变换或阶段卸荷。阶段 ``TIME`` 用于 ``STAGEEVOL=1`` 或
模型徐变/收缩龄期曲线（有限、不倒退，且同阶段不得与阶段徐变/收缩混用）；
模型顶层 ``*CREEP``/``*SHRINKAGE`` 与顶层温度、索/非线性显式拒绝。规范组合
系数由调用方以 ``CombinationRule`` 显式给出并写 basis，本模块不猜系数。
支持带 ``BridgeSpec.releases`` 的梁端释放模型：永久基准、各可变作用与
追加永久分量沿用同一释放凝聚，释放端对应 N/My/Vz 在状态与组合包络中保持 0，
结果写入 ``release_condensation`` 校验元数据；无释放模型不增加该字段。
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
_RELEASE_COMPONENT_MAP_2D = {"N": "N", "V": "Vz", "M": "My"}
_RELEASE_COMPONENT_ORDER_2D = ("N", "My", "Vz")


class ActionCombinationError(ValueError):
    """命名作用定义、模型前提或解结果不自洽；不做静默补零/近似。"""


@dataclass(frozen=True)
class PermanentLoadComponent2D:
    """在永久基准模型上追加的永久作用分量（线性静力差值，不进入可变枚举）。

    ``key`` 不能是 ``G``，也不能与可变作用重名；求解时对“基准模型 + 本分量
    荷载”作一次静力解并减去基准解，作为该永久分量的完整效应状态。
    """

    key: str
    nodal_loads: tuple[Any, ...] = ()
    elem_loads: tuple[Any, ...] = ()
    description: str = ""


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
# JTG D60-2015 表 4.1.5-2 永久作用分项系数（不利 / 有利，未乘 γ0）。
# 注：表序号 1 中钢桥采用钢桥面板时取 1.1（steel_gravity）；采用混凝土桥面板
# 时取 1.2（concrete_gravity）。基础变位作用在当前程序中作为支座沉降作用
# （settlement_concrete / settlement_steel）处理，不在此表重复登记。
JTG_PERMANENT_CATEGORIES: dict[str, tuple[float, float]] = {
    "concrete_gravity": (1.2, 1.0),
    "steel_gravity": (1.1, 1.0),
    "prestress": (1.2, 1.0),
    "soil_gravity": (1.2, 1.0),
    "shrinkage_creep": (1.0, 1.0),
    "earth_pressure": (1.4, 1.0),
    "buoyancy": (1.0, 1.0),
}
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
    permanent_categories: Mapping[str, str] = field(default_factory=dict)
    permanent_coefficients: Mapping[str, Mapping[str, float]] = field(default_factory=dict)


def _normalize_permanent_pair(raw: Any, label: str) -> dict[str, float]:
    """规范化单个永久分量的不利/有利完整系数。"""
    if isinstance(raw, Mapping):
        if set(raw) != {"unfavorable", "favorable"}:
            raise ActionCombinationError(
                f"{label} 必须且只能给 unfavorable/favorable")
        raw_u, raw_f = raw["unfavorable"], raw["favorable"]
    elif isinstance(raw, Sequence) and not isinstance(raw, (str, bytes)) \
            and len(raw) == 2:
        raw_u, raw_f = raw[0], raw[1]
    else:
        raise ActionCombinationError(
            f"{label} 必须给 unfavorable/favorable 或二元系数")
    out: dict[str, float] = {}
    for name, value in (("unfavorable", raw_u), ("favorable", raw_f)):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ActionCombinationError(f"{label}.{name} 必须为数值")
        val = float(value)
        if not math.isfinite(val) or val < 0.0:
            raise ActionCombinationError(f"{label}.{name} 必须为有限非负数")
        out[name] = val
    return out


def _resolve_permanent_template_factors(
    permanent_actions: Sequence[str] | None,
    permanent_categories: Mapping[str, str] | None,
    permanent_coefficients: Mapping[str, Any] | None,
    *,
    g0: float,
    base_unfav: float,
    base_fav: float,
) -> tuple[dict[str, dict[str, float]], str]:
    """解析 JTG 永久分量类别/显式系数，返回逐分量完整系数与 basis 片段。"""
    actions: list[str] | None = None
    if permanent_actions is not None:
        if isinstance(permanent_actions, (str, bytes)):
            raise ActionCombinationError("permanent_actions 必须是作用名数组")
        actions = []
        for raw in permanent_actions:
            key = str(raw).strip()
            if not key:
                raise ActionCombinationError("permanent_actions 含空作用名")
            if key in actions:
                raise ActionCombinationError(f"permanent_actions 作用名重复：{key}")
            actions.append(key)

    cats: dict[str, str] = {}
    if permanent_categories is not None:
        if not isinstance(permanent_categories, Mapping):
            raise ActionCombinationError("permanent_categories 必须是对象")
        for raw_key, raw_cat in permanent_categories.items():
            key = str(raw_key).strip()
            if not key:
                raise ActionCombinationError("permanent_categories 含空作用名")
            cat = str(raw_cat).strip().lower()
            if cat not in JTG_PERMANENT_CATEGORIES:
                raise ActionCombinationError(
                    f"永久作用 {key} 的类别 {raw_cat!r} 不受支持；可选："
                    + "/".join(JTG_PERMANENT_CATEGORIES))
            cats[key] = cat

    coeffs: dict[str, dict[str, float]] = {}
    if permanent_coefficients is not None:
        if not isinstance(permanent_coefficients, Mapping):
            raise ActionCombinationError("permanent_coefficients 必须是对象")
        for raw_key, raw_pair in permanent_coefficients.items():
            key = str(raw_key).strip()
            if not key:
                raise ActionCombinationError("permanent_coefficients 含空作用名")
            coeffs[key] = _normalize_permanent_pair(
                raw_pair, f"permanent_coefficients.{key}")

    if actions is not None:
        known = set(actions)
        bad_cats = sorted(set(cats) - known)
        if bad_cats:
            raise ActionCombinationError(
                f"permanent_categories 引用了未知永久作用：{bad_cats}")
        bad_coeffs = sorted(set(coeffs) - known)
        if bad_coeffs:
            raise ActionCombinationError(
                f"permanent_coefficients 引用了未知永久作用：{bad_coeffs}")
    overlap = sorted(set(cats) & set(coeffs))
    if overlap:
        raise ActionCombinationError(
            f"同一永久作用不能同时给分类和显式覆盖：{overlap}")

    keys = list(actions) if actions is not None else sorted(set(cats) | set(coeffs))
    # 单 G 聚合兼容口径：未给任何分量类别/覆盖时不写 per-action 字段，
    # 规则继续只用 permanent_unfavorable/favorable 标量，旧 JSON 保持逐位不变。
    if actions is not None and keys == ["G"] and not cats and not coeffs:
        return {}, ""

    resolved: dict[str, dict[str, float]] = {}
    parts: list[str] = []
    for key in keys:
        if key in coeffs:
            pair = dict(coeffs[key])
            source = "explicit"
        elif key in cats:
            raw_u, raw_f = JTG_PERMANENT_CATEGORIES[cats[key]]
            pair = {"unfavorable": raw_u * g0, "favorable": raw_f * g0}
            source = cats[key]
        else:
            pair = {"unfavorable": base_unfav, "favorable": base_fav}
            source = "default"
        resolved[key] = pair
        parts.append(
            f"{key}={pair['unfavorable']:g}/{pair['favorable']:g}（{source}）")
    return resolved, "；".join(parts)


def jtg_d60_2015_basic_rules(
    categories: Mapping[str, str],
    *,
    safety_class: str = "II",
    safety_factor: float | None = None,
    leading_actions: Sequence[str] | None = None,
    coefficient_overrides: Mapping[str, float] | None = None,
    vehicle_impact_factor: float = 1.0,
    permanent_actions: Sequence[str] | None = None,
    permanent_categories: Mapping[str, str] | None = None,
    permanent_coefficients: Mapping[str, Any] | None = None,
) -> JtgRuleBook:
    """生成 JTG D60-2015 §4.1.5 承载能力基本组合规则（2D 线性命名作用）。

    ``categories`` 把每个可变作用 key 映射到 vehicle / temperature / crowd /
    wind / other / settlement_concrete / settlement_steel。规则系数严格按 4.1.5
    的通用式给出：安全等级、永久作用、主导可变作用、伴随作用 ψc、风荷载与
    支座变位表 4.1.5-2 分别计算；``coefficient_overrides`` 可按最终系数覆盖，
    覆盖记录写入每条规则的 ``basis``。

    永久作用可按 ``permanent_actions`` 列出的分量分别给系数：
    ``permanent_categories`` 按 JTG D60-2015 表 4.1.5-2 分类并乘 γ0，
    ``permanent_coefficients`` 直接给最终系数（不再乘 γ0）。未列出的分量
    沿用永久作用标量默认（1.2×γ0/1.0×γ0，或被 ``coefficient_overrides``
    覆盖后的标量）。单 G 且未给分量分类/覆盖时保持旧标量写法不变。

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

    perm_unfav = 1.2 * g0
    perm_fav = 1.0 * g0
    if "permanent_unfavorable" in overrides:
        perm_unfav = overrides["permanent_unfavorable"]
    if "permanent_favorable" in overrides:
        perm_fav = overrides["permanent_favorable"]
    resolved_perm, perm_note = _resolve_permanent_template_factors(
        permanent_actions, permanent_categories, permanent_coefficients,
        g0=g0, base_unfav=perm_unfav, base_fav=perm_fav)

    rules: list[CombinationRule] = []
    for lead in leads:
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
            "混凝土 0.5 / 钢结构 1.0；永久作用默认按混凝土/圬工重力 1.2/1.0，"
            "钢桥面板重力 1.1/1.0、土侧压力 1.4/1.0、水浮力 1.0/1.0 等由分量类别给出；"
            + (f"永久分量最终系数：{perm_note}；" if perm_note else "")
            + f"车辆冲击系数={impact:g}"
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
            use="承载能力极限状态基本组合（自动生成规则；覆盖值须工程师复核）",
            permanent_coefficients=copy.deepcopy(resolved_perm)))
    return JtgRuleBook(
        standard="JTG D60-2015", limit_state="basic", safety_class=sc,
        safety_factor=g0, leading_actions=tuple(leads), rules=tuple(rules),
        categories=copy.deepcopy(cat), coefficient_overrides=copy.deepcopy(overrides),
        vehicle_impact_factor=impact,
        permanent_categories=copy.deepcopy(dict(permanent_categories or {})),
        permanent_coefficients=copy.deepcopy(resolved_perm))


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


_RULE_TEMPLATE_OPTIONAL_2D = frozenset({
    "safety_class", "safety_factor", "leading_actions",
    "coefficient_overrides", "vehicle_impact_factor",
    "permanent_categories", "permanent_coefficients",
})


def _parse_rule_template_header_2d(raw_template: Any) -> tuple[dict[str, Any], str]:
    if not isinstance(raw_template, Mapping):
        raise ActionCombinationError("rule_template 必须是对象")
    tmpl = dict(raw_template)
    _exact_keys(tmpl, {"standard", "limit_state"},
                set(_RULE_TEMPLATE_OPTIONAL_2D), "rule_template")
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
            and tmpl["coefficient_overrides"] is not None \
            and not isinstance(tmpl["coefficient_overrides"], dict):
        raise ActionCombinationError("rule_template.coefficient_overrides 必须是对象")
    for key in ("permanent_categories", "permanent_coefficients"):
        if key in tmpl and tmpl[key] is not None and not isinstance(tmpl[key], dict):
            raise ActionCombinationError(f"rule_template.{key} 必须是对象")
    if limit_state in ("frequent", "quasi") \
            and tmpl.get("vehicle_impact_factor") is not None:
        raise ActionCombinationError(
            "频遇/准永久组合必须不计冲击，不能设置 vehicle_impact_factor")
    if limit_state in ("frequent", "quasi") and any(
            tmpl.get(k) is not None
            for k in ("permanent_categories", "permanent_coefficients")):
        raise ActionCombinationError(
            "频遇/准永久组合永久作用取标准值 1.0，不接受 "
            "permanent_categories/permanent_coefficients；如需覆盖请用显式 rules")
    return tmpl, limit_state


def _rules_from_template_2d(
    spec: Any,
    actions: Sequence[VariableAction2D],
    raw_template: Any,
    *,
    permanent_keys: Sequence[str] | None = None,
) -> list[CombinationRule]:
    """按 JTG D60-2015 模板生成 2D 显式规则（含活载冲击口径核对）。"""
    tmpl, limit_state = _parse_rule_template_header_2d(raw_template)
    live_vehicle = [a for a in actions
                    if isinstance(a, LiveLoadAction2D)
                    and _action_category(a) == "vehicle"]
    need_sls = limit_state in ("frequent", "quasi", "all")
    if need_sls:
        bad_modes = [a.key for a in live_vehicle
                     if str(a.impact_mode).strip().lower() != "exclude"]
        if bad_modes:
            if limit_state == "all":
                raise ActionCombinationError(
                    "limit_state='all' 需要同一套活载状态同时满足含冲击基本组合"
                    "与不计冲击频遇/准永久组合；请用 impact_mode='exclude' 并提供 "
                    "vehicle_impact_factor")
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
                if not math.isfinite(basic_impact) or basic_impact <= 0.0:
                    raise ActionCombinationError(
                        "vehicle_impact_factor 必须为正的有限数")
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
            vehicle_impact_factor=basic_impact,
            permanent_actions=permanent_keys,
            permanent_categories=tmpl.get("permanent_categories"),
            permanent_coefficients=tmpl.get("permanent_coefficients")).rules)
    if limit_state in ("frequent", "all"):
        generated.extend(jtg_d60_2015_frequent_rules(
            categories, coefficient_overrides=tmpl.get("coefficient_overrides")).rules)
    if limit_state in ("quasi", "all"):
        generated.extend(jtg_d60_2015_quasi_rules(
            categories, coefficient_overrides=tmpl.get("coefficient_overrides")).rules)
    return generated


@dataclass
class ActionCombinationResult:
    """组合结果容器；``data`` 可直接 JSON 序列化。"""

    data: dict[str, Any]
    envelopes: dict[tuple[int, str], dict[str, CombinedEnvelope]] = field(default_factory=dict)
    permanent_states: dict[tuple[int, str], list[EffectState]] = field(default_factory=dict)
    action_states: dict[str, dict[tuple[int, str], list[EffectState]]] = field(default_factory=dict)
    permanent_keys: tuple[str, ...] = ("G",)

    def to_dict(self) -> dict[str, Any]:
        return copy.deepcopy(self.data)


def _kind_value(kind: Any) -> str:
    return str(getattr(kind, "value", kind)).upper()


def _elem_kind_map(spec: Any) -> dict[int, str]:
    return {int(t.id): _kind_value(t.kind) for t in getattr(spec, "elem_types", []) or []}


def _release_condensation_info_2d(spec: Any) -> dict[str, Any]:
    """校验并汇总 2D 梁端释放；无释放时 ``enabled=False`` 零污染。"""
    releases = list(getattr(spec, "releases", []) or [])
    if not releases:
        return {"enabled": False, "release_count": 0,
                "released_dofs": 0, "ends": []}
    kinds = _elem_kind_map(spec)
    elem_by_id = {int(e.id): e for e in getattr(spec, "elements", []) or []}
    grouped: dict[tuple[int, str], list[str]] = {}
    for rel in releases:
        try:
            eid = int(getattr(rel, "elem"))
        except (TypeError, ValueError) as exc:
            raise ActionCombinationError("2D 梁端释放 elem 必须为整数") from exc
        elem = elem_by_id.get(eid)
        if elem is None:
            raise ActionCombinationError(
                f"2D 梁端释放引用了不存在的单元 {eid}")
        if kinds.get(int(elem.type_id)) != "BEAM":
            raise ActionCombinationError(
                f"2D 梁端释放仅适用于 BEAM 单元；单元 {eid} 不是梁")
        end_raw = str(getattr(rel, "end", "I")).strip().upper()
        if end_raw in ("I", "1"):
            end = "I"
        elif end_raw in ("J", "2"):
            end = "J"
        else:
            raise ActionCombinationError(
                f"2D 梁端释放 {eid} 的端部 {end_raw!r} 非法（应为 I/J）")
        raw_types = list(getattr(rel, "types", []) or [])
        if not raw_types:
            raise ActionCombinationError(
                f"2D 梁端释放 {eid} {end} 没有释放分量")
        bucket = grouped.setdefault((eid, end), [])
        for raw_type in raw_types:
            comp = _RELEASE_COMPONENT_MAP_2D.get(str(raw_type).strip().upper())
            if comp is None:
                raise ActionCombinationError(
                    f"2D 梁端释放 {eid} {end} 含不支持的分量 {raw_type!r}")
            if comp in bucket:
                raise ActionCombinationError(
                    f"2D 梁端释放 {eid} {end} 的分量 {comp} 重复")
            bucket.append(comp)
    ends: list[dict[str, Any]] = []
    for eid, end in sorted(grouped, key=lambda key: (key[0], 0 if key[1] == "I" else 1)):
        comps = sorted(grouped[(eid, end)],
                       key=_RELEASE_COMPONENT_ORDER_2D.index)
        ends.append({"elem": int(eid), "end": end, "components": comps})
    return {
        "enabled": True,
        "release_count": len(releases),
        "released_dofs": sum(len(row["components"]) for row in ends),
        "ends": ends,
    }


def _audit_release_condensation_2d(
        info: Mapping[str, Any],
        permanent_states: Mapping[tuple[int, str], Sequence[EffectState]],
        action_states: Mapping[str, Mapping[tuple[int, str], Sequence[EffectState]]],
        envelopes: Mapping[tuple[int, str], Mapping[str, CombinedEnvelope]],
        live_lane_factors: Sequence[Mapping[str, Any]] = (),
) -> dict[str, Any]:
    """核对释放分量在永久、各作用状态及组合包络中保持 0。"""
    out = copy.deepcopy(dict(info))
    if not out.get("enabled"):
        return out
    comps_all = sorted({c for row in out.get("ends", [])
                        for c in row.get("components", [])},
                       key=_RELEASE_COMPONENT_ORDER_2D.index)
    scales = {comp: 0.0 for comp in comps_all}
    for states in permanent_states.values():
        for st in states:
            for comp in comps_all:
                scales[comp] = max(scales[comp],
                                   abs(float(st.components.get(comp, 0.0))))
    for by_sec in action_states.values():
        for states in by_sec.values():
            for st in states:
                for comp in comps_all:
                    scales[comp] = max(scales[comp],
                                       abs(float(st.components.get(comp, 0.0))))
    checks: list[dict[str, Any]] = []
    unchecked: list[str] = []
    worst_ratio = 0.0
    for row in out.get("ends", []):
        eid = int(row["elem"])
        end_label = str(row["end"]).upper()
        sec = (eid, end_label.lower())
        for comp in row.get("components", []):
            if sec not in permanent_states:
                unchecked.append(f"E{eid}_{end_label.lower()}:{comp}")
                continue
            vals: list[float] = []
            for st in permanent_states[sec]:
                if comp not in st.components:
                    raise ActionCombinationError(
                        f"释放端 E{eid}_{end_label.lower()} 缺少分量 {comp}")
                vals.append(float(st.components[comp]))
            for by_sec in action_states.values():
                for st in by_sec.get(sec, []):
                    if comp not in st.components:
                        raise ActionCombinationError(
                            f"释放端 E{eid}_{end_label.lower()} 的作用状态缺少分量 {comp}")
                    vals.append(float(st.components[comp]))
            for env in envelopes.get(sec, {}).values():
                if comp in env.min_values:
                    vals.append(float(env.min_values[comp]))
                if comp in env.max_values:
                    vals.append(float(env.max_values[comp]))
            if not vals:
                raise ActionCombinationError(
                    f"释放端 E{eid}_{end_label.lower()} 没有可审计的 {comp} 状态")
            residual = max(abs(v) for v in vals)
            if not math.isfinite(residual):
                raise ActionCombinationError(
                    f"释放端 E{eid}_{end_label.lower()} {comp} 出现非有限值")
            tol = max(1e-7, 1e-9 * scales.get(comp, 0.0))
            ratio = residual / tol
            worst_ratio = max(worst_ratio, ratio)
            checks.append({
                "elem": eid, "end": end_label, "component": comp,
                "max_abs_residual": residual, "tolerance": tol,
                "ratio": ratio, "ok": residual <= tol,
            })
            if residual > tol:
                raise ActionCombinationError(
                    f"释放端梁端内力未归零：E{eid}_{end_label.lower()} {comp} "
                    f"最大残差 {residual:.6g} > 容差 {tol:.3g}")
    out["zero_check"] = {
        "ok": True,
        "checked_dofs": len(checks),
        "unchecked_dofs": unchecked,
        "all_checked": not unchecked,
        "max_residual_ratio": worst_ratio,
        "checks": checks,
    }
    if live_lane_factors:
        out["live_lane_factors"] = [copy.deepcopy(dict(x)) for x in live_lane_factors]
    return out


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


def _model_has_time_effects_2d(spec: Any) -> bool:
    """模型是否配置了会使阶段 TIME 产生徐变/收缩的长期作用。"""
    return any(_model_age_curve_flags_2d(spec))


def _model_age_curve_flags_2d(spec: Any) -> tuple[bool, bool]:
    """返回 2D 模型是否配置了随阶段 TIME 发展的徐变/收缩龄期曲线。

    顶层 ``*CREEP``/``*SHRINKAGE`` 是一次性初应变，不随阶段 TIME 发展，
    不计入这里。
    """
    def _num(name: str) -> float:
        try:
            return float(getattr(spec, name, 0.0) or 0.0)
        except (TypeError, ValueError):
            return 0.0

    creep = bool(
        str(getattr(spec, "creep_model", "") or "").strip()
        or _num("creep_phi0") > 0.0
        or _num("creep_beta_h") > 0.0
        or _num("creep_power") > 0.0
        or getattr(spec, "creep_curve", None)
        or (_num("creep_rh") > 0.0 and _num("creep_fcm") > 0.0))
    shrinkage = bool(
        str(getattr(spec, "shrinkage_model", "") or "").strip()
        or _num("shrinkage_ecs_inf") > 0.0
        or _num("shrinkage_alpha_ds") > 0.0
        or _num("shrinkage_power") > 0.0
        or getattr(spec, "shrinkage_curve", None)
        or (_num("creep_rh") > 0.0 and _num("creep_fcm") > 0.0))
    return creep, shrinkage


def _time_effect_info_2d(spec: Any, stages: Sequence[Any]) -> dict[str, Any]:
    """汇总永久阶段基准实际配置的徐变/收缩/龄期效应（只审计，不重算）。"""
    age_creep, age_shrinkage = _model_age_curve_flags_2d(spec)
    model_creep = bool(age_creep)
    model_shrinkage = bool(age_shrinkage)
    stage_creep = any(bool(getattr(st, "creep_specs", None)) for st in stages)
    stage_shrinkage = any(bool(getattr(st, "shrinkage_specs", None)) for st in stages)
    stage_times: list[float] = []
    for st in stages:
        try:
            tm = float(getattr(st, "time", 0.0) or 0.0)
        except (TypeError, ValueError):
            tm = 0.0
        if math.isfinite(tm) and tm > 0.0:
            stage_times.append(tm)
    creep = bool(model_creep or stage_creep)
    shrinkage = bool(model_shrinkage or stage_shrinkage)
    return {
        "enabled": bool(creep or shrinkage),
        "creep": creep, "shrinkage": shrinkage,
        "model_creep": bool(model_creep), "stage_creep": bool(stage_creep),
        "model_shrinkage": bool(model_shrinkage),
        "stage_shrinkage": bool(stage_shrinkage),
        "stage_times": stage_times,
    }


def _stage_temp_profile_row_2d(
    stage_id: int,
    index: int,
    tp: Any,
    active_beam_ids: set[int],
) -> dict[str, Any]:
    """校验单条 2D 阶段温度梯度并返回不调用求解器的审计行。"""
    def _num(name: str) -> float:
        if not hasattr(tp, name):
            raise ActionCombinationError(
                f"施工阶段 {stage_id} 第 {index} 条温度梯度缺少 {name}")
        raw = getattr(tp, name)
        try:
            val = float(raw)
        except (TypeError, ValueError) as exc:
            raise ActionCombinationError(
                f"施工阶段 {stage_id} 第 {index} 条温度梯度的 {name} 必须为有限数值"
            ) from exc
        if not math.isfinite(val):
            raise ActionCombinationError(
                f"施工阶段 {stage_id} 第 {index} 条温度梯度的 {name} 必须为有限数值")
        return val

    t1 = _num("T1")
    t2 = _num("T2")
    a_t2 = _num("A")
    b_zero = _num("B")
    height = _num("H")
    if a_t2 <= 0.0:
        raise ActionCombinationError(
            f"施工阶段 {stage_id} 第 {index} 条温度梯度的 A 必须大于 0")
    if b_zero < 0.0 or height < 0.0:
        raise ActionCombinationError(
            f"施工阶段 {stage_id} 第 {index} 条温度梯度的 B/H 不能为负")
    if b_zero > 0.0 and b_zero < a_t2:
        raise ActionCombinationError(
            f"施工阶段 {stage_id} 第 {index} 条温度梯度的 B={b_zero:g} "
            f"不能小于 A={a_t2:g}")
    raw_sel = getattr(tp, "elements", None)
    if not isinstance(raw_sel, str) or not raw_sel.strip():
        raise ActionCombinationError(
            f"施工阶段 {stage_id} 第 {index} 条温度梯度缺少单元选择符")
    sel = raw_sel.strip()
    if sel.upper() == "ALL":
        selected = set(active_beam_ids)
    else:
        from temperature_gradient import parse_2d_selector
        try:
            ids = parse_2d_selector(sel)
        except ValueError as exc:
            raise ActionCombinationError(
                f"施工阶段 {stage_id} 第 {index} 条温度梯度单元选择符非法：{exc}"
            ) from exc
        if not ids:
            raise ActionCombinationError(
                f"施工阶段 {stage_id} 第 {index} 条温度梯度单元选择符不能为空")
        selected = set(ids) & active_beam_ids
    if not selected:
        raise ActionCombinationError(
            f"施工阶段 {stage_id} 第 {index} 条温度梯度未选中本阶段已激活的 "
            "BEAM 单元；请核对阶段激活顺序与 elements 选择符")
    return {
        "stage": int(stage_id),
        "elements": sel,
        "resolved_element_count": len(selected),
        "T1": t1, "T2": t2, "A": a_t2, "B": b_zero, "H": height,
    }


def _temperature_effect_info_2d(
    rows: Sequence[Mapping[str, Any]],
) -> dict[str, Any]:
    stage_ids = list(dict.fromkeys(int(r["stage"]) for r in rows))
    return {
        "enabled": bool(rows),
        "profile_count": len(rows),
        "stage_count": len(stage_ids),
        "stage_ids": stage_ids,
        "profiles": [copy.deepcopy(dict(r)) for r in rows],
    }


def _boundary_dofs_2d(raw: Any, label: str) -> list[int]:
    """解析 2D 约束自由度 ``1`` / ``1-2`` / ``1,3``，严格限制在 1~3。"""
    if isinstance(raw, bool):
        raise ActionCombinationError(f"{label} 的自由度不能是布尔值")
    if isinstance(raw, int):
        vals = [raw]
    else:
        text = str(raw or "").strip().replace("，", ",")
        if not text:
            raise ActionCombinationError(f"{label} 的自由度不能为空")
        vals = []
        for part in text.split(","):
            part = part.strip()
            if not part:
                raise ActionCombinationError(f"{label} 的自由度含空项：{raw!r}")
            if "-" in part:
                a_s, z_s = part.split("-", 1)
                try:
                    a, z = int(a_s), int(z_s)
                except ValueError as exc:
                    raise ActionCombinationError(
                        f"{label} 的自由度区间非法：{part!r}") from exc
                if a > z:
                    raise ActionCombinationError(
                        f"{label} 的自由度区间倒置：{part!r}")
                vals.extend(range(a, z + 1))
            else:
                try:
                    vals.append(int(part))
                except ValueError as exc:
                    raise ActionCombinationError(
                        f"{label} 的自由度非法：{part!r}") from exc
    if not vals or any(d not in (1, 2, 3) for d in vals):
        raise ActionCombinationError(
            f"{label} 的自由度只允许 1~3：{raw!r}")
    return sorted(set(vals))


def _dofs_to_text_2d(dofs: Sequence[int]) -> str:
    vals = sorted({int(d) for d in dofs})
    if not vals:
        return ""
    parts: list[str] = []
    start = prev = vals[0]
    for d in vals[1:]:
        if d == prev + 1:
            prev = d
            continue
        parts.append(str(start) if start == prev else f"{start}-{prev}")
        start = prev = d
    parts.append(str(start) if start == prev else f"{start}-{prev}")
    return ",".join(parts)


def _base_boundary_dofs_2d(spec: Any) -> set[tuple[int, int]]:
    out: set[tuple[int, int]] = set()
    for i, b in enumerate(getattr(spec, "boundaries", []) or [], start=1):
        node = int(getattr(b, "node", 0) or 0)
        for dof in _boundary_dofs_2d(
                getattr(b, "dofs", ""), f"基础边界第 {i} 条"):
            out.add((node, dof))
    return out


def _final_boundaries_2d(spec: Any) -> list[Any]:
    """按内核语义构造最终阶段约束：基础约束减去最终阶段解除、再加最终阶段新增。

    ``*STAGE_BOUNDARY`` 是阶段局部的；后续阶段不会继承前序新增约束。
    成桥增量模型把全部约束值归零，使阶段强制位移只计入永久 G，不在可变作用
    增量中重复施加。
    """
    from bridge_spec import BoundaryDef

    stages = list(getattr(spec, "stages", []) or [])
    final_removed: set[tuple[int, int]] = set()
    final_added: list[tuple[int, int]] = []
    if stages:
        last = max(stages, key=lambda s: int(getattr(s, "id", 0) or 0))
        for b in getattr(last, "removed_boundaries", []) or []:
            node = int(getattr(b, "node", 0) or 0)
            for dof in _boundary_dofs_2d(
                    getattr(b, "dofs", ""), "最终阶段解除约束"):
                final_removed.add((node, dof))
        seen_added: set[tuple[int, int]] = set()
        for b in getattr(last, "added_boundaries", []) or []:
            node = int(getattr(b, "node", 0) or 0)
            for dof in _boundary_dofs_2d(
                    getattr(b, "dofs", ""), "最终阶段新增约束"):
                pair = (node, dof)
                if pair not in seen_added:
                    seen_added.add(pair)
                    final_added.append(pair)

    out: list[Any] = []
    for b in getattr(spec, "boundaries", []) or []:
        node = int(getattr(b, "node", 0) or 0)
        dofs = _boundary_dofs_2d(getattr(b, "dofs", ""), "基础边界")
        kept = [d for d in dofs if (node, d) not in final_removed]
        if not kept:
            continue
        out.append(BoundaryDef(
            node=node,
            dofs=_dofs_to_text_2d(kept),
            value=0.0,
            k=float(getattr(b, "k", 0.0) or 0.0),
        ))
    for node, dof in final_added:
        out.append(BoundaryDef(node=node, dofs=str(dof), value=0.0, k=0.0))
    return out


def _validate_staged_base_2d(spec: Any) -> dict[str, Any]:
    """校验施工阶段永久基准；允许固定线性阶段荷载、等效预张拉与龄期演化。

    阶段束生命周期 ``PRESTRESS_OFF/PRESTRESS_ON`` 也属于固定线性等效预张拉
    历史：最终累计 ``final_beam`` 已包含放张/重新激活后的状态，组合侧只消费
    该最终结果，不再重算预张拉。``STAGEEVOL=1`` 龄期演化同样由阶段求解器
    一次算出最终 ``Pe(t)``；组合侧只要求阶段 ``TIME>0``、不倒退。施工阶段
    徐变/收缩（阶段参数或模型龄期曲线）也由阶段求解器一次算入永久 G，
    阶段温度梯度 ``Stage2D.temp_profiles`` 同样由阶段求解器一次算入最终 G；
    组合侧只消费该结果并写 ``base_temperature_effects`` 审计，可变温度作用在
    清除阶段温度后的成桥弹性结构上独立增量求解。阶段支座增减
    ``Stage2D.added_boundaries`` / ``removed_boundaries`` 同样由阶段求解器
    一次算入最终 G；组合侧记录 ``base_stage_boundary_changes``，成桥增量模型
    只沿用最终阶段的约束集合并把约束值归零。阶段卸荷 ``Stage2D.unloads``
    （``*STAGE_UNLOAD``，按节点自由度或单元）同样由阶段求解器一次算入最终 G；
    组合侧按阶段累计节点/单元荷载记录 ``base_stage_unloads`` 审计，成桥增量
    模型清空阶段序列与阶段荷载。
    """
    stages = list(getattr(spec, "stages", []) or [])
    if not stages:
        return {"staged": False, "stage_count": 0, "stage_ids": [],
                "stage_prestress_lifecycle": []}
    if len(stages) == 1 and any(
            getattr(st, "unloads", None) for st in stages):
        raise ActionCombinationError(
            "2D 单阶段基准不支持阶段卸荷（没有可卸除的更早阶段荷载）；"
            "请删除阶段卸荷，或提供至少两个施工阶段")
    if getattr(spec, "creep_specs", None) or getattr(spec, "shrinkage_specs", None):
        raise ActionCombinationError(
            "2D 施工阶段基准不消费模型顶层 *CREEP/*SHRINKAGE（阶段求解会按阶段覆盖）；"
            "请改用阶段 creep_specs/shrinkage_specs，或模型龄期曲线 + 阶段 TIME")
    model_time_effects = any(_model_age_curve_flags_2d(spec))
    elem_ids = {int(e.id) for e in getattr(spec, "elements", []) or []}
    node_ids = {int(n.id) for n in getattr(spec, "nodes", []) or []}
    kinds_by_type = _elem_kind_map(spec)
    beam_ids = {
        int(e.id) for e in getattr(spec, "elements", []) or []
        if kinds_by_type.get(int(getattr(e, "type_id", 0) or 0)) == "BEAM"
    }
    loss_tables = getattr(spec, "prestress_losses", {}) or {}
    active: set[int] = set()
    seen_ids: set[int] = set()
    stage_by_id: dict[int, Any] = {}
    tendon_active: dict[tuple[int, int], bool] = {}
    lifecycle_rows: list[dict[str, Any]] = []
    stage_temp_rows: list[dict[str, Any]] = []
    boundary_rows: list[dict[str, Any]] = []
    boundary_by_stage: dict[int, tuple[set[tuple[int, int]], list[dict[str, Any]]]] = {}
    stage_unload_rows: list[dict[str, Any]] = []
    stage_load_rows: list[dict[str, Any]] = []
    stage_elem_load_rows: list[dict[str, Any]] = []
    stage_cum_nodal: dict[tuple[int, int], float] = {}
    stage_cum_elem: dict[int, list[tuple[str, float, float]]] = {}
    has_stage_boundary_changes = any(
        getattr(st, "added_boundaries", None)
        or getattr(st, "removed_boundaries", None)
        for st in stages)
    base_boundary_dofs = (
        _base_boundary_dofs_2d(spec) if has_stage_boundary_changes else set())
    stage_evolve_used = any(
        int(getattr(ps, "loss_ref", 0) or 0) > 0
        and int(getattr(ps, "loss_ref", 0) or 0) in loss_tables
        and bool(getattr(loss_tables[int(getattr(ps, "loss_ref", 0))],
                         "stage_evolve", False))
        for st in stages for ps in (getattr(st, "prestresses", []) or []))
    stage_times: list[float] = []
    prev_time: float | None = None
    prev_model_time: float | None = None
    any_stage_time_positive = False
    for st in stages:
        sid = int(getattr(st, "id", 0) or 0)
        if sid <= 0 or sid in seen_ids:
            raise ActionCombinationError(
                f"施工阶段基准的阶段号必须为正且唯一：{sid!r}")
        seen_ids.add(sid)
        stage_by_id[sid] = st
        for raw in getattr(st, "activate", []) or []:
            eid = int(raw)
            if eid not in elem_ids:
                raise ActionCombinationError(
                    f"施工阶段 {sid} 激活了不存在的单元 {eid}")
            active.add(eid)
        for raw in getattr(st, "deactivate", []) or []:
            eid = int(raw)
            if eid not in elem_ids:
                raise ActionCombinationError(
                    f"施工阶段 {sid} 钝化了不存在的单元 {eid}")
            active.discard(eid)
        rem_raw = list(getattr(st, "removed_boundaries", []) or [])
        add_raw = list(getattr(st, "added_boundaries", []) or [])
        if rem_raw or add_raw:
            removed_pairs: set[tuple[int, int]] = set()
            for bi, b in enumerate(rem_raw, start=1):
                node = int(getattr(b, "node", 0) or 0)
                if node not in node_ids:
                    raise ActionCombinationError(
                        f"施工阶段 {sid} 第 {bi} 条解除约束引用了不存在的节点 {node}")
                for dof in _boundary_dofs_2d(
                        getattr(b, "dofs", ""),
                        f"施工阶段 {sid} 第 {bi} 条解除约束"):
                    pair = (node, dof)
                    if pair in removed_pairs:
                        raise ActionCombinationError(
                            f"施工阶段 {sid} 重复解除约束 N{node}/DOF{dof}")
                    if pair not in base_boundary_dofs:
                        raise ActionCombinationError(
                            f"施工阶段 {sid} 解除约束 N{node}/DOF{dof} 不存在于基础 "
                            "*BOUNDARY；阶段新增支座只在本阶段有效，临时支墩应写入"
                            "基础 boundaries 后再在落架阶段用 removed_boundaries 解除")
                    removed_pairs.add(pair)
            added_pairs: set[tuple[int, int]] = set()
            added_entries: list[dict[str, Any]] = []
            for bi, b in enumerate(add_raw, start=1):
                node = int(getattr(b, "node", 0) or 0)
                if node not in node_ids:
                    raise ActionCombinationError(
                        f"施工阶段 {sid} 第 {bi} 条新增约束引用了不存在的节点 {node}")
                try:
                    val = float(getattr(b, "value", 0.0) or 0.0)
                except (TypeError, ValueError) as exc:
                    raise ActionCombinationError(
                        f"施工阶段 {sid} 第 {bi} 条新增约束的 VALUE 必须为有限数值"
                    ) from exc
                if not math.isfinite(val):
                    raise ActionCombinationError(
                        f"施工阶段 {sid} 第 {bi} 条新增约束的 VALUE 必须为有限数值")
                for dof in _boundary_dofs_2d(
                        getattr(b, "dofs", ""),
                        f"施工阶段 {sid} 第 {bi} 条新增约束"):
                    pair = (node, dof)
                    if pair in added_pairs:
                        raise ActionCombinationError(
                            f"施工阶段 {sid} 重复新增约束 N{node}/DOF{dof}")
                    if pair in base_boundary_dofs and pair not in removed_pairs:
                        raise ActionCombinationError(
                            f"施工阶段 {sid} 新增约束 N{node}/DOF{dof} 已存在于基础 "
                            "*BOUNDARY；如需替换请在同一阶段用 removed_boundaries 解除")
                    added_pairs.add(pair)
                    added_entries.append(
                        {"node": node, "dof": dof, "value": val})
            added_entries.sort(key=lambda x: (x["node"], x["dof"]))
            boundary_by_stage[sid] = (removed_pairs, added_entries)
            boundary_rows.append({
                "stage": sid,
                "removed": [[n, d] for n, d in sorted(removed_pairs)],
                "added": copy.deepcopy(added_entries),
            })
        # 阶段卸荷（*STAGE_UNLOAD）：2D 内核每阶段先按 node/dof 移除累计节点
        # 荷载、按 elems 移除累计单元均布荷载，再加入本阶段荷载；这里按同一
        # 顺序模拟累计状态并写审计，记录实际被清掉的累计值/荷载条数。
        raw_unloads = list(getattr(st, "unloads", []) or [])
        unload_entries: list[dict[str, Any]] = []
        cleared_entries: list[dict[str, Any]] = []
        unload_node_pairs: set[tuple[int, int]] = set()
        unload_elems_seen: set[int] = set()
        for ui, u in enumerate(raw_unloads, start=1):
            elems_raw = list(getattr(u, "elems", []) or [])
            node_raw = getattr(u, "node", None)
            dofs_raw = str(getattr(u, "dofs", "") or "").strip()
            if elems_raw and (node_raw is not None or dofs_raw):
                raise ActionCombinationError(
                    f"施工阶段 {sid} 第 {ui} 条卸荷的 elems 与 node/dofs 只能取一")
            if elems_raw:
                clean_elems: list[int] = []
                for raw_e in elems_raw:
                    if isinstance(raw_e, bool):
                        raise ActionCombinationError(
                            f"施工阶段 {sid} 第 {ui} 条卸荷的单元号不能是布尔值")
                    try:
                        eid = int(raw_e)
                    except (TypeError, ValueError) as exc:
                        raise ActionCombinationError(
                            f"施工阶段 {sid} 第 {ui} 条卸荷的单元号非法：{raw_e!r}") from exc
                    if eid <= 0 or eid not in elem_ids:
                        raise ActionCombinationError(
                            f"施工阶段 {sid} 第 {ui} 条卸荷引用了不存在的单元 {eid}")
                    if eid in unload_elems_seen:
                        raise ActionCombinationError(
                            f"施工阶段 {sid} 重复卸荷单元 {eid}")
                    unload_elems_seen.add(eid)
                    clean_elems.append(eid)
                clean_elems.sort()
                unload_entries.append({"elems": clean_elems})
                had = [eid for eid in clean_elems if stage_cum_elem.get(eid)]
                if had:
                    load_count = sum(len(stage_cum_elem[eid]) for eid in had)
                    for eid in had:
                        stage_cum_elem.pop(eid, None)
                    cleared_entries.append({
                        "elems": had, "load_count": load_count})
            else:
                if node_raw is None:
                    raise ActionCombinationError(
                        f"施工阶段 {sid} 第 {ui} 条卸荷需要 elems 或 node+dofs")
                if isinstance(node_raw, bool):
                    raise ActionCombinationError(
                        f"施工阶段 {sid} 第 {ui} 条卸荷的节点号不能是布尔值")
                try:
                    node = int(node_raw)
                except (TypeError, ValueError) as exc:
                    raise ActionCombinationError(
                        f"施工阶段 {sid} 第 {ui} 条卸荷的节点号非法：{node_raw!r}") from exc
                if node not in node_ids:
                    raise ActionCombinationError(
                        f"施工阶段 {sid} 第 {ui} 条卸荷引用了不存在的节点 {node}")
                if not dofs_raw:
                    raise ActionCombinationError(
                        f"施工阶段 {sid} 第 {ui} 条卸荷的 node={node} 需要非空 dofs")
                dofs = _boundary_dofs_2d(
                    dofs_raw, f"施工阶段 {sid} 第 {ui} 条卸荷")
                for dof in dofs:
                    pair = (node, dof)
                    if pair in unload_node_pairs:
                        raise ActionCombinationError(
                            f"施工阶段 {sid} 重复卸荷 N{node}/DOF{dof}")
                    unload_node_pairs.add(pair)
                    unload_entries.append({"node": node, "dof": dof})
                    val = stage_cum_nodal.pop(pair, 0.0)
                    if val != 0.0:
                        cleared_entries.append({
                            "node": node, "dof": dof, "value": val})
        if unload_entries:
            stage_unload_rows.append({
                "stage": sid,
                "unloads": copy.deepcopy(unload_entries),
                "cleared": copy.deepcopy(cleared_entries),
            })
        # 累计本阶段新增阶段荷载（与 2D 内核“先卸后加、累计求解”同口径），
        # 同时记录每阶段节点荷载与单元分布荷载审计（只对实际填写的阶段出行）。
        load_entries: list[dict[str, Any]] = []
        for li, ld in enumerate(getattr(st, "loads", []) or [], start=1):
            try:
                node = int(getattr(ld, "node", 0) or 0)
                dof = int(getattr(ld, "dof", 0) or 0)
                val = float(getattr(ld, "value", 0.0) or 0.0)
            except (TypeError, ValueError) as exc:
                raise ActionCombinationError(
                    f"施工阶段 {sid} 第 {li} 条节点荷载格式非法") from exc
            if node not in node_ids:
                raise ActionCombinationError(
                    f"施工阶段 {sid} 第 {li} 条节点荷载引用了不存在的节点 {node}")
            if dof not in (1, 2, 3):
                raise ActionCombinationError(
                    f"施工阶段 {sid} 第 {li} 条节点荷载 DOF 只允许 1~3")
            if not math.isfinite(val):
                raise ActionCombinationError(
                    f"施工阶段 {sid} 第 {li} 条节点荷载 VALUE 必须为有限数值")
            stage_cum_nodal[(node, dof)] = (
                stage_cum_nodal.get((node, dof), 0.0) + val)
            load_entries.append({"node": node, "dof": dof, "value": val})
        if load_entries:
            stage_load_rows.append({
                "stage": sid,
                "loads": copy.deepcopy(load_entries),
            })
        elem_entries: list[dict[str, Any]] = []
        for li, el in enumerate(getattr(st, "elem_loads", []) or [], start=1):
            try:
                q1 = float(getattr(el, "q1", 0.0) or 0.0)
                q2 = float(getattr(el, "q2", 0.0) or 0.0)
            except (TypeError, ValueError) as exc:
                raise ActionCombinationError(
                    f"施工阶段 {sid} 第 {li} 条单元荷载数值非法") from exc
            if not math.isfinite(q1) or not math.isfinite(q2):
                raise ActionCombinationError(
                    f"施工阶段 {sid} 第 {li} 条单元荷载必须为有限数值")
            el_dir = str(getattr(el, "dir", "GY") or "GY").strip().upper()
            if el_dir not in ("GX", "GY", "LX", "LY"):
                raise ActionCombinationError(
                    f"施工阶段 {sid} 第 {li} 条单元荷载方向只允许 GX/GY/LX/LY：{el_dir!r}")
            elems_raw = list(getattr(el, "elems", []) or [])
            if not elems_raw:
                raise ActionCombinationError(
                    f"施工阶段 {sid} 第 {li} 条单元荷载 elems 不能为空")
            clean_elems: list[int] = []
            for raw_e in elems_raw:
                if isinstance(raw_e, bool):
                    raise ActionCombinationError(
                        f"施工阶段 {sid} 第 {li} 条单元荷载单元号不能是布尔值")
                try:
                    eid = int(raw_e)
                except (TypeError, ValueError) as exc:
                    raise ActionCombinationError(
                        f"施工阶段 {sid} 第 {li} 条单元荷载引用了非法单元号 {raw_e!r}") from exc
                if eid <= 0 or eid not in elem_ids:
                    raise ActionCombinationError(
                        f"施工阶段 {sid} 第 {li} 条单元荷载引用了不存在的单元 {eid}")
                stage_cum_elem.setdefault(eid, []).append((el_dir, q1, q2))
                clean_elems.append(eid)
            elem_entries.append({
                "elems": sorted(clean_elems), "dir": el_dir,
                "q1": q1, "q2": q2,
            })
        if elem_entries:
            stage_elem_load_rows.append({
                "stage": sid,
                "loads": copy.deepcopy(elem_entries),
            })
        try:
            stage_time = float(getattr(st, "time", 0.0) or 0.0)
        except (TypeError, ValueError) as exc:
            raise ActionCombinationError(
                f"施工阶段 {sid} 的 TIME 必须为有限数值") from exc
        if not math.isfinite(stage_time) or stage_time < 0.0:
            raise ActionCombinationError(
                f"施工阶段 {sid} 的 TIME 必须为非负有限数值")
        any_stage_time_positive = any_stage_time_positive or stage_time > 0.0
        if stage_time > 0.0 and (
                getattr(st, "creep_specs", None)
                or getattr(st, "shrinkage_specs", None)):
            raise ActionCombinationError(
                f"施工阶段 {sid} 同时给了 TIME 和阶段徐变/收缩参数；"
                "写了 TIME 走模型龄期曲线，二者只能取一")
        if stage_evolve_used:
            if stage_time <= 0.0:
                raise ActionCombinationError(
                    f"STAGEEVOL=1 阶段基准要求施工阶段 {sid} 的 TIME>0")
            if prev_time is not None and stage_time < prev_time - 1e-12:
                raise ActionCombinationError(
                    f"STAGEEVOL=1 阶段基准的施工阶段 TIME 不能倒退："
                    f"阶段 {sid} TIME={stage_time:g} < {prev_time:g}")
            prev_time = stage_time
            stage_times.append(stage_time)
        elif model_time_effects:
            if ((prev_model_time is not None)
                    and stage_time < prev_model_time - 1e-12):
                raise ActionCombinationError(
                    "2D 施工阶段基准的徐变/收缩龄期 TIME 不能倒退："
                    f"阶段 {sid} TIME={stage_time:g} < {prev_model_time:g}")
            prev_model_time = stage_time
        elif stage_time > 0.0:
            raise ActionCombinationError(
                f"施工阶段 {sid} 设置了 TIME={stage_time:g}，但模型未配置"
                "徐变/收缩龄期曲线且未启用 STAGEEVOL=1；阶段 TIME 不会生效")
        raw_temp = getattr(st, "temp_profiles", None)
        if raw_temp:
            if not isinstance(raw_temp, (list, tuple)):
                raise ActionCombinationError(
                    f"施工阶段 {sid} 的 temp_profiles 必须是列表")
            active_beams = active & beam_ids
            for ti, tp in enumerate(raw_temp, start=1):
                stage_temp_rows.append(
                    _stage_temp_profile_row_2d(sid, ti, tp, active_beams))
        # 与 BridgeSpec.validate_model 同口径校核阶段束生命周期；这里再查一遍
        # 是因为调用方可能在 Pydantic 构造后直接修改阶段对象。
        off_raw = list(getattr(st, "prestress_release", []) or [])
        on_raw = list(getattr(st, "prestress_reactivate", []) or [])
        valid: dict[str, list[tuple[int, int]]] = {
            "PRESTRESS_OFF": [], "PRESTRESS_ON": []}
        for kw, raw_refs in (("PRESTRESS_OFF", off_raw),
                             ("PRESTRESS_ON", on_raw)):
            seen_refs: set[tuple[int, int]] = set()
            for pair in raw_refs:
                if len(pair) != 2:
                    raise ActionCombinationError(
                        f"施工阶段 {sid} 的 {kw} 需要 [张拉阶段, 束号]")
                ts, tid = int(pair[0]), int(pair[1])
                ref = (ts, tid)
                if ts <= 0 or tid <= 0:
                    raise ActionCombinationError(
                        f"施工阶段 {sid} 的 {kw} 阶段号与束号必须为正整数")
                if ref in seen_refs:
                    raise ActionCombinationError(
                        f"施工阶段 {sid} 的 {kw} 重复引用阶段束 {ts}:{tid}")
                seen_refs.add(ref)
                if ts >= sid or ts not in stage_by_id:
                    raise ActionCombinationError(
                        f"施工阶段 {sid} 的 {kw} 只能引用更早阶段的束：{ts}:{tid}")
                prev_ps = list(getattr(stage_by_id[ts], "prestresses", []) or [])
                if not (1 <= tid <= len(prev_ps)):
                    raise ActionCombinationError(
                        f"施工阶段 {sid} 的 {kw} 引用了不存在的阶段束 {ts}:{tid}")
                missing = sorted(
                    int(eid) for eid in getattr(prev_ps[tid - 1], "elems", []) or []
                    if int(eid) not in active)
                if missing:
                    raise ActionCombinationError(
                        f"施工阶段 {sid} 的 {kw} 引用的阶段束 {ts}:{tid} "
                        f"含本阶段未激活单元 {missing[:8]}")
                valid[kw].append(ref)
        overlap = sorted(set(valid["PRESTRESS_OFF"]) & set(valid["PRESTRESS_ON"]))
        if overlap:
            ts, tid = overlap[0]
            raise ActionCombinationError(
                f"施工阶段 {sid} 不能在同一阶段同时放张和重新激活阶段束 {ts}:{tid}")
        for ref in valid["PRESTRESS_OFF"]:
            if ref in tendon_active and not tendon_active[ref]:
                raise ActionCombinationError(
                    f"施工阶段 {sid} 放张的阶段束 {ref[0]}:{ref[1]} 已处于放张状态")
            tendon_active[ref] = False
        for ref in valid["PRESTRESS_ON"]:
            if ref in tendon_active and tendon_active[ref]:
                raise ActionCombinationError(
                    f"施工阶段 {sid} 重新激活的阶段束 {ref[0]}:{ref[1]} 尚未放张")
            tendon_active[ref] = True
        for j in range(1, len(list(getattr(st, "prestresses", []) or [])) + 1):
            tendon_active[(sid, j)] = True
        if off_raw or on_raw:
            lifecycle_rows.append({
                "stage": sid,
                "release": [[a, b] for a, b in sorted(valid["PRESTRESS_OFF"])],
                "reactivate": [[a, b] for a, b in sorted(valid["PRESTRESS_ON"])],
            })
    missing = sorted(elem_ids - active)
    if missing:
        raise ActionCombinationError(
            "施工阶段基准的最终阶段必须激活全部单元；"
            f"当前未激活 {missing[:8]}{'…' if len(missing) > 8 else ''}")
    if model_time_effects and not any_stage_time_positive:
        raise ActionCombinationError(
            "模型配置了 2D 徐变/收缩龄期曲线，但所有施工阶段均未设置 TIME>0；"
            "龄期曲线不会生效，请补充阶段 TIME 或移除模型龄期曲线")
    info = {
        "staged": True,
        "stage_count": len(stages),
        "stage_ids": [int(st.id) for st in stages],
        "stage_prestress_lifecycle": lifecycle_rows,
    }
    if stage_evolve_used:
        info["stage_prestress_evolve"] = True
        info["stage_times"] = stage_times
    time_info = _time_effect_info_2d(spec, stages)
    if time_info.get("enabled"):
        info["base_time_effects"] = time_info
    temp_info = _temperature_effect_info_2d(stage_temp_rows)
    if temp_info.get("enabled"):
        info["base_temperature_effects"] = temp_info
    if boundary_rows:
        final_stage = max(stages, key=lambda s: int(getattr(s, "id", 0) or 0))
        final_sid = int(getattr(final_stage, "id", 0) or 0)
        final_removed, final_added = boundary_by_stage.get(
            final_sid, (set(), []))
        final_added_pairs = {(int(x["node"]), int(x["dof"]))
                             for x in final_added}
        final_dofs = (base_boundary_dofs - final_removed) | final_added_pairs
        info["base_stage_boundary_changes"] = {
            "enabled": True,
            "stage_count": len(boundary_rows),
            "stage_ids": [int(r["stage"]) for r in boundary_rows],
            "changes": copy.deepcopy(boundary_rows),
            "final_stage": final_sid,
            "final_removed": [[n, d] for n, d in sorted(final_removed)],
            "final_added": copy.deepcopy(final_added),
            "base_boundary_dof_count": len(base_boundary_dofs),
            "final_boundary_dof_count": len(final_dofs),
        }
    if stage_unload_rows:
        info["base_stage_unloads"] = {
            "enabled": True,
            "stage_count": len(stage_unload_rows),
            "stage_ids": [int(r["stage"]) for r in stage_unload_rows],
            "changes": copy.deepcopy(stage_unload_rows),
            "total_unloaded_dofs": sum(
                1 for r in stage_unload_rows for item in r["unloads"]
                if "dof" in item),
            "total_unloaded_elems": sum(
                len(item.get("elems") or []) for r in stage_unload_rows
                for item in r["unloads"] if "elems" in item),
            "total_cleared_nodal_loads": sum(
                1 for r in stage_unload_rows for c in r["cleared"]
                if "value" in c),
            "total_cleared_elem_loads": sum(
                int(c.get("load_count", 0)) for r in stage_unload_rows
                for c in r["cleared"] if "load_count" in c),
            "final_nodal_load_dof_count": sum(
                1 for v in stage_cum_nodal.values() if v != 0.0),
            "final_elem_load_count": sum(
                len(v) for v in stage_cum_elem.values()),
        }
    if stage_load_rows:
        info["base_stage_loads"] = {
            "enabled": True,
            "stage_count": len(stage_load_rows),
            "stage_ids": [int(r["stage"]) for r in stage_load_rows],
            "changes": copy.deepcopy(stage_load_rows),
            "load_entry_count": sum(len(r["loads"]) for r in stage_load_rows),
            "final_nodal_load_dof_count": sum(
                1 for v in stage_cum_nodal.values() if v != 0.0),
        }
    if stage_elem_load_rows:
        info["base_stage_elem_loads"] = {
            "enabled": True,
            "stage_count": len(stage_elem_load_rows),
            "stage_ids": [int(r["stage"]) for r in stage_elem_load_rows],
            "changes": copy.deepcopy(stage_elem_load_rows),
            "load_entry_count": sum(
                len(r["loads"]) for r in stage_elem_load_rows),
            "element_load_count": sum(
                len(load.get("elems") or []) for r in stage_elem_load_rows
                for load in r["loads"]),
            "final_element_load_count": sum(
                len(v) for v in stage_cum_elem.values()),
        }
    return info


def _validate_base_spec(spec: Any) -> dict[str, Any]:
    if str(getattr(spec, "analysis", "")).upper() != "LINEAR":
        raise ActionCombinationError(
            "2D 命名作用编排目前只支持 analysis='LINEAR'；非线性不按线性叠加隔离作用")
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
            "基准模型含顶层温度荷载；无阶段模型请把温度放入 TemperatureAction2D，"
            "阶段模型请把阶段温度写入 Stage2D.temp_profiles，"
            "避免与永久基准重复计入")
    for b in getattr(spec, "boundaries", []) or []:
        if float(getattr(b, "value", 0.0) or 0.0) != 0.0:
            raise ActionCombinationError(
                "基准模型已有非零支座位移；请把支座沉降放入 SettlementAction2D，"
                "以保证每个可变作用由零基准相对求解")
    info = _validate_staged_base_2d(spec)
    info["release_condensation"] = _release_condensation_info_2d(spec)
    return info


def _completion_base_2d(spec: Any) -> Any:
    """为施工阶段基准构造成桥线性增量模型：无阶段/时变/阶段温度、无永久荷载。

    若最终阶段有支座增减，基础约束按内核语义替换为最终阶段约束集合并把约束值
    归零；阶段局部临时支座不会带入成桥增量模型。
    """
    base = copy.deepcopy(spec)
    stages = list(getattr(spec, "stages", []) or [])
    if stages:
        final_stage = max(stages, key=lambda s: int(getattr(s, "id", 0) or 0))
        if (getattr(final_stage, "removed_boundaries", None)
                or getattr(final_stage, "added_boundaries", None)):
            base.boundaries = _final_boundaries_2d(spec)
    base.stages = []
    base.nodal_loads = []
    base.elem_loads = []
    base.self_weights = []
    base.gravity = 0.0
    base.prestresses = []
    base.prestress_losses = {}
    base.creep_model = ""
    base.creep_phi0 = 0.0
    base.creep_beta_h = 0.0
    base.creep_power = 0.0
    base.creep_curve = []
    base.creep_rh = 0.0
    base.creep_h = 0.0
    base.creep_fcm = 0.0
    base.creep_t0 = 7.0
    base.shrinkage_model = ""
    base.shrinkage_ecs_inf = 0.0
    base.shrinkage_alpha_ds = 0.0
    base.shrinkage_power = 0.0
    base.shrinkage_curve = []
    base.shrinkage_ts = 0.0
    base.creep_specs = []
    base.shrinkage_specs = []
    return _clean_base(base)


def _zero_beam_result_2d(sections: Sequence[tuple[int, str]]) -> Any:
    from types import SimpleNamespace
    return SimpleNamespace(final_beam={
        sec: {"N": 0.0, "My": 0.0, "Vz": 0.0} for sec in sections})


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


def _validate_permanent_components_2d(
    spec: Any,
    components: Sequence[PermanentLoadComponent2D],
    variable_keys: set[str],
) -> list[PermanentLoadComponent2D]:
    """求解前校验 2D 永久分量：键唯一、不与 G/可变作用冲突、荷载引用有效。"""
    from bridge_spec import ElemLoadDef, NodalLoadDef

    if isinstance(components, (str, bytes)) or not isinstance(components, Sequence):
        raise ActionCombinationError("permanent_components 必须是永久分量数组")
    node_ids = {int(n.id) for n in getattr(spec, "nodes", []) or []}
    elems = list(getattr(spec, "elements", []) or [])
    out: list[PermanentLoadComponent2D] = []
    seen: set[str] = set()
    for i, comp in enumerate(components):
        if not isinstance(comp, PermanentLoadComponent2D):
            raise ActionCombinationError(
                f"permanent_components[{i}] 必须是 PermanentLoadComponent2D")
        if not isinstance(comp.key, str) or not comp.key.strip():
            raise ActionCombinationError(f"permanent_components[{i}] 的 key 不能为空")
        key = comp.key.strip()
        if key == "G":
            raise ActionCombinationError("永久分量 key 不能使用基准保留名 G")
        if key in variable_keys:
            raise ActionCombinationError(f"永久分量 {key} 与可变作用重名")
        if key in seen:
            raise ActionCombinationError(f"永久分量 key 重复：{key}")
        seen.add(key)
        for field_name, value in (("nodal_loads", comp.nodal_loads),
                                  ("elem_loads", comp.elem_loads)):
            if not isinstance(value, Sequence) or isinstance(value, (str, bytes)):
                raise ActionCombinationError(
                    f"永久分量 {key}.{field_name} 必须是荷载数组")
        if not comp.nodal_loads and not comp.elem_loads:
            raise ActionCombinationError(
                f"永久分量 {key} 至少需要一个节点荷载或单元荷载")
        nods: list[Any] = []
        for j, raw in enumerate(comp.nodal_loads):
            try:
                ld = raw if isinstance(raw, NodalLoadDef) else NodalLoadDef.model_validate(raw)
            except Exception as exc:  # noqa: BLE001
                raise ActionCombinationError(
                    f"永久分量 {key}.nodal_loads[{j}] 格式非法：{exc}") from exc
            if int(ld.node) not in node_ids:
                raise ActionCombinationError(
                    f"永久分量 {key} 的节点荷载引用不存在节点 {ld.node}")
            if not (1 <= int(ld.dof) <= 3):
                raise ActionCombinationError(
                    f"永久分量 {key} 的节点荷载 dof={ld.dof} 越界（应为 1~3）")
            if not math.isfinite(float(ld.value)):
                raise ActionCombinationError(f"永久分量 {key} 含非有限节点荷载")
            nods.append(ld)
        els: list[Any] = []
        for j, raw in enumerate(comp.elem_loads):
            try:
                ld = raw if isinstance(raw, ElemLoadDef) else ElemLoadDef.model_validate(raw)
            except Exception as exc:  # noqa: BLE001
                raise ActionCombinationError(
                    f"永久分量 {key}.elem_loads[{j}] 格式非法：{exc}") from exc
            lo = int(ld.e_from)
            hi = int(ld.e_to) if ld.e_to is not None else lo
            if hi < lo or not any(lo <= int(e.id) <= hi for e in elems):
                raise ActionCombinationError(
                    f"永久分量 {key} 的单元荷载区间 {lo}-{hi} 内没有单元")
            vals = [float(ld.q)] + ([float(ld.q2)] if ld.q2 is not None else [])
            if not all(math.isfinite(v) for v in vals):
                raise ActionCombinationError(f"永久分量 {key} 含非有限单元荷载")
            els.append(ld)
        out.append(PermanentLoadComponent2D(
            key=key, nodal_loads=tuple(nods), elem_loads=tuple(els),
            description=str(comp.description or "")))
    return out


def _validate_rules_for_actions_2d(
    rules: Sequence[CombinationRule],
    variable_keys: set[str],
    permanent_keys: set[str],
) -> None:
    if not rules:
        raise ActionCombinationError("至少需要一个 CombinationRule")
    seen: set[str] = set()
    for i, r in enumerate(rules):
        if not isinstance(r, CombinationRule):
            raise ActionCombinationError(f"rules[{i}] 不是 CombinationRule")
        if r.key in seen:
            raise ActionCombinationError(f"规则 key 重复：{r.key}")
        seen.add(r.key)
        coeffs = set(r.variable_coefficients)
        if coeffs != variable_keys:
            raise ActionCombinationError(
                f"规则 {r.key} 可变作用集合不匹配：缺少 {sorted(variable_keys - coeffs)}，"
                f"多余 {sorted(coeffs - variable_keys)}；不使用的作用必须显式给 0 系数")
        unknown_perm = sorted(set(r.permanent_coefficients) - permanent_keys)
        if unknown_perm:
            raise ActionCombinationError(
                f"规则 {r.key} 的 permanent_coefficients 引用了未知永久作用："
                f"{unknown_perm}；当前永久作用为 {sorted(permanent_keys)}")


def _permanent_map_for_section(
    permanent: Mapping[str, Sequence[EffectState]] | Sequence[EffectState],
    permanent_keys: Sequence[str] | None = None,
) -> dict[str, list[EffectState]]:
    if isinstance(permanent, Mapping):
        return {str(k): list(v) for k, v in permanent.items()}
    seq = list(permanent)
    if permanent_keys is None or list(permanent_keys) == ["G"]:
        return {"G": seq}
    if len(seq) != len(permanent_keys):
        raise ActionCombinationError(
            f"永久作用状态数 {len(seq)} 与分量键数 {len(permanent_keys)} 不一致")
    return {str(k): [st] for k, st in zip(permanent_keys, seq)}


def _combine_section(
    section: tuple[int, str],
    permanent: Mapping[str, Sequence[EffectState]] | Sequence[EffectState],
    variable: Mapping[str, Sequence[EffectState]],
    rules: Sequence[CombinationRule],
    max_states: int,
    *,
    permanent_keys: Sequence[str] | None = None,
) -> dict[str, CombinedEnvelope]:
    perm_map = _permanent_map_for_section(permanent, permanent_keys)
    envs = combine_rules(
        perm_map, {k: list(v) for k, v in variable.items()},
        rules, max_states=max_states)
    return {env.rule.key: env for env in envs}


def combine_section_action_states(
    section: tuple[int, str],
    permanent: Mapping[str, Sequence[EffectState]] | Sequence[EffectState],
    variable: Mapping[str, Sequence[EffectState]],
    rules: Sequence[CombinationRule],
    *,
    max_states: int = 200_000,
    permanent_keys: Sequence[str] | None = None,
) -> dict[str, CombinedEnvelope]:
    """纯组合函数：给一个截面的完整作用状态与规则，返回各组合完整包络。"""
    del section  # 截面标签由调用方/外层结果记录；组合数学与标签无关。
    return _combine_section(
        (0, "i"), permanent, variable, rules, max_states,
        permanent_keys=permanent_keys)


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
    permanent_components: Sequence[PermanentLoadComponent2D] = (),
) -> ActionCombinationResult:
    """求解永久基准与各可变作用，返回逐截面的完整状态组合结果。

    ``vehicle_action_states`` 可把 ``vehicle_action_states_2d()`` 从已算车辆
    结果提取的完整状态直接交给对应的 ``LiveLoadAction2D``，无需重做活载影响线
    求解。此时组合截面范围收敛到这些车辆状态覆盖的 BEAM 梁端，未覆盖截面不会
    被补零；多个覆盖作用必须给出相同的截面集合。``permanent_components`` 在
    永久基准模型之上追加独立永久作用分量，每个分量单独求差值并按规则中
    ``permanent_coefficients`` 的逐分量系数参与组合。施工阶段基准只在原模型
    上求一次最终阶段累计永久状态（已含阶段徐变/收缩/龄期、阶段温度梯度、
    阶段支座增减与阶段卸荷效应），后续作用与分量均在清除阶段温度与时变参数后的成桥
    线性零永久模型上瞬时增量求解；阶段支座增减后的成桥增量模型沿用最终阶段
    约束并归零约束值；阶段卸荷已计入最终累计 G，成桥增量模型无阶段荷载。结果记录
    ``base_permanent_source='staged_final_cumulative'``；配置阶段时变、阶段温度、
    阶段支座增减或阶段卸荷时另写 ``base_time_effects`` / ``base_temperature_effects`` /
    ``base_stage_boundary_changes`` / ``base_stage_unloads``。
    """
    from solve_2d import solve_2d
    import live_state_concurrent as lsc
    from temperature_gradient import apply_profile_to_bridge_spec

    base_info = _validate_base_spec(permanent_spec)
    staged = bool(base_info.get("staged"))
    release_info = base_info.get("release_condensation") or {}
    release_enabled = bool(release_info.get("enabled"))
    release_live_lanes: list[dict[str, Any]] = []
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

    norm_components = _validate_permanent_components_2d(
        permanent_spec, permanent_components, set(keys))
    permanent_keys = ["G", *[c.key for c in norm_components]]
    _validate_rules_for_actions_2d(rules, set(keys), set(permanent_keys))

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
    if staged:
        # 阶段基准只解一次施工阶段正装，取最终阶段累计内力作为永久 G；
        # 可变作用与追加永久分量在成桥线性结构（零永久荷载）上增量求解。
        perm_res = _solve_variant(
            permanent_spec, out / "permanent", "permanent", timeout)
        base_spec = _completion_base_2d(permanent_spec)
        perm_beam = perm_res.final_beam
        sections = sorted(k for k in perm_beam if int(k[0]) in beam_ids)
    else:
        base_spec = _clean_base(permanent_spec)
        base_res = _solve_variant(base_spec, out / "permanent", "permanent", timeout)
        perm_beam = base_res.final_beam
        sections = sorted(k for k in perm_beam if int(k[0]) in beam_ids)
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
    if staged:
        base_res = _zero_beam_result_2d(sections)
    section_obj = {eid: _section_for_elem(permanent_spec, eid)
                   for eid in sorted({int(s[0]) for s in sections})}

    permanent_states: dict[tuple[int, str], list[EffectState]] = {}
    for sec in sections:
        sec_obj = section_obj[int(sec[0])]
        permanent_states[sec] = [
            _effect_state(sec_obj, perm_beam[sec], "G:base")
        ]
    permanent_meta: list[dict[str, Any]] = [{
        "key": "G", "kind": "base", "state_id": "G:base",
        "state_count": 1,
        "description": ("施工阶段最终阶段累计永久作用" if staged
                        else "基准模型永久作用"),
    }]
    for comp in norm_components:
        comp_spec = copy.deepcopy(base_spec)
        comp_spec.nodal_loads.extend(list(comp.nodal_loads))
        comp_spec.elem_loads.extend(list(comp.elem_loads))
        variant = _solve_variant(comp_spec, out / "permanent" / comp.key,
                                 f"G_{comp.key}", timeout)
        for sec in sections:
            sec_obj = section_obj[int(sec[0])]
            delta = _delta_from_base(base_res, variant, sec)
            permanent_states[sec].append(_effect_state(
                sec_obj, delta, f"{comp.key}:base"))
        permanent_meta.append({
            "key": comp.key, "kind": "load_delta", "state_id": f"{comp.key}:base",
            "state_count": 1,
            "description": comp.description or "追加永久作用分量",
        })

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
                if release_enabled:
                    for lane_id in sorted(data.lanes):
                        lane = data.lanes[lane_id]
                        release_live_lanes.append({
                            "action": key, "lane": int(lane_id),
                            "impact": float(lane.impact),
                            "factor": float(lane.factor),
                            "impact_mode": impact_mode,
                        })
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
        perm_map = {
            k: [st] for k, st in zip(permanent_keys, permanent_states[sec])
        }
        envs = _combine_section(
            sec, perm_map, var_map, rules, max_states,
            permanent_keys=permanent_keys)
        envelopes[sec] = envs
        section_results[f"E{sec[0]}_{sec[1]}"] = {
            rk: env.to_dict() for rk, env in envs.items()
        }

    release_audit = (_audit_release_condensation_2d(
        release_info, permanent_states, action_states, envelopes,
        release_live_lanes) if release_enabled else None)

    data = {
        "schema": ACTION_COMBINATION_SCHEMA,
        "schema_version": ACTION_COMBINATION_VERSION,
        "basis": ACTION_BASIS,
        "concurrent_states": True,
        "marginal_component_corners": False,
        "sections": section_results,
        "actions": action_meta,
        "permanent_key": "G",
        "permanent_keys": permanent_keys,
        "permanent_components": permanent_meta,
        "base_stages": base_info["stage_count"],
        "stage_ids": list(base_info["stage_ids"]),
        "stage_prestress_lifecycle": list(base_info.get("stage_prestress_lifecycle", [])),
        "base_permanent_source": ("staged_final_cumulative" if staged
                                  else "single_stage_base"),
        "variable_increment_basis": ("completed_structure_linear_elastic" if staged
                                     else "single_stage_linear_elastic"),
        "rules": [r.key for r in rules],
    }
    if base_info.get("base_time_effects"):
        data["base_time_effects"] = copy.deepcopy(base_info["base_time_effects"])
    if base_info.get("base_temperature_effects"):
        data["base_temperature_effects"] = copy.deepcopy(
            base_info["base_temperature_effects"])
    if base_info.get("base_stage_boundary_changes"):
        data["base_stage_boundary_changes"] = copy.deepcopy(
            base_info["base_stage_boundary_changes"])
    if base_info.get("base_stage_unloads"):
        data["base_stage_unloads"] = copy.deepcopy(
            base_info["base_stage_unloads"])
    if base_info.get("base_stage_loads"):
        data["base_stage_loads"] = copy.deepcopy(
            base_info["base_stage_loads"])
    if base_info.get("base_stage_elem_loads"):
        data["base_stage_elem_loads"] = copy.deepcopy(
            base_info["base_stage_elem_loads"])
    if release_audit is not None:
        data["release_condensation"] = release_audit
    if base_info.get("stage_prestress_evolve"):
        data["stage_prestress_evolve"] = True
        data["stage_times"] = list(base_info.get("stage_times") or [])
    return ActionCombinationResult(
        data=data, envelopes=envelopes,
        permanent_states=permanent_states, action_states=action_states,
        permanent_keys=tuple(permanent_keys))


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
    permanent_components: Sequence[PermanentLoadComponent2D] | None = None,
) -> dict[str, Any]:
    """把基准模型、命名作用和组合规则序列化为可审计 JSON 工程。

    可选 ``vehicle_action_states`` 将已算车辆完整状态写入工程，运行工程时
    对应 ``LiveLoadAction2D`` 不再重算活载影响线。``permanent_components``
    可选写入永久作用分量（追加节点/单元荷载），默认不写该键。
    """
    from bridge_spec import BridgeSpec
    if not isinstance(permanent_spec, BridgeSpec):
        raise ActionCombinationError("permanent_spec 必须是 BridgeSpec")
    if (rules is None) == (rule_template is None):
        raise ActionCombinationError("必须且只能给 rules 或 rule_template 之一")
    variable_keys = {str(getattr(a, "key", "")).strip() for a in actions}
    comps = _validate_permanent_components_2d(
        permanent_spec, permanent_components or (), variable_keys)
    permanent_keys = ["G", *[c.key for c in comps]]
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
    if comps:
        out["permanent_components"] = [{
            "key": c.key, "description": c.description,
            "nodal_loads": [_dump_model_or_dict(x) for x in c.nodal_loads],
            "elem_loads": [_dump_model_or_dict(x) for x in c.elem_loads],
        } for c in comps]
    if vehicle_action_states is not None:
        live_keys = {str(a.key) for a in actions if isinstance(a, LiveLoadAction2D)}
        serialized = serialize_vehicle_action_states_2d(vehicle_action_states)
        extra = sorted(set(serialized) - live_keys)
        if extra:
            raise ActionCombinationError(
                f"vehicle_action_states 的作用 key 没有对应 LiveLoadAction2D：{extra}")
        out["vehicle_action_states"] = serialized
    if rules is not None:
        _validate_rules_for_actions_2d(
            rules, variable_keys, set(permanent_keys))
        out["rules"] = [{
            "key": r.key, "name": r.name,
            "permanent_unfavorable": float(r.permanent_unfavorable),
            "permanent_favorable": float(r.permanent_favorable),
            "variable_coefficients": {str(k): float(v)
                                      for k, v in r.variable_coefficients.items()},
            "basis": r.basis, "use": r.use,
            **({"permanent_coefficients": {
                str(k): {str(kk): float(vv) for kk, vv in vv_map.items()}
                for k, vv_map in r.permanent_coefficients.items()
            }} if r.permanent_coefficients else {}),
        } for r in rules]
    else:
        _rules_from_template_2d(
            permanent_spec, actions, rule_template,
            permanent_keys=permanent_keys)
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


@dataclass(frozen=True)
class ActionProject2D:
    """已校验的 2D 命名作用工程（含可选永久分量与预计算车辆状态）。"""

    spec: Any
    actions: tuple[VariableAction2D, ...]
    rules: tuple[CombinationRule, ...]
    vehicle_states: dict[str, dict[tuple[int, str], list[EffectState]]] | None = None
    permanent_components: tuple[PermanentLoadComponent2D, ...] = ()


def _load_permanent_component_2d(obj: Any, label: str) -> PermanentLoadComponent2D:
    from bridge_spec import ElemLoadDef, NodalLoadDef
    _exact_keys(obj, {"key"}, {"description", "nodal_loads", "elem_loads"}, label)
    key = str(obj["key"]).strip()
    if not key:
        raise ActionCombinationError(f"{label} 的 key 不能为空")
    nl = obj.get("nodal_loads", [])
    el = obj.get("elem_loads", [])
    if not isinstance(nl, list) or not isinstance(el, list):
        raise ActionCombinationError(f"{label} 的荷载必须是数组")
    try:
        nods = tuple(NodalLoadDef.model_validate(x) for x in nl)
        elems = tuple(ElemLoadDef.model_validate(x) for x in el)
    except ValueError as exc:
        raise ActionCombinationError(f"{label} 的荷载格式非法：{exc}") from exc
    return PermanentLoadComponent2D(
        key=key, nodal_loads=nods, elem_loads=elems,
        description=str(obj.get("description", "")))


def _load_action_project_obj(obj: Any) -> tuple[
        Any, list[VariableAction2D], list[CombinationRule],
        dict[str, dict[tuple[int, str], list[EffectState]]] | None,
        list[PermanentLoadComponent2D]]:
    from bridge_spec import BridgeSpec, ElemLoadDef, Lane2D, NodalLoadDef
    _exact_keys(obj, {"schema", "schema_version", "permanent_spec", "actions"},
                {"rules", "rule_template", "vehicle_action_states",
                 "permanent_components"},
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

    raw_comps = obj.get("permanent_components", [])
    if not isinstance(raw_comps, list):
        raise ActionCombinationError("permanent_components 必须是数组")
    parsed_comps: list[PermanentLoadComponent2D] = [
        _load_permanent_component_2d(c, f"permanent_components[{i}]")
        for i, c in enumerate(raw_comps)]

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

    components = _validate_permanent_components_2d(spec, parsed_comps, seen_keys)
    permanent_keys = ["G", *[c.key for c in components]]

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
                            "variable_coefficients", "basis"},
                        {"use", "permanent_coefficients"}, rlab)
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
                    basis=str(r["basis"]), use=str(r.get("use", "")),
                    permanent_coefficients=r.get("permanent_coefficients", {}))
            except (TypeError, ValueError) as exc:
                raise ActionCombinationError(f"{rlab} 规则非法：{exc}") from exc
            rules.append(rule)
        _validate_rules_for_actions_2d(rules, seen_keys, set(permanent_keys))
    else:
        rules = _rules_from_template_2d(
            spec, actions, obj["rule_template"], permanent_keys=permanent_keys)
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
    return spec, actions, rules, vehicle_states, components


def load_action_project_2d_bundle(
    source: str | Path | Mapping[str, Any],
) -> ActionProject2D:
    """读取 2D 工程并保留全部字段（含永久分量与预计算车辆状态）。"""
    if isinstance(source, Mapping):
        obj = copy.deepcopy(dict(source))
    else:
        obj = json.loads(Path(source).read_text(encoding="utf-8"))
    spec, actions, rules, vehicle_states, components = _load_action_project_obj(obj)
    return ActionProject2D(
        spec=spec, actions=tuple(actions), rules=tuple(rules),
        vehicle_states=vehicle_states,
        permanent_components=tuple(components))


def load_action_project_2d(
    source: str | Path | Mapping[str, Any],
) -> tuple[Any, list[VariableAction2D], list[CombinationRule]]:
    """读取 bridgestudio.action_cases_2d v1 JSON 或对象，返回 (基准模型, 作用, 规则)。

    工程含 ``permanent_components`` 时改用 ``load_action_project_2d_bundle()``，
    避免旧三元组返回静默丢弃永久分量。
    """
    bundle = load_action_project_2d_bundle(source)
    if bundle.permanent_components:
        raise ActionCombinationError(
            "工程含 permanent_components；请改用 load_action_project_2d_bundle() "
            "或 run_action_project_2d() 以保留永久分量")
    return bundle.spec, list(bundle.actions), list(bundle.rules)


def load_action_project_2d_full(
    source: str | Path | Mapping[str, Any],
) -> tuple[Any, list[VariableAction2D], list[CombinationRule],
           dict[str, dict[tuple[int, str], list[EffectState]]] | None]:
    """读取工程并额外返回可选 ``vehicle_action_states``（无则 None）。

    工程含 ``permanent_components`` 时改用 ``load_action_project_2d_bundle()``。
    """
    bundle = load_action_project_2d_bundle(source)
    if bundle.permanent_components:
        raise ActionCombinationError(
            "工程含 permanent_components；请改用 load_action_project_2d_bundle() "
            "或 run_action_project_2d() 以保留永久分量")
    return bundle.spec, list(bundle.actions), list(bundle.rules), bundle.vehicle_states


def run_action_project_2d(
    project: str | Path | Mapping[str, Any],
    out_dir: str | Path,
    output_path: str | Path | None = None,
    *,
    timeout: float = 120.0,
    max_states: int = 200_000,
) -> ActionCombinationResult:
    """一键运行命名作用工程；可选原子写审计 JSON。"""
    bundle = load_action_project_2d_bundle(project)
    result = solve_action_combinations_2d(
        bundle.spec, list(bundle.actions), list(bundle.rules), out_dir,
        timeout=timeout, max_states=max_states,
        vehicle_action_states=bundle.vehicle_states,
        permanent_components=list(bundle.permanent_components))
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
