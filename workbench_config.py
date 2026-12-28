#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""workbench_config.py —— Streamlit 工作台的结构化高级输入真源（opt-in）。

定位
----
本模块不重算力学、不改 FEM-Eigen 内核，也不把 P0/P1 后端能力虚报成产品功能。
它只做三件明确的事：

1. 定义一份可 JSON 归档的高级配置 ``bridgestudio.workbench.v1``；
2. 把配置**显式**应用到已经由 ``ModelDoc`` 构建出的 2D/3D 模型对象；
3. 从 ``SolveResult`` / ``Solve2DResult`` 汇总出专业结果视图分组。

零污染约定
----------
* 默认配置所有工况为空，``apply_config()`` 不改变模型任何字段；
* 温度、梁端释放会写现有 FEM-Eigen 输入段（已有能力，非新增力学）；
* 动力、车辆、钢束、连接、施工、性能都只作为 opt-in 数据位或后处理，
  不偷偷写进默认 ``.dat``；
* 3D 温度入口、2D 动力入口等不存在的通道只记 note，不建假字段。

配置形状（v1）::

    {
      "schema": "bridgestudio.workbench.v1",
      "temperature": {
        "enabled": false, "uniform_dT": 0.0, "elements": [],
        "profile": {"enabled": false, "paving": "asphalt_100", ...}
      },
      "boundary": {"releases": [], "midas_links": {...}},
      "dynamic": {"spectrum_cases": [], "time_history_cases": [],
                  "seismic_equiv": False},
      "moving_load": {"cases": []},
      "tendons": {"items": [], "generator": {...}},
      "solver": {"diagram_tables": false, "loss_profile_detail": false},
      "construction": {"method": "SPAN_2D"},
      "performance": {"real_run": false},
      "dimension_parity": {"enabled": false, "strict": false},
      "shear_lag_report": {
        "enabled": false, "system": "continuous", "spans": [],
        "positions": ["mid", "support", "transition"],
        "x_fraction": 1.0, "flange": "both"
      }
    }
"""
from __future__ import annotations

import copy
import inspect
import json
import math
from pathlib import Path
from typing import Any

SCHEMA = "bridgestudio.workbench.v1"

SCOPE_NOTE = (
    "高级输入工作台为 opt-in：默认配置不改变任何既有算例；温度与梁端释放走"
    "FEM-Eigen 已有输入段，动力/车辆/钢束/连接/施工/性能只作数据位或后处理。"
    "本工作台不替代 Midas GUI、规范设计验算或几何非线性求解。"
)

DEFAULT_CONFIG: dict[str, Any] = {
    "schema": SCHEMA,
    "temperature": {
        "enabled": False,
        "uniform_dT": 0.0,
        "elements": [],
        "profile": {
            "enabled": False,
            "paving": "asphalt_100",
            "structure_type": "concrete",
            "reverse": False,
            "T1": 14.0,
            "T2": 5.5,
            "A": 0.10,
            "B": 0.30,
            "H": 0.0,
            "auto_geometry": True,
            "elements": "AUTO",
            "target_stage": "final",
        },
    },
    "boundary": {
        "releases": [],
        "midas_links": {
            "elastic_links": [],
            "rigid_links": [],
            "beam_offsets": [],
        },
    },
    "dynamic": {
        "spectrum_cases": [],
        "time_history_cases": [],
        "seismic_equiv": False,
    },
    "moving_load": {"cases": [], "groups": []},
    "tendons": {
        "items": [],
        "generator": {
            "spans": "0,30,60",
            "y_offsets": "0,0.6",
            "P_kN": 1200.0,
            "e_m": -0.2,
            "sag_m": -0.4,
            "elems_per_span": "",
            "stage": 1,
            "Ap_mm2": 1400.0,
            "fpk_MPa": 1860.0,
            "Ep_GPa": 195.0,
        },
    },
    "solver": {"diagram_tables": False, "loss_profile_detail": False},
    "construction": {"method": "SPAN_2D"},
    "performance": {"real_run": False},
    # 2D/3D 平行差异显式诊断与 opt-in 严格对齐守卫：
    # 默认全关，不改变任何 .dat / 报告 / 求解分流；strict=True 时仅对
    # 显式送入 dim_parity.require_aligned() 的跨维度引用生效。
    "dimension_parity": {"enabled": False, "strict": False},
    # 箱梁翼缘有效宽度（剪力滞）可审查报告层（JTG 3362 §4.3.4）：
    # 默认全关，不接回求解、不改 A/IY/IZ 与冻结报告；spans 为空时不生成表。
    "shear_lag_report": {
        "enabled": False,
        "system": "continuous",
        "spans": [],
        "positions": ["mid", "support", "transition"],
        "x_fraction": 1.0,
        "flange": "both",
    },
}

SECTIONS = tuple(k for k in DEFAULT_CONFIG if k != "schema")

#: 由专业结果视图单独呈现的表键；普通明细表区应跳过，避免重复摆两遍。
#: 这里只登记真实有产出的表键（2D/3D 结果层返回的键），不预留空名。
ADVANCED_TABLE_KEYS: tuple[str, ...] = (
    "dynamic_summary_table", "spectrum_mode_table",
    "seismic_summary_table", "seismic_section_table",
    "vehicle_envelope_table", "vehicle_tracer_table",
    "vehicle_state_envelope_table",
    "vehicle_group_envelope_table",
    "vehicle_group_tracer_table",
    "vehicle_static_load_summary_table", "vehicle_static_load_table",
    "tendon_schedule_table", "tendon_geometry_table",
    "tendon_profile_table", "tendon_equivalence_table",
    "tendon_psc_table", "psc_tendon_table",
    "prestress_loss_geometry_table",
    "l2_profile_table",
    "l2_stage_profile_table",
    "sfd_table", "bmd_table", "live_sfd_table", "live_bmd_table",
    "beam7_warping_dof", "beam7_bimoment",
    "stage_prestress_table", "prestress_loss_table",
    "prestress_equiv_psc_table",
    "prestress_stage_loss_table", "prestress_stage_force_table",
    "prestress_stage_psc_table", "prestress_stage_state_table",
    "prestress_state_psc_table", "stage_prestress_lifecycle_table",
)

TABLE_GROUPS: tuple[tuple[str, tuple[str, ...]], ...] = (
    ("动力工况", ("dynamic_summary_table", "spectrum_mode_table",
                "seismic_summary_table", "seismic_section_table")),
    ("车辆列阵", ("vehicle_envelope_table", "vehicle_tracer_table",
                "vehicle_state_envelope_table",
                "vehicle_group_envelope_table",
                "vehicle_group_tracer_table",
                "vehicle_static_load_summary_table", "vehicle_static_load_table")),
    ("钢束 / PSC", ("tendon_schedule_table", "tendon_geometry_table",
                    "tendon_profile_table", "tendon_equivalence_table",
                    "tendon_psc_table", "psc_tendon_table",
                    "prestress_loss_geometry_table")),
    ("SFD / BMD", ("sfd_table", "bmd_table",
                   "live_sfd_table", "live_bmd_table")),
    ("7DOF / 预应力", ("beam7_warping_dof", "beam7_bimoment",
                       "stage_prestress_table", "prestress_loss_table",
                       "prestress_equiv_psc_table",
                       "prestress_stage_loss_table",
                       "prestress_stage_force_table", "l2_profile_table",
                       "l2_stage_profile_table", "prestress_stage_psc_table",
                       "prestress_stage_state_table", "prestress_state_psc_table",
                       "stage_prestress_lifecycle_table")),
)


class WorkbenchConfigError(ValueError):
    """高级配置非法；消息必须能被 Streamlit 直接显示给工程师。"""


def _merge(base: dict[str, Any], override: dict[str, Any]) -> dict[str, Any]:
    out = copy.deepcopy(base)
    for k, v in override.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def default_config() -> dict[str, Any]:
    return copy.deepcopy(DEFAULT_CONFIG)


def normalize_config(raw: str | bytes | dict[str, Any] | None) -> dict[str, Any]:
    """解析并校验配置；空输入返回默认零污染配置。"""
    if raw is None or raw == "":
        return default_config()
    if isinstance(raw, (str, bytes)):
        try:
            obj = json.loads(raw)
        except Exception as e:                       # noqa: BLE001
            raise WorkbenchConfigError(f"高级配置 JSON 解析失败：{e}") from e
    elif isinstance(raw, dict):
        obj = copy.deepcopy(raw)
    else:
        raise WorkbenchConfigError("高级配置必须是 JSON 对象")
    if not isinstance(obj, dict):
        raise WorkbenchConfigError("高级配置必须是 JSON 对象")
    if "schema" in obj and obj["schema"] != SCHEMA:
        raise WorkbenchConfigError(
            f"高级配置版本不支持：{obj['schema']}；应为 {SCHEMA}")
    unknown = sorted(set(obj) - set(DEFAULT_CONFIG) - {"schema"})
    if unknown:
        raise WorkbenchConfigError(
            "高级配置含未知字段：" + "、".join(unknown)
            + "；请使用工作台模板重新导出")
    cfg = _merge(DEFAULT_CONFIG, {k: v for k, v in obj.items() if k != "schema"})
    for sec in SECTIONS:
        if not isinstance(cfg[sec], dict):
            raise WorkbenchConfigError(f"高级配置字段 {sec} 必须是对象")
    list_fields = (
        ("temperature", "elements"),
        ("boundary", "releases"),
        ("dynamic", "spectrum_cases"),
        ("dynamic", "time_history_cases"),
        ("moving_load", "cases"),
        ("moving_load", "groups"),
        ("tendons", "items"),
    )
    for sec, key in list_fields:
        if not isinstance(cfg[sec].get(key), list):
            raise WorkbenchConfigError(f"高级配置 {sec}.{key} 必须是数组")
    prof = cfg["temperature"].get("profile")
    if not isinstance(prof, dict):
        raise WorkbenchConfigError("高级配置 temperature.profile 必须是对象")
    if not isinstance(prof.get("elements"), str):
        raise WorkbenchConfigError("高级配置 temperature.profile.elements 必须是字符串")
    if not isinstance(prof.get("target_stage"), str):
        raise WorkbenchConfigError("高级配置 temperature.profile.target_stage 必须是字符串")
    links = cfg["boundary"].get("midas_links")
    if not isinstance(links, dict):
        raise WorkbenchConfigError("高级配置 boundary.midas_links 必须是对象")
    for key in ("elastic_links", "rigid_links", "beam_offsets"):
        if not isinstance(links.get(key), list):
            raise WorkbenchConfigError(
                f"高级配置 boundary.midas_links.{key} 必须是数组")
    parity = cfg["dimension_parity"]
    for pkey in ("enabled", "strict"):
        if not isinstance(parity.get(pkey), bool):
            raise WorkbenchConfigError(
                f"高级配置 dimension_parity.{pkey} 必须是布尔值")
    sl = cfg["shear_lag_report"]
    if not isinstance(sl.get("enabled"), bool):
        raise WorkbenchConfigError("高级配置 shear_lag_report.enabled 必须是布尔值")
    if sl.get("system") not in ("simple", "cantilever", "continuous"):
        raise WorkbenchConfigError(
            "高级配置 shear_lag_report.system 必须为 simple / cantilever / continuous")
    spans = sl.get("spans")
    if not isinstance(spans, list):
        raise WorkbenchConfigError("高级配置 shear_lag_report.spans 必须是数组")
    for s in spans:
        if isinstance(s, bool) or not isinstance(s, (int, float)) \
                or not math.isfinite(float(s)) or float(s) <= 0:
            raise WorkbenchConfigError(
                "高级配置 shear_lag_report.spans 元素必须为有限正数（m）")
    positions = sl.get("positions")
    if not isinstance(positions, list) or not positions or any(
            p not in ("mid", "support", "transition") for p in positions):
        raise WorkbenchConfigError(
            "高级配置 shear_lag_report.positions 必须由 mid / support / transition 组成且非空")
    xf = sl.get("x_fraction")
    if isinstance(xf, bool) or not isinstance(xf, (int, float)) \
            or not math.isfinite(float(xf)) or not (0.0 < float(xf) <= 1.0):
        raise WorkbenchConfigError(
            "高级配置 shear_lag_report.x_fraction 必须落在 (0, 1]")
    if sl.get("flange") not in ("both", "top", "bottom"):
        raise WorkbenchConfigError(
            "高级配置 shear_lag_report.flange 必须为 both / top / bottom")
    return cfg


def dump_config(cfg: dict[str, Any]) -> str:
    cfg = normalize_config(cfg)
    return json.dumps(cfg, ensure_ascii=False, indent=2) + "\n"


def config_template(section: str) -> dict[str, Any]:
    """给 UI 的“下载模板”；只给本节，避免把空配置误写成全量。"""
    key = str(section).strip()
    if key not in SECTIONS:
        raise WorkbenchConfigError(
            f"未知高级配置模板 {section!r}；可选：{', '.join(SECTIONS)}")
    return {key: copy.deepcopy(DEFAULT_CONFIG[key])}


def has_any_input(cfg: dict[str, Any]) -> bool:
    cfg = normalize_config(cfg)
    t = cfg["temperature"]
    if t["enabled"] and (t.get("uniform_dT") or t.get("elements")):
        return True
    if (t.get("profile") or {}).get("enabled"):
        return True
    b = cfg["boundary"]
    if b["releases"] or any(b["midas_links"].values()):
        return True
    if cfg["dynamic"]["spectrum_cases"] or cfg["dynamic"]["time_history_cases"]:
        return True
    if (cfg["moving_load"]["cases"] or cfg["moving_load"].get("groups")
            or cfg["tendons"]["items"]):
        return True
    if (cfg["solver"]["diagram_tables"]
            or cfg["solver"].get("loss_profile_detail")):
        return True
    return False


def solve_options(cfg: dict[str, Any]) -> dict[str, bool]:
    cfg = normalize_config(cfg)
    opts: dict[str, bool] = {
        "diagram_tables": bool(cfg["solver"].get("diagram_tables"))}
    if cfg["solver"].get("loss_profile_detail"):
        opts["loss_profile_detail"] = True
    return opts


# ---------------------------------------------------------------- CSV 小工具


def _csv_rows(text: str) -> list[list[str]]:
    import csv
    import io

    reader = csv.reader(io.StringIO(str(text or "").strip()))
    return [[c.strip() for c in row] for row in reader
            if row and any(str(c).strip() for c in row)]


def csv_to_spectrum_points(text: str) -> list[dict[str, float]]:
    rows = _csv_rows(text)
    out: list[dict[str, float]] = []
    for i, row in enumerate(rows):
        if i == 0 and row and row[0].lower() in ("t", "period"):
            continue
        if len(row) < 2:
            raise WorkbenchConfigError(f"反应谱第 {i + 1} 行需要 T,sa 两列")
        out.append({"T": float(row[0]), "sa": float(row[1])})
    return out


def csv_to_time_history(text: str, dt: float) -> dict[str, Any]:
    rows = _csv_rows(text)
    acc: list[float] = []
    for i, row in enumerate(rows):
        if i == 0 and row and row[0].lower() in ("t", "time"):
            continue
        if len(row) < 2:
            raise WorkbenchConfigError(f"时程第 {i + 1} 行需要 time,accel 两列")
        acc.append(float(row[1]))
    if len(acc) >= 2 and dt <= 0:
        t = [float(r[0]) for r in rows[1:] if len(r) >= 2]
        if len(t) == len(acc):
            span = (t[-1] - t[0]) / (len(t) - 1)
            if span > 0:
                dt = span
    return {"dt": float(dt), "accelerations": acc}


def csv_to_vehicle_axles(text: str) -> list[dict[str, float]]:
    rows = _csv_rows(text)
    out: list[dict[str, float]] = []
    for i, row in enumerate(rows):
        if i == 0 and row and row[0].lower() in ("load_n", "load"):
            continue
        if len(row) < 2:
            raise WorkbenchConfigError(f"车辆轴列第 {i + 1} 行需要 load_N,offset_m 两列")
        out.append({"load": float(row[0]), "offset": float(row[1])})
    return out


def parse_moving_load_cases(values: Any) -> list[dict[str, Any]]:
    """校验并规范化工作台的 2D 车队工况数组（可多条，名称必须唯一）。

    返回 ``MovingLoadCase2D.model_dump(mode="json")`` 列表，供 UI 批量 JSON
    编辑与 ``apply_config`` 共用；非法项在这里显式中文拒绝，不静默丢工况。
    每项 ``lane`` 默认 1，对应 ``_influence_lane<N>.txt`` 的内核车道号。
    空数组合法，表示清空车辆列阵；此函数不写 ``.dat``、不计算影响线。
    """
    if not isinstance(values, list):
        raise WorkbenchConfigError("车辆列阵 cases 必须是数组")
    from vehicle_load_2d import MovingLoadCase2D

    out: list[dict[str, Any]] = []
    seen: set[str] = set()
    for i, row in enumerate(values):
        if not isinstance(row, dict):
            raise WorkbenchConfigError(f"车辆列阵第 {i + 1} 条必须是对象")
        try:
            case = MovingLoadCase2D(**row)
        except Exception as e:                          # noqa: BLE001
            raise WorkbenchConfigError(
                f"车辆列阵第 {i + 1} 条无效：{e}") from e
        if case.name in seen:
            raise WorkbenchConfigError(
                f"车辆列阵工况名称重复：{case.name!r}")
        seen.add(case.name)
        out.append(case.model_dump(mode="json"))
    return out


def parse_moving_load_groups(values: Any) -> list[dict[str, Any]]:
    """校验并规范化 2D 多车道车辆分组数组（名称必须唯一）。"""
    if not isinstance(values, list):
        raise WorkbenchConfigError("车辆车道分组 groups 必须是数组")
    from vehicle_load_2d import MovingLoadLaneGroup2D

    out: list[dict[str, Any]] = []
    seen: set[str] = set()
    for i, row in enumerate(values):
        if not isinstance(row, dict):
            raise WorkbenchConfigError(f"车辆车道分组第 {i + 1} 条必须是对象")
        try:
            group = MovingLoadLaneGroup2D(**row)
        except Exception as e:                          # noqa: BLE001
            raise WorkbenchConfigError(
                f"车辆车道分组第 {i + 1} 条无效：{e}") from e
        if group.name in seen:
            raise WorkbenchConfigError(
                f"车辆车道分组名称重复：{group.name!r}")
        seen.add(group.name)
        out.append(group.model_dump(mode="json"))
    return out


# ---------------------------------------------------------------- 钢束生成


def _parse_spans(text: str) -> list[tuple[float, float]]:
    raw = str(text or "").strip()
    if not raw:
        raise WorkbenchConfigError("批量钢束必须给跨径节点，如 0,30,60 或 0-30,30-60")
    parts = [p.strip() for p in raw.replace("，", ",").split(",") if p.strip()]
    if len(parts) >= 2 and all("-" not in p for p in parts):
        xs = [float(p) for p in parts]
        return list(zip(xs[:-1], xs[1:]))
    spans: list[tuple[float, float]] = []
    for p in parts:
        bits = p.split("-")
        if len(bits) != 2:
            raise WorkbenchConfigError(f"跨段写法无效：{p}；应为 x0-x1")
        spans.append((float(bits[0]), float(bits[1])))
    return spans


def _parse_float_list(text: str, label: str) -> list[float]:
    parts = [p.strip() for p in str(text or "").replace("，", ",").split(",")
             if p.strip()]
    if not parts:
        raise WorkbenchConfigError(f"{label} 不能为空")
    return [float(p) for p in parts]


def _parse_elem_groups(text: str) -> list[list[int]] | None:
    raw = str(text or "").strip()
    if not raw:
        return None
    groups: list[list[int]] = []
    for part in raw.split(";"):
        vals: list[int] = []
        for chunk in part.replace("，", ",").split(","):
            chunk = chunk.strip()
            if not chunk:
                continue
            if "-" in chunk:
                a, b = chunk.split("-", 1)
                vals.extend(range(int(a), int(b) + 1))
            else:
                vals.append(int(chunk))
        groups.append(vals)
    return groups


def generate_tendon_items(gen: dict[str, Any]) -> list[dict[str, Any]]:
    """按生成器表单产生 ``TendonDef`` 的可归档 JSON 列表。"""
    from tendon_geometry import generate_tendons

    g = dict(gen or {})
    spans = _parse_spans(g.get("spans"))
    y_offsets = _parse_float_list(g.get("y_offsets"), "钢束横向偏移 y_offsets")
    elems = _parse_elem_groups(g.get("elems_per_span", ""))
    if elems is not None and len(elems) != len(spans):
        raise WorkbenchConfigError(
            "elems_per_span 的段数必须与跨数一致（用分号分隔）")
    tendons = generate_tendons(
        spans, y_offsets,
        P=float(g.get("P_kN", 0.0)) * 1e3,
        e=float(g.get("e_m", 0.0)),
        sag=float(g.get("sag_m", 0.0)),
        elems_per_span=elems,
        stage=int(g.get("stage", 1)),
        Ap=float(g.get("Ap_mm2", 0.0)) * 1e-6,
        fpk=float(g.get("fpk_MPa", 0.0)) * 1e6,
        Ep=float(g.get("Ep_GPa", 195.0)) * 1e9,
    )
    return [t.model_dump(mode="json") for t in tendons]


# ---------------------------------------------------------------- 配置应用


class _Holder:
    def __init__(self, model: Any):
        self.model = model


def _number(value: Any, label: str) -> float:
    try:
        out = float(value)
    except (TypeError, ValueError) as e:
        raise WorkbenchConfigError(f"{label} 必须是数字") from e
    if not math.isfinite(out):
        raise WorkbenchConfigError(f"{label} 必须是有限数")
    return out


def _release_types(value: Any) -> list[str]:
    """表格里是一列文本（N,V,M），JSON 里也可以是数组；两者都接受。"""
    import re

    if isinstance(value, str):
        return [p.strip().upper() for p in re.split(r"[,，\s]+", value)
                if p.strip()]
    return [str(v).strip().upper() for v in (value or []) if str(v).strip()]


def apply_config(doc_or_holder: Any, raw: dict[str, Any] | str | None) -> dict[str, Any]:
    """把高级配置应用到已构建的 ``doc.model``。

    返回 ``{"applied": [...], "notes": [...], "errors": [...]}``。
    出错时不返回静默成功；调用方应把 errors 显示出来并禁止求解。
    """
    cfg = normalize_config(raw)
    model = getattr(doc_or_holder, "model", None)
    if model is None:
        raise WorkbenchConfigError("没有可应用高级配置的模型")
    report: dict[str, Any] = {"applied": [], "notes": [], "errors": []}

    # ---- 温度：均匀/线性梯度（2D 工作台） + 规范双折线（2D/3D）----
    t = cfg["temperature"]
    is_3d = "etypes" in getattr(model, "model_fields", {})
    if t.get("enabled") and (float(t.get("uniform_dT") or 0.0) != 0.0
                             or t["elements"]):
        # 3D ModelSpec3D 已有 uniform_temperature 字段（内核 opt-in 温度入口），
        # 但工作台的温度配置是 2D 口径（无 α / 梁高 H），不为 3D 伪造字段。
        if hasattr(model, "uniform_temperature") and not is_3d:
            if "stages" in getattr(model, "model_fields", {}):
                from bridge_spec import ElementTempDef as _ElemT
            else:
                from model_spec import ElementTemperatureDef as _ElemT
            model.uniform_temperature = (
                None if float(t.get("uniform_dT") or 0.0) == 0.0
                else _number(t["uniform_dT"], "全桥均匀温差"))
            model.element_temperatures = [
                _ElemT(elements=str(r["elements"]),
                       kind=str(r.get("kind", "UNIFORM")).upper(),
                       dT=_number(r["dT"], "单元温差"))
                for r in t["elements"]
            ]
            report["applied"].append("温度荷载（写 FEM .dat 已有段）")
        else:
            report["notes"].append(
                "3D 温度荷载请用「②B-2 专项分析」面板（optin_spec.temperature）："
                "那里同时给线膨胀系数 α、截面高 H 与逐单元温度组，写的是同一组"
                "内核段。本工作台的温度表是 2D 口径，对 3D 不启用。")

    prof = t.get("profile") or {}
    if prof.get("enabled"):
        from temperature_gradient import (
            apply_profile_to_bridge_spec, apply_profile_to_model3d,
            infer_section_height, jtg_d60_profile_values, normalize_2d_selector,
        )
        try:
            height = float(prof.get("H") or 0.0) or infer_section_height(model)
            if height <= 0.0:
                raise ValueError("无法从模型推断截面高度 H，请显式填写 H（m）")
            paving = str(prof.get("paving") or "asphalt_100")
            auto_geom = bool(prof.get("auto_geometry", True))
            values = jtg_d60_profile_values(
                height, paving=paving,
                reverse=bool(prof.get("reverse", False)),
                structure_type=str(prof.get("structure_type") or "concrete"),
                T1=(float(prof.get("T1", 14.0)) if paving == "custom" else None),
                T2=(float(prof.get("T2", 5.5)) if paving == "custom" else None),
                A=(None if auto_geom else float(prof.get("A") or 0.10)),
                B=(None if auto_geom else float(prof.get("B") or 0.0)),
            )
            elements = str(prof.get("elements") or "").strip()
            target = str(prof.get("target_stage") or "final")
            if is_3d:
                detail = apply_profile_to_model3d(
                    model, values, elements=elements or None, target=target)
                # 选择器/引用/阶段契约复用模型自己的同一份预检。
                if hasattr(model, "check_optins"):
                    model.check_optins()
            else:
                if not hasattr(model, "temp_profiles"):
                    raise ValueError(
                        "当前 2D 单梁模型没有 *TEMP_PROFILE 入口；请改用二维梁桥模型")
                elements = normalize_2d_selector(elements)
                detail = apply_profile_to_bridge_spec(
                    model, values, elements=elements or "ALL", target=target)
            report["applied"].append(
                f"规范日照温度梯度（JTG D60-2015 §4.3.12，{detail}）")
        except Exception as e:                            # noqa: BLE001
            report["errors"].append(f"规范日照温度梯度：{e}")

    # ---- 梁端释放：FEM 同构 ----
    rel = cfg["boundary"]["releases"]
    if rel:
        if is_3d:
            # ModelSpec3D 也有 releases（Release3D，3D 6 分量），但本工作台
            # 释放表是 2D 口径（N/V/M，其中 M 在 3D 下对应 MY 还是 MZ 不唯一）。
            # 不静默把 2D 类型写成 3D *RELEASE，避免污染 .dat；3D 当前走
            # Python API / 显式 .dat，后续另设 3D 专用入口。
            report["notes"].append(
                "3D 梁端释放请用「三维梁格」参数面板的梁端释放 JSON、Python API"
                "（ModelSpec3D.releases / Release3D）或 .dat；本工作台释放表是 "
                "2D 口径（N/V/M），对 3D 不启用。")
        elif hasattr(model, "releases"):
            from bridge_spec import ReleaseDef as _Release
            model.releases = [_Release(
                elem=int(r["elem"]), end=r.get("end", "J"),
                types=_release_types(r.get("types"))) for r in rel]
            report["applied"].append("梁端释放 *RELEASE（写 FEM .dat）")
        else:
            report["notes"].append("当前模型不支持 2D 梁端释放，未启用。")

    # ---- Midas-only 连接：只挂数据位/导出 payload，不写 .dat ----
    links = cfg["boundary"]["midas_links"]
    link_count = sum(len(links[k]) for k in
                     ("elastic_links", "rigid_links", "beam_offsets"))
    if link_count:
        # 不挂到 BridgeSpec：to_dat() 对 Midas-only 连接是显式拒绝，
        # 挂上去会让求解链在导出阶段炸掉。配置只留在工作台 JSON 中，
        # 由 midas_links.py 据此单独生成 payload。
        report["applied"].append(
            "Midas 连接边界配置已登记（ELNK/RIGD/OFFS，不写 FEM .dat）")
        report["notes"].append(
            "ELNK/RIGD/OFFS 仅生成 Midas payload；FEM-Eigen 2D 无同构求解单元，"
            "不挂到 BridgeSpec，避免 to_dat() 静默丢弃或误写。")

    # ---- 动力工况：3D 模态后处理数据位，不写 .dat ----
    dyn = cfg["dynamic"]
    dyn_count = len(dyn["spectrum_cases"]) + len(dyn["time_history_cases"])
    if dyn_count:
        if hasattr(model, "spectrum_cases") and hasattr(model, "time_history_cases"):
            from dynamic_3d import SpectrumCase as _Spec
            from dynamic_3d import TimeHistoryCase as _Hist
            model.spectrum_cases = [_Spec(**r) for r in dyn["spectrum_cases"]]
            model.time_history_cases = [_Hist(**r) for r in dyn["time_history_cases"]]
            model.seismic_equiv = bool(dyn.get("seismic_equiv", False))
            report["applied"].append("动力工况（反应谱 / 线性时程，不写 FEM .dat）")
            if model.seismic_equiv:
                report["applied"].append(
                    "地震等效静力物理通道（*SEISMIC_EQUIV + JTG/T 2231-01 地震组合，opt-in）")
        else:
            report["notes"].append(
                "当前 2D 模型没有动力工况入口，动力高级输入未启用。")

    # ---- 车辆列阵：2D 影响线后处理数据位，不写 .dat ----
    cases = cfg["moving_load"]["cases"]
    if cases:
        parsed_cases = parse_moving_load_cases(cases)
        if hasattr(model, "moving_load_cases"):
            from vehicle_load_2d import MovingLoadCase2D as _Case
            model.moving_load_cases = [_Case(**r) for r in parsed_cases]
            report["applied"].append("车辆列阵（影响线后处理，不写 FEM .dat）")
        else:
            report["notes"].append(
                "当前模型不是 2D 桥型，车辆列阵未启用；本工作台不建假影响线。")
    groups = cfg["moving_load"].get("groups") or []
    if groups:
        parsed_groups = parse_moving_load_groups(groups)
        if hasattr(model, "moving_load_groups"):
            from vehicle_load_2d import MovingLoadLaneGroup2D as _Group
            model.moving_load_groups = [_Group(**r) for r in parsed_groups]
            report["applied"].append(
                "多车道车辆分组（独立/同步，影响线后处理，不写 FEM .dat）")
        else:
            report["notes"].append(
                "当前模型不是 2D 桥型，多车道车辆分组未启用。")

    # ---- 钢束几何：3D opt-in 辅助层，不写 .dat ----
    items = cfg["tendons"]["items"]
    if items:
        if hasattr(model, "tendons"):
            from tendon_geometry import TendonDef as _Tendon
            model.tendons = [_Tendon(**r) for r in items]
            report["applied"].append("钢束几何与 PSC 辅助表（不写 FEM .dat）")
            report["notes"].append(
                "钢束表为设计辅助；Ap/fpk/Ep 不进内核，不构成规范合格判定。")
        else:
            report["notes"].append("当前模型不是 3D，钢束几何未启用。")

    if report["errors"]:
        raise WorkbenchConfigError("；".join(report["errors"]))
    return report


def validate_config(raw: dict[str, Any] | str | None, model: Any) -> dict[str, Any]:
    """只在深拷贝上试应用；给界面做即时校验，不改真实模型。"""
    cfg = normalize_config(raw)
    return apply_config(_Holder(copy.deepcopy(model)), cfg)


# ---------------------------------------------------------------- 施工 / 性能


_METHOD_BUILDERS = {
    "SPAN_2D": "bridge_spec.build_beam_bridge",
    "CANTILEVER_2D": "bridge_spec.build_cable_stayed_2d",
    "CANTILEVER_3D": "cable_stayed_3d.build_cable_stayed_3d",
    "ARCH_ERECTION_3D": "arch_3d.build_arch_3d",
    "GRILLAGE_3D": "grillage_3d.build_box_grillage_3d",
}

#: 当前 doc.params 与所选工法签名不匹配时的最小预览参数。只用于“阶段计划
#: 预览”，不替换 doc.model、不写 .dat，也不能被当成完整建模输入。
_PREVIEW_FALLBACK: dict[str, dict[str, Any]] = {
    "SPAN_2D": {"span": 30.0, "n_spans": 3, "h": 2.0, "b": 8.0},
    "CANTILEVER_2D": {"main_span": 200.0, "side_span": 80.0,
                      "tower_height": 60.0, "n_cable": 12},
    "CANTILEVER_3D": {"main_span": 200.0, "side_span": 80.0,
                      "tower_height": 60.0, "n_cable": 12, "B": 12.0},
    "ARCH_ERECTION_3D": {"span": 300.0, "rise": 60.0},
    "GRILLAGE_3D": {"spans": (30.0, 50.0, 30.0), "B": 12.0, "h": 2.5},
}


def _preview_params(key: str, params: dict[str, Any]) -> dict[str, Any]:
    """把当前模型参数尽量映射成所选工法可用的预览参数。"""
    out = dict(params)
    if key == "SPAN_2D":
        if "n_spans" not in out and ("sp1" in out or "sp2" in out):
            out["n_spans"] = 3
        if "span" not in out:
            if "sp1" in out:
                out["span"] = out["sp1"]
            elif "sp2" in out:
                out["span"] = out["sp2"]
    elif key in ("CANTILEVER_2D", "CANTILEVER_3D"):
        if "main_span" not in out and "sp2" in out:
            out["main_span"] = out["sp2"]
        if "side_span" not in out and "sp1" in out:
            out["side_span"] = out["sp1"]
    elif key == "GRILLAGE_3D":
        if "spans" not in out and "sp1" in out and "sp2" in out:
            out["spans"] = (out["sp1"], out["sp2"], out["sp1"])
    return out


def _import_path(path: str) -> Any:
    import importlib

    mod, name = path.rsplit(".", 1)
    return getattr(importlib.import_module(mod), name)


def construction_preview(model_or_doc: Any, method: str) -> Any:
    """复用当前 doc.params 生成阶段计划预览；不替换当前模型。"""
    import construction_wizard as cw

    key = cw.normalize_method(method)
    fn = _import_path(_METHOD_BUILDERS[key])
    params = getattr(model_or_doc, "params", None) or {}
    if not isinstance(params, dict):
        params = {}
    params = _preview_params(key, params)
    try:
        sig = inspect.signature(fn)
    except (TypeError, ValueError):                  # pragma: no cover
        sig = None

    def _kw(src: dict[str, Any]) -> dict[str, Any]:
        out: dict[str, Any] = {}
        if sig is not None:
            for name in sig.parameters:
                if name in src and name != "staged":
                    out[name] = src[name]
        out["staged"] = True
        return out

    try:
        return cw.plan(key, **_kw(params))
    except ValueError:
        # 参数签名不匹配时退回工法默认预览；仍由 construction_wizard 硬校验
        # “必须生成阶段”，不把一次成桥模型冒充阶段计划。
        return cw.plan(key, **_kw(_PREVIEW_FALLBACK[key]))


def performance_rows(*, real_run: bool = False) -> list[dict[str, Any]]:
    import performance_benchmark as pb

    if not real_run:
        return pb.scale_scan()
    data = pb.run_benchmark()
    out: list[dict[str, Any]] = []
    for row in data["tiers"]:
        out.append({
            "tier": row.get("tier"),
            "dofs": row.get("dofs"),
            "wall_s": row.get("wall_s"),
            "peak_rss_mb": row.get("peak_rss_mb"),
            "ok": row.get("ok"),
        })
    return out


# ---------------------------------------------------------------- 结果分组


def _put_advanced_table(out: dict[str, dict[str, Any]], key: str,
                        tab: Any) -> None:
    """只收白名单内、带实际行的表；状态未成功/空表一律不透传。"""
    if (key in ADVANCED_TABLE_KEYS and isinstance(tab, dict)
            and tab.get("rows")):
        out[key] = tab


#: 2D ``Solve2DResult`` 上已有的只读取表口；统一消费，不重算力学量。
_TABLE_METHODS_2D: tuple[str, ...] = (
    "moving_load_tables",
    "tendon_tables",
    "prestress_loss_tables",
    "prestress_equiv_psc_tables",
    "prestress_loss_profile_tables",
    "prestress_stage_loss_tables",
    "prestress_stage_loss_profile_tables",
    "prestress_stage_force_tables",
    "prestress_lifecycle_tables",
    "prestress_stage_psc_tables",
    "prestress_stage_state_tables",
    "prestress_stage_state_psc_tables",
)


def collect_advanced_tables(
    res: Any, model: Any, *, is_3d: bool,
) -> dict[str, dict[str, Any]]:
    """从已有结果对象取高级表；不重算力学量、不输出空表。"""
    out: dict[str, dict[str, Any]] = {}
    if is_3d:
        tables = (res.tables(model)
                  if callable(getattr(res, "tables", None)) else {})
        if isinstance(tables, dict):
            for key in ADVANCED_TABLE_KEYS:
                _put_advanced_table(out, key, tables.get(key))
    else:
        for name in _TABLE_METHODS_2D:
            fn = getattr(res, name, None)
            if not callable(fn):
                continue
            got = fn()
            if isinstance(got, dict):
                for key, tab in got.items():
                    _put_advanced_table(out, key, tab)
        # 2D 控制点束线几何与 *PRESTRESS_LOSS 表内 THETA/X/L 只读核对：
        # 与 report_2d 同口径，仅在请求分项损失时出现；快捷束不出表。
        pl = getattr(res, "prestress_loss", None) or {}
        if pl.get("status") not in (None, "not_requested"):
            try:
                from tendon_profile import geometry_table_2d

                geo = geometry_table_2d(
                    getattr(model, "prestresses", None) or [],
                    getattr(model, "prestress_losses", None))
            except Exception:                        # noqa: BLE001
                geo = {}
            _put_advanced_table(out, "prestress_loss_geometry_table", geo)
        if (getattr(res, "diagram", None) or {}).get("status") == "ok":
            import diagram_tables

            for key, tab in diagram_tables.tables_2d(
                    res, model, include_live=True).items():
                _put_advanced_table(out, key, tab)
    return out


def group_tables(tables: dict[str, dict[str, Any]]) -> dict[str, list[str]]:
    grouped: dict[str, list[str]] = {}
    seen: set[str] = set()
    for title, keys in TABLE_GROUPS:
        hit = [k for k in keys if k in tables]
        if hit:
            grouped[title] = hit
            seen.update(hit)
    other = [k for k in tables if k not in seen]
    if other:
        grouped["其他高级结果"] = other
    return grouped
