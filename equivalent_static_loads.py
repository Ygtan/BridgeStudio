"""等效静力节点荷载的统一导出、静力回代模型与 Midas 单工况导出。

本模块只消费已经算出的结果（2D ``res.moving_load`` 与 3D
``res.surface_vehicle`` 中的 ``equivalent_static_loads``），不重算影响线、
不重新扫描车辆，也不自动给出承载力、裂缝或正常使用合格判定。

三条数据纪律：

1. 每个最大/最小控制侧独立成为一个静力工况，绝不把不同控制位置、不同响应
   目标或独立纵向车道组的最不利力值拼成同一轮位；
2. JSON 保留节点、自由度、N 单位节点力、轮载合计/已分配/面外与来源元数据；
3. 静力回代模型只保留结构刚度与约束，清空除目标静力节点荷载外的全部作用，
   使 FEM 静力解可与原影响线/影响面扫描极值直接对照。
"""

from __future__ import annotations

import copy
import json
import math
import re
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any

SCHEMA = "bridgestudio.equivalent_static_loads"
SCHEMA_VERSION = 1

SCOPE_NOTE = (
    "本文件只消费已算出的移动荷载/车行道面扫描结果中的等效静力节点荷载，"
    "按控制侧导出节点力（N）；不重算影响线，不自动给出承载力、裂缝或正常"
    "使用合格判定，也不等同于 Midas 移动荷载逐值对拍。"
)

_LOAD_CASE_RE = re.compile(r"^[A-Za-z][A-Za-z0-9_]*$")
_DOF_2D = (1, 2, 3)
_DOF_3D = (1, 2, 3, 4, 5, 6)
_SUMMARY_KEYS = ("total_wheel_load_N", "assigned_load_N",
                 "outside_load_N", "nodes_loaded")


# ---------------------------------------------------------------- 基础工具
def _finite(value: Any, label: str) -> float:
    if isinstance(value, bool):
        raise ValueError(f"{label} 必须是有限数值，收到布尔值")
    try:
        out = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{label} 必须是有限数值，收到 {value!r}") from exc
    if not math.isfinite(out):
        raise ValueError(f"{label} 必须是有限数值，收到 {value!r}")
    return out


def _integer(value: Any, label: str) -> int:
    if isinstance(value, bool):
        raise ValueError(f"{label} 必须是整数，收到布尔值")
    if isinstance(value, int):
        return value
    if isinstance(value, float):
        if not math.isfinite(value) or not value.is_integer():
            raise ValueError(f"{label} 必须是整数，收到 {value!r}")
        return int(value)
    if isinstance(value, str) and re.fullmatch(r"[+-]?\d+", value.strip()):
        return int(value.strip())
    raise ValueError(f"{label} 必须是整数，收到 {value!r}")


def _normalize_dof(value: Any, label: str) -> int | list[int]:
    if isinstance(value, (list, tuple)):
        if not value:
            raise ValueError(f"{label} 不能是空列表")
        vals = sorted({_integer(x, f"{label} 分量") for x in value})
        return vals[0] if len(vals) == 1 else vals
    return _integer(value, label)


def _normalize_loads(raw: Any, *, where: str) -> list[dict[str, Any]]:
    if raw is None:
        return []
    if not isinstance(raw, (list, tuple)):
        raise ValueError(f"{where} 的 loads 必须是数组")
    out: list[dict[str, Any]] = []
    seen: set[tuple[int, int]] = set()
    for i, row in enumerate(raw):
        loc = f"{where}.loads[{i}]"
        if isinstance(row, Mapping):
            node = _integer(row.get("node"), f"{loc}.node")
            dof = _integer(row.get("dof"), f"{loc}.dof")
            val_raw = (row.get("value_N") if "value_N" in row
                       else row.get("value"))
            value = _finite(val_raw, f"{loc}.value_N")
        elif isinstance(row, (list, tuple)) and len(row) == 3:
            node = _integer(row[0], f"{loc}.node")
            dof = _integer(row[1], f"{loc}.dof")
            value = _finite(row[2], f"{loc}.value_N")
        else:
            raise ValueError(
                f"{loc} 必须是 [node, dof, value_N] 或含 node/dof/value_N 的对象")
        key = (node, dof)
        if key in seen:
            raise ValueError(f"{where} 存在重复的节点/自由度 {key}")
        seen.add(key)
        if abs(value) > 1e-12:
            out.append({"node": node, "dof": dof, "value_N": value})
    return sorted(out, key=lambda x: (x["node"], x["dof"]))


def _summary_numbers(rec: Mapping[str, Any], loads: Sequence[Mapping[str, Any]]) -> dict[str, Any]:
    assigned_calc = sum(float(x["value_N"]) for x in loads)
    assigned = _finite(rec.get("assigned_load_N", assigned_calc),
                       "assigned_load_N")
    outside = _finite(rec.get("outside_load_N", 0.0), "outside_load_N")
    total = _finite(rec.get("total_wheel_load_N", assigned + outside),
                    "total_wheel_load_N")
    nodes = _integer(rec.get("nodes_loaded", len({x["node"] for x in loads})),
                     "nodes_loaded")
    return {
        "total_wheel_load_N": total,
        "assigned_load_N": assigned,
        "outside_load_N": outside,
        "nodes_loaded": nodes,
    }


def _source_meta(*, status: str = "", dat_path: str = "",
                 result_fingerprint: str = "", **extra: Any) -> dict[str, Any]:
    return {
        "status": str(status or ""),
        "dat_path": str(dat_path or ""),
        "result_fingerprint": str(result_fingerprint or ""),
        **extra,
    }


# ---------------------------------------------------------------- 结果 → 文档
def from_moving_2d(moving: Mapping[str, Any], *, title: str = "",
                   dat_path: str = "", result_fingerprint: str = "") -> dict[str, Any]:
    """从 2D ``res.moving_load`` 收集全部成功的等效静力节点荷载组。"""
    if not isinstance(moving, Mapping):
        raise ValueError("moving_load 必须是字典")
    cases = list(moving.get("cases") or [])
    groups = list(moving.get("groups") or [])
    sets: list[dict[str, Any]] = []

    def _append(item: Mapping[str, Any], side: str, *, kind: str,
                lane: Any = None, lane_group: str | None = None,
                label: str = "", direction: str = "", mode: str = "") -> None:
        raw = item.get("equivalent_static_loads") or {}
        if not isinstance(raw, Mapping):
            return
        rec = raw.get(side)
        if not isinstance(rec, Mapping) or rec.get("status") != "ok":
            return
        seq = len(sets) + 1
        case_name = str(rec.get("case") or item.get("name") or "")
        where = f"2D 静力组 {case_name}/{side}"
        loads = _normalize_loads(rec.get("loads") or [], where=where)
        dof = _normalize_dof(rec.get("dof", 2), f"{where}.dof")
        row: dict[str, Any] = {
            "id": f"ESL2D-{seq:03d}",
            "load_case": f"ESL2D_{seq:03d}_{side.upper()}",
            "dimension": "2d",
            "kind": kind,
            "case": case_name,
            "label": str(item.get("label") or ""),
            "direction": str(rec.get("direction") or direction or ""),
            "control_side": side,
            "head_s_m": _finite(rec.get("head_s_m"), f"{where}.head_s_m"),
            "dof": dof,
            "axles": _integer(rec.get("axles", item.get("axles", 0)),
                              f"{where}.axles"),
            "loads": loads,
        }
        if lane is not None:
            row["lane"] = _integer(lane, f"{where}.lane")
        if lane_group:
            row["lane_group"] = lane_group
        if mode:
            row["mode"] = mode
        row.update(_summary_numbers(rec, loads))
        if rec.get("control_response_N") is not None:
            row["control_response_N"] = _finite(
                rec.get("control_response_N"), f"{where}.control_response_N")
        if isinstance(rec.get("contact_patch"), Mapping):
            row["contact_patch"] = copy.deepcopy(dict(rec["contact_patch"]))
        if isinstance(rec.get("note"), str) and rec.get("note"):
            row["note"] = rec["note"]
        sets.append(row)

    for item in cases:
        if not isinstance(item, Mapping):
            continue
        lane = item.get("lane", 1)
        for side in ("max", "min"):
            _append(item, side, kind="vehicle_case", lane=lane,
                    label=str(item.get("label") or ""),
                    direction=str(item.get("direction") or ""))
    for group in groups:
        if not isinstance(group, Mapping):
            continue
        lanes = [x for x in (group.get("lanes") or []) if isinstance(x, Mapping)]
        lane_group = "+".join(str(x.get("lane")) for x in lanes)
        for side in ("max", "min"):
            _append(group, side, kind="synchronous_lane_group",
                    lane_group=lane_group,
                    label=str(group.get("label") or ""),
                    direction=str(group.get("direction") or ""),
                    mode=str(group.get("mode") or ""))

    return {
        "schema": SCHEMA,
        "schema_version": SCHEMA_VERSION,
        "dimension": "2d",
        "status": "ok" if sets else "empty",
        "title": str(title or ""),
        "units": {"length": "m", "force": "N"},
        "source": _source_meta(
            status=str(moving.get("status") or ""),
            dat_path=dat_path, result_fingerprint=result_fingerprint,
            n_cases=len(cases), n_groups=len(groups)),
        "sets": sets,
        "notes": [
            SCOPE_NOTE,
            "2D 节点荷载按车道节点里程线性形函数分配；面外轴载保留在 "
            "outside_load_N，不分配到节点；独立纵向车道组不生成单一静力轮位。",
        ],
    }


def from_surface_3d(surface_vehicle: Mapping[str, Any], *, title: str = "",
                    dat_path: str = "", result_fingerprint: str = "") -> dict[str, Any]:
    """从 3D ``res.surface_vehicle`` 收集单车辆/同步并排控制轮位静力组。"""
    if not isinstance(surface_vehicle, Mapping):
        raise ValueError("surface_vehicle 必须是字典")
    targets = [t for t in (surface_vehicle.get("targets") or [])
               if isinstance(t, Mapping)]
    sets: list[dict[str, Any]] = []
    for target in targets:
        target_info: dict[str, Any] = {
            "label": str(target.get("label") or ""),
        }
        if target.get("node") is not None:
            target_info["node"] = _integer(target.get("node"), "target.node")
        if target.get("dof") is not None:
            target_info["dof"] = _integer(target.get("dof"), "target.dof")
        for result in target.get("results") or []:
            if not isinstance(result, Mapping) or result.get("status") != "ok":
                continue
            raw = result.get("equivalent_static_loads") or {}
            if not isinstance(raw, Mapping):
                continue
            for side in ("max", "min"):
                rec = raw.get(side)
                if not isinstance(rec, Mapping) or rec.get("status") != "ok":
                    continue
                seq = len(sets) + 1
                case_name = str(rec.get("case") or result.get("case") or "")
                where = f"3D 静力组 {case_name}/{target_info['label']}/{side}"
                loads = _normalize_loads(rec.get("loads") or [], where=where)
                dof = _normalize_dof(rec.get("dof", 3), f"{where}.dof")
                row: dict[str, Any] = {
                    "id": f"ESL3D-{seq:03d}",
                    "load_case": f"ESL3D_{seq:03d}_{side.upper()}",
                    "dimension": "3d",
                    "kind": str(result.get("kind") or "single_vehicle"),
                    "case": case_name,
                    "target": dict(target_info),
                    "direction": str(rec.get("direction") or ""),
                    "control_side": side,
                    "head_x_m": _finite(rec.get("head_x_m"), f"{where}.head_x_m"),
                    "head_y_m": _finite(rec.get("head_y_m"), f"{where}.head_y_m"),
                    "dof": dof,
                    "axles": _integer(rec.get("axles", 0), f"{where}.axles"),
                    "loads": loads,
                }
                row.update(_summary_numbers(rec, loads))
                if rec.get("control_response_N") is not None:
                    row["control_response_N"] = _finite(
                        rec.get("control_response_N"),
                        f"{where}.control_response_N")
                if isinstance(rec.get("contact_patch"), Mapping):
                    row["contact_patch"] = copy.deepcopy(dict(rec["contact_patch"]))
                if isinstance(rec.get("grid"), Mapping):
                    row["surface_grid"] = copy.deepcopy(dict(rec["grid"]))
                if isinstance(rec.get("note"), str) and rec.get("note"):
                    row["note"] = rec["note"]
                sets.append(row)

    return {
        "schema": SCHEMA,
        "schema_version": SCHEMA_VERSION,
        "dimension": "3d",
        "status": "ok" if sets else "empty",
        "title": str(title or ""),
        "units": {"length": "m", "force": "N"},
        "source": _source_meta(
            status=str(surface_vehicle.get("status") or ""),
            dat_path=dat_path, result_fingerprint=result_fingerprint,
            n_targets=len(targets),
            n_results=sum(len(t.get("results") or []) for t in targets)),
        "sets": sets,
        "notes": [
            SCOPE_NOTE,
            "3D 轮载按车行道面网格双线性形函数分配；多目标各自的控制位置"
            "分别成组，不能跨目标相加为同一静力轮位；面外轮载保留在 "
            "outside_load_N。",
        ],
    }


def from_result(result: Any, *, title: str = "") -> dict[str, Any]:
    """按结果对象自动分派 2D/3D，仅接受真实已算出的静力荷载组。"""
    sv = getattr(result, "surface_vehicle", None) or {}
    ml = getattr(result, "moving_load", None) or {}
    has_sv = isinstance(sv, Mapping) and bool(sv.get("targets"))
    has_ml = isinstance(ml, Mapping) and bool(ml.get("cases") or ml.get("groups"))
    if has_sv and has_ml:
        raise ValueError("结果对象同时含 moving_load 与 surface_vehicle，无法判断导出维度")
    try:
        fingerprint = str(getattr(result, "fingerprint", "") or "")
    except Exception:                                # noqa: BLE001
        fingerprint = ""
    dat_path = str(getattr(result, "dat_path", "") or "")
    title = str(title or getattr(result, "title", "") or "")
    if has_sv:
        doc = from_surface_3d(sv, title=title, dat_path=dat_path,
                              result_fingerprint=fingerprint)
    elif has_ml:
        doc = from_moving_2d(ml, title=title, dat_path=dat_path,
                             result_fingerprint=fingerprint)
    else:
        detail = str(ml.get("detail") or sv.get("reason") or "")
        msg = ("当前结果没有已算出的等效静力节点荷载组；需先完成 2D 车辆列阵"
               "或 3D 车行道面单车辆/同步并排扫描。")
        if detail:
            msg += f"原因：{detail}"
        raise ValueError(msg)
    if not doc["sets"]:
        raise ValueError(
            "当前结果没有 status=ok 的等效静力节点荷载组（独立纵向车道组、"
            "未完成或失败项不生成可导出静力工况）。")
    return doc


# ---------------------------------------------------------------- 校验与选择
def _validate_set(load_set: Any, *, dimension: str, model: Any = None,
                  require_summary: bool = True) -> list[str]:
    errs: list[str] = []
    if not isinstance(load_set, Mapping):
        return ["静力荷载组必须是对象"]
    set_dim = str(load_set.get("dimension") or dimension).lower()
    if set_dim != dimension:
        errs.append(f"荷载组 dimension={set_dim!r} 与文档 {dimension!r} 不一致")
    allowed_dofs = _DOF_2D if dimension == "2d" else _DOF_3D
    if not isinstance(load_set.get("id"), str) or not load_set.get("id"):
        errs.append("荷载组缺少非空 id")
    lc = load_set.get("load_case")
    if not isinstance(lc, str) or not _LOAD_CASE_RE.fullmatch(lc):
        errs.append(
            f"荷载组 {load_set.get('id', '?')} 的 load_case={lc!r} 不是 Midas 安全的"
            " ASCII 名称（字母开头，仅字母/数字/下划线）")
    side = load_set.get("control_side")
    if side not in ("max", "min"):
        errs.append(f"荷载组 {load_set.get('id', '?')} 的 control_side 必须是 max/min")
    if "head_s_m" in load_set:
        try:
            _finite(load_set.get("head_s_m"), "head_s_m")
        except ValueError as exc:
            errs.append(str(exc))
    for key in ("head_x_m", "head_y_m", "control_response_N"):
        if key in load_set:
            try:
                _finite(load_set.get(key), key)
            except ValueError as exc:
                errs.append(str(exc))

    dof_val = load_set.get("dof")
    if dof_val is not None:
        try:
            vals = dof_val if isinstance(dof_val, list) else [dof_val]
            if not vals:
                raise ValueError("dof 不能为空")
            for raw_dof in vals:
                d = _integer(raw_dof, "dof")
                if d not in allowed_dofs:
                    raise ValueError(f"DOF {d} 超出 {dimension} 允许范围 {allowed_dofs}")
        except ValueError as exc:
            errs.append(str(exc))

    loads_raw = load_set.get("loads")
    loads: list[dict[str, Any]] = []
    if not isinstance(loads_raw, list):
        errs.append("loads 必须是数组")
    else:
        seen: set[tuple[int, int]] = set()
        for i, row in enumerate(loads_raw):
            if not isinstance(row, Mapping):
                errs.append(f"loads[{i}] 必须是对象")
                continue
            try:
                node = _integer(row.get("node"), f"loads[{i}].node")
                dof = _integer(row.get("dof"), f"loads[{i}].dof")
                value = _finite(row.get("value_N"), f"loads[{i}].value_N")
            except ValueError as exc:
                errs.append(str(exc))
                continue
            if dof not in allowed_dofs:
                errs.append(f"loads[{i}].dof={dof} 超出 {dimension} 允许范围 {allowed_dofs}")
            key = (node, dof)
            if key in seen:
                errs.append(f"loads 中存在重复的 (node,dof)={key}")
            seen.add(key)
            loads.append({"node": node, "dof": dof, "value_N": value})

    if model is not None:
        node_ids = {int(n.id) for n in (getattr(model, "nodes", []) or [])
                    if getattr(n, "id", None) is not None}
        bad_nodes = sorted({x["node"] for x in loads if x["node"] not in node_ids})
        if bad_nodes:
            errs.append(f"节点荷载引用了模型中不存在的节点：{bad_nodes[:5]}")

    if require_summary:
        missing = [k for k in _SUMMARY_KEYS if k not in load_set]
        if missing:
            errs.append(f"缺少汇总字段：{missing}")
        else:
            try:
                assigned = _finite(load_set.get("assigned_load_N"), "assigned_load_N")
                outside = _finite(load_set.get("outside_load_N"), "outside_load_N")
                total = _finite(load_set.get("total_wheel_load_N"),
                                "total_wheel_load_N")
                nodes_loaded = _integer(load_set.get("nodes_loaded"), "nodes_loaded")
            except ValueError as exc:
                errs.append(str(exc))
            else:
                sum_force = sum(x["value_N"] for x in loads)
                scale = max(1.0, abs(assigned), abs(total), sum_force,
                            sum(abs(x["value_N"]) for x in loads))
                tol = 1e-7 * scale
                if abs(sum_force - assigned) > tol:
                    errs.append(
                        f"节点荷载代数和 {sum_force:.10g} N 与 assigned_load_N "
                        f"{assigned:.10g} N 不一致")
                if outside < -tol:
                    errs.append(f"outside_load_N={outside:.10g} 不能为负")
                if abs(total - assigned - outside) > tol:
                    errs.append(
                        f"total_wheel_load_N={total:.10g} 不等于 assigned+outside")
                unique_nodes = len({x["node"] for x in loads})
                if nodes_loaded != unique_nodes:
                    errs.append(
                        f"nodes_loaded={nodes_loaded} 与实际唯一加载节点数 "
                        f"{unique_nodes} 不一致")
    return errs


def validate_document(document: Any, *, model: Any = None,
                      require_nonempty: bool = True) -> list[str]:
    """校验统一 JSON 文档；返回中文错误列表，空列表表示结构自洽。"""
    errs: list[str] = []
    if not isinstance(document, Mapping):
        return ["文档必须是 JSON 对象"]
    if document.get("schema") != SCHEMA:
        errs.append(f"schema 必须为 {SCHEMA!r}，收到 {document.get('schema')!r}")
    if document.get("schema_version") != SCHEMA_VERSION:
        errs.append(f"schema_version 必须为 {SCHEMA_VERSION}，收到 "
                    f"{document.get('schema_version')!r}")
    dim = str(document.get("dimension") or "").lower()
    if dim not in ("2d", "3d"):
        errs.append(f"dimension 必须是 '2d' 或 '3d'，收到 {document.get('dimension')!r}")
    units = document.get("units")
    if not isinstance(units, Mapping) or units.get("force") != "N":
        errs.append("units.force 必须明确为 'N'")
    sets = document.get("sets")
    if not isinstance(sets, list):
        errs.append("sets 必须是数组")
        return errs
    if require_nonempty and not sets:
        errs.append("文档不含任何等效静力节点荷载组")
    seen_ids: set[str] = set()
    seen_cases: set[str] = set()
    for i, load_set in enumerate(sets):
        errs.extend(f"sets[{i}]: {e}" for e in _validate_set(
            load_set, dimension=dim, model=model, require_summary=True))
        if isinstance(load_set, Mapping):
            sid = str(load_set.get("id") or "")
            lc = str(load_set.get("load_case") or "")
            if sid in seen_ids:
                errs.append(f"sets[{i}]: 重复的 id {sid!r}")
            seen_ids.add(sid)
            if lc in seen_cases:
                errs.append(f"sets[{i}]: 重复的 load_case {lc!r}")
            seen_cases.add(lc)
    return errs


def select_set(document: Mapping[str, Any], *, set_id: str | None = None,
               load_case: str | None = None, index: int | None = None) -> dict[str, Any]:
    """从文档中精确选出一组静力荷载；三种选择器只能给一个。"""
    errs = validate_document(document)
    if errs:
        raise ValueError("等效静力节点荷载文档非法：" + "；".join(errs))
    supplied = sum(x is not None for x in (set_id, load_case, index))
    if supplied > 1:
        raise ValueError("set_id / load_case / index 只能指定一个")
    sets = document["sets"]
    if set_id is not None:
        for row in sets:
            if row["id"] == set_id:
                return copy.deepcopy(row)
        raise ValueError(
            f"未找到 id={set_id!r}；可用：{[r['id'] for r in sets]}")
    if load_case is not None:
        for row in sets:
            if row["load_case"] == load_case:
                return copy.deepcopy(row)
        raise ValueError(
            f"未找到 load_case={load_case!r}；可用：{[r['load_case'] for r in sets]}")
    idx = 0 if index is None else _integer(index, "index")
    if not 0 <= idx < len(sets):
        raise ValueError(f"index={idx} 越界（共 {len(sets)} 组）")
    return copy.deepcopy(sets[idx])


def _coerce_load_set(load_set: Mapping[str, Any] | dict[str, Any], *,
                     dimension: str, model: Any = None) -> dict[str, Any]:
    if not isinstance(load_set, Mapping):
        raise ValueError("静力荷载组必须是对象")
    if load_set.get("schema") == SCHEMA:
        if len(load_set.get("sets") or []) != 1:
            raise ValueError("传入的是多组文档，请先用 select_set() 选出单组")
        return select_set(load_set, index=0)
    obj = copy.deepcopy(dict(load_set))
    obj.setdefault("dimension", dimension)
    if not obj.get("id"):
        obj["id"] = f"ESL{dimension.upper()}-SINGLE"
    if not obj.get("load_case"):
        obj["load_case"] = f"ESL{dimension.upper()}_SINGLE"
    if not obj.get("control_side"):
        obj["control_side"] = "max"
    if all(k in obj for k in _SUMMARY_KEYS):
        errs = _validate_set(obj, dimension=dimension, model=model,
                             require_summary=True)
    else:
        errs = _validate_set(obj, dimension=dimension, model=model,
                             require_summary=False)
        for key in ("total_wheel_load_N", "assigned_load_N",
                    "outside_load_N"):
            if key in obj:
                try:
                    _finite(obj[key], key)
                except ValueError as exc:
                    errs.append(str(exc))
        if "nodes_loaded" in obj:
            try:
                _integer(obj["nodes_loaded"], "nodes_loaded")
            except ValueError as exc:
                errs.append(str(exc))
    if errs:
        raise ValueError("等效静力节点荷载组非法：" + "；".join(errs))
    if not obj.get("loads"):
        raise ValueError("该荷载组没有分配到任何节点荷载（全部轮载在车道/路面范围外），"
                         "不能用于静力回代或 Midas 导出")
    return obj


# ---------------------------------------------------------------- JSON 读写
def to_json_text(document: Mapping[str, Any]) -> str:
    """校验后序列化为 UTF-8 可读 JSON 文本（末尾带换行）。"""
    errs = validate_document(document)
    if errs:
        raise ValueError("等效静力节点荷载文档非法：" + "；".join(errs))
    return json.dumps(document, ensure_ascii=False, indent=2) + "\n"


def write_json(document_or_result: Any, path: str | Path, *,
               title: str = "") -> dict[str, Any]:
    """把统一文档（或求解结果自动收集后的文档）写入 JSON。"""
    if isinstance(document_or_result, Mapping) and document_or_result.get("schema") == SCHEMA:
        doc = document_or_result
    else:
        doc = from_result(document_or_result, title=title)
    text = to_json_text(doc)
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(text, encoding="utf-8", newline="\n")
    return {
        "path": str(p),
        "dimension": doc["dimension"],
        "n_sets": len(doc["sets"]),
        "load_cases": [row["load_case"] for row in doc["sets"]],
    }


def read_json(path: str | Path) -> dict[str, Any]:
    """读取并校验统一 JSON；结构非法时抛 ValueError。"""
    p = Path(path)
    try:
        doc = json.loads(p.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"无法读取等效静力节点荷载 JSON：{p}（{exc}）") from exc
    errs = validate_document(doc)
    if errs:
        raise ValueError("等效静力节点荷载 JSON 非法：" + "；".join(errs))
    return doc


# ---------------------------------------------------------------- 静力回代模型
def replay_model_2d(spec: Any, load_set: Mapping[str, Any] | dict[str, Any]) -> Any:
    """生成 2D 纯静力回代模型副本（原模型不变）。

    只保留结构刚度、约束与目标节点力；清空恒载、阶段、车道/影响线、温度、
    预应力及其他永久作用，并强制线性一次成桥分析，以便与已算出的影响线
    扫描极值直接对照。
    """
    obj = _coerce_load_set(load_set, dimension="2d", model=spec)
    if any(getattr(spec, attr, []) for attr in
           ("elastic_links", "rigid_links", "beam_offsets")):
        raise ValueError(
            "模型含 Midas-only 弹性/刚性连接或梁端刚域，FEM 静力回代与 2D "
            "MCT 静载链无法保持其刚度，拒绝静默丢弃。")
    from bridge_spec import NodalLoadDef

    out = spec.model_copy(deep=True)
    label = f"{getattr(spec, 'title', '') or 'model2d'} [静力回代 {obj['load_case']}]"
    out.title = label
    out.nodal_loads = [
        NodalLoadDef(node=x["node"], dof=x["dof"], value=float(x["value_N"]))
        for x in obj["loads"]
    ]
    out.elem_loads = []
    out.self_weights = []
    out.stages = []
    out.gravity = 0.0
    out.lanes = []
    out.influences = []
    out.moving_load_cases = []
    out.moving_load_groups = []
    out.prestresses = []
    out.prestress_losses = {}
    out.uniform_temperature = None
    out.element_temperatures = []
    out.temp_profiles = []
    out.shrinkage_specs = []
    # 收缩/徐变龄期模型属于永久作用或阶段历史；回代只隔离车辆静力荷载。
    # 顶层 *CREEP（creep_specs）是线性刚度折减，保留以匹配原影响线刚度。
    out.creep_model = ""
    out.creep_phi0 = 0.0
    out.creep_beta_h = 0.0
    out.creep_power = 0.0
    out.creep_curve = []
    out.creep_rh = 0.0
    out.creep_h = 0.0
    out.creep_fcm = 0.0
    out.shrinkage_model = ""
    out.shrinkage_ecs_inf = 0.0
    out.shrinkage_alpha_ds = 0.0
    out.shrinkage_power = 0.0
    out.shrinkage_curve = []
    out.shrinkage_ts = 0.0
    out.cambers = []
    out.feedbacks = []
    out.stage_targets = []
    out.stage_controls = []
    out.stage_constraints = []
    out.length_2d = None
    out.opt_2d = None
    out.analysis = "LINEAR"
    # 单元初应变是永久效应；回代只保留车辆静力荷载。
    out.elem_types = [
        et.model_copy(update={"istrn": 0.0})
        if getattr(et, "istrn", None) not in (None, 0, 0.0) else et
        for et in out.elem_types
    ]
    return out


def replay_model_3d(model: Any, load_set: Mapping[str, Any] | dict[str, Any]) -> Any:
    """生成 3D 纯静力回代模型副本（原模型不变）。

    3D 阶段内核只读 ``Stage3D.loads``，因此回代副本写入“全单元激活单阶段”
    目标节点荷载，同时双写顶层 ``loads`` 供 Midas 导出等单工况消费者使用。
    该单阶段无激活历史、无预应力/CE 覆盖/龄期/温度增量，与影响面线弹性
    全构件刚度口径一致。
    """
    obj = _coerce_load_set(load_set, dimension="3d", model=model)
    if getattr(model, "cable_bridge", None) is not None:
        raise ValueError(
            "索承/成桥态模型不适用三维线性影响面静力回代：不能用纯静力副本"
            "替代原非线性体系。")
    from model_spec_3d import NodalLoad3D, Stage3D

    out = model.model_copy(deep=True)
    nloads = [
        NodalLoad3D(node=x["node"], dof=x["dof"], value=float(x["value_N"]))
        for x in obj["loads"]
    ]
    out.title = f"{getattr(model, 'title', '') or 'model3d'} [静力回代 {obj['load_case']}]"
    out.loads = list(nloads)
    out.stages = [Stage3D(
        id=1, activate=sorted(int(e.id) for e in out.elements),
        loads=list(nloads))]
    out.elem_loads = []
    out.self_weights = []
    out.gravity = (0.0, 0.0, 0.0)
    out.uniform_temperature = None
    out.element_temperatures = []
    out.temp_profiles = []
    out.spectrum_cases = []
    out.time_history_cases = []
    out.tendons = []
    out.plate_cases = []
    out.prestress_losses = {}
    out.influences = []
    out.lanes = []
    out.lane_surface = None
    out.surface_vehicle_cases = []
    out.cable_bridge = None
    out.shrinkage_ecs = 0.0
    out.creep_phi0 = 0.0
    out.creep_rh = 0.0
    out.creep_h = 0.0
    out.creep_fcm = 0.0
    out.k0_creep_couple = False
    out.elements = [
        e.model_copy(update={"k0y": 0.0, "k0z": 0.0})
        if (getattr(e, "k0y", 0.0) or getattr(e, "k0z", 0.0)) else e
        for e in out.elements
    ]
    return out


def backcheck_response_2d(spec: Any, load_set: Mapping[str, Any] | dict[str, Any],
                          static_result: Any, *, rel_tol: float = 1e-6,
                          abs_tol: float = 1e-15) -> dict[str, Any]:
    """把 2D 静力回代结果与该荷载组的控制响应/扫描极值对照。"""
    obj = _coerce_load_set(load_set, dimension="2d")
    expected_raw = obj.get("control_response_N")
    label = str(obj.get("label") or "")
    target = None
    for inf in (getattr(spec, "influences", []) or []):
        if str(getattr(inf, "id", "")) == label:
            target = inf
            break
    base: dict[str, Any] = {
        "dimension": "2d", "set_id": obj.get("id"),
        "load_case": obj.get("load_case"), "label": label,
    }
    if target is None:
        return {**base, "status": "unavailable",
                "reason": f"原模型找不到 *INFLUENCE id={label!r} 的目标定义"}
    if expected_raw is None:
        return {**base, "status": "unavailable",
                "reason": "该荷载组未带 control_response_N（旧结果无扫描峰值）"}
    try:
        expected = _finite(expected_raw, "control_response_N")
    except ValueError as exc:
        return {**base, "status": "error", "reason": str(exc)}
    kind = str(getattr(target, "kind", "")).upper()
    actual: float | None = None
    if kind == "DISP":
        key = (int(target.node), int(target.dof))
        if key in (getattr(static_result, "final_disp", {}) or {}):
            actual = float(static_result.final_disp[key])
        desc = f"DISP node={key[0]} dof={key[1]}"
    elif kind == "FORCE":
        end = "i" if int(target.end) == 1 else "j"
        comp = {"N": "N", "M": "My", "V": "Vz"}.get(
            str(getattr(target, "component", "")).upper())
        row = ((getattr(static_result, "final_beam", {}) or {})
               .get((int(target.elem), end)) or {})
        if comp in row:
            actual = float(row[comp])
        desc = f"FORCE elem={target.elem} {getattr(target, 'component', '')} end={end}"
    else:
        return {**base, "status": "unavailable",
                "reason": f"2D 静力回代结果未暴露 {kind} 目标字段"}
    if actual is None:
        return {**base, "status": "unavailable", "target": desc,
                "expected": expected,
                "reason": f"静力结果缺少 {desc} 对应输出"}
    diff = actual - expected
    abs_err = abs(diff)
    rel_err = abs_err / max(abs(expected), abs(actual), 1e-30)
    passed = abs_err <= abs_tol + rel_tol * max(abs(expected), abs(actual))
    return {
        **base, "status": "ok" if passed else "mismatch",
        "passed": bool(passed), "target": desc,
        "expected": expected, "actual": actual,
        "abs_error": abs_err, "rel_error": rel_err,
        "tolerance": {"rel": rel_tol, "abs": abs_tol},
    }


def backcheck_response_3d(load_set: Mapping[str, Any] | dict[str, Any],
                          static_result: Any, *, rel_tol: float = 1e-6,
                          abs_tol: float = 1e-15) -> dict[str, Any]:
    """把 3D 静力回代结果与该荷载组的响应目标控制值对照。"""
    obj = _coerce_load_set(load_set, dimension="3d")
    base: dict[str, Any] = {
        "dimension": "3d", "set_id": obj.get("id"),
        "load_case": obj.get("load_case"),
    }
    target = obj.get("target") or {}
    try:
        node = _integer(target.get("node"), "target.node")
        dof = _integer(target.get("dof"), "target.dof")
    except ValueError as exc:
        return {**base, "status": "unavailable", "reason": str(exc)}
    if obj.get("control_response_N") is None:
        return {**base, "status": "unavailable",
                "reason": "该荷载组未带 control_response_N（旧结果无扫描峰值）"}
    try:
        expected = _finite(obj.get("control_response_N"), "control_response_N")
    except ValueError as exc:
        return {**base, "status": "error", "reason": str(exc)}
    actual: float | None = None
    key = (node, dof)
    final_disp = getattr(static_result, "final_disp", {}) or {}
    disp = getattr(static_result, "disp", {}) or {}
    if key in final_disp:
        actual = float(final_disp[key])
    elif key in disp:
        lo, hi = disp[key]
        if math.isclose(float(lo), float(hi), rel_tol=rel_tol,
                        abs_tol=max(abs_tol, 1e-12 * max(abs(float(hi)), 1.0))):
            actual = float(lo)
        else:
            return {**base, "status": "unavailable", "target": f"node={node} dof={dof}",
                    "expected": expected,
                    "reason": "静力结果给出多个状态且无 final_disp，无法唯一对照"}
    if actual is None:
        return {**base, "status": "unavailable", "target": f"node={node} dof={dof}",
                "expected": expected,
                "reason": f"静力结果缺少节点 {node} DOF {dof} 位移"}
    diff = actual - expected
    abs_err = abs(diff)
    rel_err = abs_err / max(abs(expected), abs(actual), 1e-30)
    passed = abs_err <= abs_tol + rel_tol * max(abs(expected), abs(actual))
    return {
        **base, "status": "ok" if passed else "mismatch",
        "passed": bool(passed), "target": f"node={node} dof={dof}",
        "expected": expected, "actual": actual,
        "abs_error": abs_err, "rel_error": rel_err,
        "tolerance": {"rel": rel_tol, "abs": abs_tol},
    }


# ---------------------------------------------------------------- Midas 静载导出
def _midas_warnings(load_set: Mapping[str, Any]) -> list[str]:
    warns = [
        "本 .mct 是控制位置折算后的等效静力节点荷载单工况，不是 Midas 移动荷载"
        "定义，不含冲击放大、规范组合或承载力/裂缝合格判定。"
    ]
    outside = float(load_set.get("outside_load_N") or 0.0)
    if outside > 1e-9:
        warns.append(
            f"控制位置有 {outside:.6g} N 轮载落在车道/车行道面之外，未分配到节点；"
            "该静力工况不含这部分荷载。")
    if load_set.get("contact_patch"):
        warns.append(
            "接触长度/宽度已按 Gauss-Legendre 积分点折算为等效节点力；"
            "Midas 中施加的是节点力。")
    return warns


def export_midas_2d(spec: Any, load_set: Mapping[str, Any] | dict[str, Any],
                    path: str | Path, *, load_case: str | None = None) -> dict[str, Any]:
    """把一组 2D 等效静力节点荷载导出为单工况 Midas ``.mct``。"""
    obj = _coerce_load_set(load_set, dimension="2d", model=spec)
    lc = str(load_case or obj["load_case"])
    if not _LOAD_CASE_RE.fullmatch(lc):
        raise ValueError(f"Midas 工况名 {lc!r} 非法：需字母开头且仅含字母/数字/下划线")
    replay = replay_model_2d(spec, obj)
    from export_2d_formats import to_plane, write_midas_2d

    plane, warns = to_plane(replay)
    if getattr(spec, "releases", None):
        warns.append(
            f"模型含 {len(spec.releases)} 条梁端释放，2D .mct 静载链未写出；"
            "在 Midas 中需另行定义端部释放。")
    if getattr(spec, "ces", None):
        warns.append(
            f"模型含 {len(spec.ces)} 条约束方程，.mct 未写出；Midas 静载结果"
            "不等同于含约束方程的 FEM 回代。")
    if getattr(spec, "creep_specs", None):
        warns.append("顶层徐变刚度折减未写入 .mct；Midas 静载结果不含该折减。")
    p = Path(path)
    write_midas_2d(
        plane, p, load_case=lc,
        load_case_desc=f"BridgeStudio 等效静力节点荷载 {obj['id']}")
    out_warns = list(warns) + _midas_warnings(obj)
    return {"path": str(p), "dimension": "2d", "set_id": obj["id"],
            "load_case": lc, "n_loads": len(obj["loads"]),
            "warnings": out_warns}


def export_midas_3d(model: Any, load_set: Mapping[str, Any] | dict[str, Any],
                    path: str | Path, *, load_case: str | None = None) -> dict[str, Any]:
    """把一组 3D 等效静力节点荷载导出为单工况 Midas ``.mct``。"""
    obj = _coerce_load_set(load_set, dimension="3d", model=model)
    lc = str(load_case or obj["load_case"])
    if not _LOAD_CASE_RE.fullmatch(lc):
        raise ValueError(f"Midas 工况名 {lc!r} 非法：需字母开头且仅含字母/数字/下划线")
    if getattr(model, "ces", None):
        raise ValueError(
            "模型含约束方程（*CE），当前 3D .mct 导出器不写出该段，拒绝导出一份"
            "刚度不一致的静力工况。")
    replay = replay_model_3d(model, obj)
    # MCT 是单工况静力文件：去掉回代用阶段壳，让 to_canonical 直接读取顶层 loads。
    mct_model = replay.model_copy(deep=True)
    mct_model.stages = []
    import mct_io

    p = Path(path)
    warns = list(mct_io.write_mct(mct_model, p, load_case=lc))
    if getattr(model, "shear3d", False):
        warns.append("模型启用 SHEAR3D，.mct 以 Midas 梁单元刚度导出；剪切口径可能不同。")
    if getattr(model, "creep_phi", 0.0):
        warns.append("模型含顶层徐变刚度折减，.mct 不写出该折减。")
    if any(getattr(e, "k0y", 0.0) or getattr(e, "k0z", 0.0)
           for e in (getattr(model, "elements", []) or [])):
        warns.append("模型含单元初始曲率 k0y/k0z，静力回代已隔离该永久作用，.mct 不含它。")
    warns.extend(_midas_warnings(obj))
    return {"path": str(p), "dimension": "3d", "set_id": obj["id"],
            "load_case": lc, "n_loads": len(obj["loads"]),
            "warnings": warns}


__all__ = [
    "SCHEMA", "SCHEMA_VERSION", "SCOPE_NOTE",
    "from_moving_2d", "from_surface_3d", "from_result",
    "validate_document", "select_set", "to_json_text", "write_json", "read_json",
    "replay_model_2d", "replay_model_3d",
    "backcheck_response_2d", "backcheck_response_3d",
    "export_midas_2d", "export_midas_3d",
]
