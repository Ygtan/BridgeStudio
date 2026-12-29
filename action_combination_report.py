"""2D / 3D 命名作用完整状态组合的同源计算书与四出口。

输入是 ``ActionCombinationResult`` 或其 JSON 字典；本模块只整理已算出的
组合包络，不重新求解、不重算力学。输出统一 ``report_3d.Report``，复用
HTML/DOCX/CSV/PDF 四出口渲染器，保证报告、CSV 与 JSON 中的控制状态 ID 同源。
"""
from __future__ import annotations

import copy
import datetime as _dt
import hashlib
import json
from pathlib import Path
from typing import Any, Mapping

from action_combinations_2d import (
    ACTION_COMBINATION_SCHEMA as ACTION_COMBINATION_SCHEMA_2D)
from action_combinations_3d import (
    ACTION_COMBINATION_SCHEMA as ACTION_COMBINATION_SCHEMA_3D,
    VEHICLE_RESPONSE_COMBINATION_SCHEMA)


class ActionCombinationReportError(ValueError):
    pass


_SCHEMA_INFO: dict[str, dict[str, Any]] = {
    ACTION_COMBINATION_SCHEMA_2D: {
        "title": "2D 命名作用完整状态组合计算书",
        "kind": "2d_action_combination",
        "boundaries": [
            "当前为 2D 线性固定刚度命名作用模型（无阶段或线性施工阶段成桥态）；施工阶段时变、阶段温度梯度、阶段支座增减、阶段卸荷与阶段节点/单元分布荷载由阶段求解器一次算入永久 G，组合侧不重演时变、阶段温度、阶段支座变换或阶段荷载；非线性、含 CABLE/STRUT 活动集不适用。",
            "组合系数与规范依据以规则 basis 为准；规则模板不构成规范合格判定。",
            "本报告不自动判定承载力、裂缝或正常使用限值，也不替代第三方对拍。",
        ],
    },
    ACTION_COMBINATION_SCHEMA_3D: {
        "title": "3D 命名作用完整状态组合计算书",
        "kind": "3d_action_combination",
        "boundaries": [
            "当前为 3D 固定线性 BEAM 命名作用模型（单阶段一次成桥或线性施工阶段成桥态）；施工阶段徐变/收缩/模型龄期曲线/阶段 DPHI、多阶段温度梯度、阶段支座增减、阶段卸荷与阶段节点/单元分布荷载由阶段求解器一次算入永久 G，可变作用在清除阶段温度与时变参数后的成桥弹性结构上增量求解；组合侧不重演阶段卸荷/阶段荷载；索承体系/非线性不适用。",
            "3D 完整状态覆盖 N/Vy/Vz/T/My/Mz 六分量梁端内力；N/My 线性正应力与 Vz 剪应力由同一截面换算，T/Vy/Mz 仅作内力分量，未做弯扭组合应力/翘曲应力或规范验算。",
            "组合系数与规范依据以规则 basis 为准；自动模板不构成规范合格判定。",
            "本报告不自动判定承载力、裂缝或正常使用限值，也不替代第三方对拍。",
        ],
    },
    VEHICLE_RESPONSE_COMBINATION_SCHEMA: {
        "title": "3D 车行道面车辆目标响应完整状态组合计算书",
        "kind": "3d_vehicle_response_combination",
        "boundaries": [
            "只消费 3D 固定横向多目标并发 state_scan；横向扫描、独立纵向车道组、目标不齐或失败项不进入并发状态。",
            "永久/温度/沉降/附加荷载按同一目标节点/DOF 的静力响应差值生成；同一控制状态保存 G 与全部可变作用状态 ID。",
            "预计算车辆状态按已给轴载口径，不自动叠加冲击；规则系数以调用方 basis 为准。",
            "本报告不自动判定承载力、裂缝或正常使用限值，也不替代第三方对拍。",
        ],
    },
}


def _schema_info(data: dict[str, Any]) -> dict[str, Any]:
    info = _SCHEMA_INFO.get(str(data.get("schema", "")))
    if info is None:
        supported = "/".join(sorted(_SCHEMA_INFO))
        raise ActionCombinationReportError(
            f"不是受支持的动作组合结果：{data.get('schema')!r}（支持 {supported}）")
    return info


def _as_data(result: Any) -> dict[str, Any]:
    if hasattr(result, "to_dict"):
        data = result.to_dict()
    elif isinstance(result, Mapping):
        data = copy.deepcopy(dict(result))
    else:
        raise ActionCombinationReportError("输入必须是 ActionCombinationResult 或其 JSON 字典")
    if not isinstance(data, dict):
        raise ActionCombinationReportError("组合结果必须是对象")
    _schema_info(data)
    if not isinstance(data.get("sections"), dict) or not data["sections"]:
        raise ActionCombinationReportError("组合结果 sections 不能为空")
    if not isinstance(data.get("actions"), list) or not data["actions"]:
        raise ActionCombinationReportError("组合结果 actions 不能为空")
    if not isinstance(data.get("rules"), list) or not data["rules"]:
        raise ActionCombinationReportError("组合结果 rules 不能为空")
    return data


def _num(v: Any) -> str:
    try:
        x = float(v)
    except (TypeError, ValueError):
        return str(v)
    return f"{x:.6g}"


def _state_text(ids: Mapping[str, str] | None) -> str:
    if not ids:
        return "—"
    return "；".join(f"{k}={v}" for k, v in sorted(ids.items()))


def _section_sort_key(key: str) -> tuple[int, str]:
    if key.startswith("E") and "_" in key:
        eid, end = key[1:].split("_", 1)
        try:
            return int(eid), end
        except ValueError:
            pass
    return (10**12, key)


def action_combination_tables(
    result: Any, *, max_control_rows: int = 1000,
) -> dict[str, dict[str, Any]]:
    """生成计算书/CSV 用的三张表（作用状态、系数、逐截面控制结果）。"""
    if not isinstance(max_control_rows, int) or max_control_rows < 0:
        raise ActionCombinationReportError("max_control_rows 必须是非负整数")
    data = _as_data(result)
    is_response = data.get("schema") == VEHICLE_RESPONSE_COMBINATION_SCHEMA
    sections = data["sections"]
    rule_keys = [str(x) for x in data["rules"]]
    rule_defs: dict[str, dict[str, Any]] = {}
    for skey in sorted(sections, key=_section_sort_key):
        for rk, env in (sections[skey] or {}).items():
            rule_defs.setdefault(str(rk), dict((env or {}).get("rule") or {}))
    for rk in rule_keys:
        if rk not in rule_defs:
            raise ActionCombinationReportError(f"结果缺少规则 {rk} 的包络定义")

    action_rows: list[list[Any]] = []
    for a in data["actions"]:
        extra_parts: list[str] = []
        if a.get("impact_mode"):
            extra_parts.append(f"冲击口径={a.get('impact_mode')}")
        if a.get("source") in ("precomputed_vehicle_state_scan",
                                "precomputed_surface_vehicle_state_scan"):
            extra_parts.append("来源=已算车辆完整状态扫描（未重算影响线）")
        if a.get("load_layout"):
            extra_parts.append(f"加载方式={a.get('load_layout')}")
        if a.get("joint_lane_ids") is not None:
            ids = a.get("joint_lane_ids")
            if isinstance(ids, (list, tuple)):
                extra_parts.append("联合车道=" + ",".join(str(x) for x in ids))
            else:
                extra_parts.append(f"联合车道={ids}")
        if a.get("load_layout") == "multilane_joint" and a.get("lane_group_factor") is not None:
            extra_parts.append(f"组系数={_num(a.get('lane_group_factor'))}")
        if a.get("description"):
            extra_parts.append(str(a.get("description")))
        extra = "；".join(extra_parts)
        action_rows.append([
            str(a.get("key", "")), str(a.get("kind", "")),
            str(a.get("category", "")), str(a.get("state_count", "")), extra,
        ])
    # 追加永久分量排在可变作用之后，保持无永久分量工程的既有行序不变。
    for p in data.get("permanent_components") or []:
        if not isinstance(p, Mapping):
            raise ActionCombinationReportError("permanent_components 每项必须是对象")
        pkey = str(p.get("key", ""))
        if not pkey or pkey == "G":
            continue
        extra_parts = ["追加永久分量=基准永久作用之外的独立静力差值"]
        if p.get("description"):
            extra_parts.append(str(p.get("description")))
        action_rows.append([
            pkey, "permanent_load_delta", "permanent",
            str(p.get("state_count", 1)), "；".join(extra_parts),
        ])
    action_table = {
        "title": "命名作用与完整状态",
        "headers": ["作用", "类型", "JTG 类别", "状态数", "冲击口径/说明"],
        "rows": action_rows,
        "note": (
            "每个作用的状态均为同一工况下的完整目标响应向量（固定横向车辆状态 "
            "保留同一车头位置 x 的全部目标分量）；组合规则系数由 basis 说明。"
            if is_response else
            ("每个作用的状态均为同一工况下的完整 N/Vy/Vz/T/My/Mz 六分量梁端"
             "内力及由 N/My/Vz 换算的线性应力分量；"
             if data.get("schema") == ACTION_COMBINATION_SCHEMA_3D else
             "每个作用的状态均为同一工况下的完整 N/My/Vz 向量及线性应力分量；")
            +
            "活载 impact_mode=exclude 表示已逐车道去除冲击，供频遇/准永久组合使用；"
            "预计算车辆作用保留已算工况/分组与车头位置状态 ID，不补零未覆盖截面。"),
    }
    if data.get("base_permanent_source") == "staged_final_cumulative":
        action_table["note"] += (
            f" 永久基准 G 取自施工阶段最终阶段累计成桥内力"
            f"（{data.get('base_stages')} 个阶段，阶段 {data.get('stage_ids')}；"
            "未使用施工阶段包络）；可变温度/沉降/附加荷载/活载与追加永久分量在"
            "成桥线性结构上增量求解。")
        life = data.get("stage_prestress_lifecycle") or []
        if life:
            bits = []
            for row in life:
                if not isinstance(row, Mapping):
                    continue
                sid = row.get("stage")
                off = [f"{a}:{b}" for a, b in row.get("release") or []]
                on = [f"{a}:{b}" for a, b in row.get("reactivate") or []]
                detail = []
                if off:
                    detail.append("放张 " + ", ".join(off))
                if on:
                    detail.append("重新激活 " + ", ".join(on))
                if detail:
                    bits.append(f"阶段 {sid} " + " / ".join(detail))
            if bits:
                action_table["note"] += (
                    " 阶段预应力生命周期（最终累计 G 已反映）：" + "；".join(bits) + "。")
        if data.get("stage_prestress_evolve"):
            times = data.get("stage_times") or []
            time_txt = "、".join(f"{float(t):g}" for t in times) if times else "未记录"
            action_table["note"] += (
                f" 阶段基准含 STAGEEVOL=1 龄期演化预张拉（各阶段 TIME={time_txt}）："
                "最终累计 G 已反映末阶段有效力与生命周期，组合侧不重算损失。")
    release = data.get("release_condensation")
    if isinstance(release, Mapping) and release.get("enabled"):
        note = (
            f" 基准与全部作用/增量共用 {int(release.get('release_count', 0) or 0)} 条"
            f"梁端释放（{int(release.get('released_dofs', 0) or 0)} 个释放分量）")
        check = release.get("zero_check")
        if isinstance(check, Mapping):
            checked = int(check.get("checked_dofs", 0) or 0)
            unchecked = check.get("unchecked_dofs") or []
            if check.get("ok"):
                note += (
                    f"；已核查 {checked} 个释放分量在永久/各作用状态与组合包络"
                    f"中保持 0（最大残差/容差={_num(check.get('max_residual_ratio'))}）")
            else:
                note += "；释放端零值审计未通过"
            if unchecked:
                note += f"，另有 {len(unchecked)} 个未纳入本次报告截面"
        else:
            note += "；预计算目标响应仅登记基准释放配置，未做全梁端零值审计"
        if release.get("live_lane_factors"):
            note += ("；内核回显车道冲击因子见 release_condensation."
                     "live_lane_factors")
        action_table["note"] += note + "。"
    time_eff = data.get("base_time_effects")
    if isinstance(time_eff, Mapping) and time_eff.get("enabled"):
        bits: list[str] = []
        if time_eff.get("creep"):
            bits.append("徐变")
        if time_eff.get("shrinkage"):
            bits.append("收缩")
        times = time_eff.get("stage_times") or []
        if times:
            bits.append("阶段龄期 " + "、".join(f"{float(t):g}" for t in times))
        action_table["note"] += (
            " 永久基准 G 取自施工阶段最终累计成桥响应，含" + "、".join(bits)
            + "效应；可变温度/沉降/附加荷载/活载与追加永久分量在清除时变参数后的"
            "成桥弹性结构上瞬时增量求解，组合侧不重演时变。")
    temp_eff = data.get("base_temperature_effects")
    if isinstance(temp_eff, Mapping) and temp_eff.get("enabled"):
        count = int(temp_eff.get("profile_count", 0) or 0)
        ids = [str(x) for x in (temp_eff.get("stage_ids") or [])]
        id_txt = "、".join(ids) if ids else "未记录"
        action_table["note"] += (
            f" 永久基准 G 已含施工阶段温度梯度（{count} 条，阶段 {id_txt}）；"
            "命名温度作用在清除阶段温度后的成桥弹性结构上独立增量求解，"
            "组合侧不重算阶段温度。")
    boundary_eff = data.get("base_stage_boundary_changes")
    if isinstance(boundary_eff, Mapping) and boundary_eff.get("enabled"):
        bits: list[str] = []
        for row in boundary_eff.get("changes") or []:
            if not isinstance(row, Mapping):
                continue
            parts: list[str] = []
            removed = row.get("removed") or []
            if removed:
                rem_txt = []
                for pair in removed:
                    if isinstance(pair, (list, tuple)) and len(pair) == 2:
                        rem_txt.append(f"N{pair[0]}/DOF{pair[1]}")
                if rem_txt:
                    parts.append("解除 " + "、".join(rem_txt))
            added = row.get("added") or []
            if added:
                add_txt = []
                for item in added:
                    if isinstance(item, Mapping):
                        add_txt.append(f"N{item.get('node')}/DOF{item.get('dof')}")
                if add_txt:
                    parts.append("新增 " + "、".join(add_txt))
            if parts:
                bits.append(f"阶段 {row.get('stage')} " + " / ".join(parts))
        if bits:
            final_n = int(boundary_eff.get("final_boundary_dof_count", 0) or 0)
            action_table["note"] += (
                " 阶段支座增减（最终累计 G 已反映）：" + "；".join(bits)
                + f"。成桥增量沿用最终阶段约束（约束值归零，共 {final_n} 个约束自由度），"
                "组合侧不重演阶段支座变换。")
    unload_eff = data.get("base_stage_unloads")
    if isinstance(unload_eff, Mapping) and unload_eff.get("enabled"):
        bits = []
        for row in unload_eff.get("changes") or []:
            if not isinstance(row, Mapping):
                continue
            ulist = []
            for item in row.get("unloads") or []:
                if isinstance(item, Mapping):
                    if "elems" in item:
                        vals = [str(x) for x in (item.get("elems") or [])]
                        if vals:
                            ulist.append("单元 " + ",".join(vals))
                    else:
                        ulist.append(f"N{item.get('node')}/DOF{item.get('dof')}")
            if ulist:
                bits.append(f"阶段 {row.get('stage')} 卸除 " + "、".join(ulist))
        if bits:
            action_table["note"] += (
                " 施工阶段卸荷（最终累计 G 已反映）：" + "；".join(bits)
                + "。被卸除的累计阶段节点/单元荷载从后续阶段消除，组合侧不重演阶段卸荷。")
    elem_eff = data.get("base_stage_elem_loads")
    if isinstance(elem_eff, Mapping) and elem_eff.get("enabled"):
        bits = []
        for row in elem_eff.get("changes") or []:
            if not isinstance(row, Mapping):
                continue
            llist = []
            for item in row.get("loads") or []:
                if not isinstance(item, Mapping):
                    continue
                elems = [str(x) for x in (item.get("elems") or [])]
                if elems:
                    llist.append(
                        f"单元 {','.join(elems)} "
                        f"({item.get('dir')} {_num(item.get('q1'))}/{_num(item.get('q2'))})")
            if llist:
                bits.append(f"阶段 {row.get('stage')} 施加 " + "、".join(llist))
        if bits:
            action_table["note"] += (
                " 施工阶段单元分布荷载（最终累计 G 已反映）：" + "；".join(bits)
                + "。组合侧不重演阶段荷载。")
    load_eff = data.get("base_stage_loads")
    if isinstance(load_eff, Mapping) and load_eff.get("enabled"):
        bits = []
        for row in load_eff.get("changes") or []:
            if not isinstance(row, Mapping):
                continue
            llist = []
            for item in row.get("loads") or []:
                if isinstance(item, Mapping):
                    llist.append(
                        f"N{item.get('node')}/DOF{item.get('dof')}="
                        f"{_num(item.get('value'))}")
            if llist:
                bits.append(f"阶段 {row.get('stage')} 施加 " + "、".join(llist))
        if bits:
            action_table["note"] += (
                " 施工阶段节点荷载（最终累计 G 已反映）：" + "；".join(bits)
                + "。组合侧不重演阶段荷载。")
    gravity_eff = data.get("base_stage_gravity")
    if isinstance(gravity_eff, Mapping) and gravity_eff.get("enabled"):
        gbits = []
        for row in gravity_eff.get("changes") or []:
            if not isinstance(row, Mapping):
                continue
            vec = row.get("gravity") or []
            if isinstance(vec, (list, tuple)) and len(vec) == 3:
                gtxt = ",".join(_num(v) for v in vec)
                gbits.append(f"阶段 {row.get('stage')} G=({gtxt})")
        if gbits:
            auto_n = int(gravity_eff.get("auto_weight_element_count", 0) or 0)
            action_table["note"] += (
                " 施工阶段重力/自重（最终累计 G 已反映）："
                + "；".join(gbits)
                + f"（自动计重单元 {auto_n} 个）；自动密度自重在单元首次处于"
                "有重力阶段时只计一次；组合侧不重演阶段重力/自重。")
    sw_eff = data.get("base_stage_self_weights")
    if isinstance(sw_eff, Mapping) and sw_eff.get("enabled"):
        sbits = []
        for row in sw_eff.get("changes") or []:
            if not isinstance(row, Mapping):
                continue
            wlist = []
            for item in row.get("weights") or []:
                if not isinstance(item, Mapping):
                    continue
                elems = item.get("elems")
                etxt = ("ALL" if elems is None
                        else ",".join(str(x) for x in elems))
                wlist.append(
                    f"单元 {etxt} {item.get('rule')} {_num(item.get('value'))}")
            if wlist:
                sbits.append(f"阶段 {row.get('stage')} 叠加 " + "、".join(wlist))
        if sbits:
            action_table["note"] += (
                " 施工阶段显式自重（最终累计 G 已反映）：" + "；".join(sbits)
                + "。显式自重按阶段增量叠加，组合侧不重演阶段重力/自重。")
    st_temp_eff = data.get("base_stage_temperatures")
    if isinstance(st_temp_eff, Mapping) and st_temp_eff.get("enabled"):
        tbits: list[str] = []
        for row in st_temp_eff.get("uniform_changes") or []:
            if isinstance(row, Mapping):
                tbits.append(
                    f"阶段 {row.get('stage')} 均匀 DT={_num(row.get('dt'))}")
        for row in st_temp_eff.get("element_changes") or []:
            if not isinstance(row, Mapping):
                continue
            load_txt = []
            for item in row.get("loads") or []:
                if not isinstance(item, Mapping):
                    continue
                elems = [str(x) for x in (item.get("elems") or [])]
                if elems:
                    load_txt.append(
                        f"单元 {','.join(elems)} {item.get('kind')} "
                        f"DT={_num(item.get('dt'))}")
            if load_txt:
                tbits.append(
                    f"阶段 {row.get('stage')} " + "、".join(load_txt))
        if tbits:
            action_table["note"] += (
                " 施工阶段均匀/线性温度（最终累计 G 已反映）：" + "；".join(tbits)
                + "。阶段温度按阶段增量施加，组合侧不重演阶段温度。")

    factor_rows: list[list[Any]] = []
    basis_rows: list[list[Any]] = []
    for rk in rule_keys:
        rd = rule_defs[rk]
        vc = rd.get("variable_coefficients") or {}
        coef_text = "；".join(f"{k}={_num(v)}" for k, v in sorted(vc.items()))
        perm_c = rd.get("permanent_coefficients") or {}
        if isinstance(perm_c, Mapping) and perm_c and all(
                isinstance(v, Mapping) for v in perm_c.values()):
            p_unfav_text = "；".join(
                f"{k}={_num((v or {}).get('unfavorable', 0))}"
                for k, v in sorted(perm_c.items()))
            p_fav_text = "；".join(
                f"{k}={_num((v or {}).get('favorable', 0))}"
                for k, v in sorted(perm_c.items()))
        else:
            p_unfav_text = _num(rd.get("permanent_unfavorable", 0))
            p_fav_text = _num(rd.get("permanent_favorable", 0))
        factor_rows.append([
            rk, str(rd.get("name", "")), p_unfav_text,
            p_fav_text, coef_text,
        ])
        basis_rows.append([rk, str(rd.get("basis", "")), str(rd.get("use", ""))])
    factor_table = {
        "title": "组合规则与最终系数",
        "headers": ["规则", "规则名称", "永久不利系数", "永久有利系数", "可变作用系数"],
        "rows": factor_rows,
        "note": ("可变作用系数已包含调用方给出的分项/组合/冲击/覆盖值；"
                 "永久作用按分量列出各自最终系数（未单列时套用标量默认），"
                 "每个控制分量的实际应用系数另记于包络 JSON 的 "
                 "permanent_action_factors_min/max。"),
    }
    basis_table = {
        "title": "规则依据与用途",
        "headers": ["规则", "规范/系数依据", "用途"],
        "rows": basis_rows,
        "note": ("basis 由规则生成器/工程师显式给出；自动模板的覆盖值也写入其中。"
                 "本计算书不把 basis 当作规范合格判定。"),
    }

    control_rows: list[list[Any]] = []
    truncated = False
    component_map = dict(data.get("component_map") or {}) if is_response else {}
    for skey in sorted(sections, key=_section_sort_key):
        for rk in rule_keys:
            env = (sections[skey] or {}).get(rk)
            if not env:
                continue
            comps = env.get("components") or []
            mins = env.get("min_values") or {}
            maxs = env.get("max_values") or {}
            min_ids = env.get("min_states") or {}
            max_ids = env.get("max_states") or {}
            for comp in comps:
                if max_control_rows and len(control_rows) >= max_control_rows:
                    truncated = True
                    break
                target_label = (str((component_map.get(str(comp)) or {}).get("label")
                                    or comp) if is_response else skey)
                control_rows.append([
                    target_label, rk, str(comp), _num(mins.get(comp)), _num(maxs.get(comp)),
                    _state_text(min_ids.get(comp)), _state_text(max_ids.get(comp)),
                ])
            if truncated:
                break
        if truncated:
            break
    force_label = ("N/Vy/Vz/T/My/Mz"
                   if data.get("schema") == ACTION_COMBINATION_SCHEMA_3D
                   else "N/My/Vz")
    note = ("每个最小值/最大值均来自同一完整状态；状态 ID 记录该控制状态下实际参与的"
            f"永久作用与各可变作用，禁止把不同状态的 {force_label} 边际极值拼成伪并发角点。"
            "永久作用有利/不利系数在各控制状态下独立选择。")
    if any("E_SRSS:" in str(cell)
           for row in control_rows for cell in row[5:7]):
        note += (
            " 地震三向 SRSS 结果中的 E=E_SRSS:<控制方向>:<minus|plus> 为合成追溯标签，"
            "不对应 actions 中单个地震状态 ID；真实逐方向状态见结果 cases 与 "
            "directional_audit，禁止将该标签直接送入通用状态响应重算。")
    if truncated:
        note += f" 表格仅显示前 {max_control_rows} 行，完整结果见 JSON。"
    control_table = {
        "title": ("逐响应目标完整状态组合控制结果" if is_response
                  else "逐截面完整状态组合控制结果"),
        "headers": [("响应目标" if is_response else "截面"), "规则", "分量",
                    "最小值", "最大值",
                    "最小控制状态", "最大控制状态"],
        "rows": control_rows,
        "note": note,
    }
    return {"action_states_table": action_table,
            "combination_factors_table": factor_table,
            "combination_basis_table": basis_table,
            "combination_control_table": control_table}


def build_action_combination_document(
    result: Any, *, title: str | None = None,
    subtitle: str = "BridgeStudio · FEM-Eigen",
    max_control_rows: int = 1000,
) -> Any:
    """构造 ``report_3d.Report``（不写文件、不调内核、不重算结果）。"""
    from report_3d import Report
    data = _as_data(result)
    info = _schema_info(data)
    is_response = data.get("schema") == VEHICLE_RESPONSE_COMBINATION_SCHEMA
    title = title or info["title"]
    boundaries = list(data.get("boundaries") or info["boundaries"])
    release = data.get("release_condensation")
    if (isinstance(release, Mapping) and release.get("enabled")
            and isinstance(release.get("zero_check"), Mapping)
            and not any("release_condensation" in str(b) for b in boundaries)):
        boundaries.append(
            "梁端释放模型在永久基准与各作用/增量中沿用同一 *RELEASE 静力凝聚；"
            "释放端对应内力保持 0，归零审计与车道冲击因子见结果 "
            "release_condensation。")
    time_eff = data.get("base_time_effects")
    if (isinstance(time_eff, Mapping) and time_eff.get("enabled")
            and not any("组合侧不重演时变" in str(b) for b in boundaries)):
        boundaries.append(
            "永久基准 G 为施工阶段最终累计成桥响应，已含徐变/收缩/阶段龄期效应；"
            "可变作用与追加永久分量在清除时变参数后的成桥弹性结构上增量求解，"
            "组合侧不重演时变。")
    temp_eff = data.get("base_temperature_effects")
    if (isinstance(temp_eff, Mapping) and temp_eff.get("enabled")
            and not any("阶段温度梯度" in str(b) for b in boundaries)):
        boundaries.append(
            "永久基准 G 已含施工阶段温度梯度；命名温度作用仍在清除阶段温度后的"
            "成桥弹性结构上独立增量求解，组合侧不重算阶段温度。")
    boundary_eff = data.get("base_stage_boundary_changes")
    if (isinstance(boundary_eff, Mapping) and boundary_eff.get("enabled")
            and not any("阶段支座变换" in str(b) for b in boundaries)):
        boundaries.append(
            "永久基准 G 已含施工阶段支座增减/体系转换；可变作用与追加永久分量在"
            "最终阶段约束（约束值归零）的成桥弹性结构上增量求解，"
            "组合侧不重演阶段支座变换。")
    unload_eff = data.get("base_stage_unloads")
    if (isinstance(unload_eff, Mapping) and unload_eff.get("enabled")
            and not any("阶段卸荷" in str(b) for b in boundaries)):
        boundaries.append(
            "永久基准 G 已含施工阶段卸荷（被卸除的累计阶段节点荷载在后续阶段消除）；"
            "可变作用与追加永久分量在成桥弹性结构上增量求解，组合侧不重演阶段卸荷。")
    elem_eff = data.get("base_stage_elem_loads")
    if (isinstance(elem_eff, Mapping) and elem_eff.get("enabled")
            and not any("阶段单元分布荷载" in str(b) for b in boundaries)):
        boundaries.append(
            "永久基准 G 已含施工阶段单元分布荷载；可变作用与追加永久分量在成桥弹性结构上"
            "增量求解，组合侧不重演阶段荷载。")
    load_eff = data.get("base_stage_loads")
    if (isinstance(load_eff, Mapping) and load_eff.get("enabled")
            and not any("阶段节点荷载" in str(b) for b in boundaries)):
        boundaries.append(
            "永久基准 G 已含施工阶段节点荷载；可变作用与追加永久分量在成桥弹性结构上"
            "增量求解，组合侧不重演阶段荷载。")
    gravity_eff = data.get("base_stage_gravity")
    if (isinstance(gravity_eff, Mapping) and gravity_eff.get("enabled")
            and not any("阶段重力/自重" in str(b) for b in boundaries)):
        boundaries.append(
            "永久基准 G 已含施工阶段重力/自重（*STAGE_GRAVITY / *STAGE_SELF_WEIGHT；"
            "自动密度自重按单元首次计重一次，显式自重按阶段增量叠加）；"
            "可变作用与追加永久分量在成桥弹性结构上增量求解，组合侧不重演阶段重力/自重。")
    st_temp_eff = data.get("base_stage_temperatures")
    if (isinstance(st_temp_eff, Mapping) and st_temp_eff.get("enabled")
            and not any("阶段均匀/线性温度" in str(b) for b in boundaries)):
        boundaries.append(
            "永久基准 G 已含施工阶段均匀/线性温度荷载（*STAGE_TEMPERATURE / "
            "*STAGE_ELEMENT_TEMPERATURE，按阶段增量施加）；命名温度作用在清除阶段温度后的"
            "成桥弹性结构上独立增量求解，组合侧不重算阶段均匀/线性温度。")
    tables = action_combination_tables(result, max_control_rows=max_control_rows)
    canonical = json.dumps(data, ensure_ascii=False, sort_keys=True,
                           separators=(",", ":"), allow_nan=False)
    fp = hashlib.sha1(canonical.encode("utf-8")).hexdigest()[:12]
    n_sections = len(data["sections"])
    n_targets = len(data.get("components") or []) if is_response else n_sections
    n_rules = len(data["rules"])
    scope_label = "目标" if is_response else "梁端截面"
    scope_meta = "作用数 / 目标数 / 规则数" if is_response else "作用数 / 截面数 / 规则数"
    meta = [
        ("结果模式", f"{data.get('schema')} v{data.get('schema_version')}"),
        ("计算口径", str(data.get("basis", ""))),
        (scope_meta, f"{len(data['actions'])} / {n_targets} / {n_rules}"),
        ("并发状态", "是（marginal_component_corners=false）"
         if data.get("concurrent_states") else "否"),
        ("结果指纹", fp),
    ]
    if data.get("base_permanent_source") == "staged_final_cumulative":
        meta.insert(2, (
            "永久基准",
            f"施工阶段最终累计（{data.get('base_stages')} 阶段，未用阶段包络）"))
    blocks: list[dict[str, Any]] = [
        {"type": "h1", "text": "计算概要"},
        {"type": "p", "text": (
            f"本报告整理 {len(data['actions'])} 个命名作用、{n_targets} 个{scope_label}、"
            f"{n_rules} 条组合规则的完整状态组合结果。组合在笛卡尔积完整状态上计算并"
            "记录每个控制分量的真实参与状态，不把不同作用/加载位置的边际极值拼成"
            "伪并发工况。全部数值来自已完成的求解与组合结果，本报告不重新求解。")},
        {"type": "bullets", "items": [
            str(x) for x in boundaries
        ]},
        {"type": "h1", "text": "作用与完整状态"},
        {"type": "table", "key": "action_states_table"},
        {"type": "h1", "text": "组合规则与系数依据"},
        {"type": "table", "key": "combination_factors_table"},
        {"type": "table", "key": "combination_basis_table"},
        {"type": "h1", "text": "逐截面控制结果"},
        {"type": "table", "key": "combination_control_table"},
        {"type": "note", "text": (
            "状态 ID 是审计入口：例如 G:base 表示永久基准状态，T_pos/T_neg 表示正/反"
            "温差状态，Q 状态保留车道与位置来源（3D 联合活载可见 ML[...]）。"
            "本报告不自动判定承载力、裂缝或正常使用限值；"
            "未验项和适用范围应由工程师按项目规范另行复核。")},
    ]
    return Report(
        title=title, subtitle=subtitle, kind=info["kind"], meta=meta,
        blocks=blocks, figures={}, tables=tables,
        diagnostics=boundaries,
        fingerprint=fp,
        generated_at=_dt.datetime.now().strftime("%Y-%m-%d %H:%M"),
    )


def write_action_combination_report(
    result: Any, out_dir: str | Path, stem: str = "action_combination", *,
    pdf: bool = True, max_control_rows: int = 1000,
    title: str | None = None,
) -> dict[str, Path]:
    """写 HTML/DOCX/CSV ZIP（以及可选 PDF）；复用四出口渲染器。"""
    from report_3d import write_all
    rep = build_action_combination_document(
        result, title=title, max_control_rows=max_control_rows)
    return write_all(rep, out_dir, stem=stem, pdf=pdf)
