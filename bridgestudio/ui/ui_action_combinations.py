"""2D/3D 命名作用完整状态组合的 Streamlit 主界面入口（opt-in）。

界面只负责收集“命名作用 + 规则/规则模板”JSON，并把当前 ModelDoc 的模型
自动注入为 `permanent_spec`；实际求解、完整状态组合、审计 JSON 与四出口
计算书全部复用 `action_combinations_2d/3d.py` 和 `action_combination_report.py`。
本模块不另写力学、不重算组合结果。
"""

from __future__ import annotations

import copy
import json
import tempfile
from pathlib import Path
from typing import Any, Mapping

from action_combination_report import (
    action_combination_tables,
    write_action_combination_report,
)


class ActionCombinationUIError(ValueError):
    """界面输入不满足命名作用工程契约。"""


def default_payload(model: Any, dimension: str) -> dict[str, Any]:
    """当前模型可用的最小作用/规则模板；有车道时默认一个含冲击活载。"""
    dim = str(dimension).lower()
    if dim not in ("2d", "3d"):
        raise ActionCombinationUIError("dimension 只能是 2d 或 3d")
    template: dict[str, Any] = {
        "standard": "JTG D60-2015",
        "limit_state": "basic",
        "safety_class": "II",
    }
    lanes = list(getattr(model, "lanes", []) or [])
    actions: list[dict[str, Any]] = []
    if lanes:
        actions.append({
            "kind": "live", "key": "Q", "category": "vehicle",
            "impact_mode": "include",
        })
    return {"actions": actions, "rule_template": template}


def default_payload_text(model: Any, dimension: str) -> str:
    return json.dumps(default_payload(model, dimension), ensure_ascii=False, indent=2)


def build_project_payload(
    model: Any, payload: str | Mapping[str, Any], dimension: str,
) -> dict[str, Any]:
    """把界面输入与当前模型拼成 action_cases_2d/3d v1 工程对象。"""
    dim = str(dimension).lower()
    if dim not in ("2d", "3d"):
        raise ActionCombinationUIError("dimension 只能是 2d 或 3d")
    if isinstance(payload, str):
        try:
            obj = json.loads(payload)
        except json.JSONDecodeError as exc:
            raise ActionCombinationUIError(
                f"命名作用 JSON 解析失败：{exc}") from exc
    elif isinstance(payload, Mapping):
        obj = copy.deepcopy(dict(payload))
    else:
        raise ActionCombinationUIError("命名作用输入必须是 JSON 对象或其文本")
    if not isinstance(obj, dict):
        raise ActionCombinationUIError("命名作用 JSON 必须是一个对象")
    allowed = {"actions", "rules", "rule_template", "vehicle_action_states",
               "permanent_components"}
    unknown = sorted(set(obj) - allowed)
    if unknown:
        raise ActionCombinationUIError(
            "界面只需填写 actions 以及 rules 或 rule_template；"
            f"不要填写 {('、'.join(unknown))}（永久基准模型自动取当前模型）")
    if "vehicle_action_states" in obj and dim != "2d":
        raise ActionCombinationUIError(
            "vehicle_action_states 目前只支持 2D 预计算车辆完整状态组合")
    if "permanent_components" in obj and not isinstance(
            obj["permanent_components"], list):
        raise ActionCombinationUIError("permanent_components 必须是数组")
    if "actions" not in obj or not isinstance(obj["actions"], list):
        raise ActionCombinationUIError("命名作用 JSON 必须包含 actions 数组")
    has_rules, has_template = "rules" in obj, "rule_template" in obj
    if has_rules == has_template:
        raise ActionCombinationUIError("必须且只能给 rules 或 rule_template 之一")
    if not hasattr(model, "model_dump"):
        raise ActionCombinationUIError("当前界面模型不能序列化为作用组合永久基准")
    permanent = model.model_dump(mode="json")
    if not isinstance(permanent, dict) or not permanent:
        raise ActionCombinationUIError("当前模型为空，无法作为作用组合永久基准")
    is_vehicle_response = (dim == "3d" and any(
        isinstance(a, Mapping)
        and str(a.get("kind", "")).strip().lower() == "vehicle_scan"
        for a in obj["actions"]))
    if dim == "2d":
        from action_combinations_2d import (
            ACTION_PROJECT_SCHEMA, ACTION_PROJECT_VERSION)
    elif is_vehicle_response:
        from action_combinations_3d import (
            VEHICLE_RESPONSE_PROJECT_SCHEMA as ACTION_PROJECT_SCHEMA,
            VEHICLE_RESPONSE_PROJECT_VERSION as ACTION_PROJECT_VERSION)
    else:
        from action_combinations_3d import (
            ACTION_PROJECT_SCHEMA, ACTION_PROJECT_VERSION)
    out: dict[str, Any] = {
        "schema": ACTION_PROJECT_SCHEMA,
        "schema_version": ACTION_PROJECT_VERSION,
        "permanent_spec": permanent,
        "actions": copy.deepcopy(obj["actions"]),
    }
    key = "rules" if has_rules else "rule_template"
    out[key] = copy.deepcopy(obj[key])
    if "vehicle_action_states" in obj:
        out["vehicle_action_states"] = copy.deepcopy(obj["vehicle_action_states"])
    if "permanent_components" in obj:
        out["permanent_components"] = copy.deepcopy(obj["permanent_components"])
    return out


def run_from_ui(
    model: Any,
    payload: str | Mapping[str, Any],
    dimension: str,
    out_dir: str | Path,
    *,
    timeout: float = 120.0,
    max_states: int = 200_000,
) -> Any:
    """按当前模型构造工程并调用既有 2D/3D 组合引擎。"""
    project = build_project_payload(model, payload, dimension)
    from action_combinations_3d import VEHICLE_RESPONSE_PROJECT_SCHEMA
    if project.get("schema") == VEHICLE_RESPONSE_PROJECT_SCHEMA:
        from action_combinations_3d import run_vehicle_response_project_3d

        return run_vehicle_response_project_3d(
            project, out_dir, timeout=timeout, max_states=max_states)
    if str(dimension).lower() == "2d":
        from action_combinations_2d import run_action_project_2d

        return run_action_project_2d(
            project, out_dir, timeout=timeout, max_states=max_states)
    from action_combinations_3d import run_action_project_3d

    return run_action_project_3d(
        project, out_dir, timeout=timeout, max_states=max_states)


def result_tables(
    result: Any, *, max_control_rows: int = 1000,
) -> dict[str, dict[str, Any]]:
    return action_combination_tables(result, max_control_rows=max_control_rows)


def result_json_text(result: Any) -> str:
    data = result.to_dict() if hasattr(result, "to_dict") else dict(result)
    return json.dumps(data, ensure_ascii=False, indent=2, sort_keys=True)


def _markdown_table(tb: Mapping[str, Any]) -> str:
    headers = [str(h) for h in tb.get("headers") or []]
    rows = list(tb.get("rows") or [])
    lines = ["| " + " | ".join(headers) + " |",
             "|" + "---|" * len(headers)]
    for row in rows:
        cells = [str(v).replace("|", "\\|").replace("\n", " ") for v in row]
        lines.append("| " + " | ".join(cells) + " |")
    return "\n".join(lines)


def render_panel(doc: Any, dimension: str, *, state_prefix: str) -> None:
    """在 2D/3D 求解结果页渲染命名作用完整状态组合面板。"""
    import streamlit as st

    dim = str(dimension).lower()
    k_payload = f"{state_prefix}_payload"
    k_run = f"{state_prefix}_result"
    k_report = f"{state_prefix}_report"
    k_pdf = f"{state_prefix}_pdf"
    with st.expander("命名作用完整状态组合（opt-in）", expanded=False):
        st.caption(
            "以当前模型为永久作用基准，按 actions 分别求解温度/沉降/附加荷载/"
            "活载完整状态，再按 rules 或 JTG D60-2015 rule_template 组合。"
            "界面只填 actions 与 rules/rule_template；永久模型自动取当前模型。"
            "可选 permanent_components 在基准永久作用上追加独立分量（2D 节点/"
            "单元荷载，3D 节点荷载），规则用 permanent_coefficients 或模板 "
            "permanent_categories 给逐分量系数。"
            "2D 可选填 vehicle_action_states（由 serialize_vehicle_action_states_2d "
            "生成的已算车辆完整状态）以直接组合车辆状态，不重算活载影响线。"
            "3D 可把已算固定横向多目标 state_scan 作为 kind='vehicle_scan' 作用并"
            "提供显式 rules 或 JTG D60-2015 rule_template，进入目标节点/DOF "
            "响应组合（不含冲击推断，impact_mode=exclude 时用 "
            "vehicle_impact_factor 显式给 1+μ）。"
            "支持一次成桥固定线性 BEAM，也支持施工阶段序列的成桥态（最终阶段"
            "全单元激活；阶段累计成桥内力作为 G，含固定有效系数阶段束的放张/"
            "重新激活、STAGEEVOL 龄期演化、2D 阶段徐变/收缩或模型龄期曲线，"
            "以及 3D creep_phi/creep_chi/shrinkage_ecs、模型龄期曲线（creep_phi0 "
            "或 JTG RH/FCM + 理论厚度，全阶段 TIME>0）与阶段 creep_dphi；"
            "2D 阶段模型与 3D 多阶段的阶段温度梯度、3D 多阶段的阶段均匀/线性温度（*STAGE_TEMPERATURE/*STAGE_ELEMENT_TEMPERATURE）、2D/3D 多阶段阶段支座增减、2D/3D 多阶段阶段卸荷、2D/3D 多阶段阶段节点荷载、2D/3D 多阶段阶段单元分布荷载与 3D 多阶段阶段重力/自重也计入 G；"
            "可变温度作用与其余"
            "可变作用在清除阶段温度与时变参数后的成桥弹性结构上增量求解，"
            "组合侧不重演时变、阶段温度、阶段卸荷、阶段荷载或阶段重力/自重，2D/3D 阶段支座变换后的成桥增量沿用最终"
            "约束且约束值归零）；"
            "2D 单阶段阶段卸荷、3D 单阶段阶段温度（含均匀/线性温度）/阶段支座增减/卸荷/阶段单元分布荷载/阶段重力自重、索张拉、CE 覆盖、K0 等不满足时中文拒绝，"
            "不静默改用恒载组合。")
        if k_payload not in st.session_state:
            st.session_state[k_payload] = default_payload_text(doc.model, dim)
        payload_text = st.text_area(
            "命名作用 JSON（actions + rules/rule_template）",
            key=k_payload,
            height=220,
            help=("例：{\"actions\":[{\"kind\":\"live\",\"key\":\"Q\","
                  "\"category\":\"vehicle\",\"impact_mode\":\"include\"}],"
                  "\"rule_template\":{\"standard\":\"JTG D60-2015\","
                  "\"limit_state\":\"basic\",\"safety_class\":\"II\"}}。"
                  "频遇/准永久组合需要活载 impact_mode='exclude' 并满足模板对"
                  "冲击系数的要求。"))
        c1, c2 = st.columns([3, 1])
        if k_pdf not in st.session_state:
            st.session_state[k_pdf] = False
        pdf_on = c1.checkbox(
            "生成计算书时同时导出 PDF（需本机浏览器）",
            key=k_pdf,
        )
        run_clicked = c2.button(
            "运行命名作用组合", type="primary",
            key=f"{state_prefix}_run")
        if run_clicked:
            try:
                out_dir = Path(tempfile.mkdtemp(prefix=f"{state_prefix}_"))
                result = run_from_ui(doc.model, payload_text, dim, out_dir)
                st.session_state[k_run] = {
                    "sha": str(getattr(doc, "content_sha256", "")),
                    "result": result,
                }
                st.session_state.pop(k_report, None)
            except Exception as exc:               # noqa: BLE001
                st.session_state.pop(k_run, None)
                st.session_state.pop(k_report, None)
                st.error(f"命名作用完整状态组合失败：{exc}")
        cached = st.session_state.get(k_run)
        if cached is not None:
            if cached.get("sha") != str(getattr(doc, "content_sha256", "")):
                st.warning("模型参数已修改，旧命名作用组合结果已隐藏，请重新运行。")
                cached = None
        if cached is None:
            st.caption("填写 JSON 后点「运行命名作用组合」；未运行时不展示旧结果。")
            return
        result = cached["result"]
        try:
            tabs = result_tables(result)
            json_txt = result_json_text(result)
        except Exception as exc:                   # noqa: BLE001
            st.error(f"命名作用组合结果无法整理为同源表：{exc}")
            return
        st.caption(
            f"作用 {len(tabs['action_states_table']['rows'])} 个、"
            f"规则 {len(tabs['combination_factors_table']['rows'])} 条；"
            "四张表与审计 JSON/计算书同源，不重新求解。")
        for key in ("action_states_table", "combination_factors_table",
                    "combination_basis_table", "combination_control_table"):
            tb = tabs[key]
            st.markdown(f"**{tb['title']}**")
            st.markdown(_markdown_table(tb))
            st.caption(str(tb.get("note", "")))
        st.download_button(
            "下载组合审计 JSON",
            data=json_txt.encode("utf-8"),
            file_name=f"{state_prefix}_action_combinations.json",
            mime="application/json",
            key=f"{state_prefix}_json_download",
        )
        if st.button("生成四出口计算书（HTML / DOCX / CSV）",
                     key=f"{state_prefix}_report_build"):
            try:
                rep_dir = Path(tempfile.mkdtemp(prefix=f"{state_prefix}_report_"))
                paths = write_action_combination_report(
                    result, rep_dir, stem=f"{state_prefix}_action_combination",
                    pdf=bool(st.session_state.get(k_pdf, False)),
                    max_control_rows=1000)
                blobs: dict[str, tuple[str, bytes, str]] = {}
                mimes = {
                    "html": "text/html",
                    "docx": "application/vnd.openxmlformats-officedocument.wordprocessingml.document",
                    "zip": "application/zip",
                    "pdf": "application/pdf",
                }
                for fmt, path in paths.items():
                    p = Path(path)
                    if p.is_file():
                        blobs[fmt] = (p.name, p.read_bytes(), mimes.get(fmt, "application/octet-stream"))
                st.session_state[k_report] = blobs
            except Exception as exc:               # noqa: BLE001
                st.error(f"计算书生成失败：{exc}")
        blobs = st.session_state.get(k_report) or {}
        for fmt, (name, data, mime) in blobs.items():
            st.download_button(
                f"下载计算书 {fmt.upper()}：{name}",
                data=data, file_name=name, mime=mime,
                key=f"{state_prefix}_report_{fmt}_download",
            )
