#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ui_workbench.py —— Streamlit 工作台高级输入与专业结果视图。

只负责“摆控件 / 摆表”，力学与配置校验都在 ``workbench_config.py``：

* ``render_inputs(doc)``：自然语言与基础参数之后、求解之前的结构化输入；
* ``render_advanced_results(doc, res, cfg)``：求解之后的分组专业结果视图。

默认全部 opt-in：空配置不改变任何既有算例，也不写默认 ``.dat``。
"""
from __future__ import annotations

import csv
import hashlib
import io
import json
import math
import tempfile
from pathlib import Path
from typing import Any

import streamlit as st

import workbench_config as wc

SS_CONFIG = "workbench_config"
SS_ERECTION = "workbench_erection_tables"
SS_PERF = "workbench_perf_rows"
SS_VEH_REV = "workbench_vehicle_rev"
SS_VEH_PENDING = "workbench_vehicle_pending_pick"


def _csv_bytes(headers: list[str], rows: list[list[Any]]) -> bytes:
    buf = io.StringIO()
    w = csv.writer(buf)
    w.writerow(headers)
    w.writerows(rows)
    return ("\ufeff" + buf.getvalue()).encode("utf-8")


def _config() -> dict[str, Any]:
    cfg = st.session_state.get(SS_CONFIG)
    if not isinstance(cfg, dict):
        cfg = wc.default_config()
        st.session_state[SS_CONFIG] = cfg
    return wc.normalize_config(cfg)


def _save(cfg: dict[str, Any]) -> dict[str, Any]:
    cfg = wc.normalize_config(cfg)
    st.session_state[SS_CONFIG] = cfg
    return cfg


def _records(edited: Any) -> list[dict[str, Any]]:
    if edited is None:
        return []
    if hasattr(edited, "to_dict"):
        rows = edited.to_dict("records")
    elif isinstance(edited, list):
        rows = edited
    else:
        return []
    out: list[dict[str, Any]] = []
    for row in rows:
        if not isinstance(row, dict):
            continue
        clean = {k: v for k, v in row.items()
                 if v is not None and not (isinstance(v, float) and v != v)}
        if clean:
            out.append(clean)
    return out


def _editor(rows: list[dict[str, Any]], columns: dict[str, Any],
            label: str, key: str | None = None) -> list[dict[str, Any]]:
    st.caption(label)
    # Streamlit 1.45 的参数名是 column_config，不是 columns。
    return _records(st.data_editor(rows, column_config=columns,
                                   num_rows="dynamic",
                                   use_container_width=True, hide_index=True,
                                   key=key))


def _download_template(name: str, section: str) -> None:
    st.download_button(
        f"下载 {name} 模板 (.json)",
        data=json.dumps(wc.config_template(section), ensure_ascii=False,
                        indent=2) + "\n",
        file_name=f"workbench_{section}.json", mime="application/json",
        key=f"wb_tpl_{section}")


# ---------------------------------------------------------------- 各页签


def _tab_boundary(cfg: dict[str, Any], doc: Any) -> None:
    temp = cfg["temperature"]
    is_3d = bool(getattr(doc, "is_3d", False))
    if is_3d:
        # 3D 温度走「②B-2 专项分析」面板（optin_spec.temperature）：那里能同时
        # 给线膨胀系数 α、截面高 H 与逐单元温度组，写的是同一组内核段
        # （*TEMPERATURE / *ELEMENT_TEMPERATURE / *R ALPHA,H）。工作台不再保留
        # 第二份入口——两处都能设、实际只生效一处是最坏的一种"看起来支持"。
        st.caption("3D 均匀温度与逐单元线性温度仍在「②B-2 专项分析」面板设置；"
                   "下方的规范日照温度梯度（JTG D60-2015 §4.3.12，双折线）"
                   "对 2D/3D 均可用，3D 阶段模型自动写入 *STAGE_TEMP_PROFILE。")
        temp["enabled"] = False
        temp["elements"] = []
        temp["uniform_dT"] = 0.0
    else:
        temp["enabled"] = st.checkbox(
            "启用均匀/逐单元温度荷载（2D 桥型；3D 见专项分析面板）",
            value=bool(temp.get("enabled")), key="wb_temp_enable",
            help="全桥均匀 ΔT 与单元温度写 *TEMPERATURE / *ELEMENT_TEMPERATURE。"
                 "规范日照双折线请用下方「规范日照温度梯度」入口。")
        temp["uniform_dT"] = st.number_input(
            "全桥均匀温差 ΔT（℃，正=升温）",
            value=float(temp.get("uniform_dT") or 0.0), step=1.0,
            key="wb_temp_uniform", format="%.2f")
        temp["elements"] = _editor(
            temp.get("elements") or [],
            {
                "elements": st.column_config.TextColumn(
                    "单元号 / 区间 / ALL", help="如 1-10、ALL"),
                "kind": st.column_config.SelectboxColumn(
                    "类型", options=["UNIFORM", "GRADIENT"]),
                "dT": st.column_config.NumberColumn("温差 ℃", format="%.2f"),
            },
            "单元温度表（空表=不启用）")

    # ---- 规范日照温度梯度（JTG D60-2015 §4.3.12，2D/3D 共用一个入口）----
    import temperature_gradient as _tg
    prof = temp.setdefault("profile", {})
    base_prof = wc.default_config()["temperature"]["profile"]
    for k, v in base_prof.items():
        prof.setdefault(k, v)
    st.markdown("**规范日照温度梯度（JTG D60-2015 §4.3.12，折线 / 反温差）**")
    prof["enabled"] = st.checkbox(
        "启用规范折线温度梯度（T1→T2→0，可反温差 -0.5）",
        value=bool(prof.get("enabled")), key="wb_temp_profile_enable",
        help="2D 梁桥写 *TEMP_PROFILE / *STAGE_TEMP_PROFILE；3D 梁格按"
             "纵梁宽度剖面 *TEMP_SECTION 精确积分，阶段模型写入 *STAGE_TEMP_PROFILE。")
    if prof.get("enabled"):
        h_int = 0.0
        try:
            h_int = _tg.infer_section_height(getattr(doc, "model", None))
        except Exception:
            h_int = 0.0
        c1, c2, c3 = st.columns(3)
        paving_opts = list(_tg.JTG_D60_PRESETS)
        cur_p = prof.get("paving") if prof.get("paving") in paving_opts else "asphalt_100"
        prof["paving"] = c1.selectbox(
            "桥面铺装档位", paving_opts,
            index=paving_opts.index(cur_p), key="wb_temp_prof_paving",
            format_func=lambda k: _tg.JTG_D60_PRESETS[k]["label"])
        st_opts = ["concrete", "steel_concrete"]
        cur_st = prof.get("structure_type") if prof.get("structure_type") in st_opts else "concrete"
        prof["structure_type"] = c2.selectbox(
            "结构类型", st_opts, index=st_opts.index(cur_st),
            key="wb_temp_prof_stype",
            format_func=lambda s: {"concrete": "混凝土上部结构",
                                   "steel_concrete": "带混凝土桥面板的钢结构"}[s])
        prof["reverse"] = c3.checkbox("日照反温差（× -0.5）",
                                      value=bool(prof.get("reverse")),
                                      key="wb_temp_prof_reverse")
        if prof["paving"] == "custom":
            c1, c2 = st.columns(2)
            prof["T1"] = c1.number_input("自定义 T1（℃）",
                                          value=float(14.0 if prof.get("T1") is None else prof["T1"]),
                                          step=0.5, key="wb_temp_prof_t1")
            prof["T2"] = c2.number_input("自定义 T2（℃）",
                                          value=float(5.5 if prof.get("T2") is None else prof["T2"]),
                                          step=0.5, key="wb_temp_prof_t2")

        c1, c2, c3 = st.columns(3)
        prof["H"] = c1.number_input(
            "截面高度 H（m；0=自动取模型梁高）", value=float(prof.get("H") or 0.0),
            min_value=0.0, step=0.05, format="%.3f", key="wb_temp_prof_H",
            help=(f"当前模型识别梁高 {h_int:g} m" if h_int > 0 else "未识别到梁高，请显式填写"))
        prof["auto_geometry"] = c2.checkbox(
            "按规范自动 A=0.10 / 归零深度 B", value=bool(prof.get("auto_geometry", True)),
            key="wb_temp_prof_auto_geom",
            help="规范 A_std：H>=0.40m 取 0.30m；H<0.40m 取 H-0.10m；"
                 "带混凝土桥面板钢结构取 0.30m。程序字段 A=T2 深度，B=归零深度。")
        cur_sel = str(prof.get("elements") or "").strip()
        if not cur_sel or cur_sel.upper() in ("AUTO", "BEAM_AUTO"):
            cur_sel = "AUTO" if is_3d else "ALL"
        prof["elements"] = c3.text_input(
            "单元范围（2D: ALL；3D: AUTO=箱梁纵梁）",
            value=cur_sel,
            key="wb_temp_prof_elems",
            help="3D 默认 AUTO 仅选带 *TEMP_SECTION 的箱梁纵梁；也可填 1-10 或 1,3。")

        stages = list(getattr(getattr(doc, "model", None), "stages", []) or [])
        if stages:
            stage_choices = ["final", "all"] + [str(s.id) for s in stages]
            cur_t = str(prof.get("target_stage") or "final")
            if cur_t not in stage_choices:
                cur_t = "final"
            prof["target_stage"] = st.selectbox(
                "施加阶段", stage_choices, index=stage_choices.index(cur_t),
                format_func=lambda s: {"final": "最终阶段（默认）",
                                       "all": "全部阶段（每阶段各施加一次）"}.get(s, f"阶段 {s}"),
                key="wb_temp_prof_stage")
        else:
            prof["target_stage"] = "final"

        if not prof["auto_geometry"]:
            c1, c2 = st.columns(2)
            prof["A"] = c1.number_input(
                "程序 A：T2 控制点深度（m，规范 0.10）",
                value=float(prof.get("A") or 0.10), min_value=0.001,
                step=0.01, format="%.3f", key="wb_temp_prof_A")
            prof["B"] = c2.number_input(
                "程序 B：温度归零深度（m，对应规范 A_std）",
                value=float(prof.get("B") or 0.30), min_value=0.001,
                step=0.01, format="%.3f", key="wb_temp_prof_B")
        try:
            hv = float(prof.get("H") or 0.0) or h_int
            if hv > 0:
                vals = _tg.jtg_d60_profile_values(
                    hv, paving=prof["paving"], reverse=bool(prof["reverse"]),
                    structure_type=prof["structure_type"],
                    T1=(float(14.0 if prof.get("T1") is None else prof["T1"])
                        if prof["paving"] == "custom" else None),
                    T2=(float(5.5 if prof.get("T2") is None else prof["T2"])
                        if prof["paving"] == "custom" else None),
                    A=(None if prof["auto_geometry"] else
                       float(0.10 if prof.get("A") is None else prof["A"])),
                    B=(None if prof["auto_geometry"] else
                       float(0.0 if prof.get("B") is None else prof["B"])))
                pts = _tg.profile_points(vals)
                st.caption(
                    f"当前折线：T1={vals['T1']:g}℃ → (z={vals['A']:g}m) T2={vals['T2']:g}℃ "
                    f"→ (z={vals['B']:g}m) 0℃；H={vals['H']:g}m；"
                    + "；".join(f"{z:g}m:{t:g}℃" for z, t in pts))
            else:
                st.caption("请填写截面高度 H（或确保模型实常数带有 H）后预览折线。")
        except Exception as e:                          # noqa: BLE001
            st.error(f"规范日照温度梯度参数：{e}")

    st.divider()
    b = cfg["boundary"]
    b["releases"] = _editor(
        b.get("releases") or [],
        {
            "elem": st.column_config.NumberColumn("梁单元号", format="%d"),
            "end": st.column_config.SelectboxColumn("端", options=["I", "J"]),
            "types": st.column_config.TextColumn(
                "释放自由度", help="N/V/M，逗号分隔；如 M 或 N,V,M"),
        },
        "梁端释放表（*RELEASE，2D BEAM；空表=不启用）")

    st.caption("Midas-only 连接边界（ELNK/RIGD/OFFS）：只生成 payload 数据位，"
               "FEM-Eigen 2D 无同构求解单元，不写 .dat。")
    raw_links = st.text_area(
        "连接边界 JSON（留空 = 不启用）",
        value=json.dumps(b["midas_links"], ensure_ascii=False, indent=2),
        height=130, key="wb_links_json")
    try:
        b["midas_links"] = wc.normalize_config(
            {"boundary": {"midas_links": json.loads(raw_links)}}
        )["boundary"]["midas_links"]
    except Exception as e:                           # noqa: BLE001
        st.error(f"连接边界 JSON 无效：{e}")
    links = b["midas_links"]
    if any(links.values()):
        try:
            from bridge_spec import (BeamOffsetDef, ElasticLinkDef,
                                     RigidLinkDef)
            from midas_links import (beam_offset_payload, elastic_link_payload,
                                     rigid_link_payload)

            payload = {
                "ELNK": elastic_link_payload(
                    [ElasticLinkDef(**r) for r in links["elastic_links"]]),
                "RIGD": rigid_link_payload(
                    [RigidLinkDef(**r) for r in links["rigid_links"]]),
                "OFFS": beam_offset_payload(
                    [BeamOffsetDef(**r) for r in links["beam_offsets"]]),
            }
            st.caption("Midas API payload 预览（不写 FEM .dat）")
            st.code(json.dumps(payload, ensure_ascii=False, indent=2),
                    language="json")
        except Exception as e:                       # noqa: BLE001
            st.error(f"连接边界 payload 生成失败：{e}")
    _download_template("连接边界", "boundary")


def _tab_dynamic(cfg: dict[str, Any]) -> None:
    dyn = cfg["dynamic"]
    st.caption(wc.SCOPE_NOTE)
    st.markdown("**反应谱（T–Sa，m/s²）**")
    name = st.text_input("工况名", value="SX", key="wb_spec_name")
    direction = st.selectbox("方向", ["X", "Y", "Z"], key="wb_spec_dir")
    damping = st.number_input("阻尼比", value=0.05, min_value=0.0,
                              max_value=1.0, step=0.01, key="wb_spec_zeta")
    combo = st.selectbox("组合", ["SRSS", "CQC"], key="wb_spec_combo")
    scale = st.number_input("谱缩放", value=1.0, min_value=0.0,
                            step=0.1, key="wb_spec_scale")
    up = st.file_uploader("导入 T–Sa CSV（T,sa）", type=["csv"],
                          key="wb_spec_csv")
    points = dyn["spectrum_cases"][0]["points"] if dyn["spectrum_cases"] else []
    if up is not None:
        try:
            points = wc.csv_to_spectrum_points(
                up.getvalue().decode("utf-8-sig"))
            st.success(f"已读取 {len(points)} 个谱点")
        except Exception as e:                       # noqa: BLE001
            st.error(f"反应谱 CSV 无效：{e}")
    points = _editor(
        points,
        {
            "T": st.column_config.NumberColumn("T (s)", format="%.4f"),
            "sa": st.column_config.NumberColumn("Sa (m/s²)", format="%.4f"),
        },
        "谱点表")
    if points:
        dyn["spectrum_cases"] = [{
            "name": name, "direction": direction, "damping": damping,
            "combination": combo, "scale": scale, "points": points,
        }]
    else:
        dyn["spectrum_cases"] = []

    st.divider()
    st.markdown("**线性时程（地面加速度 m/s²）**")
    hname = st.text_input("工况名", value="THX", key="wb_hist_name")
    hdir = st.selectbox("方向", ["X", "Y", "Z"], key="wb_hist_dir")
    dt = st.number_input("时间步 dt (s)", value=0.02, min_value=1e-6,
                         step=0.01, key="wb_hist_dt", format="%.6f")
    hzeta = st.number_input("阻尼比", value=0.05, min_value=0.0,
                            max_value=1.0, step=0.01, key="wb_hist_zeta")
    hcombo = st.selectbox("组合", ["SRSS", "CQC"], key="wb_hist_combo")
    out_node = st.text_input("输出节点号（留空=自动取峰值节点）",
                             value="", key="wb_hist_node")
    hup = st.file_uploader("导入时程 CSV（time,accel）", type=["csv"],
                           key="wb_hist_csv")
    hist = dyn["time_history_cases"][0] if dyn["time_history_cases"] else {}
    if hup is not None:
        try:
            parsed = wc.csv_to_time_history(
                hup.getvalue().decode("utf-8-sig"), dt)
            hist.update(parsed)
            st.success(f"已读取 {len(parsed['accelerations'])} 个加速度点")
        except Exception as e:                       # noqa: BLE001
            st.error(f"时程 CSV 无效：{e}")
    acc = hist.get("accelerations") or []
    if acc:
        st.caption(f"时程点数：{len(acc)}；前 6 点："
                   + ", ".join(f"{float(v):.4g}" for v in acc[:6]))
        dyn["time_history_cases"] = [{
            "name": hname, "direction": hdir, "dt": float(hist.get("dt", dt)),
            "accelerations": [float(v) for v in acc], "damping": hzeta,
            "combination": hcombo, "scale": 1.0,
            "output_node": (int(out_node) if out_node.strip().isdigit() else None),
        }]
    else:
        dyn["time_history_cases"] = []
    st.divider()
    st.markdown("**地震等效静力与 JTG 抗震组合（3D，opt-in）**")
    dyn["seismic_equiv"] = st.checkbox(
        "输出 Mφ 并计算 JTG/T 2231-01 地震组合（永久+地震三向 SRSS，不计汽车活载）",
        value=bool(dyn.get("seismic_equiv", False)),
        key="wb_seismic_equiv",
        help=("仅 3D 生效：内核 *SEISMIC_EQUIV 在模态段追加 Mφ，"
              "按 p=ω²q·Mφ 构造等效静力恢复力进六分量完整状态组合。"
              "谱由用户给定；不含 γ_RE/E1·E2 重要性系数、支座/墩柱延性验算，"
              "不替代施工图抗震设计。"))
    if st.button("清空动力工况", key="wb_dyn_clear"):
        dyn["spectrum_cases"] = []
        dyn["time_history_cases"] = []
        dyn["seismic_equiv"] = False


def _tab_vehicle(cfg: dict[str, Any]) -> None:
    cases = list(cfg["moving_load"]["cases"] or [])
    rev = int(st.session_state.get(SS_VEH_REV, 0) or 0)
    if cases:
        opts = [f"工况 {i + 1}" for i in range(len(cases))]
        st.caption("现有工况：" + "；".join(
            f"{i + 1}) {c.get('name', '?')} "
            f"[{c.get('label', '?')} / {c.get('direction', '?')}]"
            for i, c in enumerate(cases)))
        pick_key = f"wb_veh_pick_{rev}"
        pending = st.session_state.pop(SS_VEH_PENDING, None)
        if isinstance(pending, int) and 0 <= pending < len(opts):
            st.session_state[pick_key] = opts[pending]
        elif st.session_state.get(pick_key) not in opts:
            st.session_state[pick_key] = opts[0]
        picked = st.selectbox(
            "选择要编辑的工况", opts, key=pick_key)
        selected_idx = opts.index(picked) if picked in opts else 0
    else:
        st.session_state.pop(SS_VEH_PENDING, None)
        selected_idx = 0
    existing = (cases[selected_idx]
                if cases and isinstance(cases[selected_idx], dict) else {})
    suffix = f"_{rev}_{selected_idx}"

    def vk(base: str) -> str:
        return f"{base}{suffix}"

    st.caption("影响线标签必须匹配内核输出（如 E1_M1 / D3_2）。"
               "本工作台只做车队线性叠加，不是二维影响面；接触长度只沿"
               "2D 影响线纵向积分，不含横向接触宽度。"
               + (f"当前共 {len(cases)} 条工况；表单编辑第 {selected_idx + 1} 条，"
                  "其余工况保留。" if len(cases) > 1 else ""))

    def _num(key: str, default: float, lo: float | None = None) -> float:
        try:
            value = float(existing.get(key, default))
        except (TypeError, ValueError):
            value = default
        if not math.isfinite(value) or (lo is not None and value < lo):
            return float(default)
        return value

    name = st.text_input(
        "工况名", value=str(existing.get("name", "TRUCK")),
        key=vk("wb_veh_name"))
    label = st.text_input(
        "影响线标签", value=str(existing.get("label", "E1_M1")),
        key=vk("wb_veh_label"))
    try:
        lane_val = max(1, int(existing.get("lane", 1) or 1))
    except (TypeError, ValueError):
        lane_val = 1
    lane = st.number_input(
        "车道号（对应内核影响线 laneN）", value=lane_val, min_value=1,
        step=1, key=vk("wb_veh_lane"),
        help="1 对应 <stem>_influence_lane1.txt，N 对应 laneN；属于内核车道编号，"
             "不同于 Midas ITEMS 的折减下标。")
    step = st.number_input(
        "扫描步长 (m)", value=max(1e-3, _num("step_m", 0.5, 1e-3)),
        min_value=1e-3, step=0.1, key=vk("wb_veh_step"), format="%.3f")
    speed = st.number_input(
        "车速 (m/s，0=不计时间列)", value=max(0.0, _num("speed_mps", 0.0, 0.0)),
        min_value=0.0, step=1.0, key=vk("wb_veh_speed"))
    directions = ["FORWARD", "BACKWARD"]
    d0 = str(existing.get("direction", "FORWARD")).upper()
    if d0 not in directions:
        d0 = "FORWARD"
    direction = st.selectbox("方向", ["FORWARD", "BACKWARD"],
                             index=directions.index(d0), key=vk("wb_veh_dir"))
    contact_len = _num("contact_length_m", 0.0, 0.0)
    try:
        contact_order = int(existing.get("contact_order", 3) or 3)
    except (TypeError, ValueError):
        contact_order = 3
    if contact_order not in (1, 2, 3, 4, 5):
        contact_order = 3
    contact_len = st.number_input(
        "轴载接触长度 (m，0=点轴载)", value=contact_len, min_value=0.0,
        step=0.1, key=vk("wb_veh_contact_len"), format="%.3f",
        help="沿 2D 影响线的有限接触长度；Gauss-Legendre 平均，里程外零响应。")
    contact_order = st.selectbox(
        "接触长度积分阶数", [1, 2, 3, 4, 5],
        index=contact_order - 1, key=vk("wb_veh_contact_order"),
        help="仅 contact_length_m>0 时生效，高阶更接近连续积分。")
    up = st.file_uploader("导入轴列 CSV（load_N,offset_m）", type=["csv"],
                          key=vk("wb_veh_csv"))
    raw_axles = existing.get("axles") if existing else []
    axles_valid = (isinstance(raw_axles, list)
                   and all(isinstance(r, dict) for r in raw_axles))
    had_axles = bool(axles_valid and raw_axles)
    axles = list(raw_axles) if axles_valid else []
    if up is not None:
        try:
            axles = wc.csv_to_vehicle_axles(
                up.getvalue().decode("utf-8-sig"))
            st.success(f"已读取 {len(axles)} 根轴")
        except Exception as e:                       # noqa: BLE001
            st.error(f"车辆轴列 CSV 无效：{e}")
    axles = _editor(
        axles,
        {
            "load": st.column_config.NumberColumn("轴重 N", format="%.0f"),
            "offset": st.column_config.NumberColumn("距车头 m", format="%.3f"),
        },
        "车辆轴列表", key=vk("wb_veh_axles"))

    candidate: dict[str, Any] | None = None
    if axles:
        raw_case = {
            "name": name, "label": label,
            "lane": int(lane),
            "axles": [{"load": float(a["load"]), "offset": float(a["offset"])}
                      for a in axles],
            "step_m": step, "speed_mps": speed, "direction": direction,
            "contact_length_m": float(contact_len),
            "contact_order": int(contact_order),
        }
        try:
            candidate = wc.parse_moving_load_cases([raw_case])[0]
        except Exception as e:                       # noqa: BLE001
            st.error(f"当前车辆工况无效：{e}")

    if candidate is not None:
        try:
            updated = list(cases)
            if updated:
                updated[selected_idx] = candidate
            else:
                updated = [candidate]
            cfg["moving_load"]["cases"] = wc.parse_moving_load_cases(updated)
        except Exception as e:                       # noqa: BLE001
            st.error(str(e))
            candidate = None
    elif not axles and existing and had_axles:
        # 用户在轴列表里删光行：移除当前选中项，其余工况保留。
        updated = list(cases)
        updated.pop(selected_idx)
        cfg["moving_load"]["cases"] = wc.parse_moving_load_cases(updated)
        _save(cfg)
        st.session_state[SS_VEH_REV] = rev + 1
        st.session_state[SS_VEH_PENDING] = min(
            selected_idx, max(0, len(updated) - 1))
        st.rerun()
    elif not axles and existing:
        st.error("当前选中工况缺少有效轴列；未自动删除，请修正或使用下方 JSON 替换。")
    elif not axles and not existing:
        cfg["moving_load"]["cases"] = []

    c1, c2, c3 = st.columns(3)
    with c1:
        add_clicked = st.button(
            "复制当前工况为新工况", key=vk("wb_veh_append"),
            disabled=candidate is None or not cases)
    with c2:
        del_clicked = st.button(
            "删除当前工况", key=vk("wb_veh_del"), disabled=not cases)
    with c3:
        clear_clicked = st.button("清空车辆工况", key=vk("wb_veh_clear"))

    if add_clicked and candidate is not None:
        try:
            taken = {str(c.get("name", "")) for c in cases}
            base = str(candidate["name"])
            copy_name = f"{base}_copy"
            i = 2
            while copy_name in taken:
                copy_name = f"{base}_copy{i}"
                i += 1
            clone = dict(candidate)
            clone["name"] = copy_name
            merged = wc.parse_moving_load_cases(cases + [clone])
            cfg["moving_load"]["cases"] = merged
            _save(cfg)
            st.session_state[SS_VEH_REV] = rev + 1
            st.session_state[SS_VEH_PENDING] = len(merged) - 1
            st.rerun()
        except Exception as e:                       # noqa: BLE001
            st.error(f"无法复制当前工况：{e}")
    if del_clicked:
        updated = list(cases)
        updated.pop(selected_idx)
        cfg["moving_load"]["cases"] = wc.parse_moving_load_cases(updated)
        _save(cfg)
        st.session_state[SS_VEH_REV] = rev + 1
        st.session_state[SS_VEH_PENDING] = min(
            selected_idx, max(0, len(updated) - 1))
        st.rerun()
    if clear_clicked:
        cfg["moving_load"]["cases"] = []
        _save(cfg)
        st.session_state[SS_VEH_REV] = rev + 1
        st.session_state[SS_VEH_PENDING] = 0
        st.rerun()

    st.divider()
    st.markdown("**多工况列表 JSON（可粘贴 Midas 批量转换结果）**")
    current = cfg["moving_load"]["cases"]
    json_text = json.dumps(current, ensure_ascii=False, indent=2)
    json_key = "wb_veh_cases_json_" + hashlib.sha1(
        json_text.encode("utf-8")).hexdigest()[:12]
    edited_json = st.text_area(
        "车辆列阵 cases JSON（数组；[] 表示清空）", value=json_text,
        height=220, key=json_key,
        help="每项为 MovingLoadCase2D；支持 name/label/lane/axles/step_m/speed_mps/"
             "direction/contact_length_m/contact_order。Midas 转换结果 "
             "build_moving_load_line_cases(...) 可直接发布为 JSON 列表。")
    if st.button("应用多工况 JSON", key=vk("wb_veh_json_apply")):
        try:
            parsed_cases = wc.parse_moving_load_cases(json.loads(edited_json))
            cfg["moving_load"]["cases"] = parsed_cases
            _save(cfg)
            st.session_state[SS_VEH_REV] = rev + 1
            st.session_state[SS_VEH_PENDING] = 0
            st.success(f"已应用 {len(parsed_cases)} 条车辆工况")
            st.rerun()
        except Exception as e:                       # noqa: BLE001
            st.error(f"应用车辆列阵 JSON 失败：{e}")

    st.divider()
    st.markdown("**多车道车辆分组 JSON（独立纵向叠加 / 同步并排）**")
    group_items = cfg["moving_load"].get("groups") or []
    group_text = json.dumps(group_items, ensure_ascii=False, indent=2)
    group_key = "wb_veh_groups_json_" + hashlib.sha1(
        group_text.encode("utf-8")).hexdigest()[:12]
    edited_groups = st.text_area(
        "车辆车道分组 groups JSON（数组；[] 表示清空）", value=group_text,
        height=170, key=group_key,
        help="每项为 MovingLoadLaneGroup2D：name/label/mode(independent|synchronous)/"
             "lanes[]；各 lane 为 MovingLoadCase2D，车道号与名称组内唯一、label 一致，"
             "同步模式还要求 direction/step_m/speed_mps 一致。")
    if st.button("应用车道分组 JSON", key=vk("wb_veh_groups_apply")):
        try:
            parsed_groups = wc.parse_moving_load_groups(json.loads(edited_groups))
            cfg["moving_load"]["groups"] = parsed_groups
            _save(cfg)
            st.success(f"已应用 {len(parsed_groups)} 个车辆车道分组")
            st.rerun()
        except Exception as e:                       # noqa: BLE001
            st.error(f"应用车辆车道分组 JSON 失败：{e}")


def _tab_tendon(cfg: dict[str, Any]) -> None:
    g = cfg["tendons"]["generator"]
    st.caption("批量生成抛物线钢束；仅共线、首尾等高且有单元链时可映射为"
               "FEM 等效荷载候选。折线/变高只做清单与采样。")
    g["spans"] = st.text_input("跨径节点 / 跨段", value=str(g["spans"]),
                               key="wb_ten_spans",
                               help="0,30,60 表示两跨；也支持 0-30,30-60")
    g["y_offsets"] = st.text_input("横向偏移 y (m，逗号分隔)",
                                   value=str(g["y_offsets"]), key="wb_ten_y")
    g["P_kN"] = st.number_input("张拉控制力 P (kN)",
                                value=float(g["P_kN"]), min_value=0.0,
                                key="wb_ten_p")
    g["e_m"] = st.number_input("端部偏心 e (m，形心上方为正)",
                               value=float(g["e_m"]), key="wb_ten_e")
    g["sag_m"] = st.number_input("矢高 sag (m，上拱为正)",
                                 value=float(g["sag_m"]), key="wb_ten_sag")
    g["elems_per_span"] = st.text_input(
        "每跨单元链（分号分隔；留空=不生成候选）",
        value=str(g["elems_per_span"]), key="wb_ten_elems",
        help="如 1-5;6-10，段数必须与跨数一致")
    g["stage"] = st.number_input("张拉阶段", value=int(g["stage"]),
                                 min_value=0, key="wb_ten_stage")
    g["Ap_mm2"] = st.number_input("束面积 Ap (mm²，信息性)",
                                  value=float(g["Ap_mm2"]), min_value=0.0,
                                  key="wb_ten_ap")
    g["fpk_MPa"] = st.number_input("fpk (MPa，信息性)",
                                   value=float(g["fpk_MPa"]), min_value=0.0,
                                   key="wb_ten_fpk")
    g["Ep_GPa"] = st.number_input("Ep (GPa，信息性)",
                                  value=float(g["Ep_GPa"]), min_value=1.0,
                                  key="wb_ten_ep")
    if st.button("生成并写入钢束配置", key="wb_ten_gen"):
        try:
            cfg["tendons"]["items"] = wc.generate_tendon_items(g)
            st.success(f"已生成 {len(cfg['tendons']['items'])} 束")
        except Exception as e:                       # noqa: BLE001
            st.error(f"钢束批量生成失败：{e}")

    items = cfg["tendons"]["items"]
    if items:
        from tendon_geometry import TendonDef, schedule_table

        tb = schedule_table([TendonDef(**r) for r in items])
        st.dataframe([dict(zip(tb["headers"], r)) for r in tb["rows"]],
                     use_container_width=True, hide_index=True)
        st.caption(tb["note"])
    st.download_button(
        "下载钢束配置 (.json)",
        data=json.dumps({"tendons": {"items": items}}, ensure_ascii=False,
                        indent=2) + "\n",
        file_name="workbench_tendons.json", mime="application/json",
        key="wb_ten_dl")
    if st.button("清空钢束配置", key="wb_ten_clear"):
        cfg["tendons"]["items"] = []


def _tab_build_perf(cfg: dict[str, Any], doc: Any) -> None:
    import construction_wizard as cw

    cfg["solver"]["diagram_tables"] = st.checkbox(
        "结果中生成 SFD/BMD 明细表（opt-in，默认关闭）",
        value=bool(cfg["solver"].get("diagram_tables")),
        key="wb_solver_diagram",
        help="只整理内核已输出的单元端值/包络，不做单元内插值；"
             "不写 .dat，不改变既有算例逐位结果。")
    cfg["solver"]["loss_profile_detail"] = st.checkbox(
        "结果中生成 σl2(x) 沿程分布（opt-in，默认关闭）",
        value=bool(cfg["solver"].get("loss_profile_detail")),
        key="wb_solver_loss_profile",
        help="只对启用 L2ANTI=1 且存在摩擦的 *PRESTRESS_LOSS 表，从同批 "
             "LF/DSL2D/DSL2PEAK/BRANCH 与模型束长 L 按 JTG 3362 附录 G "
             "展开沿程设计辅助表（2D 非阶段 + 2D 阶段 / 3D 阶段束）；不重算、不接 "
             "σpe/Pe，不写 .dat，默认不出表。")

    st.markdown("**施工工法向导（阶段计划预览）**")
    labels = {k: v["label"] for k, v in cw.METHODS.items()}
    methods = list(labels)
    method = st.selectbox(
        "工法", methods, format_func=lambda k: labels[k],
        key="wb_build_method",
        help="只复用既有建造器的 *STAGE 序列，不等于 Midas ILM/FCM/MSS/FSM。")
    if st.button("生成阶段计划预览", key="wb_build_plan"):
        try:
            plan = wc.construction_preview(doc, method)
            st.session_state[SS_ERECTION] = plan.tables()
            st.success(f"已生成 {plan.label} 阶段计划")
        except Exception as e:                       # noqa: BLE001
            st.session_state.pop(SS_ERECTION, None)
            st.error(f"阶段计划预览失败：{e}")
    for tb in (st.session_state.get(SS_ERECTION) or {}).values():
        st.markdown(f"**{tb['title']}**")
        st.dataframe([dict(zip(tb["headers"], r)) for r in tb["rows"]],
                     use_container_width=True, hide_index=True)
        st.caption(tb.get("note", ""))

    st.divider()
    st.markdown("**FEM 内部性能基准**")
    cfg["performance"]["real_run"] = st.checkbox(
        "本机真跑（显式调用内核 exe；默认只做离线规模扫描）",
        value=bool(cfg["performance"].get("real_run")),
        key="wb_perf_real",
        help="真跑只写 out/performance_benchmark/，不调用 Midas、"
             "不与 Midas 比性能。")
    if st.button("运行性能基准", key="wb_perf_run"):
        with st.spinner("性能基准运行中…"):
            try:
                rows = wc.performance_rows(
                    real_run=bool(cfg["performance"].get("real_run")))
                st.session_state[SS_PERF] = rows
            except Exception as e:                   # noqa: BLE001
                st.session_state.pop(SS_PERF, None)
                st.error(f"性能基准失败：{e}")
    rows = st.session_state.get(SS_PERF) or []
    if rows:
        st.dataframe(rows, use_container_width=True, hide_index=True)
        st.caption(wc.SCOPE_NOTE)


def _tab_config(cfg: dict[str, Any], doc: Any) -> None:
    st.download_button(
        "导出完整高级配置 (.json)", data=wc.dump_config(cfg),
        file_name="workbench_config.json", mime="application/json",
        key="wb_cfg_dl")
    up = st.file_uploader("导入完整高级配置 (.json)", type=["json"],
                          key="wb_cfg_up")
    if up is not None:
        try:
            _save(wc.normalize_config(up.getvalue()))
            st.session_state[SS_VEH_REV] = int(
                st.session_state.get(SS_VEH_REV, 0) or 0) + 1
            st.session_state[SS_VEH_PENDING] = 0
            st.success("高级配置已导入，界面将刷新")
            st.rerun()
        except Exception as e:                       # noqa: BLE001
            st.error(f"高级配置导入失败：{e}")
    if st.button("恢复零污染默认配置", key="wb_cfg_reset"):
        _save(wc.default_config())
        st.session_state[SS_VEH_REV] = int(
            st.session_state.get(SS_VEH_REV, 0) or 0) + 1
        st.session_state[SS_VEH_PENDING] = 0
        st.success("已恢复默认空配置")
        st.rerun()
    report = wc.validate_config(cfg, doc.model)
    if report["applied"]:
        st.markdown("**本次将应用**")
        for item in report["applied"]:
            st.markdown(f"- {item}")
    if report["notes"]:
        st.markdown("**边界说明**")
        for note in report["notes"]:
            st.caption(f"· {note}")
    if report["errors"]:
        st.error("；".join(report["errors"]))


# ---------------------------------------------------------------- 对外入口


def render_inputs(doc: Any) -> tuple[dict[str, Any], dict[str, Any]]:
    """在基础参数面板之后、校验/求解之前渲染高级输入。"""
    cfg = _config()
    st.markdown("### ②B 高级输入工作台（结构化 / 可归档 / opt-in）")
    st.caption(wc.SCOPE_NOTE)
    with st.expander("展开高级输入（温度与边界 / 动力 / 车辆 / 钢束 / 施工 / 配置）",
                     expanded=False):
        tabs = st.tabs(["温度与边界", "动力工况", "车辆列阵",
                        "钢束 / PSC", "施工与性能", "配置与校验"])
        with tabs[0]:
            _tab_boundary(cfg, doc)
        with tabs[1]:
            _tab_dynamic(cfg)
        with tabs[2]:
            _tab_vehicle(cfg)
        with tabs[3]:
            _tab_tendon(cfg)
        with tabs[4]:
            _tab_build_perf(cfg, doc)
        with tabs[5]:
            _tab_config(cfg, doc)
    cfg = _save(cfg)
    report = wc.validate_config(cfg, doc.model)
    if report["notes"]:
        with st.expander(f"高级输入边界说明（{len(report['notes'])} 条）",
                         expanded=False):
            for note in report["notes"]:
                st.caption(f"· {note}")
    if report["errors"]:
        st.error("高级输入配置有误：" + "；".join(report["errors"]))
    return cfg, report


def render_advanced_results(doc: Any, res: Any, cfg: dict[str, Any]) -> None:
    """求解后的分组专业结果视图；只取已有结果，不改数值。"""
    tables = wc.collect_advanced_tables(
        res, doc.model, is_3d=bool(getattr(doc, "is_3d", False)))
    st.markdown("### 专业结果视图（opt-in）")
    _dp = cfg.get("dimension_parity") or {}
    if st.checkbox("显示 2D/3D 平行差异显式诊断（opt-in）",
                   value=bool(_dp.get("enabled")),
                   key="wb_dim_parity"):
        import dim_parity

        st.caption("静态读取同一工程 2D 与 3D .dat，不重算力学、不改默认结果；"
                   "strict 模式仅对显式跨维度引用生效。")
        c2, c3 = st.columns(2)
        f2 = c2.file_uploader("2D .dat", type=["dat"], key="wb_parity_dat_2d")
        f3 = c3.file_uploader("3D .dat", type=["dat"], key="wb_parity_dat_3d")
        if f2 is not None and f3 is not None:
            _rep = dim_parity.diagnose(
                f2.getvalue().decode("utf-8", errors="replace"),
                f3.getvalue().decode("utf-8", errors="replace"))
            st.markdown(_rep.to_markdown())
            try:
                dim_parity.require_aligned(_rep,
                                           strict=bool(_dp.get("strict")))
            except dim_parity.ParityViolation as exc:
                st.error(str(exc))
        else:
            st.info("请同时给出 2D 与 3D 两份 .dat 以进行口径诊断。")
    _sl = cfg.get("shear_lag_report") or {}
    if st.checkbox("显示箱梁翼缘有效宽度（剪力滞）可审查表（opt-in）",
                   value=bool(_sl.get("enabled")),
                   key="wb_shear_lag_report"):
        import shear_lag_report as slr

        st.caption("JTG 3362-2018 §4.3.4 设计辅助量；不接回求解、不改 A/IY/IZ/It。"
                   "截面与跨径须显式填写，本层不推断、不补默认。")
        c1, c2 = st.columns(2)
        spans_txt = c1.text_input(
            "计算跨径（m，逗号分隔）",
            value=", ".join(str(x) for x in (_sl.get("spans") or [])),
            key="wb_sl_spans")
        _sys = _sl.get("system") or "continuous"
        _sys_opts = ("continuous", "simple", "cantilever")
        system = c2.selectbox(
            "结构体系", _sys_opts,
            index=_sys_opts.index(_sys) if _sys in _sys_opts else 0,
            key="wb_sl_system")
        c3, c4, c5 = st.columns(3)
        h_txt = c3.text_input("截面外高 h (m)", key="wb_sl_h")
        b_bot_txt = c4.text_input("底板外宽 B_bot (m)", key="wb_sl_bbot")
        b_top_txt = c5.text_input("顶板外宽 B_top (m，省略=B_bot)", key="wb_sl_btop")
        c6, c7 = st.columns(2)
        tw_txt = c6.text_input("外腹板厚 tw (m)", key="wb_sl_tw")
        nc_txt = c7.text_input("箱室数 n_cells", key="wb_sl_ncells")
        if st.button("生成有效宽度表", key="wb_sl_run"):
            try:
                spans = [float(p.strip()) for p in spans_txt.split(",") if p.strip()]
                sec = {"h": float(h_txt), "B_bot": float(b_bot_txt),
                       "tw": float(tw_txt), "n_cells": int(nc_txt)}
                if b_top_txt.strip():
                    sec["B_top"] = float(b_top_txt)
                rep = slr.build_shear_lag_report(
                    sec, spans=spans, system=system,
                    positions=tuple(_sl.get("positions") or
                                    ("mid", "support", "transition")),
                    x_fraction=float(_sl.get("x_fraction") or 1.0),
                    flange=str(_sl.get("flange") or "both"))
                st.markdown(rep.to_markdown())
            except Exception as exc:
                st.error(f"有效宽度表生成失败：{exc}")
    if st.checkbox("显示图形建模视图（模型树 / 钢束绘制 / 阶段动画，opt-in）",
                   value=False, key="wb_graphical_modeling"):
        import graphical_modeling as gm

        _model = getattr(doc, "model", None)
        if not getattr(doc, "is_3d", False) and _model is not None \
                and hasattr(_model, "nodes"):
            st.components.v1.html(gm.render_workbench_panel(_model), height=460)
        else:
            st.info("图形建模视图当前只覆盖 2D BridgeSpec 显式网格。")

    _psc_loop = getattr(res, "psc_closed_loop", None) or {}
    if str(_psc_loop.get("status") or "") != "not_applicable":
        with st.expander("PSC 三阶段应力与 JTG 3362 验算闭环（张拉 / 成桥 / 运营）",
                         expanded=False):
            import psc_closed_loop as pcl

            for _key, _t in (_psc_loop.get("tables") or {}).items():
                if _t.get("rows"):
                    st.markdown(f"**{_t['title']}**")
                    st.caption(_t.get("note", ""))
                    st.table(_t["rows"])
            for _u in _psc_loop.get("unverified") or []:
                st.caption(f"未验：{_u['name']}（{_u['status']}）— {_u['reason']}")
    _profiles = [getattr(res, "prestress_loss_profile", None) or {}]
    if not getattr(doc, "is_3d", False):
        _profiles.append(
            getattr(res, "prestress_stage_loss_profile", None) or {})
    _has_ok_profile = any(
        str(p.get("status") or "") == "profile_ok" for p in _profiles)
    _seen_prof: set[tuple[str, str]] = set()
    if not _has_ok_profile:
        for _prof in _profiles:
            _pst = str(_prof.get("status") or "profile_not_requested")
            if _pst in ("profile_not_requested", "profile_ok"):
                continue
            _key = (_pst, str(_prof.get("reason") or ""))
            if _key in _seen_prof:
                continue
            _seen_prof.add(_key)
            if getattr(doc, "is_3d", False):
                from prestress_loss_profile_3d import status_text as _p3_txt

                st.warning(_p3_txt(_prof))
            else:
                from prestress_loss_profile_2d import status_text as _p2_txt

                st.warning(_p2_txt(_prof))
    if not tables:
        st.info("本次没有可展示的高级结果表，或对应工况未产出结果。"
                "请检查「②B 高级输入工作台」或 2D 专项开关后重新求解。")
        return
    groups = wc.group_tables(tables)
    tabs = st.tabs(list(groups))
    for tab, title in zip(tabs, groups):
        with tab:
            for key in groups[title]:
                tb = tables[key]
                st.markdown(f"**{tb['title']}**")
                st.dataframe(
                    [dict(zip(tb["headers"], r)) for r in tb["rows"]],
                    use_container_width=True, hide_index=True)
                if tb.get("note"):
                    st.caption(tb["note"])
                st.download_button(
                    f"下载 {tb['title']} (.csv)",
                    data=_csv_bytes(tb["headers"], tb["rows"]),
                    file_name=f"{key}.csv", mime="text/csv",
                    key=f"wb_dl_{key}")
    _eq_keys = {"vehicle_static_load_summary_table",
                "surface_vehicle_static_load_summary_table"}
    if _eq_keys & set(tables):
        import equivalent_static_loads as _esl

        try:
            _eq_title = str(
                getattr(getattr(doc, "model", None), "title", "")
                or getattr(doc, "kind", ""))
            _eq_doc = _esl.from_result(res, title=_eq_title)
        except Exception as _exc:                    # noqa: BLE001
            st.warning(f"等效静力节点荷载导出不可用：{_exc}")
        else:
            st.markdown("**等效静力节点荷载导出（只消费本次已算结果）**")
            _eq_kind = str(getattr(doc, "kind", "model") or "model")
            _eq_fp = str(getattr(res, "fingerprint", "") or "current")
            _eq_cols = st.columns([1, 1, 1])
            _eq_cols[0].download_button(
                "下载全部节点荷载 (.json)",
                data=_esl.to_json_text(_eq_doc).encode("utf-8"),
                file_name=f"{_eq_kind}_equivalent_static_loads.json",
                mime="application/json",
                key=f"wb_esl_json_{_eq_kind}_{_eq_fp}")
            _eq_by_id = {s["id"]: s for s in _eq_doc["sets"]}
            _eq_labels = {
                sid: f"{s['load_case']} · {s['case']} · {s['control_side']}"
                for sid, s in _eq_by_id.items()
            }
            _eq_sid = _eq_cols[1].selectbox(
                "选择单组静力工况", list(_eq_labels),
                format_func=lambda sid: _eq_labels[sid],
                key=f"wb_esl_pick_{_eq_kind}_{_eq_fp}")
            _eq_chosen = _eq_by_id[_eq_sid]
            _eq_model = getattr(doc, "model", None)
            _eq_tmp = tempfile.TemporaryDirectory(prefix="bs_esl_ui_")
            try:
                _eq_path = Path(_eq_tmp.name) / f"{_eq_chosen['load_case']}.mct"
                if _eq_chosen["dimension"] == "2d":
                    _esl.export_midas_2d(_eq_model, _eq_chosen, _eq_path)
                else:
                    _esl.export_midas_3d(_eq_model, _eq_chosen, _eq_path)
                _eq_mct = _eq_path.read_bytes()
            except Exception as _exc:                # noqa: BLE001
                _eq_cols[2].caption(f"Midas 静力工况生成失败：{_exc}")
            else:
                _eq_cols[2].download_button(
                    f"下载 {_eq_chosen['load_case']} (.mct)",
                    data=_eq_mct, file_name=_eq_path.name,
                    mime="application/octet-stream",
                    key=f"wb_esl_mct_{_eq_kind}_{_eq_fp}_{_eq_sid}")
            finally:
                _eq_tmp.cleanup()
            st.caption(_esl.SCOPE_NOTE)
    with st.expander("同源重生成计算书（当前模型 + 当前结果）", expanded=False):
        if st.button("重生成四出口计算书", key="wb_calcbook_regen"):
            try:
                from calcbook_regen import regenerate

                info = regenerate(
                    res, doc.model, Path("out/workbench/calcbook"),
                    stem=f"{doc.kind}_calcbook", pdf=True)
                st.session_state["wb_calcbook"] = info
            except Exception as e:                   # noqa: BLE001
                st.session_state.pop("wb_calcbook", None)
                st.error(f"计算书重生成失败：{e}")
        got = st.session_state.get("wb_calcbook")
        if got and str(got["info"].get("result_fingerprint", "")) != str(
                getattr(res, "fingerprint", "")):
            got = None
        if got:
            info = got["info"]
            if info.get("stale"):
                st.warning("结果记录与当前模型不一致；这次是旧结果对照导出。")
            cols = st.columns(4)
            for col, (key, label) in zip(
                    cols, (("html", "HTML"), ("docx", "Word"),
                           ("zip", "CSV 数据包"), ("pdf", "PDF"))):
                path = Path(got["paths"].get(key, ""))
                if path.is_file():
                    col.download_button(
                        f"下载 {label}", data=path.read_bytes(),
                        file_name=path.name, key=f"wb_calcbook_{key}")
    st.caption(wc.SCOPE_NOTE)
