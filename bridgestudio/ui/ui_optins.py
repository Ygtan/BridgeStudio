#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ui_optins.py —— 「专项分析（求解器 opt-in）」界面面板。

只摆控件；能力清单、预检与落地全在 ``optin_spec.py``。默认全关：
一个都不勾时 ``apply_all`` 不改模型任何字段，默认 ``.dat`` 逐字节不变。

面板位置刻意放在参数面板之后、求解之前（``app.py`` 里 workbench 之后）：
这些开关改的是**求解口径**，不是几何参数——用户改完几何再勾它，不会把
几何参数顶掉；反过来也不会因为勾了它就让参数面板重算一遍。

分组顺序由 ``optin_spec.GROUPS`` 决定（荷载 → 单元 → 材料 → 非线性 →
索承体系），与工程审图的阅读顺序一致。
"""
from __future__ import annotations

import hashlib
from typing import Any

import streamlit as st

import optin_spec as O

SS_CONFIG = "optin_config"
SS_REPORT = "optin_report"


def _dat_fp(text: str) -> str:
    return hashlib.sha256((text or "").encode("utf-8")).hexdigest()[:16]


def stash(rep: dict[str, Any], dat_text: str) -> None:
    """把「本次生效的专项」连同**它作用在那份 `.dat` 上**的指纹存起来。

    用 `.dat` 指纹而不是结果指纹：应用时刻还没有求解结果，而 `SolveResult`
    的 `dat_text` 就是求解器实际读到的字节——两者相等才说明"这块说明讲的
    就是屏幕上这份结果"，模型一改就自动不再显示。
    """
    if not rep.get("applied") and not rep.get("notes"):
        st.session_state[SS_REPORT] = None
        return
    st.session_state[SS_REPORT] = {
        "applied": list(rep.get("applied") or []),
        "notes": list(rep.get("notes") or []),
        "dat": _dat_fp(dat_text),
    }


def _config() -> dict[str, Any]:
    cfg = st.session_state.get(SS_CONFIG)
    if not isinstance(cfg, dict):
        cfg = O.default_config()
        st.session_state[SS_CONFIG] = cfg
    return O.normalize(cfg)


def _save(cfg: dict[str, Any]) -> dict[str, Any]:
    cfg = O.normalize(cfg)
    st.session_state[SS_CONFIG] = cfg
    return cfg


def _field(col: Any, f: dict[str, Any], item: dict[str, Any], wkey: str) -> None:
    """按字段元数据渲染控件并写回 item（与 `app._render_field` 同一套类型）。"""
    k, ty = f["key"], f["type"]
    if ty == "float":
        item[k] = col.number_input(
            f["label"], value=float(item.get(k) or 0.0),
            min_value=float(f["min"]), max_value=float(f["max"]),
            step=float(f["step"]), format=f.get("format", "%.4g"), key=wkey,
            help=f.get("help", ""))
    elif ty == "int":
        item[k] = int(col.number_input(
            f["label"], value=int(item.get(k) or 0),
            min_value=int(f["min"]), max_value=int(f["max"]),
            step=int(f["step"]), key=wkey, help=f.get("help", "")))
    elif ty == "bool":
        item[k] = bool(col.checkbox(f["label"], value=bool(item.get(k)),
                                    key=wkey, help=f.get("help", "")))
    elif ty == "choice":
        opts = list(f["choices"])
        fmt = f.get("fmt", {})
        cur = item.get(k, f.get("default"))
        idx = opts.index(cur) if cur in opts else 0
        item[k] = col.selectbox(f["label"], opts, index=idx, key=wkey,
                                format_func=lambda v, _f=fmt: _f.get(v, v) or "（不写）",
                                help=f.get("help", ""))
    else:
        item[k] = col.text_area(f["label"], value=str(item.get(k) or ""),
                                key=wkey, height=int(f.get("height", 90)),
                                help=f.get("help", ""))


def render_inputs(doc: Any) -> dict[str, Any]:
    """渲染专项分析面板，返回配置（**不改模型**；应用由调用方在 rebuild 之后做）。"""
    usable = O.for_doc(doc)
    cfg = _config()
    if not usable:
        _save(cfg)
        return cfg
    n_on = sum(1 for s in usable if cfg["items"][s.key]["enabled"])
    title = "②B-2 专项分析（求解器 opt-in）" + (f"　已启用 {n_on} 项" if n_on else "")
    with st.expander(title, expanded=bool(n_on)):
        st.caption(
            "这里只放**求解器已经有、但几何参数里表达不出来**的开关：温度、"
            "Timoshenko 剪切、非线性稳定全过程、约束方程、无应力曲率、徐变收缩、"
            "目标索力优化、成桥态模式、车行道面影响面。全部默认关闭；不勾任何"
            "一项时 `.dat` 与不装这个面板时逐字节相同。")
        prefix = f"oi{doc.kind}{st.session_state.get('doc_version', 0)}"
        for group in O.GROUPS:
            items = [s for s in usable if s.group == group]
            if not items:
                continue
            st.markdown(f"**{group}**")
            for spec in items:
                item = cfg["items"][spec.key]
                item["enabled"] = bool(st.checkbox(
                    f"{spec.label}　—　{spec.summary}",
                    value=bool(item.get("enabled")),
                    key=f"{prefix}_{spec.key}_on",
                    help=spec.boundary or None))
                if not item["enabled"]:
                    continue
                rows = [spec.fields[i:i + 3] for i in range(0, len(spec.fields), 3)]
                for row in rows:
                    cols = st.columns(len(row))
                    for col, f in zip(cols, row):
                        _field(col, f, item, f"{prefix}_{spec.key}_{f['key']}")
                errs = spec.check(getattr(doc, "model", None), item)
                for e in errs:
                    st.error(e)
                if spec.boundary:
                    st.caption(f"边界：{spec.boundary}")
        c1, c2 = st.columns([1.2, 2.6])
        if c1.button("清空全部专项", key=f"{prefix}_clear"):
            cfg = _save(O.default_config())
            st.session_state[SS_REPORT] = None
            # 只把配置重置成"全关"是不够的，两处都得清：
            # ① 带 key 的控件会恢复**上一轮自己存的值**（`value=` 在 key 已存在
            #    时被忽略）；
            # ② `st.rerun()` 会跳过本函数末尾的 `_save`，不清会话里的配置就
            #    等于什么都没改（实测「按了没反应」，界面停在原勾选状态）。
            for k in [k for k in list(st.session_state.keys())
                      if isinstance(k, str) and k.startswith(prefix + "_")]:
                st.session_state.pop(k, None)
            st.rerun()
        c2.caption("勾选后点「求解」生效。填了参数但没勾选的项不会生效，"
                   "求解前的预检会点名。")
    _save(cfg)
    return cfg


def render_result_block(doc: Any, res: Any) -> None:
    """求解之后：把本次生效的专项与结果状态摆出来（没有就不出这一块）。"""
    rep = st.session_state.get(SS_REPORT)
    if not isinstance(rep, dict):
        return
    if rep.get("dat") != _dat_fp(getattr(res, "dat_text", "")):
        return                      # 模型改过、这份说明不再对应屏幕上的结果
    st.markdown("**本次生效的专项分析**")
    for line in rep["applied"]:
        st.caption("· " + line)
    for note in rep.get("notes") or []:
        st.caption("· " + note)
