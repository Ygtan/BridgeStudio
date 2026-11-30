"""离散机构专用界面（质量/弹簧/阻尼器/惯容器/CE 变速器）。

与 `ui_3d.py` 分叉的原因：离散机构虽挂在 3d 维度（节点 id/x/y/z、dof 1~6），
但模型是 `DiscreteModel`、结果是 `DiscreteResult`；`ui_3d.render` 会调用
`validate_model_3d(DiscreteModel)` 期望 materials/sections 等桥梁字段，
并假设结果有 `metrics()/is_stale()/kind` 等 SolveResult 接口，二者不能混用。

本模块只做四件事：模型摘要、导出 .dat/.cfg、调用 inerter_td_probe 求解、
回读时程/CE 内部状态/变速比序列并展示。不触碰任何桥型归档。
"""
from __future__ import annotations

import base64
import hashlib
from pathlib import Path

import streamlit as st

from discrete_solve import probe_path
from discrete_topology import topology_svg
from model_doc import DIM_LABELS, KIND_LABELS, ModelDoc

SS_DISCRETE_RESULT = "discrete_result"
SS_DISCRETE_FP = "discrete_result_fp"


def cfg_text(doc: ModelDoc) -> str:
    """按当前参数面板值生成探针 .cfg（自然语言解析时 dt/tend 已写进 params）。"""
    p = doc.params
    return doc.model.to_cfg(
        dt=float(p.get("dt") or 0.01),
        tend=float(p.get("tend") or 1.0),
        cycles=int(p.get("cycles") or 1),
        cnode=1,
        cdof=int(p.get("dof") or 1),
        freq=float(p.get("freq") or 0.0),
        model_path="discrete.dat",
    )


def fingerprint(doc: ModelDoc) -> str:
    """结果随参数自动过期：按交付给内核的 .dat + .cfg 文本判定。"""
    try:
        text = doc.to_dat() + cfg_text(doc)
    except Exception:                            # noqa: BLE001
        text = doc.to_dat()
    return hashlib.sha256(text.encode("ascii", errors="replace")).hexdigest()


def _svg_html(svg: str) -> str:
    """SVG 内联为 base64 <img>：与 app.py 的 _svg_html 同口径，避免裸 SVG 被过滤。"""
    b64 = base64.b64encode(svg.encode("utf-8")).decode("ascii")
    return (f'<img src="data:image/svg+xml;base64,{b64}" '
            f'style="width:100%;background:#ffffff;border:1px solid #d0d7de;'
            f'border-radius:6px"/>')


def _chart(series: dict[str, list[float]], index: list[float]) -> None:
    """时程折线：优先 st.line_chart(DataFrame)，pandas 缺失时降级为文本摘录。

    序列与索引按最短长度截齐：内核少写/截断 T 行时长度不齐，
    否则 pandas 直接 ValueError 崩界面。
    """
    n = min([len(index)] + [len(v) for v in series.values()]) if series else len(index)
    index = index[:n]
    series = {k: v[:n] for k, v in series.items()}
    try:
        import pandas as pd

        st.line_chart(pd.DataFrame(series, index=index))
    except ImportError:
        step = max(1, n // 20)
        st.text("\n".join(
            f"t={index[i]:.4f}s  " + "  ".join(
                f"{k}={v[i]:.6g}" for k, v in series.items())
            for i in range(0, n, step)))


def _ratio_series(res) -> dict[str, list[float]]:
    """把 T3 变速比序列按规则语义拆成 {rm: [...], rk: [...], rc: [...]}。

    rm=辅助质量、rk=变速弹簧、rc=变速阻尼（由 CE 从属节点单元类型推断，
    见 discrete_solve.ratio_labels）；未标注语义时退化为 r{idx}。
    多规则时内核每步交错输出 n_rules 条 T3（read_csv 记入 ratio_rule），
    直接整段画图会出现 len(ratios)=n_rules*steps ≠ len(t) 的错位；
    单规则旧格式 ratio_rule 为空，退化为 {"rm": ratios}。
    """
    if not res.ratios:
        return {}
    if not res.ratio_rule:
        return {"rm": list(res.ratios)}
    labels = getattr(res, "ratio_labels", {}) or {}
    out: dict[str, list[float]] = {}
    for r, v in zip(res.ratio_rule, res.ratios):
        name = labels.get(r) or f"r{r}"
        out.setdefault(name, []).append(v)
    return out


def render(doc: ModelDoc) -> None:
    """渲染离散机构区块。调用前 app.py 已把参数写进 doc.params 并 build/validate。"""
    cap = doc.capability()
    st.divider()
    st.subheader(f"③④ 模型与求解 · {KIND_LABELS[doc.kind]}（{DIM_LABELS[doc.dimension]}）")

    st.markdown("**模型**")
    st.text("\n".join(doc.summary()["lines"]))

    hints = doc.hints_3d()
    if hints:
        with st.expander(f"模型校验提示（{len(hints)} 条，不影响求解）"):
            for h in hints[:15]:
                st.caption(f"· {h}")

    # ---- 求解前先看拓扑：确认机构连接/元件/变速器/激励是否如预期 ----
    st.markdown("**机构拓扑（求解前核对）**")
    topology = topology_svg(doc.model)
    st.markdown(_svg_html(topology), unsafe_allow_html=True)
    st.caption("图为力学连接示意，节点/元件按 .dat 拓扑绘制；尺寸不成立比例。")

    # ---- 工程文件：不依赖内核，先给导出 ----
    st.markdown("**工程文件（FEM-Eigen `inerter_td_probe`）**")
    try:
        dat_text = doc.to_dat()
        cfg = cfg_text(doc)
        c1, c2 = st.columns(2)
        c1.download_button("下载 .dat", data=dat_text, file_name="discrete.dat",
                           mime="text/plain", key="dis_dl_dat")
        c2.download_button("下载 .cfg", data=cfg, file_name="discrete.cfg",
                           mime="text/plain", key="dis_dl_cfg")
    except ValueError as e:
        st.error(f"导出配置失败：{e}")

    if not cap["fem_eigen"]:
        st.warning(
            f"未找到离散动力探针 `{probe_path()}`。上面仍可导出 .dat/.cfg "
            "手动跑内核；要在本界面求解，请先编译 FEM-Eigen 的 inerter_td_probe。")
        return

    # ---- 求解 ----
    if st.button("求解（离散机构）", type="primary", key="dis_solve"):
        with st.spinner("生成 .dat/.cfg → 调用 inerter_td_probe → 回读 CSV …"):
            try:
                _res = doc.solve(out_dir="out/discrete", dat_name="discrete")
                st.session_state[SS_DISCRETE_RESULT] = _res
                st.session_state[SS_DISCRETE_FP] = fingerprint(doc)
            except Exception as e:                  # noqa: BLE001
                st.session_state.pop(SS_DISCRETE_RESULT, None)
                st.error(f"求解失败：{e}")

    res = st.session_state.get(SS_DISCRETE_RESULT)
    if res is None:
        st.caption("调好参数后点求解。结果随参数自动过期（按 .dat/.cfg 文本指纹判定）。")
        return
    if st.session_state.get(SS_DISCRETE_FP) != fingerprint(doc):
        st.warning("模型参数已修改，结果来自上一次求解，已隐藏。请重新点求解。")
        return

    if not res.converged:
        st.error(f"动力时程未收敛：{res.error or '见内核输出'}")
        return

    # ---- 指标卡 ----
    # 注意：st.metric 第三位置参数是 delta（涨跌语义，会带红绿色），不是单位；
    # 单位必须并进 value 字符串。
    c1, c2, c3, c4 = st.columns(4)
    c1.metric("端口基频", f"{res.frequency:.4f} Hz",
              help="闭式 sqrt(k/(m+b_eff))/(2π)，集中参数系统无模态截断")
    c2.metric("位移峰值", f"{res.u_max:.6g} m")
    c3.metric("末位移", f"{res.u_final:.6g} m")
    c4.metric("收敛步数", f"{res.steps} 步")

    ratio_series = _ratio_series(res)
    if ratio_series:
        tail = "，".join(f"{k} 末值 {v[-1]:.4g}" for k, v in ratio_series.items())
        st.caption(f"位移相关变速比：{tail}（每规则 {len(next(iter(ratio_series.values())))} 步）")
    if res.u2:
        ratio = res.u2[-1] / res.u_final if res.u_final else float("nan")
        st.caption(f"CE 辅助质量：u2={res.u2[-1]:.6g} m，u2/u1={ratio:.4g}，"
                   f"F2={res.F2[-1]:.6g} N（F2=m2·a2）")

    # ---- 时程图 ----
    if res.t:
        st.markdown("**位移时程**")
        _chart({"u (m)": res.u}, res.t)
        if ratio_series:
            st.markdown("**变速比时程**")
            n_ratio = max(len(v) for v in ratio_series.values())
            _chart(ratio_series, res.t[:n_ratio])

    # ---- 原始输出 ----
    if res.csv_path and Path(res.csv_path).is_file():
        st.download_button("下载时程 CSV",
                           data=Path(res.csv_path).read_text(
                               encoding="utf-8", errors="replace"),
                           file_name="discrete_td.csv", mime="text/csv",
                           key="dis_dl_csv")
    with st.expander("内核原始输出"):
        st.caption(f"数据文件：{res.dat_path}　｜　{res.cfg_path}　｜　{res.csv_path}")
        if res.error:
            st.code(res.error, language="text")
