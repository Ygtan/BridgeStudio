"""ui_3d.py —— 三维区块的界面（⑥）。

为什么从 app.py 里搬出来
------------------------
改造前 ⑥ 梁格 与 ⑦ 斜拉桥 是两段各 150 行的手写控件：两套 exe 名、两套
session_state 键、两套"参数变了作废结果"的判断，第四张图还得再抄一遍。
结果是"加一个内核"= 复制 150 行 + 改 20 处字符串。

接入之后这里只剩三件事：

    参数由 doc.param_rows() 给 → 求解由 doc.solve() 做 → 展示由 SolveResult 出

界面不再知道内核叫什么、exe 在哪、输出文件分几段。换内核只改 solver_3d.py。

图不再由界面自己画：`report_3d.figures()` 出 PNG，界面只负责摆。这样
"屏幕上看到的图"与"报告里的图"是同一个文件，不是各画一张再对齐。

导出也是一处：`report_3d` 的 Word / HTML / CSV / PDF 四个出口吃同一份
`Report`；PDF 由同一份 HTML 打印得到，需要本机 Edge / Chrome，缺浏览器时
明确警告并保留其余三个出口，不假装四份都生成了。
斜拉桥另保留"详细计算书（7 章带公式推导）"与"三方格式导出"两个专属按钮，
因为下料索长与制造线形是 cable 独有的量。
"""

from __future__ import annotations

import csv
import hashlib
import io
import os
import uuid
from pathlib import Path
from typing import Any

import streamlit as st

from model_doc import DIM_LABELS, KIND_LABELS, ModelDoc
import ui_workbench
import workbench_config as wc
from report_3d import (PDFExportError, build_document,
                       figures as build_figures, write_all, write_pdf)
from result_3d import SolveResult

#: 结果缓存键（带模型指纹，避免"换模型后显示上一个模型的结果"）
SS_RESULT = "r3d_result"
SS_FIGURES = "r3d_figures"
SS_REPORT = "r3d_report"
SS_WORKBENCH_FP = "r3d_workbench_fp"
SS_PARAMS_SHA = "r3d_params_sha256"
RUNS_ROOT = Path(os.environ.get("BRIDGESTUDIO_RUN_ROOT", "out")) / "runs"


def _result_dir(res: SolveResult, suffix: str = "") -> Path:
    """返回本次不可变结果专属目录，禁止回报到按桥型共享的路径。"""
    raw = str(getattr(res, "dat_path", "") or "")
    base = (Path(raw).resolve().parent if raw else
            RUNS_ROOT / uuid.uuid4().hex / str(getattr(res, "kind", "result")))
    return base / suffix if suffix else base


# ---------------------------------------------------------------- 小工具


def _doc_fp(doc: ModelDoc) -> str:
    """模型指纹（.dat 文本 sha256）：导出/试算缓存据此过期，
    与求解结果的 is_stale 同一口径。"""
    try:
        text = doc.to_dat()
    except Exception:                               # noqa: BLE001
        return ""
    return hashlib.sha256(text.encode("ascii", errors="replace")).hexdigest()


def _bytes_fp(b: bytes) -> str:
    """上传文件指纹：MIDAS/APDL 导入试算缓存据此绑定当次上传。"""
    return hashlib.sha256(b).hexdigest()


def _csv_bytes(headers: list[str], rows: list[list[Any]]) -> bytes:
    buf = io.StringIO()
    w = csv.writer(buf)
    w.writerow(headers)
    w.writerows(rows)
    # Excel 需要 BOM 才认 UTF-8
    return ("\ufeff" + buf.getvalue()).encode("utf-8")


def _checks_block(res: SolveResult, model: Any) -> None:
    """校核清单：一条一行，不通过的红字。"""
    checks = res.checks(model)
    bad = [c for c in checks if c.status in ("fail", "warning")]
    if not checks:
        st.caption("本次求解没有产出可判定的校核项。")
        return
    n_pass = sum(c.status == "pass" for c in checks)
    n_info = sum(c.status == "info" for c in checks)
    head = (f"工程校核：{n_pass} 项通过，{len(bad)} 项需关注，"
            f"{n_info} 项仅说明")
    (st.warning if bad else st.info if n_pass == 0 else st.success)(head)
    icons = {"pass": "✅", "warning": "⚠️", "fail": "❌", "info": "ℹ️"}
    for c in checks:
        icon = icons[c.status]
        st.markdown(f"{icon} **{c.name}** — {c.detail}")


def _tables_block(res: SolveResult, model: Any, skip: tuple[str, ...] = ()) -> None:
    """明细表：SolveResult.tables() 出数据，这里只负责摆。

    `skip` 用来让已在别处展示过的表不重复出现（组合表在组合块里给）。
    """
    tabs = {k: v for k, v in res.tables(model).items() if k not in skip}
    if not tabs:
        st.caption("本次结果没有可导出的明细表。")
        return
    names = list(tabs)
    _t = st.tabs([tabs[n]["title"] for n in names])
    for _tab, n in zip(_t, names):
        tb = tabs[n]
        with _tab:
            st.dataframe(
                [dict(zip(tb["headers"], r)) for r in tb["rows"]],
                use_container_width=True, hide_index=True)
            if tb.get("note"):
                st.caption(tb["note"])
            st.download_button(
                f"下载 {tb['title']} (.csv)",
                data=_csv_bytes(tb["headers"], tb["rows"]),
                file_name=f"{n}.csv", mime="text/csv", key=f"dl_{n}")


def _combination_block(res: SolveResult, model: Any) -> None:
    """荷载组合块：三种组合的控制值 + 系数出处 + 逐截面明细。

    数据直接取自 `res.tables()` 里那三张表——与 Word/HTML 报告同一份 dict，
    界面与报告不会各算一遍。呈现上分三层：控制值（一屏看完）、系数（复核
    依据）、逐截面（配筋用，收进展开器）。
    """
    tabs = res.tables(model)
    summ = tabs.get("combo_summary")
    if summ is None:
        return
    st.markdown("**荷载组合（JTG D60-2015）**")
    combos = res.combinations()
    if combos and not combos[0].has_live:
        st.warning("模型未定义车道荷载（`*LANE_3D`），下列组合值只有恒载项乘"
                   "系数，**不是组合值**——补齐车道定义前不得用于设计。")
    st.dataframe([dict(zip(summ["headers"], r)) for r in summ["rows"]],
                 use_container_width=True, hide_index=True)
    st.caption(summ["note"])
    st.caption("恒载项取成桥态单值（各阶段累加，非施工阶段包络），"
               "组合按单元 × i/j 端进行："
               "阶段包络含未浇筑悬臂的临时内力，与运营期活载不属同一构型；"
               "两端弯矩异号，先外包再相加会把一端恒载配另一端活载。")
    with st.expander("组合系数与依据 / 基本组合逐截面结果"):
        coef = tabs.get("combo_coef")
        if coef:
            st.dataframe([dict(zip(coef["headers"], r)) for r in coef["rows"]],
                         use_container_width=True, hide_index=True)
            st.caption(coef["note"])
        ult = tabs.get("combo_ultimate")
        if ult:
            st.markdown(f"**{ult['title']}**")
            st.dataframe([dict(zip(ult["headers"], r)) for r in ult["rows"]],
                         use_container_width=True, hide_index=True)
            st.caption(ult["note"])
            st.download_button(
                "下载基本组合逐截面 (.csv)",
                data=_csv_bytes(ult["headers"], ult["rows"]),
                file_name="combo_ultimate.csv", mime="text/csv",
                key="dl_combo_ultimate")


# ---------------------------------------------------------------- 图


def _figures_block(doc: ModelDoc, res: SolveResult) -> None:
    """图来自 report_3d（与 Word / HTML 报告同一批 PNG）。

    按结果指纹缓存：Streamlit 每次交互都会重跑脚本，重新生成 5 张 matplotlib
    图要 1 s 左右，而结果没变时图也不会变。
    """
    key = (res.fingerprint, res.kind, str(getattr(res, "dat_path", "")))
    cached = st.session_state.get(SS_FIGURES)
    if not cached or cached[0] != key:
        figs = build_figures(res, doc.model, _result_dir(res, "report"))
        st.session_state[SS_FIGURES] = (key, figs)
        cached = st.session_state[SS_FIGURES]
    figs = cached[1]
    if not figs:
        st.caption("本次结果没有可绘制的曲线（内核未输出位移或内力）。")
        return
    for f in figs.values():
        st.image(str(f.path), use_container_width=True)
        st.caption(f"**{f.caption}**" + (f"　{f.note}" if f.note else ""))


# ---------------------------------------------------------------- 三维交互视图


#: 变形放大倍数的可选档位。用离散档位而不是 1–2000 的连续滑杆：连续滑杆上
#: "×317" 这种数字没有意义，也复现不了（换个浏览器就是别的值）。
_SCALES = (1, 2, 5, 10, 20, 50, 100, 200, 300, 500, 1000)


def _scene_block(doc: ModelDoc, res: SolveResult) -> None:
    """可旋转的三维视图（plotly）。几何与着色场由 view_3d 装配，这里只摆控件。

    为什么界面上要这个、报告里却是 PNG：屏幕上能转是"看形态"的刚需——梁格
    的横向分配、斜拉桥两排索的空间关系，一个固定视角讲不清楚；而 Word 里
    印不出交互，只能用同一份场景投影一张轴测图。两边同源，不各画一套。
    """
    import view_3d as V

    try:                                   # plotly 只是这一块的依赖
        import plotly.graph_objects  # noqa: F401
    except ImportError:
        st.info("未安装 plotly，三维交互视图不可用（`pip install plotly`）。"
                "指标、校核、组合、图、表、报告都不受影响。")
        return

    fs = V.fields(res, doc.model)
    if not fs:
        return
    labels = {f.key: f.label for f in fs}
    st.markdown("**三维交互视图**")
    st.caption("拖动旋转、滚轮缩放、悬停读每个单元的值。"
               "同一份几何在报告里印成轴测图（图 2）。")

    # 控件 key 带结果指纹：换模型后旧的选择（比如"成桥索力"）在新模型里
    # 不存在，selectbox 会抛 "value not in options"。
    fp = res.fingerprint
    c1, c2, c3, c4 = st.columns([2.4, 1.0, 1.1, 1.5])
    fk = c1.selectbox("着色场", [f.key for f in fs],
                      format_func=lambda k: labels[k], key=f"v3d_field_{fp}")
    deform = c2.checkbox("显示变形", value=True, key=f"v3d_deform_{fp}",
                         help="按放大倍数绘制挠曲形态；放大倍数会写在图注里")
    prop = c3.selectbox("比例", ["自动压缩", "真实比例"], key=f"v3d_prop_{fp}",
                        help="自动压缩把横向/竖向放大到看得见的比例；"
                             "真实比例横纵一致，长桥会是一条线")
    suggest = V.deform_scale_suggest(res, doc.model)
    scale = suggest
    if deform:
        opts = list(_SCALES)
        if suggest not in opts:                    # 建议值不在档位里就补进去
            opts = sorted(opts + [suggest])
        scale = c4.select_slider("变形放大 ×", options=opts, value=suggest,
                                 key=f"v3d_scale_{fp}_{fk}")

    cache_key = (fp, fk, bool(deform), float(scale), prop)
    got = st.session_state.get("v3d_scene")
    if not got or got[0] != cache_key:
        scene = V.build_scene(res, doc.model, fk, deform=deform, scale=scale,
                             true_proportion=(prop == "真实比例"))
        fig = V.to_plotly(scene, height=560)
        st.session_state["v3d_scene"] = (cache_key, scene, fig)
        got = st.session_state["v3d_scene"]
    scene, fig = got[1], got[2]

    st.plotly_chart(fig, width="stretch", key=f"v3d_chart_{fp}")
    for n in scene.notes:
        st.caption(f"· {n.replace('**', '')}")

    # 单独发出去的 html：审图的人不一定装了这个程序，截图只能看一个角度。
    c5, c6 = st.columns([1.2, 2.4])
    if c5.button("生成可旋转视图 (.html)", key=f"v3d_html_{fp}",
                 help="内联 plotly.js 的单文件，约 4 MB，双击即可打开"):
        try:
            p = V.write_html(scene, _result_dir(res, "report") / f"view_3d_{fp}.html",
                             title=f"{res.title or doc.kind_label} · {labels[fk]}")
            st.session_state["v3d_html_path"] = str(p)
        except Exception as e:                     # noqa: BLE001
            st.session_state.pop("v3d_html_path", None)
            st.error(f"生成失败：{e}")
    _hp = st.session_state.get("v3d_html_path")
    if _hp and Path(_hp).exists():
        c6.download_button(
            "下载三维视图 (.html)", data=Path(_hp).read_bytes(),
            file_name="view_3d.html", mime="text/html", key="v3d_dl_html")
        c6.caption(f"{Path(_hp).stat().st_size / 1024 / 1024:.1f} MB，"
                   "已内联渲染引擎，离线可开。")
    else:
        c6.caption("导出的是**当前这个着色场与视角参数**下的场景。")


# ---------------------------------------------------------------- MIDAS 互导


def _interop_block(doc: ModelDoc) -> None:
    """MIDAS ``.mct`` 双向互导：导出当前模型 / 导入别人的模型试算。

    为什么不把导入的模型直接塞回 ``doc``：``ModelDoc`` 是"参数 → 展开模型"
    的产物，而 .mct 里没有"跨径布置"这种参数，只有节点和单元。硬塞进去会让
    ``doc.params`` 与实际模型对不上（改一个参数重算，模型就变回原样）。
    所以导入的结果走独立的"试算"面板：能算、能看、能导出 .dat，但不冒充
    参数化模型。
    """
    import mct_io

    st.markdown("**与 MIDAS Civil 互导（.mct）**")
    c1, c2 = st.columns([1.0, 1.7])

    # ---- 导出 ----
    if c1.button("导出当前模型 (.mct)", key="mi_export_btn",
                 help="节点、单元、材料、截面、约束与荷载工况；车道荷载与施工阶段"
                      "不在 MCT 的范围内，会逐条列出"):
        try:
            _export_dir = RUNS_ROOT / "exports" / uuid.uuid4().hex
            _export_dir.mkdir(parents=True, exist_ok=False)
            p = _export_dir / f"{doc.kind}.mct"
            warns = mct_io.write_mct(doc.model, p)
            st.session_state["mi_export"] = {
                "path": str(p), "warnings": warns, "fp": _doc_fp(doc)}
        except Exception as e:                      # noqa: BLE001
            st.session_state.pop("mi_export", None)
            c1.error(f"导出失败：{e}")
    got = st.session_state.get("mi_export")
    if got and got.get("fp") != _doc_fp(doc):       # 参数变了旧导出失效
        got = None
        c1.caption("模型参数已修改，先前导出已失效。请重新导出。")
    if got and Path(got["path"]).exists():
        _p = Path(got["path"])
        c1.download_button("下载 .mct", data=_p.read_bytes(), file_name=_p.name,
                           mime="text/plain", key="mi_dl")
        with c1.expander(f"导出说明（{len(got['warnings'])} 条，含丢失项）"):
            for w in got["warnings"]:
                st.caption(f"· {w}")
    else:
        c1.caption("MCT 是单工况模型：施工阶段会被合并为一条荷载工况。")

    # ---- 导入 ----
    up = c2.file_uploader("导入 MIDAS .mct（只读，不覆盖当前模型）",
                          type=["mct", "txt"], key="mi_upload")
    if up is None:
        c2.caption("导入后可看「读进来什么、丢了什么」，并直接写出 FEM-Eigen "
                   ".dat 或就地试算一次。")
        return

    imp = mct_io.read_mct(up.getvalue(), title=up.name.rsplit(".", 1)[0])
    sm = imp.summary()
    c2.caption(f"{sm['nodes']} 节点 / {sm['elements']} 单元 / "
               f"{sm['materials']} 材料 / {sm['reals']} 截面 / "
               f"{sm['boundaries']} 约束 / {sm['loads']} 节点力　"
               f"｜　单位 {sm['unit'][0]}, {sm['unit'][1]}　"
               f"｜　竖向合力 {sm['load_sum_z'] / 1e3:,.1f} kN")

    for e in imp.errors[:5]:
        c2.error(e)
    if len(imp.errors) > 5:
        c2.caption(f"…另有 {len(imp.errors) - 5} 条错误")
    if imp.notes:
        for x in imp.notes:
            c2.info(x)
    if imp.warnings:
        with c2.expander(f"告警（{len(imp.warnings)} 条：能算，但与原模型不完全一致）"):
            for w in imp.warnings:
                st.caption(f"· {w}")
    if imp.losses:
        with c2.expander(f"带不走的（{len(imp.losses)} 条：文件里有，本程序没有）"):
            for x in imp.losses:
                st.caption(f"· {x}")

    if not imp.ok:
        return

    _errs, _warns = imp.lint()
    if _errs:
        c2.error("模型校验不通过：" + "；".join(_errs[:3]))
        return
    if _warns:
        with c2.expander(f"模型校验提示（{len(_warns)} 条）"):
            for w in _warns:
                st.caption(f"· {w}")

    _c1, _c2 = c2.columns(2)
    try:
        _imp_dat = imp.model.to_dat().encode("utf-8")
    except Exception as _dat_err:                 # noqa: BLE001
        _c1.caption(f"暂不能直接下载线性 .dat：{_dat_err}")
    else:
        _c1.download_button(
            "写出 FEM-Eigen .dat", data=_imp_dat,
            file_name=f"{up.name.rsplit('.', 1)[0]}.dat",
            mime="text/plain", key="mi_dl_dat")
    if getattr(imp.model, "mct_tenscomp_links", None):
        _c1.caption("含 Midas TENS/COMP 单向连接：请用下方活动集试算或回写 MCT；"
                    "工程 JSON 已通过顶层 mct_semantics 持久化单向连接与刚域来源，"
                    "但 TENS/COMP 与 *STAGE 不可同用。")
    try:
        from imported_project import ImportedProject
        _ip = ImportedProject.from_model(
            imp.model, source_format="mct", source_name=up.name,
            source_bytes=up.getvalue(),
            report={"errors": list(imp.errors), "warnings": list(imp.warnings),
                    "losses": list(imp.losses), "notes": list(imp.notes)})
        _c1.download_button(
            "保存导入工程 (.json)", data=_ip.to_bytes(),
            file_name=f"{up.name.rsplit('.', 1)[0]}.bridge-import.json",
            mime="application/json", key="mi_dl_project")
    except Exception as _pe:                       # noqa: BLE001
        _c1.caption(f"导入工程包暂不能保存：{type(_pe).__name__}: {_pe}")
    if _c2.button("用本内核试算（恒载静力）", key="mi_solve_btn"):
        from solver_3d import detect_kind as _detect_kind
        from solver_3d import solve as _solve

        with st.spinner("导入模型 → 导出 .dat → 调用内核 …"):
            try:
                _kind = _detect_kind(imp.model)
                st.session_state["mi_result"] = {
                    "fp": _bytes_fp(up.getvalue()),   # 绑定当次上传
                    "kind": _kind,
                    "res": _solve(imp.model, kind=_kind,
                                  out_dir=str(RUNS_ROOT / "interop" / uuid.uuid4().hex)),
                }
            except Exception as e:                  # noqa: BLE001
                st.session_state.pop("mi_result", None)
                c2.error(f"试算失败：{e}")
    _rr = st.session_state.get("mi_result")
    _r = (_rr or {}).get("res") if (
        _rr and _rr.get("fp") == _bytes_fp(up.getvalue())) else None
    if _r is not None and _r.final_beam and _r.final_disp:
        _mymax = max(abs(v.get("My", 0.0)) for v in _r.final_beam.values())
        _dz = min(v for (_n, d), v in _r.final_disp.items() if d == 3) if any(
            d == 3 for (_n, d) in _r.final_disp) else 0.0
        _k = c2.columns(3)
        _k[0].metric("控制弯矩 |My|", f"{_mymax / 1e3:,.0f} kN·m")
        _k[1].metric("成桥挠度", f"{_dz * 1000:.2f} mm")
        _k[2].metric("自由度", str(_r.stats.get("dofs", "—")))
        c2.caption(
            f"试算按模型内容路由至 `{(_rr or {}).get('kind', 'grillage3d')}` 内核，"
            "只算恒载（车道荷载不在 MCT 里），结果不参与本页的校核与组合。")

    # 已保存的导入工程包：帮助确认“原 APDL/MCT 文件如何恢复”，不与参数化工程混用。
    st.markdown("**打开已保存的 MCT / APDL 导入工程**")
    _saved = st.file_uploader(
        "打开已保存的 MCT / APDL 导入工程（显式网格 JSON）",
        type=["json"], key="imported_project_upload")
    if _saved is not None:
        try:
            from imported_project import ImportedProject
            _proj = ImportedProject.loads(_saved.getvalue())
            _im = _proj.model
            st.caption(
                f"来源 {_proj.source_format} · {_proj.source_name or '未记名'} · "
                f"{len(_im.nodes)} 节点 / {len(_im.elements)} 单元 · "
                f"内容 {_proj.content_sha256[:12]}…"
                + (f" · MCT 语义已恢复（{(getattr(_proj, 'mct_semantics', None) or {}).get('status', '')}）"
                   if (getattr(_proj, "mct_semantics", None) or {}).get("status") not in
                   ("", "empty") else ""))
            _sc1, _sc2 = st.columns([1.2, 1.0])
            _sc1.download_button(
                "写出 FEM-Eigen .dat", data=_im.to_dat().encode("utf-8"),
                file_name="imported_project.dat", mime="text/plain",
                key="saved_import_dl_dat")
            if _sc2.button("用本内核试算（恒载静力）", key="saved_import_solve"):
                from solver_3d import detect_kind as _detect_kind
                from solver_3d import solve as _solve
                try:
                    _kind = _detect_kind(_im)
                    st.session_state["imported_saved_result"] = {
                        "fp": _bytes_fp(_saved.getvalue()),
                        "kind": _kind,
                        "res": _solve(_im, kind=_kind, out_dir=str(
                            RUNS_ROOT / "saved_import" / uuid.uuid4().hex)),
                    }
                except Exception as exc:           # noqa: BLE001
                    st.session_state.pop("imported_saved_result", None)
                    st.error(f"试算失败：{exc}")
            _ir = st.session_state.get("imported_saved_result")
            if (_ir and _ir.get("fp") == _bytes_fp(_saved.getvalue())
                    and _ir["res"].final_beam and _ir["res"].final_disp):
                _sr = _ir["res"]
                _mmax = max(abs(v.get("My", 0.0))
                            for v in _sr.final_beam.values())
                st.success(f"复算完成：控制弯矩 |My|={_mmax / 1e3:,.0f} kN·m")
        except Exception as exc:                   # noqa: BLE001
            st.error(f"导入工程读取失败：{exc}")


# ---------------------------------------------------------------- APDL 只读导入


def _apdl_import_block(doc: ModelDoc) -> None:
    """只读导入 ANSYS APDL 建模命令流 → ``ModelSpec3D`` → `.dat` / 试算。

    与 MIDAS 面板并列，但**绝不写回 doc / session doc**：导入别人的模型只是
    "取一条建模路径"，不是替换当前工作模型。有损映射与拒绝边界逐条显示，
    不做任何静默兜底。
    """
    from apdl_io import parse_apdl

    up = st.file_uploader("导入 ANSYS APDL（只读，不覆盖当前模型）",
                          type=["ans", "inp", "txt"], key="apdl_upload")
    if up is None:
        st.caption(
            "支持本程序四个导出器生成的 APDL 子集：BEAM4 / BEAM188 / "
            "LINK180 / LINK10 + "
            "N / FILL / E / EN / MP / R / RMORE / SECDATA / TYPE / MAT / REAL / "
            "D / F / SFBEAM / ACE / CE（约束方程，罚函数实现）。"
            "BEAM3 平面模型、施工阶段、求解控制与 *DO 循环显式拒绝。")
        return

    try:
        text = up.getvalue().decode("utf-8", errors="replace")
        result = parse_apdl(text, source=up.name)
    except Exception as e:                          # noqa: BLE001
        st.error(f"APDL 解析失败：{e}")
        return

    rep, m = result.report, result.model
    st.caption(
        f"{len(m.nodes)} 节点 / {len(m.elements)} 单元 / "
        f"{len(m.materials)} 材料 / {len(m.reals)} 实常数 / "
        f"{len(m.boundaries)} 约束 / {len(m.loads)} 节点力"
        f"　｜　读入 {sum(rep.read.values())} 条 / "
        f"忽略 {sum(rep.ignored.values())} 条 / "
        f"拒绝 {len(rep.rejected)} 条")

    for x in rep.rejected[:5]:
        st.error(x)
    if len(rep.rejected) > 5:
        st.caption(f"…另有 {len(rep.rejected) - 5} 条拒绝项")
    if rep.ignored:
        with st.expander(f"已忽略命令（{sum(rep.ignored.values())} 条："
                         "段控制 / 求解控制，未导入）"):
            for k, v in sorted(rep.ignored.items()):
                st.caption(f"· {k} ×{v}")
    if rep.warnings:
        with st.expander(f"告警（{len(rep.warnings)} 条：能算，但与原模型不完全一致）"):
            for w in rep.warnings:
                st.caption(f"· {w}")

    # LINK 只拉杆靠初应变 ISTRN 表达索力（F=E·A·ISTRN）。把台账列出来，
    # 让使用者一眼核对导入后索力完整保留，而不是笼统告警“失去索语义”。
    if rep.cable_forces:
        with st.expander(f"索力台账（LINK 初应变，{len(rep.cable_forces)} 根："
                         "F=E·A·ISTRN）", expanded=True):
            st.caption("APDL 的 LINK10 只拉杆用初应变表达索力，导入后索力完整保留：")
            for eid, (A, istrn, E, F) in sorted(rep.cable_forces.items()):
                st.caption(
                    f"· 单元 {eid}：A={A:g} m²，ISTRN={istrn:g}，"
                    f"E={E / 1e9:.1f} GPa → F={F / 1e3:,.1f} kN")
            st.caption("有损项仅为「只受拉单向判定」与「W/L0 垂度几何非线性」；"
                       "需要垂度请补 W 走 nonlinear cable_solver。")

    # APDL CE（约束方程）：把 Σcoef·u=b 逐条列出，便于核对罚函数约束是否读对。
    if getattr(m, "ces", None):
        with st.expander(f"约束方程台账（APDL CE，{len(m.ces)} 条：Σcoef·u=b）",
                         expanded=False):
            st.caption("APDL 的 CE 用罚函数实现（PENALTY 默认 1e12），"
                       "结果在罚容差内满足 Σcoef·u=b。")
            for ce in m.ces:
                terms = " + ".join(
                    f"{t.coef:g}·u({t.node},{t.dof})" for t in ce.terms)
                st.caption(f"· CE {ce.id}：{terms} = {ce.constant:g}")

    if not rep.ok:
        st.caption("存在显式拒绝项，未生成可用模型；请按上面原因修正 APDL。")
        return

    _c1, _c2 = st.columns(2)
    _c1.download_button(
        "写出 FEM-Eigen .dat", data=result.to_dat().encode("utf-8"),
        file_name=f"{up.name.rsplit('.', 1)[0]}.dat",
        mime="text/plain", key="apdl_dl_dat")
    try:
        from imported_project import ImportedProject
        _aip = ImportedProject.from_model(
            m, source_format="apdl", source_name=up.name,
            source_bytes=up.getvalue(),
            report={"rejected": list(rep.rejected),
                    "ignored": dict(rep.ignored), "warnings": list(rep.warnings),
                    "read": dict(rep.read)})
        _c1.download_button(
            "保存导入工程 (.json)", data=_aip.to_bytes(),
            file_name=f"{up.name.rsplit('.', 1)[0]}.bridge-import.json",
            mime="application/json", key="apdl_dl_project")
    except Exception as _pe:                       # noqa: BLE001
        _c1.caption(f"导入工程包暂不能保存：{type(_pe).__name__}: {_pe}")
    if _c2.button("用本内核试算（恒载静力）", key="apdl_solve_btn"):
        from solver_3d import detect_kind as _detect_kind
        from solver_3d import solve as _solve

        with st.spinner("导入模型 → 导出 .dat → 调用内核 …"):
            try:
                _kind = _detect_kind(m)
                st.session_state["apdl_result"] = {
                    "fp": _bytes_fp(up.getvalue()),   # 绑定当次上传
                    "kind": _kind,
                    "res": _solve(m, kind=_kind,
                                  out_dir=str(RUNS_ROOT / "apdl_import" / uuid.uuid4().hex)),
                }
            except Exception as e:                  # noqa: BLE001
                st.session_state.pop("apdl_result", None)
                st.error(f"试算失败：{e}")
    _ar = st.session_state.get("apdl_result")
    _r = (_ar or {}).get("res") if (
        _ar and _ar.get("fp") == _bytes_fp(up.getvalue())) else None
    if _r is not None and _r.final_beam and _r.final_disp:
        _mymax = max(abs(v.get("My", 0.0)) for v in _r.final_beam.values())
        _dz = min(v for (_n, d), v in _r.final_disp.items() if d == 3) if any(
            d == 3 for (_n, d) in _r.final_disp) else 0.0
        _k = st.columns(3)
        _k[0].metric("控制弯矩 |My|", f"{_mymax / 1e3:,.0f} kN·m")
        _k[1].metric("成桥挠度", f"{_dz * 1000:.2f} mm")
        _k[2].metric("自由度", str(_r.stats.get("dofs", "—")))
    st.caption("导入模型不覆盖当前 doc；求解控制（重力 / 荷载步 / SOLVE）"
               "未导入，如需请自行施加。")


# ---------------------------------------------------------------- 报告导出


def _opt_block(doc: ModelDoc, res: SolveResult) -> None:
    """减一档索面积，用最小弯曲能重算，并按弯矩和塔偏决定是否采纳。"""
    st.markdown("**一轮优化**")
    st.caption("把拉索面积向安全系数 2.5 收一档（最多减 30%），清掉预先给定的索力，"
               "由求解器按最小弯曲能重算。主梁弯矩或塔顶偏位变差时退回原方案。")
    if st.button("重算一轮", key="r3d_opt_btn"):
        with st.spinner("调整拉索面积并调用 cable_solver …"):
            try:
                from cable_opt import run_opt_round

                _run_dir = (Path(res.dat_path).parent
                            if getattr(res, "dat_path", "") else
                            RUNS_ROOT / uuid.uuid4().hex / doc.kind)
                opt = run_opt_round(doc.model, res, out_dir=str(_run_dir / "opt"))
                st.session_state["r3d_opt"] = {"fp": res.fingerprint, "opt": opt}
            except Exception as e:                  # noqa: BLE001
                st.session_state.pop("r3d_opt", None)
                st.error(f"优化重算失败：{e}")
    cached = st.session_state.get("r3d_opt")
    if not cached or cached.get("fp") != res.fingerprint:
        return
    opt = cached["opt"]
    if opt.get("status") == "accepted":
        st.success(opt.get("reason") or "采纳")
    elif opt.get("status") == "rejected":
        st.warning(opt.get("reason") or "退回原方案")
    else:
        st.info(opt.get("reason") or "本轮不重算")
    rows = opt.get("rows") or []
    if rows:
        st.table({
            "项目": [r[0] for r in rows],
            "基准": [r[1] for r in rows],
            "重算": [r[2] for r in rows],
            "接受条件": [r[3] for r in rows],
        })


def _report_block(doc: ModelDoc, res: SolveResult) -> None:
    """Word / HTML / CSV / PDF 四出口，同一份 Report。

    PDF 单独一步：它依赖本机浏览器。失败时给 warning 并保留另外三个出口，
    而不是让整份报告生成失败、也不假装"四份都好了"。
    """
    st.markdown("**报告与数据导出**")
    st.caption("「索长迭代与成桥态几何闭合」章只对索承体系（斜拉桥 / 悬索桥）"
               "成桥态且内核给出 [LENGTH] 段时出现：展示逐轮收敛、影响矩阵与"
               "下料索长 / 制造线形。紧随其后的「内层 Newton 与共转列式求解」"
               "章展示同一次成桥态里荷载步 / 残差 / 位移增量的逐迭代收敛"
               "（[NEWTON] 段），非线性施工阶段每阶段各一段；两层迭代的控制量"
               "与判据不同，不要混读。线性梁格、桁架、拱桥没有这类迭代，报告"
               "不摆空表；MODE=STATIC 与悬索桥找形走闭式反算，只标注"
               "「本次无迭代」，不伪装成收敛过程。「带约束成桥目标索力优化」"
               "章只在 OPTIMIZE=1 时有过程数据（[OPT] 段）：展示体系守卫三条"
               "判据（索承担桥面恒载、支座不上拔、同跨相邻索力比）的写回前"
               "预估与成桥态实测、逐轮目标下降与逐索 T*，并明确区分线性化"
               "弯矩目标、成桥态实际 max|My| 与无量纲归一化目标三个口径。"
               "守卫拒绝时内核保留原索力、APPLIED=0，逐索表只是过程量，"
               "不能当设计索力；SYSGUARD=0 仅供诊断，只记录不拦截。"
               "OPTIMIZE=0 时只标注「本次未请求优化」，既有索力口径逐位不变。"
               "迭代轮数、残差、误差与"
               "优化收敛率都没有规范合格限值，这三章不据此给出设计合格判定。")
    c1, c2 = st.columns([1.1, 2.2])
    if c1.button("生成报告", key="r3d_report_btn",
                 help="同一份内容同时产出 Word、HTML、CSV 数据包与 PDF 计算书"
                      "（PDF 需本机 Microsoft Edge / Chrome；归档版带页码与"
                      "章节书签；索承体系成桥态另含索长迭代、内层 Newton "
                      "与成桥目标索力优化三个过程章）"):
        with st.spinner("排版报告（表格、插图、结论、PDF 打印）…"):
            try:
                _opt = st.session_state.get("r3d_opt")
                _opt_payload = (_opt.get("opt") if _opt and _opt.get("fp") == res.fingerprint
                                else None)
                _report_dir = _result_dir(res, "report")
                rep = build_document(res, doc.model, project=res.title,
                                     out_dir=_report_dir,
                                     kind_label=KIND_LABELS.get(doc.kind),
                                     opt=_opt_payload,
                                     # 无应力曲率明细：求解期已把内核原文挂在
                                     # 结果上（只有带 K0Y/K0Z 的模型才有）。
                                     # 空串传 None，报告层据此不出该章。
                                     curvature_txt=(res.curvature_txt or None))
                _out = _report_dir
                _stem = f"{doc.kind}_report"
                # 三件套先落盘，PDF 单独打印：一次浏览器失败只降级这一个
                # 出口（pdf_error + st.warning），其余三种照常可下载。
                # 这里的 pdf=False **不是「界面不出 PDF」**，别改成
                # write_all(pdf=True)——那会让 PDF 抛错吞掉整份报告。
                paths = write_all(rep, _out, stem=_stem, pdf=False)
                pdf_error = None
                try:
                    paths["pdf"] = write_pdf(rep, _out / f"{_stem}.pdf")
                except PermissionError:
                    # 目标 PDF 正被阅读器占用：改名写，与三件套的 _put 同口径
                    paths["pdf"] = write_pdf(
                        rep, _out / f"{_stem}_{res.fingerprint}.pdf")
                except PDFExportError as e:
                    pdf_error = str(e)
                st.session_state[SS_REPORT] = {
                    "fingerprint": res.fingerprint, "paths": paths,
                    "pdf_error": pdf_error,
                    "n_blocks": len(rep.blocks)}
            except Exception as e:                  # noqa: BLE001
                st.session_state.pop(SS_REPORT, None)
                st.error(f"报告生成失败：{e}")

    got = st.session_state.get(SS_REPORT)
    if not got:
        c2.caption("报告含：计算概要、工程校核、结果图、模态与自振特性、"
                   "线性屈曲与稳定、荷载组合、承载力计算书、结论与说明、明细表；"
                   "按模型另有「索长迭代与成桥态几何闭合」"
                   "「内层 Newton 与共转列式求解」"
                   "「带约束成桥目标索力优化」「施工阶段索力」"
                   "「施工阶段（分级找形）」「优化建议」「施工监控细则」等条件章。"
                   "数值与界面逐项同源（同一个 SolveResult）。")
        return
    if got["fingerprint"] != res.fingerprint:
        c2.warning("报告是上一次求解的结果，模型已变，请重新生成。")
        return
    if got.get("pdf_error"):
        c2.warning(f"PDF 计算书未生成：{got['pdf_error']}　其余格式照常可下载。")
    names = {"docx": ("Word (.docx)", "application/vnd.openxmlformats-"
                                      "officedocument.wordprocessingml.document"),
             "html": ("HTML (.html)", "text/html"),
             "zip": ("数据表 (.zip)", "application/zip"),
             "pdf": ("PDF 计算书 (.pdf)", "application/pdf")}
    cols = c2.columns(4)
    for i, (fmt, (label, mime)) in enumerate(names.items()):
        p = got["paths"].get(fmt)
        if p is None:
            continue
        p = Path(p)
        if p.exists():
            cols[i].download_button(label, data=p.read_bytes(), file_name=p.name,
                                    mime=mime, key=f"r3d_dl_{fmt}")


# ------------------------------------------------------------ 索承体系共用出口


def _export_block(doc: ModelDoc, res: SolveResult, *, out_dir: str,
                  stem: str, key: str,
                  caption: str | None = None) -> None:
    """三方复核导出（ANSYS / Abaqus / MIDAS）。

    所有三维桥型共用这一段：斜拉桥 / 悬索桥在各自专属出口调用，梁格 / 桁架 /
    拱桥在 `render()` 的通用出口调用（"建模后导出 APDL"）。`out_dir` 与 `stem`
    **必须各给各的**：悬索桥若沿用 `out/cable/export` + `stem="cable"`，两种
    桥型互相覆盖，而且导出的模型在第三方软件里叫 "cable"——打开的人无从
    判断这是哪一座桥、哪一次求解。两个参数必填而非默认，就是为了让调用点
    必须显式表态。

    `key` 是 widget key 前缀：同一次会话里只会有一种桥型渲染，但 key 撞了
    会在切换桥型时留下旧状态（Streamlit 按 key 复用 widget），所以分开。
    `caption` 是未导出时的提示语；不传则用通用文案，索承桥型传专属文案。
    """
    c3, c4 = st.columns([1.2, 2.0])
    if c3.button("导出 ANSYS / Abaqus / MIDAS", key=f"{key}_export_btn"):
        try:
            from export_formats import export_all

            _r = export_all(doc.model, out_dir=out_dir, stem=stem)
            _r["fp"] = _doc_fp(doc)          # 参数变了旧导出即失效
            st.session_state[f"{key}_export"] = _r
        except Exception as e:                      # noqa: BLE001
            st.session_state.pop(f"{key}_export", None)
            st.error(f"导出失败：{e}")
    _ex = st.session_state.get(f"{key}_export")
    if _ex and _ex.get("fp") != _doc_fp(doc):
        _ex = None
        c4.caption("模型参数已修改，先前导出已失效。请重新导出。")
    if _ex:
        _cols = c4.columns(3)
        for _i, (_fmt, _lab) in enumerate((("ansys", "ANSYS (.ans)"),
                                           ("abaqus", "Abaqus (.inp)"),
                                           ("midas", "MIDAS (.mct)"))):
            _ep = Path(_ex["paths"][_fmt])
            if _ep.exists():
                _cols[_i].download_button(_lab, data=_ep.read_bytes(),
                                          file_name=_ep.name,
                                          key=f"{key}_ex_{_fmt}")
        for _w in _ex.get("warnings", [])[:4]:
            st.caption(f"· {_w}")
        st.caption("导出的是同一套节点/单元/实常数；惯矩按「绕哪根轴」同名映射，"
                   "泊松比由 G 反算。三格式均只建模、不含求解控制。"
                   "ANSYS 的 .ans 即 APDL 命令流，可直接由 ANSYS180.exe -b 读入。")
    else:
        c4.caption(caption or "建模后导出 ANSYS APDL (.ans) / Abaqus / MIDAS，"
                              "可在第三方软件里独立建算复核。")


def _inverse_rows(variables: list[Any], x: dict[str, float],
                  base_l0: dict[int, float]) -> list[dict[str, Any]]:
    """把反演解组装成下料表（纯函数：不碰 st，便于离线验证）。

    三种变量写法在这里收口，别在界面里各算一遍：

    - 分组 ``L0`` 相对量：``x`` 是相对改动 → ``L0 = L0⁰·(1+x)``；
    - 分组 ``L0`` 绝对量（``relative=False``）：``L0 = L0⁰ + x``；
    - 逐根 ``L0``：``x`` 本身就是 L0（米）。
    """
    rows: list[dict[str, Any]] = []
    for i, v in enumerate(variables):
        name = getattr(v, "name", "") or f"v{i}"
        if name not in x:
            continue
        if getattr(v, "kind", "L0") != "L0":
            continue                     # 本块只出 L0 下料表
        xv = float(x[name])
        is_group = hasattr(v, "elems")
        elems = list(getattr(v, "elems", [])) if is_group else [int(v.elem)]
        elems = [e for e in elems if e > 0]
        if not elems:
            continue
        b0 = base_l0.get(elems[0])
        if is_group:
            rel = bool(getattr(v, "relative", True))
            if rel:
                l0s = [base_l0[e] * (1.0 + xv) for e in elems]
                pct = 100.0 * xv
            else:
                l0s = [base_l0[e] + xv for e in elems]
                pct = 100.0 * xv / b0 if b0 else 0.0
        else:
            l0s = [xv]
            pct = 100.0 * (xv / b0 - 1.0) if b0 else 0.0
        rows.append(dict(
            组名=name, 索数=len(elems),
            相对改动_pct=round(pct, 6),
            L0_min_m=round(min(l0s), 6), L0_max_m=round(max(l0s), 6),
            索号=",".join(str(e) for e in elems)))
    return rows


def _inverse_block(doc: ModelDoc, res: SolveResult) -> None:
    """无应力状态法反演（opt-in）：以成桥线形目标反算各索下料长度 L0。

    为什么放在求解之后而不是建模层：反演把内核当黑箱，一轮要跑"变量数 + 1"
    次完整施工阶段正演，属于一次性分析、不是建模步骤；结果也不回写模型
    （施工控制要的是一张下料表，不是自动改掉用户填的 L0）。

    只在"斜拉桥 + 施工阶段"上出现：没有 `stages` 就没有 L0 可调，线性求解
    结果里也没有成桥态这个概念。**不宣称**这是规范意义上的成桥优化——
    这里只解"给定目标线形下的无应力索长"这一个反问题。
    """
    model = doc.model
    stages = list(getattr(model, "stages", None) or [])
    kinds = {t.id: t.kind for t in getattr(model, "etypes", [])}
    cables = sorted(int(e.id) for e in model.elements
                    if kinds.get(e.etype) == "CABLE")
    if not stages or len(cables) < 2:
        return

    st.markdown("**无应力状态法反演（opt-in，内核当黑箱）**")
    st.caption(
        "给成桥线形目标，反算各索下料长度 L0。变量按几何自动配对成"
        "对称张拉组（同组索下料长度相同），不逐根猜。"
        "每轮 = 变量数 + 1 次完整施工阶段正演，组数越多越慢；"
        "结果只出下料表，不改模型里的 L0。")

    nm = {int(n.id): n for n in model.nodes}
    em = {int(e.id): e for e in model.elements}

    def _deck_end(e: int) -> int:
        a, b = nm[em[e].n1], nm[em[e].n2]
        return int(a.id) if abs(a.z) <= abs(b.z) else int(b.id)

    ends = {e: _deck_end(e) for e in cables}
    ys = {round(float(n.y), 3) for n in model.nodes if abs(n.z) < 1e-6}
    is_dual = len(ys) > 1

    mode_labels = ["按索面分层（对称张拉组）"] if is_dual else []
    mode_labels += ["按 x 镜像（对称张拉组）", "逐根（不分组）"]

    c1, c2, c3, c4 = st.columns([1.3, 1.3, 1.0, 1.0])
    target_mm = c1.number_input(
        "目标竖向位移 (mm)", value=0.0, step=1.0, format="%.2f",
        key="inv3d_target_mm",
        help="设计线形 = 0；要留预拱就填负值。控制点取每根索的梁端节点。")
    mode = c2.selectbox("变量分组", mode_labels, key="inv3d_mode")
    reg = c3.selectbox("正则 reg", [0.0, 0.01, 0.05, 0.1], index=0,
                       key="inv3d_reg",
                       help="越大越保守：下料改动量更小、残差更大。")
    max_iter = c4.number_input("迭代上限", value=8, min_value=1, max_value=30,
                               step=1, key="inv3d_iter")

    if st.button("反算无应力索长", key="inv3d_run"):
        from unstressed_inverse_3d import (
            Target, Variable, mirror_groups, plane_groups, solve_inverse,
        )

        try:
            if mode.startswith("按索面分层"):
                variables, ginfo = plane_groups(model, cables, tol=0.05)
            elif mode.startswith("按 x 镜像"):
                variables, ginfo = mirror_groups(model, cables, tol=0.05)
            else:
                variables, ginfo = ([Variable(kind="L0", elem=e)
                                     for e in cables], {})
            nodes = sorted({ends[e] for e in cables})
            tg = float(target_mm) * 1e-3
            targets = [Target(kind="DISP", node=n, dof=3, value=tg)
                       for n in nodes]
            with st.spinner(
                    f"反演中：{len(variables)} 个变量 / {len(targets)} 个控制点，"
                    f"上限 {int(max_iter)} 轮 …"):
                r = solve_inverse(
                    model, variables, targets, max_iter=int(max_iter),
                    tol=1e-4, reg=float(reg),
                    out_dir=str(RUNS_ROOT / "inverse" / uuid.uuid4().hex),
                    dat_name="inv3d.dat")
            st.session_state["inv3d_state"] = dict(
                r=r, variables=variables, ginfo=ginfo, fp=res.fingerprint,
                target_mm=float(target_mm), mode=mode,
                n_control=len(nodes))
        except Exception as e:                      # noqa: BLE001
            st.session_state.pop("inv3d_state", None)
            st.error(f"反演失败：{e}")

    state = st.session_state.get("inv3d_state")
    if not state:
        st.caption("点按钮开始；不点不会跑任何迭代。")
        return
    if state.get("fp") != res.fingerprint:
        st.warning("模型或求解结果已变，反演结果来自上一次，已隐藏。请重新反算。")
        return

    # Variable 必须在这里再导入一次：按钮块里的 import 只在该次 rerun 的
    # if 体内绑定，下一次 rerun（button 为 False）执行到这里会 NameError。
    from unstressed_inverse_3d import Variable, read_variable, trace_text

    r = state["r"]
    m1, m2, m3, m4 = st.columns(4)
    # residual_phys 是**逐目标**的原量纲残差列表（位移 m / 索力 N），
    # 不是标量；本块只给位移目标，所以最大值直接读成 mm。
    _rp = [abs(float(v)) for v in (r.get("residual_phys") or [])]
    _rp_max = max(_rp) if _rp else None
    m1.metric("状态", "收敛" if r["converged"] else "未收敛",
              help=r.get("status") or None)
    m2.metric("残差 max", f"{_rp_max * 1e3:.3f} mm" if _rp_max is not None else "—")
    m3.metric("轮数 / 正演", f"{r['iterations']} / {r['n_solve']}")
    m4.metric("秩 / 类型", f"{r['rank']}/{len(r['x'])}", help=r["do_type"])
    st.caption(
        f"变量 {len(state['variables'])} 个、控制点 {state.get('n_control', 0)} 个；"
        f"目标位移 {state.get('target_mm', 0.0):+.2f} mm。"
        "变量多于控制点时给最小范数解（`underdetermined`），"
        "不代表下料长度唯一。")

    if not r["converged"]:
        st.warning(
            "未收敛：下料表不可直接采用。可加大迭代上限、减小 reg，"
            "或把目标位移改成更接近当前成桥态的值。")

    base_l0 = {e: read_variable(model, Variable(kind="L0", elem=e))
               for e in cables}
    rows = _inverse_rows(list(state["variables"]), r["x"], base_l0)
    if not rows:
        st.warning("反演解里没有可成表的 L0 变量（本块只出索的下料表）。")
        return
    st.dataframe(rows, use_container_width=True, hide_index=True)
    csv = _csv_bytes(list(rows[0].keys()), [list(r0.values()) for r0 in rows])
    st.download_button("下载下料表 (.csv)", data=csv,
                       file_name="unstressed_L0.csv", mime="text/csv",
                       key="inv3d_csv")

    gin = state.get("ginfo") or {}
    partial = gin.get("partial") or []
    unmatched = gin.get("unmatched") or []
    if partial or unmatched:
        st.caption(f"几何配对不完整：{len(partial)} 条退化、"
                   f"{len(unmatched)} 根无镜像——这些组按实际成员求解，"
                   f"不强行凑成对称组。")
    with st.expander("反演轨迹（派生记录，不冒充第二套数据源）"):
        st.text(trace_text(r))


def _cable_extras(doc: ModelDoc, res: SolveResult) -> None:
    """斜拉桥：计算书 + 三方导出。数据全部取自 SolveResult。"""
    st.markdown("**详细计算书（7 章，含公式推导）与第三方复核**")
    c1, c2 = st.columns([1.2, 2.0])

    if c1.button("生成详细计算书 (.docx)", key="cb_report_btn"):
        with st.spinner("排版计算书（表格、插图、目录）…"):
            try:
                from report_docx import build_cable_report

                p = dict(doc.params)
                # 文件名带结果指纹：一是"这份计算书对应哪次求解"一目了然，
                # 二是避免覆盖 Word 正打开着的同名文件（实测直接
                # PermissionError，界面上只剩一句"生成失败"）。
                out = build_cable_report(
                    model=doc.model, info=doc.info,
                    res=res.as_legacy_dict(), params=p,
                    out_path=str(_result_dir(res, "report") / f"report_{res.fingerprint}.docx"),
                    project=res.title or "双塔三跨斜拉桥")
                st.session_state["cb_report_path"] = str(out)
            except Exception as e:                  # noqa: BLE001
                st.session_state.pop("cb_report_path", None)
                st.error(f"计算书生成失败：{e}")
    _rp = st.session_state.get("cb_report_path")
    if _rp and Path(_rp).exists():
        c2.download_button(
            "下载计算书 (.docx)", data=Path(_rp).read_bytes(),
            file_name="斜拉桥成桥态计算书.docx",
            mime=("application/vnd.openxmlformats-officedocument"
                  ".wordprocessingml.document"), key="cb_dl_docx")
        c2.caption(f"已生成 {Path(_rp).stat().st_size / 1024:.0f} KB。"
                   "数值全部来自本次求解结果，不含二次力学计算。")
    else:
        c2.caption("计算书内的表格与界面显示逐项一致：同一个 SolveResult。")

    _export_block(doc, res, out_dir=str(_result_dir(res, "export")),
                  stem="cable", key="cb")


def _susp_extras(doc: ModelDoc, res: SolveResult) -> None:
    """悬索桥：计算书 + 三方导出。

    与斜拉桥分开，不是因为排版不同，而是因为**内容不同**：悬索桥要讲的是
    主缆找形（H 由矢高反求，不是人为给定）、两种体系只差边界条件、以及
    平衡边跨这个自锚式独有的几何约束。这些东西塞进斜拉桥那 7 章里会互相
    打架，所以 report_docx 里本来就是两套 `_sec_*`。

    导出段则与斜拉桥共用（`_export_block`）——那里没有力学差异，
    只有目录与文件名的差别。
    """
    st.markdown("**详细计算书（含找形推导、施工阶段与体系校核）与第三方复核**")
    c1, c2 = st.columns([1.2, 2.0])
    if c1.button("生成详细计算书 (.docx)", key="susp_report_btn"):
        with st.spinner("排版计算书（表格、插图、目录）…"):
            try:
                from report_docx import build_suspension_report

                out = build_suspension_report(
                    model=doc.model, info=doc.info, res=res,
                    params=dict(doc.params),
                    out_path=str(_result_dir(res, "report") / f"report_{res.fingerprint}.docx"),
                    project=res.title or res.kind_label,
                    fig_dir=str(_result_dir(res, "report") / f"figs_{res.fingerprint}"))
                st.session_state["susp_report_path"] = str(out)
            except Exception as e:                  # noqa: BLE001
                st.session_state.pop("susp_report_path", None)
                st.error(f"计算书生成失败：{e}")
    _rp = st.session_state.get("susp_report_path")
    if _rp and Path(_rp).exists():
        c2.download_button(
            "下载计算书 (.docx)", data=Path(_rp).read_bytes(),
            file_name="悬索桥成桥态计算书.docx",
            mime=("application/vnd.openxmlformats-officedocument"
                  ".wordprocessingml.document"), key="susp_dl_docx")
        c2.caption(f"已生成 {Path(_rp).stat().st_size / 1024:.0f} KB。")
    else:
        c2.caption("计算书与界面显示同源：主缆/吊索/加劲梁三张表直接取 "
                   "SolveResult，不做二次力学计算。")

    # 悬索桥的导出与斜拉桥共用同一段代码，但目录与文件名分开：
    # out/susp/export/susp.ans，不与 out/cable/export/cable.* 互相覆盖。
    _export_block(doc, res, out_dir=str(_result_dir(res, "export")),
                  stem="susp", key="susp")


# ---------------------------------------------------------------- 主入口


def render(doc: ModelDoc, cfg: dict[str, Any] | None = None) -> None:
    """渲染三维求解区块。调用前 ① ② 已把参数写进 doc.params。"""
    cfg = wc.normalize_config(cfg)
    cap = doc.capability()
    solver_name = "三维内核"
    try:
        from solver_3d import solvers

        # 非线性施工阶段已注册为 stage_nl；它的结果 kind 仍是 grillage3d，
        # 所以不能拿 doc.solver_kind 去查表，否则会显示成线性梁格 exe。
        key = ("stage_nl" if doc.params.get("staged")
               and doc.params.get("nonlinear_stages") else doc.solver_kind)
        spec = solvers().get(key)
        solver_name = spec.exe_name if spec else solver_name
    except Exception:                               # noqa: BLE001
        pass

    st.divider()
    st.subheader(f"③④ 模型与求解 · {KIND_LABELS[doc.kind]}（{DIM_LABELS[doc.dimension]}）")

    if not cap["fem_eigen"]:
        st.warning(
            f"未找到 {KIND_LABELS[doc.kind]}（{DIM_LABELS[doc.dimension]}）对应的三维内核，"
            f"本区块不可用。\n\n"
            f"可用环境变量 `FEM_EIGEN_DIR` 指向内核目录，然后编译对应目标。")
        diag = doc.capability_diagnostics()
        if not diag["ok"]:
            st.error(f"三维能力判定原始失败原因（{diag['stage']}）："
                     f"{diag['error_type']}: {diag['error']}")
        st.text("\n".join(doc.summary()["lines"]))
        return

    # ---- 模型摘要 ----
    st.markdown("**模型**")
    st.text("\n".join(doc.summary()["lines"]))

    hints = doc.hints_3d()
    if hints:
        with st.expander(f"模型校验提示（{len(hints)} 条，不影响求解）"):
            for h in hints[:15]:
                st.caption(f"· {h}")

    # ---- 互导（放在求解之前：导入别人的模型本身就是一条"取模型"的路）----
    # Streamlit >= 1.45 明确禁止 expander 嵌套 expander：_interop_block() 内的
    # c1/c2.expander 若被外层 st.expander 包住会抛
    # StreamlitAPIException("Expanders may not be nested inside other expanders")
    # 并中断整个 script run。外层改用普通 container，保留内层 4 个折叠块、
    # 全部按钮 / 下载 / 试算功能与守卫断言；仅去掉「互导整块可折叠」这一层包装。
    with st.container():
        st.caption("与 MIDAS 互导（.mct）：导出当前模型 / 导入 MIDAS 模型试算")
        _interop_block(doc)
    with st.container():
        st.caption("与 ANSYS APDL 互导（只读）：导入命令流 → FEM-Eigen .dat / 试算")
        _apdl_import_block(doc)

    # ---- 求解 ----
    if doc.params.get("nonlinear_stages") and doc.params.get("staged"):
        # exe 名由上面的注册表给出，这里只说明工况，不再硬编码文件名。
        case = "非线性施工阶段（全量平衡，索力由无应力索长命中）"
    elif cap["nonlinear"]:
        case = "几何非线性成桥态（索垂度 + 索长反算）"
    else:
        case = "线性阶段 + 活载包络"
    st.caption(
        f"求解器：`{solver_name}`　｜　工况：{case}"
        f"　｜　能力自述：{', '.join(k for k, v in cap.items() if v) or '—'}")

    # 阶段 B / P1：默认产出完整状态并发设计值（N/My/Vz 同加载位置），
    # 应力与承载力校核逐并发状态调用；关闭后按旧分量包络上界并明确标注。
    _concurrent3d_on = st.checkbox(
        "按完整状态并发组合验算（默认开启，可关闭）",
        value=True, key="concurrent3d_opt",
        help="调用 action_combinations_3d 产出 JTG 基本/频遇/准永久并发状态，"
             "应力与承载力逐状态验算；无车道或非梁格时如实标 not_defined / "
             "not_supported，不把分量包络角点冒充并发设计值。")
    if st.button(f"求解（{KIND_LABELS[doc.kind]}）", type="primary",
                 key="r3d_solve",
                 disabled=not bool(st.session_state.get("nl_solve_gate", True))):
        with st.spinner("构建模型 → 导出 .dat → 调用内核 …"):
            try:
                _opts = wc.solve_options(cfg)
                _run_dir = RUNS_ROOT / uuid.uuid4().hex / doc.kind
                _res = doc.solve(out_dir=str(_run_dir),
                                 concurrent_3d=_concurrent3d_on, **_opts)
                st.session_state[SS_RESULT] = _res
                st.session_state[SS_WORKBENCH_FP] = wc.dump_config(cfg)
                st.session_state[SS_PARAMS_SHA] = doc.content_sha256
                st.session_state["r3d_concurrent3d"] = _concurrent3d_on
            except Exception as e:                  # noqa: BLE001
                st.session_state.pop(SS_RESULT, None)
                st.session_state.pop(SS_PARAMS_SHA, None)
                st.error(f"求解失败：{e}")
                try:
                    _mf = _run_dir / "run_manifest.json"
                    if _mf.is_file():
                        st.caption(f"本次失败现场：`{_mf}`")
                except Exception:                   # noqa: BLE001
                    pass

    res: SolveResult | None = st.session_state.get(SS_RESULT)
    if res is None:
        st.caption("调好参数后点求解。结果随参数自动过期（按 .dat 文本指纹判定）。")
        return

    # 换过模型类型就不能拿旧结果凑数
    if res.kind != doc.solver_kind:
        st.info(f"当前模型是{KIND_LABELS[doc.kind]}（{DIM_LABELS[doc.dimension]}），"
                f"缓存结果来自{res.kind_label}，已隐藏。请重新求解。")
        return
    if res.is_stale(doc.to_dat()):
        st.warning("模型参数已修改，结果来自上一次求解，已隐藏。请重新点求解。")
        return
    if str(st.session_state.get(SS_PARAMS_SHA, "")) != doc.content_sha256:
        st.warning("模型参数已修改或缺少输入指纹，结果来自上一次求解，已隐藏。请重新点求解。")
        return
    if str(st.session_state.get(SS_WORKBENCH_FP, "")) != wc.dump_config(cfg):
        st.warning("高级输入配置已修改，结果来自上一次求解，已隐藏。请重新点求解。")
        return
    if bool(st.session_state.get("r3d_concurrent3d", False)) != _concurrent3d_on:
        st.warning("并发组合求解开关已修改，结果来自上一次求解，已隐藏。请重新点求解。")
        return
    _expected_opts = dict(wc.solve_options(cfg))
    _lineage = res.lineage_status(expected_analysis_options=_expected_opts)
    if _lineage is not None and not _lineage.get("verified"):
        st.warning("求解器二进制、产物或分析选项与本次运行清单不一致，旧结果已隐藏。"
                   "请重新求解；原清单仍保留在本次运行目录中供核查。")
        return

    # ---- 三方复核导出（ANSYS APDL / Abaqus / MIDAS）--------------------
    # 求解完成后立刻可见：放在指标卡之前，避免用户只看到 FEM-Eigen 的 .dat
    # 而找不到 APDL 入口。索承体系走各自专属出口（保留 cb/susp 的 widget key
    # 与目录），其余桥型（梁格 / 桁架 / 拱桥）统一接通用出口。
    if res.kind not in ("cable_stayed", "suspension"):
        with st.container():
            st.markdown("**三方复核导出（ANSYS APDL / Abaqus / MIDAS）**")
            _export_block(doc, res,
                          out_dir=str(Path(res.dat_path).parent / "export"),
                          stem=doc.kind, key=f"{doc.kind}")

    # ---- 本次生效的专项分析（温度 / 剪切 / 稳定 / CE / κ0 / 徐变 / 优化）----
    # 按 `.dat` 指纹匹配：模型一改这块就不再显示，不会把上一次的说明挂在
    # 这一次的结果上。放在指标卡之前——它解释的是"这次算的是哪个口径"。
    import ui_optins

    ui_optins.render_result_block(doc, res)

    # ---- 指标卡 ----
    # 超过 5 张就换行：梁格现在有 7 张（含组合控制弯矩），一线排 7 列时
    # 每列不足 130 px，"基本组合控制弯矩"会被折成三行。
    _m = res.metrics(doc.model)
    if _m:
        per = 5
        for _s in range(0, len(_m), per):
            _chunk = _m[_s:_s + per]
            _cols = st.columns(per)
            for _c, _mt in zip(_cols, _chunk):
                _c.metric(_mt.label, _mt.value + (f" {_mt.unit}" if _mt.unit else ""))
                if _mt.hint:
                    _c.caption(_mt.hint)

    # ---- 校核 ----
    _checks_block(res, doc.model)

    # ---- 荷载组合（梁格才有；斜拉桥内核不出梁内力）----
    _combination_block(res, doc.model)

    # ---- 命名作用完整状态组合（固定线性单阶段 BEAM 前提；不满足时显式拒绝）----
    from ui_action_combinations import render_panel as _render_action_combos

    _render_action_combos(doc, "3d", state_prefix="ui_ac3d")

    # ---- 三维交互视图（报告里的轴测图出自同一份场景）----
    _scene_block(doc, res)

    # ---- 图（与报告同一批 PNG）----
    _figures_block(doc, res)

    # ---- 表 ----
    _tables_block(
        res, doc.model,
        skip=("combo_coef", "combo_summary", "combo_ultimate")
        + wc.ADVANCED_TABLE_KEYS)

    # ---- P1-UI 专业结果视图（分组高级表，与普通明细表不重复）------------
    ui_workbench.render_advanced_results(doc, res, cfg)

    # ---- 一轮优化（只对斜拉桥成桥态；力学仍由 cable_solver 做）----
    if res.kind == "cable_stayed":
        _opt_block(doc, res)
        _inverse_block(doc, res)

    # ---- 报告导出 ----
    _report_block(doc, res)

    # ---- 索承体系专属出口 ----
    if res.kind == "cable_stayed":
        _cable_extras(doc, res)
    elif res.kind == "suspension":
        _susp_extras(doc, res)

    _bd = res.backend_diagnostics()
    if _bd["fallback"]:
        st.warning(
            f"求解后端已回退：请求 {_bd['requested_backend']}，实际使用 "
            f"{_bd['used_backend']}（{_bd['fallback_reason'] or '未给出原因'}）；"
            f"最大相对残差 {_bd['residual']}，请人工复核精度与收敛口径。")
    with st.expander(f"内核原始输出（{res.solver}）"):
        for d in res.diagnostics:
            st.caption(f"· {d}")
        st.text(f"后端 {_bd['used_backend']}｜回退 {'是' if _bd['fallback'] else '否'}"
                f"｜残差 {_bd['residual']}"
                f"｜运行键 {res.fingerprint}｜{res.dat_path}")
        if res.stdout:
            st.code(res.stdout[-1500:], language="text")
        st.code(res.dat_text[:4000] + ("\n…（已截断）" if len(res.dat_text) > 4000 else ""),
                language="text")
