"""自然语言驱动有限元前处理 · Streamlit 原型（统一 ModelDoc 入口）。

C 方案改造后的界面结构：**一条输入，七种结构，三条内核链路**。

    ① 自然语言输入（单梁 / 拱桥 / 桁架桥 / 梁桥 / 三维梁格 / 斜拉桥）
    ② 参数面板（按当前类型的字段元数据自动渲染）
    ── 二维链路 ──────────────────────────────────────
    ③ 模型（梁：截面图 + 模型图；桥：节点单元简图）
    ④ FEM-Eigen 二维求解与可视化（7 张 SVG）
    ⑤ 施工阶段与规范组合（JTG D60）
    ── 三维链路（ui_3d.py）───────────────────────────
    ③④ 模型与求解（SolveResult：指标卡 / 工程校核 / 图 / 明细表 / 计算书）
    ── 离散机构链路（ui_discrete.py）─────────────────
    ③④ 模型与动力时程（DiscreteResult：时程 / 变速比 / CE 内部状态 / 端口基频）

与改造前的关键差别：
- 界面不持有 ModelSpec / ModelSpec3D / BridgeSpec，只持有 `ModelDoc`；
- "走哪个内核"由 `doc.capability()` 与 `doc.solve()` 自述，
  界面里没有 `if 是梁格 / if 是斜拉桥`；
- 三维结果统一是 `SolveResult`（result_3d.py），界面/Word/CSV 共用一份。

运行：streamlit run app.py
"""

from __future__ import annotations

import base64
import hashlib
import json
import os
import uuid
from pathlib import Path

import matplotlib.pyplot as plt
import streamlit as st

import ai_change_plan as _CP
from artifact_lineage import verify_run_manifest
from llm_parser import LLMConfig, probe
from model_doc import DIM_LABELS, KIND_LABELS, ModelDoc
import ui_workbench
import workbench_config as wc
from viz import (
    draw_bridge_geometry,
    draw_model,
    draw_section_fig,
)

# ---------------------------------------------------------------- FEM-Eigen
try:
    from fem_eigen_export import (
        EXE_RESULT_CANDIDATES,
        EXE_VIZ_CANDIDATES,
        FEM_EIGEN_DIR,
        fem_eigen_available,
        parse_result,
        run_fem_eigen,
    )

    _FEM_EXES = [p for p in (EXE_RESULT_CANDIDATES + EXE_VIZ_CANDIDATES) if p.is_file()]
    FEM_AVAILABLE = fem_eigen_available()
except Exception:          # 模块缺失/路径不存在都不该让界面崩掉
    FEM_EIGEN_DIR = None
    _FEM_EXES = []
    FEM_AVAILABLE = False

SVG_LABELS = {
    "model": "模型图",
    "disp": "位移图",
    "moment": "弯矩图",
    "shear": "剪力图",
    "axial": "轴力图",
    "stress_top": "上缘应力",
    "stress_bottom": "下缘应力",
}


def _svg_key(path: str | Path) -> str:
    """从文件名反推图种。

    文件名是 `<dat_stem>_<key>.svg`，而 key 本身可能含下划线
    （stress_top / stress_bottom），所以不能用 split('_')[-1]，
    必须按键名做**后缀匹配**。
    """
    stem = Path(path).stem
    for key in SVG_LABELS:
        if stem.endswith("_" + key):
            return key
    return stem.split("_")[-1]


def _svg_html(path: str | Path) -> str:
    """SVG 内联为 base64 <img>：Streamlit 不能直接渲染裸 SVG。"""
    b64 = base64.b64encode(Path(path).read_bytes()).decode("ascii")
    return (
        f'<img src="data:image/svg+xml;base64,{b64}" '
        f'style="width:100%;background:#ffffff;border:1px solid #d0d7de;border-radius:6px"/>'
    )


EXAMPLES: list[tuple[str, str]] = [
    ("梁 · 简支钢梁", "一座跨度30米的简支钢梁，矩形截面高1.2米宽0.6米，承受20kN/m均布荷载"),
    ("梁 · 三跨连续", "三跨连续梁总长60米，混凝土箱梁截面高2米宽4米，跨中施加50kN集中力"),
    ("梁 · 两端固支", "两端固支的工字钢梁，跨度12米，截面高0.8米宽0.3米腹板20mm翼缘15mm，均布荷载15kN/m"),
    ("桥 · 拱桥", "跨度100米的下承式拱桥，矢高20米，9对吊杆，桥面承受20kN/m均布荷载"),
    ("桥 · 桁架", "跨度60米桁架桥，8个节间，桁高6米，每个下弦节点100kN"),
    ("三维 · 桁架", "空间桁架桥，跨度60米，8个节间，桁高6米，桥宽10米，桥面恒载100kN/m"),
    ("三维 · 梁格", "三跨连续箱梁，边跨30米中跨50米，梁高2.5米，箱宽12米，逐跨施工"),
    ("三维 · 斜拉桥", "空间单索面斜拉桥，主跨200米，边跨80米，塔高60米，每塔每侧12根索"),
    ("三维 · 地锚式悬索桥",
     "空间单索面地锚式悬索桥，主跨300米，矢跨比1/10，桥面恒载100kN/m"),
    ("三维 · 自锚式悬索桥",
     "空间单索面自锚式悬索桥，主跨300米，矢跨比1/10，桥面恒载100kN/m"),
    ("三维 · 组合体系",
     "斜拉-悬索协作体系桥，主跨1000米，悬索段占50%，塔高1/6主跨，每塔每侧2根斜拉索"),
    ("三维 · 系杆拱",
     "梁拱组合桥，系杆拱自锚，主跨300米，矢高60米，桥面恒载200kN/m，二期60kN/m"),
    ("三维 · 拱梁组合",
     "拱梁组合结构，外部推力，主跨300米，矢高60米，桥面恒载200kN/m，二期60kN/m"),
    ("二维 · 斜拉桥", "双塔三跨斜拉桥，主跨200米，边跨80米，塔高60米，每塔每侧12根索"),
    ("二维 · 地锚式悬索桥",
     "地锚式悬索桥，主跨300米，矢跨比1/10，桥面恒载100kN/m"),
]

KIND_OPTIONS = ["自动识别", "单梁", "拱桥", "桁架桥", "梁桥", "斜拉桥", "悬索桥"]
DIM_OPTIONS = ["自动", "二维", "三维"]


def _run_storage_root() -> Path:
    """作业根目录；部署时可由环境变量隔离到服务专属数据盘。"""
    return Path(os.environ.get("BRIDGESTUDIO_RUN_ROOT", "out"))

st.set_page_config(page_title="NL-FE 前处理原型", layout="wide")
st.title("自然语言驱动有限元前处理 · 原型")
st.caption(
    "一条输入 → 自动识别 桥型（单梁 / 拱桥 / 桁架 / 梁桥 / 斜拉桥 / 悬索桥 /"
    " 七自由度薄壁梁）"
    "× 维度（二维 / 三维）→ 统一 ModelDoc → .dat → FEM-Eigen（2D / 3D 双链路）"
    "求解与出图"
)

# ---------------------------------------------------------------- 侧栏：LLM
st.sidebar.markdown("### LLM 解析设置")
_force_rule = st.sidebar.checkbox(
    "强制使用规则解析（离线）", value=False,
    help="勾选后完全不调用 LLM。适合离线演示或节省额度。"
         "桥梁解析目前本身就是规则实现。",
)

_env_key = os.getenv("DEEPSEEK_API_KEY") or os.getenv("LLM_API_KEY") or ""
_ui_key = st.sidebar.text_input(
    "API Key", value="", type="password",
    placeholder="留空则用环境变量 DEEPSEEK_API_KEY",
    help="只保存在当前会话内存中，不会写入磁盘。",
)
_ui_base = st.sidebar.text_input(
    "Base URL", value=os.getenv("DEEPSEEK_BASE_URL", "https://api.deepseek.com"),
)
_ui_model = st.sidebar.text_input(
    "模型", value=os.getenv("DEEPSEEK_MODEL", "deepseek-chat"),
)

llm_config = None
if not _force_rule:
    _key = _ui_key.strip() or _env_key
    if _key:
        llm_config = LLMConfig(api_key=_key, base_url=_ui_base.strip(),
                               model=_ui_model.strip())
        st.sidebar.success(f"LLM 已启用：{_ui_model.strip()}")
    else:
        st.sidebar.info("未配置 API Key，使用内置规则解析（离线可用）")
else:
    st.sidebar.info("已强制使用规则解析")

if llm_config is not None and st.sidebar.button("测试 LLM 连通性"):
    with st.spinner("连接中…"):
        _ok, _msg = probe(llm_config)
    (st.sidebar.success if _ok else st.sidebar.error)(
        f"{'连通' if _ok else '失败'}：{_msg}")

st.sidebar.markdown("---")
st.sidebar.caption(
    f"FEM-Eigen：{'可用' if FEM_AVAILABLE else '未找到'}\n\n"
    f"`{FEM_EIGEN_DIR if FEM_EIGEN_DIR else '—'}`"
)

# ---------------------------------------------------------------- 会话状态
if "doc" not in st.session_state:
    st.session_state.doc = ModelDoc.from_text(EXAMPLES[0][1])[0]
if "source" not in st.session_state:
    st.session_state.source = "rule"
if "diag" not in st.session_state:
    st.session_state.diag = None
if "doc_version" not in st.session_state:
    # 每次整体替换模型（点示例 / 重新解析 / 增删荷载）就 +1，
    # 让所有带 key 的控件换一批 key。
    # Streamlit 的 widget 状态按 key 持久化——沿用旧 key 会把上一个模型的
    # 数值回填到新模型上（实测过：示例2 的 50kN 被旧模型的 20 顶掉）。
    st.session_state.doc_version = 0


def _load_text(text: str, hint: str, dim_hint: str | None) -> None:
    """解析文本并整体替换当前模型。"""
    try:
        with st.spinner("解析中…"):
            new_doc, source, diag = ModelDoc.from_text(
                text, prev=st.session_state.doc, llm_config=llm_config, hint=hint,
                dim_hint=dim_hint,
            )
    except Exception as e:                       # noqa: BLE001
        # 离散机构在解析阶段就 build（pydantic gt=0 校验），非法参数会在这里
        # 抛 ValidationError；不兜底的话 traceback 直接甩到界面。
        st.error(f"解析失败：{_short_err(e)}。请检查参数是否合法（如刚度/质量须 >0）。")
        return
    st.session_state.doc = new_doc
    st.session_state.source = source
    st.session_state.diag = diag
    st.session_state["capacity2d_cfg"] = str(
        new_doc.design_attributes.get("rebar_2d_json", "") or "")
    st.session_state["design_grade"] = str(
        new_doc.design_attributes.get("grade", "") or "")
    st.session_state.pop("nl_infer_ack", None)   # 换了描述/模型，推断确认须重做
    st.session_state["change_plan"] = getattr(diag, "change_plan", None)
    st.session_state.pop("fe_result", None)      # 模型换了，旧结果作废
    st.session_state.doc_version += 1


def _short_err(e: Exception) -> str:
    """pydantic ValidationError 很长，只取首行给用户看。"""
    msg = str(e).splitlines()[0] if str(e) else type(e).__name__
    return msg[:200]


# ---------------------------------------------------------------- 工程文件
with st.sidebar.expander("工程文件（版本 2）", expanded=False):
    _project_bytes = (json.dumps(st.session_state.doc.to_dict(), ensure_ascii=False,
                                 indent=2, allow_nan=False) + "\n").encode("utf-8")
    st.download_button(
        "保存当前工程 (.json)", data=_project_bytes,
        file_name=f"{st.session_state.doc.kind}_{st.session_state.doc.content_sha256[:8]}.json",
        mime="application/json", key="project_save_v2")
    _project_up = st.file_uploader(
        "打开工程文件", type=["json"], key="project_open_v2",
        help="读取 BridgeStudio 工程模式 v1/v2；内容哈希不一致或单位声明不同会拒绝。")
    if _project_up is not None and st.button("打开并替换当前模型", key="project_apply_v2"):
        try:
            _raw_project = _project_up.getvalue()
            _obj = json.loads(_raw_project.decode("utf-8"))
            _opened = ModelDoc.from_dict(_obj)
            st.session_state.doc = _opened
            st.session_state["capacity2d_cfg"] = str(
                _opened.design_attributes.get("rebar_2d_json", "") or "")
            st.session_state["design_grade"] = str(
                _opened.design_attributes.get("grade", "") or "")
            st.session_state.source = "project"
            st.session_state.diag = None
            for _sk in ("fe_result", "solve2d", "r3d_result", "r3d_figures", "r3d_report"):
                st.session_state.pop(_sk, None)
            st.session_state.doc_version += 1
            st.rerun()
        except Exception as _pe:                   # noqa: BLE001
            st.error(f"工程文件读取失败：{_short_err(_pe)}")


# ---------------------------------------------------------------- ① 输入
st.subheader("① 自然语言输入")

with st.expander("类型纠正（仅识别不准时展开，平时不用管）", expanded=False):
    hint = st.selectbox(
        "结构类型", KIND_OPTIONS, key="kind_hint",
        help="默认「自动识别」即可：按描述里的桥型关键词判断。只有描述没写桥型名"
             "（如只给桁高/塔高/双索面）被误判成单梁时，才手动指定——"
             "指定后完全跳过自动判断，你的选择优先。",
    )

_dim_sel = st.selectbox(
    "维度", DIM_OPTIONS, key="dim_hint",
    help="自动 = 按描述判定（默认二维；出现「三维/空间/梁格/偏载/扭转」等词转三维）。"
         "「双索面」不会生成第二索面。多数桥可简化二维，复杂空间结构选三维。",
)
_dim_hint: str | None = {"二维": "2d", "三维": "3d"}.get(_dim_sel)

# 示例按钮必须在 text_area「之前」：若在 text_area 实例化之后再赋值
# session_state.nl_input，widget 状态会在下一次运行把它覆盖掉。
st.write("示例（点击直接建模；也可改写下方输入框后点「解析并更新模型」）：")
# 示例多到 9 个，排成两行；一行 9 个按钮每个只有几十像素宽，字全被截断。
_clicked = None
_PER_ROW = 5
for _r0 in range(0, len(EXAMPLES), _PER_ROW):
    _ec = st.columns(_PER_ROW)
    for _j, (_label, _txt) in enumerate(EXAMPLES[_r0:_r0 + _PER_ROW]):
        if _ec[_j].button(_label, key=f"ex{_r0 + _j}", use_container_width=True):
            _clicked = _txt

if "nl_input" not in st.session_state:
    st.session_state.nl_input = ""

if _clicked is not None:
    st.session_state.nl_input = _clicked
    _load_text(_clicked, hint, _dim_hint)
    st.rerun()

_nl_text = st.text_area(
    "用中文描述你想建立的结构：", key="nl_input", height=80,
    placeholder="例如：跨度30米的简支钢梁，矩形截面高1.2米宽0.6米，承受20kN/m均布荷载；"
                "或：跨度100米的拱桥，矢高20米，9对吊杆，桥面20kN/m",
)

if st.button("解析并更新模型", type="primary"):
    if _nl_text.strip():
        _load_text(_nl_text.strip(), hint, _dim_hint)
        st.rerun()
    else:
        st.warning("请先输入一句描述。")

# 解析完成后统一取最新 doc（上面的 rerun 会回到这里）
doc: ModelDoc = st.session_state.doc
ver: int = st.session_state.doc_version

_ck = doc.params.get("combo_kind")
if _ck == "STAY_SUSP":
    _kind_label = "斜拉-悬索协作体系"
elif _ck == "BEAM_ARCH":
    _at = str(doc.params.get("arch_type", "TIED")).upper()
    _kind_label = ("梁拱组合（系杆拱自锚）" if _at == "TIED"
                   else "梁拱组合（拱梁外部推力）")
else:
    _kind_label = KIND_LABELS[doc.kind]
st.caption(
    f"识别结果：**{_kind_label}（{DIM_LABELS[doc.dimension]}）**"
    f"　｜　解析来源：**{st.session_state.source}**"
)

_diag = st.session_state.get("diag")
_nl_inferred = bool(_diag is not None and _diag.notes)
if _diag is not None:
    if not _diag.ok:
        st.warning(f"LLM 解析未采用，已回退规则解析。原因：{_diag.error}")
    # 注意：回退时也会有 notes（例如规则路径的单位哨兵提示），
    # 所以这里不能写成 elif，否则回退后的提示会被吞掉。
    if _diag.notes or _diag.raw:
        with st.expander("解析诊断（替你默认了什么）", expanded=bool(_diag.notes)):
            if _diag.notes:
                st.markdown("**以下信息未在描述中给出，已按工程默认值处理（请确认）：**")
                for _n in _diag.notes:
                    st.markdown(f"- {_n}")
            st.checkbox(
                "我已核对上述推断 / 默认字段，确认按此模型求解",
                value=False, key="nl_infer_ack",
                help="桥梁设计中跨径、支承、材料、荷载任一被推断，后续组合"
                     "与验算都会跟着偏；未勾选前所有求解按钮禁用。")
            _plan = st.session_state.get("change_plan")
            if (isinstance(_plan, dict)
                    and st.session_state.get("nl_infer_ack")
                    and _plan.get("adoption", {}).get("status") != "adopted"):
                # C-9：勾选确认即生成可审查采纳记录，正文哈希不变，绑定当前模型指纹
                st.session_state["change_plan"] = _CP.record_adoption(
                    _plan, "adopted", "用户已在解析诊断中逐条核对并勾选确认",
                    result_fingerprint=doc.content_sha256)
                _plan = st.session_state["change_plan"]
            if isinstance(_plan, dict):
                with st.expander("AI 变更方案审查表（字段来源 / 依据 / 影响范围）",
                                 expanded=False):
                    st.markdown(_CP.to_markdown(_plan))
                    st.download_button(
                        "下载审查方案 (.json)",
                        data=(json.dumps(_plan, ensure_ascii=False, indent=2,
                                         allow_nan=False) + "\n").encode("utf-8"),
                        file_name=f"ai_change_plan_{_plan['body_sha256'][:8]}.json",
                        mime="application/json", key="ai_plan_download")
            else:
                st.caption("全部关键字段均从描述中识别。")
            if _diag.raw:
                st.markdown("**LLM 原始输出**")
                st.code(_diag.raw, language="json")
# 推断确认门：解析成功即可求解是 P1 风险，此处强制显式确认后才开放求解。
st.session_state["nl_solve_gate"] = (
    bool(st.session_state.get("nl_infer_ack", False)) if _nl_inferred else True)
if _nl_inferred and not st.session_state["nl_solve_gate"]:
    st.warning("本次建模含推断 / 默认字段：请在上方「解析诊断」中逐条核对并勾选确认后再求解。")

# ---------------------------------------------------------------- ② 参数
st.subheader("② 参数面板（改动即时重算）")
_p = doc.params


def _render_field(col, field: dict, params: dict, prefix: str) -> None:
    """按字段元数据渲染一个控件，并把值写回 params。

    控件类型由元数据决定，四种结构共用这一段代码——这就是把"每类模型写一套
    面板"换成"一份元数据驱动"的收益。
    """
    key = field["key"]
    wkey = f"{prefix}_{key}"
    ftype = field["type"]

    if ftype == "float":
        raw = params.get(key)
        val = float(raw) if raw is not None else float(field.get("default", field["min"]))
        params[key] = col.number_input(
            field["label"], value=val, min_value=float(field["min"]),
            max_value=float(field["max"]), step=float(field["step"]),
            # 默认仍是 %.3f（既有控件逐位不变）；E=2e11 / A=0.01 这类跨
            # 数量级的参数用字段自带的 %.6g，避免显示成 0.000 或长串数字，
            # 用户一碰就静默改口径。
            format=field.get("format", "%.3f"),
            key=wkey, help=field.get("help", ""),
        )
    elif ftype == "int":
        # 和 float 一样支持 `default`：新增的求解控制量（荷载步 / 迭代上限）
        # 若没有默认值就会被顶到 min 上，界面一打开就把 .dat 口径改了。
        raw = params.get(key)
        val = int(raw) if raw is not None else int(field.get("default", field["min"]))
        params[key] = int(col.number_input(
            field["label"], value=val,
            min_value=int(field["min"]), max_value=int(field["max"]),
            step=int(field["step"]), key=wkey,
        ))
    elif ftype == "choice":
        opts = field["choices"]
        fmt = field.get("fmt", {})
        cur = params.get(key)
        idx = opts.index(cur) if cur in opts else 0
        params[key] = col.selectbox(
            field["label"], opts, index=idx, key=wkey,
            format_func=lambda v, _f=fmt: _f.get(v, v),
        )
    elif ftype == "bool":
        # `default` 从这里读：新加的开关（塔柱横梁计自重、拱肋横撑）默认是
        # **开**的，若沿用 `bool(params.get(key, False))` 会被渲染成未勾选，
        # 用户不动就静默关掉了结构构件。没有写 default 的既有布尔字段仍然
        # 得到 False，逐位不变。
        params[key] = col.checkbox(
            field["label"],
            value=bool(params.get(key, field.get("default", False))),
            key=wkey, help=field.get("help", ""))
    elif ftype == "text":
        # 一整组规范参数（分项预应力损失表）用一行 JSON 表达，比铺 22 个
        # number_input 更可读；空串 = 不启用，既有 .dat 口径逐位不变。
        params[key] = col.text_input(
            field["label"],
            value=str(params.get(key, field.get("default", "")) or ""),
            key=wkey, help=field.get("help", ""))


_prefix = f"p{doc.kind}{ver}"
for _row in doc.param_rows():
    _cols = st.columns(len(_row))
    for _col, _f in zip(_cols, _row):
        _render_field(_col, _f, _p, _prefix)

# 离散机构的 rm/rk/rc 三条变速比折线由自然语言描述写入（list 类型无法用
# number_input 编辑）；在参数面板就地只读展示，避免「图上有 rk/rc、面板
# 却看不到」的信息不全。标量刚度/阻尼 k_var/c_var 已在上方控件里。
if doc.kind == "discrete":
    def _vr_text(key: str) -> str:
        pts = _p.get(key) or []
        if len(pts) < 2:
            return "未设（无位移相关变速比）"
        (dlo, rlo), (dhi, rhi) = pts[0], pts[1]
        return f"|u|≤{dlo:g}m→{rlo:g}、≥{dhi:g}m→{rhi:g}"

    st.caption(
        "**位移相关变速比（由自然语言描述写入，此处只读）**：\n"
        f"- **rm**（CE1 辅助质量）：{_vr_text('var_points')}\n"
        f"- **rk**（CE2 变速弹簧）：{_vr_text('var_points_k')}\n"
        f"- **rc**（CE3 变速阻尼）：{_vr_text('var_points_c')}")
    st.caption(
        "r* 为行程放大倍数（无量纲）：从属节点行程 = r × 主节点行程，"
        "反馈力按 r² 折算到主质量。改折线请修改自然语言描述后重新解析；"
        "仅改 rk/rc 刚度阻尼标量时，须已有对应折线才会生成 CE2/CE3。")

# 逐跨张拉是等效荷载法的施工阶段量，不是规范意义上的预应力设计验算。
# 口径必须就地写清，否则用户会把"总损失系数"当成 JTG 3362 的分项损失。
if (doc.builder_key == "beam_bridge" and _p.get("staged")
        and float(_p.get("stage_tension_kN") or 0.0) > 0.0):
    st.caption(
        "逐跨张拉：每个施工阶段给该跨写一条 `*STAGE_PRESTRESS`，内核强制走"
        "等效荷载法（EQUIV）。P 为张拉控制力，有效预加力 Pe = P × loss；"
        "loss 是**总损失系数**（1.0 = 不扣损失），不是 JTG 3362 的摩阻/锚固/"
        "松弛/收缩徐变分项损失。钢束按直线筋 + 端部偏心处理，不做筋-混凝土"
        "协同（TENDON）；填写「曲线钢束线形 JSON」后每跨按梁节点采样为逐节点 "
        "`PROFILE=`，此时标量 e/F 留 0；各阶段按增量累加进成桥态，过程量不构成规范合格判定。")

# 3D 梁格逐跨张拉走的是 *STAGE 行内 PRESTRESS=，与 2D 的 *STAGE_PRESTRESS
# 不是同一个段；口径同样要就地写清，避免把「全宽张拉力」当成每根束的力，
# 或把总损失系数当成规范分项损失。
if (doc.builder_key == "grillage3d" and _p.get("staged")
        and float(_p.get("stage_tension_kN") or 0.0) > 0.0):
    st.caption(
        "3D 梁格逐跨张拉：每个施工阶段给该跨的每条纵梁线各写一条 "
        "`*STAGE ... PRESTRESS=`（等效荷载法）。「逐跨张拉力」是**全宽总量**，"
        "按纵梁线条数均分到各束；有效预加力 Pe = P × loss，loss 是总损失系数"
        "（1.0 = 不扣损失），不是 JTG 3362 的 σl1~σl6 分项损失。矢高 s=0 是"
        "直线筋，s≠0 走曲线筋（跨内上拱）；填写「曲线钢束线形 JSON」后每跨"
        "按梁节点采样为逐节点 `PROFILE=`，此时标量 e/s 留 0。不做筋-混凝土协同、次内力与"
        "截面应力验算，过程量不构成规范合格判定。")

# --- 荷载编辑（仅单梁：桥型的荷载已折进参数里）---
if doc.kind == "beam":
    st.markdown("**荷载**")
    for _i, _ld in enumerate(_p["loads"]):
        _c = st.columns([2, 2, 2, 1])
        _c[0].write(f"荷载{_i + 1}：{'均布' if _ld['type'] == 'udl' else '集中'}")
        _ld["value"] = _c[1].number_input(
            "值", value=float(_ld["value"]), step=1.0,
            key=f"ldv{ver}_{_i}", format="%.2f",
        )
        if _ld["type"] == "point":
            _pos = _ld.get("position")
            _ld["position"] = _c[2].number_input(
                "位置(m)",
                value=float(_pos) if _pos is not None else float(_p["length"]) / 2,
                step=0.5, key=f"ldp{ver}_{_i}", format="%.2f",
            )
        if _c[3].button("删除", key=f"lld{ver}_{_i}"):
            _p["loads"].pop(_i)
            st.session_state.doc_version += 1
            st.rerun()

    _ab1, _ab2, _ab3 = st.columns([1, 1, 2])
    if _ab1.button("＋ 均布 20 kN/m"):
        _p["loads"].append({"type": "udl", "value": 20.0, "start": None,
                            "end": None, "position": None})
        st.session_state.doc_version += 1
        st.rerun()
    if _ab2.button("＋ 跨中集中 50 kN"):
        _p["loads"].append({"type": "point", "value": 50.0, "start": None,
                            "end": None, "position": float(_p["length"]) / 2})
        st.session_state.doc_version += 1
        st.rerun()

    with _ab3:
        st.download_button(
            "下载工程文件 (.json)",
            data=json.dumps(doc.to_dict(), ensure_ascii=False, indent=2),
            file_name=f"{doc.kind}.json", mime="application/json",
            help="参数是纯 JSON：存下来就能原样复现这个模型。",
        )

# --- ②B 高级输入工作台：结构化输入 / JSON 归档 / opt-in 零污染 -----------
# 离散机构没有温度/动力/钢束等桥梁契约，直接给空配置，避免无意义控件。
if doc.kind == "discrete":
    wb_cfg = wc.default_config()
    wb_report = {"applied": [], "notes": [], "errors": []}
else:
    wb_cfg, wb_report = ui_workbench.render_inputs(doc)

# --- ②B-2 专项分析（求解器 opt-in）：温度 / 剪切 / 稳定 / CE / κ0 / 徐变 /
# 索力优化 / 成桥态模式。这些是「内核有、几何参数表达不出来」的开关，
# 面板只摆控件、不碰模型；应用统一在 validate() 重建之后（同 workbench）。
if doc.is_3d and doc.kind != "discrete":
    import optin_spec
    import ui_optins

    oi_cfg = ui_optins.render_inputs(doc)
else:
    oi_cfg = None

# --- 校验：参数问题必须在求解前以中文说清楚 ---
# validate() 内部自行 build 并把 pydantic/几何异常转成中文错误；不要在这里
# 裸调 doc.build()，否则非法参数（如 弹簧刚度 0）会直接把 traceback 甩到界面。
_errs = doc.validate()
if _errs:
    for _e in _errs:
        st.error(_e)
    st.stop()

# validate() 会重建模型；高级配置必须在重建之后应用，否则会被覆盖。
if doc.kind != "discrete" and wb_report.get("errors"):
    for _e in wb_report["errors"]:
        st.error(_e)
    st.stop()
try:
    wb_report = wc.apply_config(doc, wb_cfg)
except Exception as _e:                              # noqa: BLE001
    st.error(f"高级配置应用失败：{_e}")
    st.stop()
if wb_report.get("errors"):
    for _e in wb_report["errors"]:
        st.error(_e)
    st.stop()

# 专项分析必须在 rebuild 之后、求解之前应用：它改的是 `doc.model` 上的求解
# 口径字段（STABILITY / SHEAR3D / *TEMPERATURE / *CE / K0 / *CREEP /
# OPTIMIZE / MODE），而 validate() 会重建模型。应用失败一律禁止求解——
# 不能"带病跑一遍"再让人去结果里猜哪项没生效。
if oi_cfg is not None:
    try:
        _oi_rep = optin_spec.apply_all(doc, oi_cfg)
    except Exception as _e:                            # noqa: BLE001
        st.error(f"专项分析应用失败：{_e}")
        st.stop()
    if _oi_rep.get("errors"):
        for _e in _oi_rep["errors"]:
            st.error(_e)
        st.stop()
    ui_optins.stash(_oi_rep, doc.to_dat())
else:
    _oi_rep = {"applied": [], "notes": [], "errors": []}

_cap = doc.capability()

# 离散机构虽然挂在 3d 维度（3D 节点/dof），但模型与结果都和桥型分叉：
# DiscreteModel 没有 materials/sections，DiscreteResult 没有 metrics()/is_stale()。
# 先按 kind 分流到专用界面，否则 ui_3d 会把 DiscreteModel 送进
# validate_model_3d 触发 AttributeError: 'DiscreteModel' object has no attribute 'materials'。
if doc.kind == "discrete":
    import ui_discrete

    ui_discrete.render(doc)
    st.stop()

# 三维模型：一条独立但**同构**的路径——参数仍是 doc.params，求解仍是
# "导出 .dat → 内核 → 结果"，只是内核换成三维的、结果换成 SolveResult。
# 界面层不再写 if 梁格 / if 斜拉桥，只问 doc.kind 与 capability()。
if doc.is_3d:
    import ui_3d

    ui_3d.render(doc, wb_cfg)
    st.stop()          # 三维走 ui_3d 独立分支，后面的 2D 区块不适用

# ---------------------------------------------------------------- ③ 模型
st.subheader("③ 模型")

# ------------------------------------------------- 建模后：三方复核导出 ---
# 三条导出链输入契约不同，互不冒充：
#   ModelSpec(单梁)    -> export_beam_apdl.py::export_beam_apdl  (.ans)
#   BridgeSpec(2D桥型) -> export_2d_formats.py::export_2d_all   (.ans/.inp/.mct)
#   ModelSpec3D(3D)    -> ui_3d.py::_export_block              (.ans/.inp/.mct)
# 按钮放在模型区最前面，不要藏在 JSON 结构文件之后导致看不到。
try:
    from bridge_spec import BridgeSpec as _BridgeSpec2D
except Exception:                                  # noqa: BLE001
    _BridgeSpec2D = ()
_is_bridge2d = isinstance(doc.model, _BridgeSpec2D) if _BridgeSpec2D else False
_e2a, _e2b = st.columns([1.2, 2.0])
_btn_label = ("导出 ANSYS APDL (.ans) / Abaqus / MIDAS" if _is_bridge2d
              else "导出 ANSYS APDL (.ans)")
if _e2a.button(_btn_label, key="e2d_export_btn"):
    try:
        _export_dir = _run_storage_root() / "exports" / uuid.uuid4().hex
        _export_dir.mkdir(parents=True, exist_ok=False)
        if _is_bridge2d:
            from export_2d_formats import export_2d_all as _export_2d_all
            _r2 = _export_2d_all(
                doc.model, out_dir=str(_export_dir), stem=doc.kind)
            _r2["kind"] = doc.kind
            _r2["fp"] = hashlib.sha256(
                doc.to_dat().encode("ascii", errors="replace")).hexdigest()
            st.session_state["e2d_export"] = _r2
        else:
            from export_beam_apdl import export_beam_apdl as _export_beam_apdl
            _apdl = _export_beam_apdl(
                doc.model, _export_dir / f"{doc.kind}.ans")
            st.session_state["e2d_export"] = {
                "kind": doc.kind,
                "fp": hashlib.sha256(
                    doc.to_dat().encode("ascii", errors="replace")).hexdigest(),
                "paths": {"ansys": str(_apdl)}, "warnings": [],
            }
    except Exception as e:                          # noqa: BLE001
        st.session_state.pop("e2d_export", None)
        st.error(f"导出失败：{e}")
_e2d = st.session_state.get("e2d_export")
if _e2d and _e2d.get("kind") != doc.kind:   # 换桥型后旧结果立即失效，不能再拿旧键取新格式
    _e2d = None
if _e2d:                                     # 参数变了旧导出同样失效（与求解结果同口径）
    try:
        _fp_now = hashlib.sha256(
            doc.to_dat().encode("ascii", errors="replace")).hexdigest()
    except Exception:                                  # noqa: BLE001
        _fp_now = None
    if _e2d.get("fp") != _fp_now:
        _e2d = None
        _e2b.caption("模型参数已修改，先前导出已失效。请重新导出。")
if _e2d:
    _fmts = ((("ansys", "ANSYS (.ans)"), ("abaqus", "Abaqus (.inp)"),
              ("midas", "MIDAS (.mct)")) if _is_bridge2d
             else (("ansys", "ANSYS (.ans)"),))
    _dcols = _e2b.columns(len(_fmts))
    for _i, (_fmt, _lab) in enumerate(_fmts):
        _dp = Path(_e2d["paths"][_fmt])
        if _dp.exists():
            _dcols[_i].download_button(_lab, data=_dp.read_bytes(),
                                       file_name=_dp.name,
                                       key=f"e2d_ex_{_fmt}")
    if _is_bridge2d:
        for _w in _e2d.get("warnings", [])[:4]:
            st.caption(f"· {_w}")
        st.caption("2D 导出只含 x/y 平面、3 个自由度、单一惯矩；"
                   "车道 / 影响线 / 成桥态 / 施工阶段 / 预应力等有损项只登记、不还原。"
                   "ANSYS 的 .ans 即 APDL 命令流。")
    else:
        st.caption("单梁 APDL 与 FEM-Eigen .dat 同源（同一网格与截面口径），"
                   "只含建模命令流，求解控制请按需要在 ANSYS 内添加。")
else:
    _e2b.caption("建模后点左侧按钮导出 ANSYS APDL；桥型还可导出 Abaqus / MIDAS。")
if _cap["matplotlib"]:
    _scol, _mcol = st.columns([1, 3])
    with _scol:
        _fig = draw_section_fig(doc.model)
        st.pyplot(_fig)
        plt.close(_fig)
        from section_lib import section_properties as _section_properties
        _props = _section_properties(doc.model.section)
        st.markdown("**截面属性**")
        st.write(f"面积 A = {_props['A']:.4f} m²")
        st.write(f"惯性矩 I = {_props['I']:.5e} m⁴")
    with _mcol:
        _fig = draw_model(doc.model)
        st.pyplot(_fig)
        plt.close(_fig)
else:
    _fig = draw_bridge_geometry(doc.model)
    st.pyplot(_fig)
    plt.close(_fig)

st.text("\n".join(doc.summary()["lines"]))


# ---------------------------------------------------------------- ④ FEM-Eigen
st.subheader("④ FEM-Eigen 二维求解与可视化")

if not _cap["fem_eigen"]:
    st.warning(
        "未找到 FEM-Eigen 可执行文件，本环节不可用。\n\n"
        f"期望在 `{FEM_EIGEN_DIR}` 下存在 `build/example_mixed.exe` 或 "
        "`build/example_viz.exe`。"
    )
else:
    st.caption(f"求解器：`{_FEM_EXES[0].name}`　｜　目录：`{_FEM_EXES[0].parent}`　"
               f"｜　自重：**{'计入' if _p.get('self_weight') else '不计'}**（在②中切换）")

    _dat_now = doc.to_dat()

    # SVG 编号显示：只影响出图，不改 .dat / .result / 冻结证据。
    _vncol, _vecol = st.columns(2)
    _show_node_no = _vncol.checkbox(
        "图中显示节点编号", value=True, key="viz_node_labels",
        help="模型图/位移图/弯矩图/剪力图/轴力图/应力图统一开关；改后需重新点下方求解。")
    _show_elem_no = _vecol.checkbox(
        "图中显示单元编号（E 前缀）", value=False, key="viz_elem_labels",
        help="默认关闭。单元号用蓝色 E+编号 标在单元中点，与黑色节点号区分。")
    _viz_fp = f"{int(_show_node_no)}{int(_show_elem_no)}"

    if st.button("导出 .dat 并调用 FEM-Eigen 求解", type="primary",
                 disabled=not bool(st.session_state.get("nl_solve_gate", True))):
        # 每次点击使用独立作业目录；Streamlit 会话共享进程和工作目录，
        # 固定文件名会让并发求解互相覆盖。
        _outdir = _run_storage_root() / "gui_runs" / uuid.uuid4().hex
        _outdir.mkdir(parents=True, exist_ok=False)
        _dat_path = _outdir / "gui_model.dat"
        _dat_path.write_text(_dat_now, encoding="utf-8")
        with st.spinner("FEM-Eigen 求解中…"):
            try:
                _info = run_fem_eigen(_dat_path, workdir=_outdir,
                                      show_node_labels=_show_node_no,
                                      show_elem_labels=_show_elem_no)
                st.session_state.fe_result = {
                    "dat_text": _dat_now,
                    "params_sha256": doc.content_sha256,
                    "dat_path": str(_dat_path),
                    "viz_fp": _viz_fp,
                    "result": str(_info["result"]) if _info["result"] else None,
                    "svgs": [str(x) for x in _info["svgs"]],
                    "stdout": _info["stdout"],
                    "ok": _info["ok"],
                    "status": _info.get("status", "unknown"),
                    "solve_status": _info.get("solve_status", "unknown"),
                    "workdir": str(_info.get("workdir", _outdir)),
                    "manifest": str(_info["manifest"]) if _info.get("manifest") else None,
                }
            except Exception as _e:
                st.session_state.fe_result = None
                st.error(f"FEM-Eigen 求解失败：{_e}")

    _fr = st.session_state.get("fe_result")
    _lineage_bad = False
    if _fr and _fr.get("ok") and _fr.get("manifest"):
        _lineage_bad = not verify_run_manifest(_fr["manifest"])[0]
    # 旧缓存没有 viz_fp，按默认「显示节点号、不显示单元号」(10) 处理。
    _stale = bool(_fr) and (_fr.get("dat_text") != _dat_now
                           or str(_fr.get("params_sha256", "")) != doc.content_sha256
                           or _fr.get("viz_fp", "10") != _viz_fp
                           or _lineage_bad)

    if _fr and _stale:
        st.warning("模型参数、编号显示选项或求解器/产物已变化，下方结果来自上一次求解，"
                   "已隐藏。请重新点上方按钮。")

    if _fr and not _stale and not _fr["ok"]:
        st.error(f"FEM-Eigen 求解未完成（{_fr.get('solve_status', 'unknown')}），"
                 "本次没有采用任何结果，请查看下方日志。")
        st.code(_fr["stdout"][-2000:] or "（无输出）", language="text")

    if _fr and not _stale and _fr["ok"]:
        # --- FEM-Eigen 单内核结果（已移除 anastruct 草算交叉比对）---
        try:
            _rr = parse_result(_fr["result"]) if _fr["result"] else None
            if _rr:
                _v_fem = min((n["v"] for n in _rr["nodes"].values()), default=0.0)
                _m_fem = max((max(abs(e["M1"]), abs(e["M2"]))
                              for e in _rr["elements"].values()), default=0.0)
                _r_fem = sum(v["value"] for v in _rr["reactions"].values()
                             if v["dof"] == 2)
                _c1, _c2, _c3, _c4 = st.columns(4)
                # 竖向位移向下为负：指标卡显示幅值，措辞说明方向，避免负号误读。
                _c1.metric("最大挠度（向下）", f"{abs(_v_fem) * 1000:.3f} mm")
                _c2.metric("最大弯矩", f"{_m_fem / 1000:.2f} kN·m")
                _c3.metric("支反力合计", f"{_r_fem / 1000:.2f} kN")
                _c4.metric("单元数", f"{len(_rr['elements'])}")
                st.caption("结果来自 FEM-Eigen 单内核；anastruct 草算与交叉比对已移除。")
        except Exception as _e:
            st.warning(f"结果解析失败（SVG 仍可用）：{_e}")

        # --- SVG ---
        st.markdown("**FEM-Eigen 生成的可视化**")
        if _fr["svgs"]:
            _named = [(SVG_LABELS.get(_svg_key(x), _svg_key(x)), x) for x in _fr["svgs"]]
            _named.sort(key=lambda t: list(SVG_LABELS).index(_svg_key(t[1]))
                        if _svg_key(t[1]) in SVG_LABELS else 99)
            _tabs = st.tabs([lab for lab, _ in _named])
            for _tab, (_lab, _f) in zip(_tabs, _named):
                with _tab:
                    st.markdown(_svg_html(_f), unsafe_allow_html=True)
                    st.caption(Path(_f).name)
        else:
            st.info("本次未生成 SVG（可能只跑了数值求解器）。")

        with st.expander("查看导出的 .dat（FEM-Eigen new format）"):
            st.code(_fr["dat_text"], language="text")
            st.code(_fr["stdout"][-1500:] or "（无输出）", language="text")

# ---------------------------------------------------------------- ⑤ 施工阶段 + 规范组合
# 档二：二维桥型的施工阶段正装 + 车道活载 + JTG D60 组合（solve_2d 链）。
# 只有桥型（非单梁）才进这里；三维桥走 ui_3d 的 SolveResult，不经过本段。
if doc.kind != "beam" and _cap.get("solve2d"):
    st.subheader("⑤ 施工阶段与规范组合（JTG D60）")
    st.caption(
        "二维施工正装（`example_stage.exe`）→ 成桥态累计内力 + 车道活载"
        "完整状态影响线（`example_influence.exe --live-state-influence`）→ "
        "**默认并发设计组合**（同一车辆位置的完整 N/My/Vz，γ_G 不利 1.2 / "
        "有利 1.0，γ_Q 含冲击 1.4）。下方旧组合表仅作**分量包络上界**对照："
        "各分量最不利值不保证来自同一车辆位置，不得作为并发设计值。"
    )
    if not (doc.params.get("staged") or doc.params.get("lane")):
        st.info("当前模型未开「逐跨施工」或「车道活载」，组合只有恒载项。可在②中勾选。")

    # 2D 自振 / 屈曲是 opt-in 求解选项（不是模型参数，不进 .dat）：
    # 只读 example_modal.exe 写出的 .modal.txt，缺 exe / 缺段如实写明。
    _modal2d_on = st.checkbox(
        "同时输出 2D 自振频率与线性屈曲（需 example_modal.exe，默认关闭）",
        value=False, key="modal2d_opt",
        help="不重算 K/M；默认只给频率与 λ。若要周期 T / 振型 / 两向参与质量，"
             "另勾下方「2D 模态明细」；内核没写出的字段一律不补。"
             "缺 exe 或缺段只在结果里写中文说明，不影响静力与活载。")
    if not _cap.get("modal2d"):
        st.caption("未编译 example_modal.exe；勾选也只会得到中文「做不了」说明。")
    # 第二层 opt-in：必须叠在 2D 自振开关之上，不单独跑内核。
    _modal2d_detail_on = False
    if _modal2d_on:
        _modal2d_detail_on = st.checkbox(
            "同时输出 2D 模态明细：周期 T / X·Y 两向参与质量 / 节点振型（默认关闭）",
            value=False, key="modal2ddetail_opt",
            help="给 example_modal.exe 追加 --modal-detail，由 FE 内核写出 "
                 "[MODAL2D] 段；Python 只解析、不现算 T、不重算 K/M。"
                 "BASIS=xy：2D 没有出平面自由度，Z 向参与质量不存在（不是 0），"
                 "θz 只作振型展示、不设参与质量。")
    else:
        st.caption("2D 模态明细需先勾选上方「2D 自振频率与线性屈曲」。")

    # 阶段 B（2026-12-24 放行）：2D 截面应力验算与 Mu / Vu 承载力改为默认
    # 开启（仍可手动关闭），与审核「二维默认打开应力与承载力」一致；两章均
    # 消费并发 EffectState，缺 grade/kind/AW/板厚或配筋时整章中文拒绝、不补零。
    # 求解选项仍只由 app.py 传入，ModelDoc.solve / solve_2d 的签名默认值保持
    # False，冻结归档回归的命令行与 .dat / .result 逐位不变。
    _strength2d_on = st.checkbox(
        "同时输出 2D 截面应力验算（默认开启，可关闭）",
        value=True, key="strength2d_opt",
        help="只从成桥态内力与 JTG D60 并发组合取值，不解析内核「单元应力」段。"
             "需模型显式给出材料等级 grade、构件类型 kind、腹板面积 AW"
             "与钢材板厚；缺任一项会在结果里整章写明原因，不补零。")
    if not _cap.get("strength2d"):
        st.caption("2D 求解链不可用；勾选也只会得到中文「做不了」说明。")

    # 2D 分项预应力损失明细（第十次 opt-in）：参数显式挂在 BridgeSpec，
    # 不进 DEFAULTS / FIELDS；doc.build() 每次 rerun 会重建 model，故此处重挂。
    # 留空 / 非法 JSON 一律中文说明，不静默兜底、不猜参数、不补零。
    _loss2d_on = st.checkbox(
        "同时输出 2D 分项预应力损失明细（默认关闭，需填参数）",
        value=False, key="loss2ddetail_opt",
        help="[PRESTRESSLOSS2D] 段由 FE 内核写出，Python 只解析、不重算 σl1~σl6。"
             "非阶段段里不设 STAGE 占位；默认 σl3/σl5/σl6 不进 σpe 与 Pe，"
             "JSON 可显式 final_effective=true（FINAL=1）计入最终有效比。"
             "参数留空只会得到中文「不做」说明，不补零。")
    _loss2d_cfg = ""
    if _loss2d_on:
        _loss2d_cfg = st.text_area(
            "2D 分项损失参数 JSON（loss 表 + tendon 束；留空 = 不启用）",
            value="", key="loss2d_cfg", height=130,
            help="格式：{\"loss\": {22 键参数表}, \"tendon\": "
                 "{\"elems\": [1,2,3,4], \"P\": 1500000, \"F\": 0.2}}。"
                 "loss 可加 final_effective:true；阶段束配合 stage_evolve:true "
                 "（需 final_effective:true、c2d:1 与阶段 TIME>0）启用 2D 龄期演化；"
                 "loss 对应 JTG 3362 §6.2 的 *PRESTRESS_LOSS 表；tendon 是"
                 "非阶段 *PRESTRESS 束，elems / P 必须显式给出。两者都会写进"
                 " .dat，默认留空时一个字节不多写。")
    _tendon_profile_on = False
    _tendon_profile_obj = None
    _tendon_profile_text = ""
    _tendon_profile_auto_loss = False
    if (_loss2d_on and hasattr(doc.model, "prestress_losses")
            and hasattr(doc.model, "nodes")):
        _tendon_profile_on = st.checkbox(
            "使用分段控制点束线（首版 LINE / PARABOLA，覆盖 E1/E2/F）",
            value=False, key="tendon_profile2d_on",
            help="e 为相对梁形心的竖向偏心，向上为正；sag 是该段中点相对"
                 "两端弦线的附加偏心，向上为正。里程 s 为沿 ELEM 梁链累计长度。")
        if _tendon_profile_on:
            try:
                import pandas as pd
                from tendon_profile import TendonProfile, preview_figure

                _xs = [float(n.x) for n in doc.model.nodes]
                _span = (max(_xs) - min(_xs)) if len(_xs) >= 2 else 30.0
                _half_h = 0.5 * float(next((float(r.H)
                    for r in getattr(doc.model, "elem_types", [])
                    if float(getattr(r, "H", 0.0) or 0.0) > 0.0), 1.0))
                _e_low = -max(0.1, 0.75 * _half_h)
                _seed = pd.DataFrame([
                    {"s": 0.0, "e": _e_low, "shape": "PARABOLA", "sag": 0.0},
                    {"s": _span / 2.0, "e": 0.0, "shape": "PARABOLA", "sag": 0.0},
                    {"s": _span, "e": _e_low, "shape": "PARABOLA", "sag": 0.0},
                ])
                _edited = st.data_editor(
                    _seed, key="tendon_profile2d_editor", num_rows="dynamic",
                    column_config={
                        "s": st.column_config.NumberColumn("里程 s (m)", format="%.3f"),
                        "e": st.column_config.NumberColumn("偏心 e (m，上正)", format="%.3f"),
                        "shape": st.column_config.SelectboxColumn(
                            "曲线段（由前一点到本点）", options=["PARABOLA", "LINE"]),
                        "sag": st.column_config.NumberColumn("附加矢高 sag (m，上正)", format="%.3f"),
                    })
                _tendon_profile_obj = TendonProfile.from_rows(
                    _edited.to_dict("records"), id=1, name="界面控制点束")
                _tendon_profile_text = json.dumps(
                    _tendon_profile_obj.to_dict(), ensure_ascii=False, sort_keys=True)
                st.caption("预览仅用于核对线形；求解时取每个梁节点里程处的偏心，"
                           "当前不在梁单元内部自动追加独立筋节点。")
                _fig = preview_figure(_tendon_profile_obj, title="束线预览")
                st.pyplot(_fig, clear_figure=True)
                _geo = _tendon_profile_obj.loss_geometry()
                _kink_note = (
                    f"控制点折角 {int(_geo['kink_count'])} 处（已计入累计转角）"
                    if int(_geo["kink_count"]) > 0 else "控制点切线连续")
                st.caption(
                    f"束线几何（张拉端起点→远端）：总弧长 l={_geo['l']:.3f} m，"
                    f"累计转角 θ={_geo['theta']:.4f} rad（{_geo['theta_deg']:.2f}°）；"
                    f"{_kink_note}。")
                _tendon_profile_auto_loss = st.checkbox(
                    "用束线几何覆盖损失表 THETA / X / L（保留其余损失参数）",
                    value=False, key="tendon_profile2d_auto_loss",
                    help="勾选后按当前控制点束线计算：theta=张拉端到远端的累计绝对"
                         "切线转角（含控制点折角，rad），x=真实曲线弧长（默认全长截面，"
                         "σl1 最大、保守），l=束线总弧长；MU/K/DELTA_L/SIGMA_CON 等仍"
                         "按上方 loss JSON 原值。不勾选时保留 JSON 中手填的 THETA/X/L。")
            except Exception as _tpe:              # noqa: BLE001
                _tendon_profile_obj = None
                st.error(f"束线控制点无效：{_tpe}")
    _loss2d_supported = hasattr(doc.model, "prestress_losses")
    _stage_lossref2d_on = False
    _stage_prestress2d = [
        ps for st in (getattr(doc.model, "stages", None) or [])
        for ps in (getattr(st, "prestresses", None) or [])
    ]
    if _loss2d_on and _loss2d_supported and _stage_prestress2d:
        _stage_lossref2d_on = st.checkbox(
            "将分项损失表同时应用到逐跨施工阶段束（LOSSREF=1）",
            value=False, key="stage_lossref2d_on",
            help="把上方同一张 *PRESTRESS_LOSS 表挂到每个已有阶段束，按 "
                 "σpe/σcon 替代总损失系数；需同时勾选下方「2D 阶段分项预应力"
                 "损失明细」查看阶段表。仅对已开启逐跨施工且张拉力 > 0 的模型"
                 "出现；默认不勾，既有 .dat 与结果不变。")
    if _loss2d_supported:
        # build() 每次 rerun 重建 model，清空后再按本次控件值重挂。
        doc.model.prestress_losses = {}
        doc.model.prestresses = []
    if _loss2d_on and not _loss2d_supported:
        st.info("当前模型不是 BridgeSpec，2D 分项损失明细不可用；"
                "本次只给中文「不做」说明。")
    elif _loss2d_on and not (_loss2d_cfg or "").strip():
        st.info("未填 2D 分项损失参数；本次求解只给中文「不做」说明，不补零。")
    elif _loss2d_on:
        try:
            from bridge_spec import Prestress2D, PrestressLoss2D

            _cfg = json.loads(_loss2d_cfg)
            if (not isinstance(_cfg, dict)
                    or not isinstance(_cfg.get("loss"), dict)
                    or not isinstance(_cfg.get("tendon"), dict)):
                raise ValueError("JSON 必须含 loss 与 tendon 两个对象")
            _tendon = Prestress2D(**_cfg["tendon"])
            _tendon.loss_ref = 1
            _loss_obj = PrestressLoss2D(**_cfg["loss"])
            if _tendon_profile_on:
                if _tendon_profile_obj is None:
                    raise ValueError("束线控制点表尚未通过校验")
                from tendon_profile import (apply_geometry_to_loss,
                                            apply_to_tendon)
                apply_to_tendon(_tendon_profile_obj, _tendon, doc.model)
                if _tendon_profile_auto_loss:
                    apply_geometry_to_loss(_tendon_profile_obj, _loss_obj)
            doc.model.prestress_losses = {1: _loss_obj}
            doc.model.prestresses = [_tendon]
            if _stage_lossref2d_on:
                for _st in (getattr(doc.model, "stages", None) or []):
                    for _ps in (getattr(_st, "prestresses", None) or []):
                        _ps.loss_ref = 1
                        _ps.loss = 1.0
            _loss_errs = [e for e in doc.model.validate_model()
                          if "PRESTRESS" in e]
            if _loss_errs:
                raise ValueError("；".join(_loss_errs))
        except Exception as _le:
            doc.model.prestress_losses = {}
            doc.model.prestresses = []
            st.error(f"2D 分项损失参数无效：{_le}")

    # 2D 阶段预应力明细（opt-in）：与上面的非阶段损失严格隔离，两个开关
    # 各自触发 example_stage.exe 的独立结果段，默认关闭时命令行/产物不变。
    _stage_loss2d_on = st.checkbox(
        "同时输出 2D 阶段分项预应力损失明细（默认关闭，需阶段 LOSSREF 束）",
        value=False, key="stage_loss2ddetail_opt",
        help="只对带施工阶段且阶段束引用 *PRESTRESS_LOSS 表（*STAGE_PRESTRESS ... "
             "LOSSREF=）的模型追加 --stage-loss-detail，读取 BASIS=2d_stage 段；"
             "可在上方 2D 分项损失面板勾选「应用到逐跨施工阶段束」写入 "
             "LOSSREF=1。Python 只解析 σl1~σl6/σpe，不重算、不补零。"
             "与非阶段损失表不同文件。")
    _stage_force2d_on = st.checkbox(
        "同时输出 2D 阶段有效预加力明细（默认关闭，需阶段预应力）",
        value=False, key="stage_force2ddetail_opt",
        help="对带施工阶段预应力的模型追加 --stage-prestress-force，读取 "
             "[PRESTRESSFORCE2D]（STAGE<n> P<id> PE=P·loss）；Python 只解析、"
             "不反推索力、不补零；若阶段束填有 Ap/Ep/fpk 还会派生 2D PSC "
             "应力/伸长量信息表。与阶段损失段不同文件，可同时开启。")

    # 2D 内层 Newton 逐迭代过程量（第十一次 opt-in）：不需要新模型参数，
    # 但必须模型本身显式声明 *ANALYSIS TYPE=NONLINEAR；线性模型只给中文
    # 「不做」，绝不为了出表而把分析类型偷偷改成非线性。
    _newton2d_on = st.checkbox(
        "同时输出 2D 内层 Newton 逐迭代过程量（默认关闭，需 NONLINEAR 模型）",
        value=False, key="newton2ddetail_opt",
        help="[NEWTON2D] 段由 FE 内核留痕写出，Python 只解析、不重算 "
             "K·ΔU=R。2D 没有 REFACT、没有 TOLF/TOLD 拆分、没有阶段占位；"
             "第十三次起 [LENGTH2D] 平面索长闭合、第十四次起 [OPT2D] 平面"
             "索力优化都由各自单独开关接入（2D 独立段）；[OPT]（3D 三层迭代 "
             "+ 体系守卫）那一层仍没有对应力学；本开关只覆盖内层 Newton。"
             "线性模型只会得到中文「不做」说明。")

    # 2D 承载力 Mu / Vu（第十二次 opt-in，纯 BS 侧）：配筋是
    # Python-only 契约，不写进 .dat、不进 DEFAULTS / FIELDS；doc.build()
    # 每次 rerun 重建 model，故先清空再按本次控件值重挂，绝不猜配筋。
    _design_grade = st.text_input(
        "材料牌号覆盖（留空沿用模型内 grade，随工程文件保存）",
        value=str(st.session_state.doc.design_attributes.get("grade", "") or ""),
        key="design_grade",
        help="例如 C40 或 Q345qD；显式给出后写入工程文件 design_attributes.grade，"
             "不猜牌号，覆盖 ElemTypeDef.grade 与材料 grade。")
    if st.session_state.doc.design_attributes.get("grade", "") != _design_grade.strip():
        st.session_state.doc.design_attributes["grade"] = _design_grade.strip()
        st.session_state.doc.build()

    _capacity2d_on = st.checkbox(
        "同时输出 2D 正截面抗弯 / 斜截面抗剪承载力 Mu、Vu（默认开启，需填配筋）",
        value=True, key="capacity2d_opt",
        help="只走 flex 链：优先逐完整并发状态调用 section_strength.check_capacity，"
             "缺并发状态时回退旧分量包络并标明「分量包络上界」。"
             "压弯 / 轴压由下面独立的「2D 压弯 / 轴压」勾选框负责"
             "（需活载轴力包络与 l0，仍默认关闭）。"
             "参数留空或模型无混凝土 grade 时整章中文拒绝，不补零。")
    _capacity2d_cfg = ""
    if _capacity2d_on:
        _capacity2d_cfg = st.text_area(
            "2D 配筋 JSON（按实常数类型 id 给 RebarSpec2D；留空 = 不启用）",
            value=str(st.session_state.doc.design_attributes.get("rebar_2d_json", "") or ""),
            key="capacity2d_cfg", height=150,
            help='格式：{"1": {"h": 2000, "b": 300, "As": 4000, '
                 '"bf": 1200, "hf": 200, "as_": 60, "Asp": 0, '
                 '"asp": 40, "Asv": 200, "sv": 150, '
                 '"grade_rebar": "HRB400", "grade_stirrup": "HRB400"}}。'
                 '尺寸 mm、面积 mm²，几何与配筋全部必填；不写进 .dat。'
                 '裂缝宽度另需可选字段 bar_diameter（mm）、cover（mm）、'
                 'rebar_surface（ribbed/plain/epoxy）、exposure_class（I~VII）、'
                 'member_type（beam/slab），缺 d/c 则裂缝章整章拒绝。')
    _crack2d_on = st.checkbox(
        "同时输出 JTG 3362 §6.4 RC / B 类 PSC 受弯最大裂缝宽度（默认开启，需填钢筋直径 d 与保护层 c）",
        value=True, key="crack2d_opt",
        help="RC 按作用频遇组合并发设计状态算 σss，准永久组合算长期系数 C2；"
             "B 类 PSC 按 §6.4.4-11 用 N_p0/e_p/M_p2，需 RebarSpec2D.psc_crack "
             "显式给 Ap/Ep/Np0/ep/prestress_type，M_p2 取自同批 psc_secondary_2d "
             "或显式 Mp2；缺任一项整章中文拒绝、不补零，不以 RC 公式替代 PSC。")
    _anticrack2d_on = st.checkbox(
        "同时输出 JTG 3362 §6.3.1 正截面抗裂验算（全预应力 / A 类 / B 类，opt-in，默认关闭）",
        value=False, key="anticrack2d_opt",
        help="全预应力按工艺取 σ_st−0.85σ_pc≤0（预制）/ 0.80σ_pc（分段浇筑或砂浆"
             "接缝）；A 类同时判频遇 σ_st−σ_pc≤0.7f_tk 与准永久 σ_lt−σ_pc≤0；"
             "B 类按 §6.3.1 第 1 款 3) 判结构自重作用下受拉边缘不消压 "
             "σ_G1−σ_pc≤0，M_G1 由本程序自动真跑仅结构自重单独工况取得"
             "（非阶段、只计 *GRAVITY + 材料 DENS/ADDMASS 自动自重，不含 "
             "*SELF_WEIGHT 二期/附加自重与预应力）。需 RebarSpec2D.psc_crack 显式"
             "给 Np0/e_p0_mm/crack_class（全预应力另需 fabrication），全预应力/"
             "A 类另需同批频遇/准永久并发状态；缺任一项整章中文拒绝、不补零。")
    _shearcrack2d_on = st.checkbox(
        "同时输出 JTG 3362 §6.3.1 第 2 款 / §6.3.3 斜截面抗裂验算（σ_tp，opt-in，默认关闭）",
        value=False, key="shearcrack2d_opt",
        help="全预应力预制 ≤0.6f_tk、现场浇筑 ≤0.4f_tk；A/B 类预制 ≤0.7f_tk、"
             "现场浇筑 ≤0.5f_tk。主拉应力 σ_tp 由 σ_cx=σ_pc+M_s·y0/I0、显式 σ_cy "
             "与 τ=V_s·S0/(b·I0)−τ_bend 逐频遇并发状态计算取包络。需 "
             "psc_crack[\"oblique\"] 显式给 b_mm/S0_mm3/I0_mm4/y0_mm/sigma_cy_MPa/"
             "tau_bend_MPa/site_type；缺任一项整章中文拒绝、不补零。")
    _requested_checks = [name for flag, name in (
        (_strength2d_on, "截面应力"),
        (_capacity2d_on, "抗弯/抗剪承载力"),
        (_crack2d_on, "裂缝宽度"),
        (_anticrack2d_on, "正截面抗裂"),
        (_shearcrack2d_on, "斜截面抗裂"),
    ) if flag]
    if _requested_checks:
        st.caption("本次求解自动请求的 2D 设计验算："
                   + "、".join(_requested_checks)
                   + "。缺配筋、钢筋直径或保护层时对应章整章拒绝，不补零。")
    _psc2d_on = st.checkbox(
        "分离 TENDON 协同主/次弯矩 M_p2（opt-in，默认关闭，真跑仅预应力工况）",
        value=False, key="psc2d_opt",
        help="仅 2D 非阶段 METHOD=TENDON 模型适用：清空外荷载后真跑同一内核，"
             "按 M_p2=M_r−M_1 逐梁端分离次弯矩；METHOD=EQUIV 与阶段束拒绝。")
    _fatigue_on = st.checkbox(
        "计算 JTG D60 §4.3.7 疲劳荷载应力幅（opt-in，默认关闭，需 RC / PSC 配筋契约）",
        value=False, key="fatigue_opt",
        help="模型 I 为等效车道荷载 0.3q/0.7p（去冲击），模型 II 双车、模型 III 单车；"
             "RC 受弯 Δσs=ΔM/(0.87As·h0)；模型含预应力束时按 crack_class 分流："
             "全预应力 / A 类走未裂截面线弹性 Δσp=(Ep/Ec)·ΔM·|e_p0|/I0（另列混凝土"
             "边缘 Δσc=ΔM/W0），需 psc_crack 显式给 Ep/Ec/I0_mm4/e_p0_mm；"
             "B 类（或缺省）走开裂截面 Δσ=ΔM/[(Ap+As)z]，需 psc_crack（Ap/Np0/ep）"
             "与同批 psc_secondary 或显式 Mp2；缺参整章拒绝。JTG 3362-2018 未设"
             "混凝土疲劳验算专章，未给许用应力幅时只输出应力幅、不作规范合格判定。")
    _fatigue_model_on = None
    _fatigue_limit_on = None
    if _fatigue_on:
        _fatigue_model_on = st.selectbox(
            "疲劳荷载计算模型（JTG D60-2015 §4.3.7）",
            ["I", "II", "III"], key="fatigue_model_opt",
            help="模型 I 对应无限寿命等效车道荷载；模型 I 不满足时按模型 II 双车；"
                 "桥面系构件用模型 III 单车。")
        _fatigue_limit_in = st.number_input(
            "受拉钢筋 / 预应力筋许用应力幅 Δσ（MPa，0 = 不限值，仅算应力幅）",
            min_value=0.0, value=0.0, step=10.0, key="fatigue_limit_opt")
        _fatigue_limit_on = float(_fatigue_limit_in) if _fatigue_limit_in > 0.0 else None
    _cap2d_supported = hasattr(doc.model, "elem_types")
    if _cap2d_supported:
        for _t2 in doc.model.elem_types:
            if hasattr(_t2, "rebar"):
                _t2.rebar = None
    if _capacity2d_on and not _cap2d_supported:
        st.info("当前模型不是 BridgeSpec，2D 承载力不可用；"
                "本次只给中文「不做」说明。")
    elif _capacity2d_on and not (_capacity2d_cfg or "").strip():
        st.info("未填 2D 配筋参数；本次求解只给中文「不做」说明，不补零。")
    elif _capacity2d_on:
        try:
            from bridge_spec import RebarSpec2D

            _cfg2 = json.loads(_capacity2d_cfg)
            if not isinstance(_cfg2, dict):
                raise ValueError("JSON 必须是 {实常数类型 id: RebarSpec2D} 对象")
            _by_id2 = {int(t.id): t for t in doc.model.elem_types}
            for _k2, _v2 in _cfg2.items():
                _tid2 = int(_k2)
                if _tid2 not in _by_id2:
                    raise ValueError(f"实常数类型 {_tid2} 不存在")
                if not isinstance(_v2, dict):
                    raise ValueError(f"类型 {_tid2} 的配筋必须是对象")
                _by_id2[_tid2].rebar = RebarSpec2D(**_v2)
            doc.design_attributes["rebar_2d_json"] = _capacity2d_cfg
            _cap2d_errs = [e for e in doc.model.validate_model()
                           if "RebarSpec2D" in e]
            if _cap2d_errs:
                raise ValueError("；".join(_cap2d_errs))
        except Exception as _ce:
            for _t2 in doc.model.elem_types:
                if hasattr(_t2, "rebar"):
                    _t2.rebar = None
            st.error(f"2D 配筋参数无效：{_ce}")

    # 2D .dat 紧凑写法（第十七次 opt-in，纯文本层 / FE 内核零改动）：
    # 连续等距节点写 *FILL、规则单元写 *DO，内核 preprocess 展开后与逐行版
    # 是同一个模型；每个宏先过可逆性自检，压不动就逐行。默认关闭时写盘
    # .dat / .result / 默认 HTML 逐位不变，单梁 spec_to_dat 本轮不覆盖。
    _compact2d_on = st.checkbox(
        "2D .dat 用紧凑写法（*FILL / *DO，默认关闭）",
        value=False, key="compact2ddat_opt",
        help="只改文本层：节点有规律递增时写 *FILL 首末点，单元按编号"
             "规律写 *DO I … *ENDDO，由 FE 内核 preprocess 原样展开。"
             "不做力学近似、不改求解结果；每个宏都先自检展开后与逐行版"
             "逐字段相同，0→10 m 分 3 段这类会漂移的段自动退回逐行。"
             "勾选后写盘 .dat、结果指纹与下方下载内容都是紧凑版。")

    # 2D 压弯 / 轴压（第十六次 opt-in，纯 BS 侧独立口径层）：复用上面
    # capacity_2d 勾选框里填的同一份 RebarSpec2D（含必填 l0），不另建
    # 第二套配筋控件；缺活载轴力包络或 l0 时整章中文拒绝，不摆空表。
    _axial2d_on = st.checkbox(
        "同时输出 2D 偏心受压（压弯）/ 轴心受压承载力（默认关闭，需填配筋与 l0）",
        value=False, key="axialcapacity2d_opt",
        help="复用上方 2D 配筋 JSON（RebarSpec2D.l0 必填、单位 mm），"
             "效应直接取内核已算出的活载轴力包络 NMin/NMax，按同一"
             "(单元, 端) 配对枚举角点；不修改 12 角点应力口径。"
             "无车道活载轴力包络或未填 l0 时整章中文拒绝，不静默兜底。")

    # 2D 平面索长闭合 [LENGTH2D]（第十三次 opt-in，FE 内核新造力学）：
    # 目标索力 T* 必须由用户显式给出，程序不猜、不改分析类型、不偷写段。
    # 契约挂上后 to_dat() 才会写 *CABLE_LENGTH2D，默认路径逐位不变。
    _length2d_on = st.checkbox(
        "同时输出 2D 平面索长闭合过程量（默认关闭，需填逐索目标索力 T*）",
        value=False, key="length2ddetail_opt",
        help="[LENGTH2D] 段由 FE 内核新造的 2D 力学写出（无垂度线性杆 + "
             "中心有限差分 Jacobian + LM），Python 只解析、不重算。"
             "需模型显式挂 BridgeSpec.length_2d；[OPT]（3D 三层迭代 + 体系"
             "守卫）那一层仍不做、不造占位，第十四次另立的 [OPT2D] 平面"
             "索力优化是独立 2D 段、由单独开关接入。留空或目标单元不是 "
             "CABLE 时只给中文「不做」说明，不补零。")
    _length2d_cfg = ""
    if _length2d_on:
        _length2d_cfg = st.text_area(
            "2D 索长闭合 JSON（目标索力 T*，单位 N；留空 = 不启用）",
            value="", key="length2d_cfg", height=110,
            help='格式：{"targets": {"<CABLE 单元号>": 1000000.0}, '
                 '"tol_t": 1e-6, "max_iter": 20}。'
                 '目标索力 T* 受拉为正、必须 > 0。只有显式填写才在 .dat '
                 '写 *CABLE_LENGTH2D，默认 .dat 逐位不变。')
    if hasattr(doc.model, "length_2d"):
        doc.model.length_2d = None   # 每次 rerun 先清空，绝不沿用上次契约
    if _length2d_on and not (_length2d_cfg or "").strip():
        st.info("未填 2D 索长闭合目标索力；本次求解只给中文「不做」说明，"
                "不猜 T*、不补零。")
    elif _length2d_on and not hasattr(doc.model, "length_2d"):
        st.info("当前模型不是 BridgeSpec，2D 索长闭合不可用；"
                "本次只给中文「不做」说明。")
    elif _length2d_on:
        try:
            from bridge_spec import LengthSpec2D

            _lcfg = json.loads(_length2d_cfg)
            if not isinstance(_lcfg, dict):
                raise ValueError("JSON 必须是对象")
            _tg = _lcfg.get("targets")
            if not isinstance(_tg, dict) or not _tg:
                raise ValueError("targets 必须是非空的 {单元号: T*} 对象")
            _tg2 = {int(k): float(v) for k, v in _tg.items()}
            doc.model.length_2d = LengthSpec2D(
                targets=_tg2,
                tol_t=float(_lcfg.get("tol_t", 1e-6)),
                max_iter=int(_lcfg.get("max_iter", 20)))
            _lgerrs = [e for e in doc.model.validate_model()
                       if "2D 索长闭合" in e]
            if _lgerrs:
                raise ValueError("；".join(_lgerrs))
        except Exception as _le:
            doc.model.length_2d = None
            st.error(f"2D 索长闭合契约无效：{_le}")

    # 2D 平面索力优化 [OPT2D]（第十四次 opt-in，FE 内核新造力学）：
    # 索力箱 TMIN/TMAX、逐 CABLE 初始名义索力 T0、登记 BEAM 端弯矩都必须
    # 由用户显式给出，程序不猜、不改分析类型、不偷写段。契约挂上后
    # to_dat() 才会写 *CABLE_OPT2D，默认路径逐位不变。
    _opt2d_on = st.checkbox(
        "同时输出 2D 平面索力优化过程量（默认关闭，需填显式索力箱与梁端弯矩登记）",
        value=False, key="opt2ddetail_opt",
        help="[OPT2D] 段由 FE 内核新造的 2D 力学写出（MINMAXM + 显式索力箱 + "
             "中心有限差分 Jacobian + IRLS + 投影梯度），Python 只解析、不重算。"
             "需模型显式挂 BridgeSpec.opt_2d；min max|M| 只针对用户显式登记的 "
             "BEAM 端弯矩，不自动识别主梁。不是 3D 的 J=M·D 闭式影响矩阵，"
             "也不等于 3D [OPT]→[LENGTH]→[NEWTON] 三层迭代。留空或 TMIN/TMAX "
             "不合法时只给中文「不做」说明，不补零、不猜参数。")
    _opt2d_cfg = ""
    if _opt2d_on:
        _opt2d_cfg = st.text_area(
            "2D 索力优化 JSON（索力箱 + 逐索 T0 + 登记梁端；留空 = 不启用）",
            value="", key="opt2d_cfg", height=130,
            help='格式：{"t_min": 200000.0, "t_max": 1500000.0, '
                 '"targets": {"<CABLE 单元号>": 1000000.0}, '
                 '"moments": [[<BEAM 单元号>, <端号 1|2>]], '
                 '"tol": 1e-7, "max_iter": 120, "irls": 4, '
                 '"round_tol": 1e-5}。'
                 'TMIN/TMAX 必须显式给且 0 < TMIN < TMAX；T0 受拉为正、>0。'
                 '只有显式填写才在 .dat 写 *CABLE_OPT2D，默认 .dat 逐位不变。')
    if hasattr(doc.model, "opt_2d"):
        doc.model.opt_2d = None   # 每次 rerun 先清空，绝不沿用上次契约
    if _opt2d_on and not (_opt2d_cfg or "").strip():
        st.info("未填 2D 索力优化契约；本次求解只给中文「不做」说明，"
                "不猜索力箱 / T0 / 登记端、不补零。")
    elif _opt2d_on and not hasattr(doc.model, "opt_2d"):
        st.info("当前模型不是 BridgeSpec，2D 索力优化不可用；"
                "本次只给中文「不做」说明。")
    elif _opt2d_on:
        try:
            from bridge_spec import OptSpec2D

            _ocfg = json.loads(_opt2d_cfg)
            if not isinstance(_ocfg, dict):
                raise ValueError("JSON 必须是对象")
            if "t_min" not in _ocfg or "t_max" not in _ocfg:
                raise ValueError("必须显式给出 t_min / t_max（0 < TMIN < TMAX）")
            _otg = _ocfg.get("targets")
            if not isinstance(_otg, dict) or not _otg:
                raise ValueError("targets 必须是非空的 {CABLE 单元号: T0} 对象")
            _om = _ocfg.get("moments")
            if not isinstance(_om, list) or not _om:
                raise ValueError("moments 必须是非空的 [[BEAM 单元号, 端号]] 列表")
            _otg2 = {int(k): float(v) for k, v in _otg.items()}
            _om2 = [(int(p[0]), int(p[1])) for p in _om]
            doc.model.opt_2d = OptSpec2D(
                targets=_otg2, moments=_om2,
                t_min=float(_ocfg["t_min"]), t_max=float(_ocfg["t_max"]),
                tol=float(_ocfg.get("tol", 1e-7)),
                max_iter=int(_ocfg.get("max_iter", 120)),
                irls=int(_ocfg.get("irls", 4)),
                round_tol=float(_ocfg.get("round_tol", 1e-5)))
            _operrs = [e for e in doc.model.validate_model()
                       if "2D 索力优化" in e]
            if _operrs:
                raise ValueError("；".join(_operrs))
        except Exception as _oe:
            doc.model.opt_2d = None
            st.warning(f"2D 索力优化契约无效：{_oe}")
    _dat_now_2d = doc.to_dat()
    if st.button("运行施工阶段 + 规范组合求解", type="primary",
                 disabled=not bool(st.session_state.get("nl_solve_gate", True))):
        _outdir = _run_storage_root() / "gui_2d_runs" / uuid.uuid4().hex
        _outdir.mkdir(parents=True, exist_ok=False)
        with st.spinner("二维施工阶段 + 车道活载求解中…"):
            try:
                _res2d = doc.solve(out_dir=_outdir, dat_name="gui_2d.dat",
                                   modal_2d=_modal2d_on,
                                   strength_2d=_strength2d_on,
                                   modal_2d_detail=_modal2d_detail_on,
                                   loss_2d_detail=_loss2d_on,
                                   stage_loss_2d_detail=_stage_loss2d_on,
                                   stage_force_2d_detail=_stage_force2d_on,
                                   newton_2d_detail=_newton2d_on,
                                   capacity_2d=_capacity2d_on,
                                   axial_capacity_2d=_axial2d_on,
                                   length_2d_detail=_length2d_on,
                                   opt_2d_detail=_opt2d_on,
                                   compact_2d_dat=_compact2d_on,
                                   diagram_tables=wc.solve_options(wb_cfg)["diagram_tables"],
                                   loss_profile_detail=bool(
                                       wc.solve_options(wb_cfg).get(
                                           "loss_profile_detail", False)),
                                   fatigue_model=_fatigue_model_on,
                                   fatigue_allowable_MPa=_fatigue_limit_on,
                                   crack_width_2d=_crack2d_on,
                                   crack_resistance_2d=_anticrack2d_on,
                                   shear_crack_2d=_shearcrack2d_on,
                                   psc_secondary_2d=_psc2d_on)
                st.session_state.solve2d = {"dat_text": _dat_now_2d,
                                            "params_sha256": doc.content_sha256,
                                            "workbench_cfg": wc.dump_config(wb_cfg),
                                            "workdir": str(_outdir),
                                            "modal2d": _modal2d_on,
                                            "modal2ddetail": _modal2d_detail_on,
                                            "strength2d": _strength2d_on,
                                            "loss2ddetail": _loss2d_on,
                                            "loss2dcfg": _loss2d_cfg,
                                            "stagelossref2d": _stage_lossref2d_on,
                                            "stageloss2ddetail": _stage_loss2d_on,
                                            "stageforce2ddetail": _stage_force2d_on,
                                            "profile2d": _tendon_profile_text,
                                            "profile2dautoloss": _tendon_profile_auto_loss,
                                            "newton2ddetail": _newton2d_on,
                                            "capacity2d": _capacity2d_on,
                                            "capacity2dcfg": _capacity2d_cfg,
                                            "crack2d": _crack2d_on,
                                            "anticrack2d": _anticrack2d_on,
                                            "shearcrack2d": _shearcrack2d_on,
                                            "psc2d": _psc2d_on,
                                            "fatigue_model": _fatigue_model_on,
                                            "fatigue_limit": _fatigue_limit_on,
                                            "axialcapacity2d": _axial2d_on,
                                            "length2ddetail": _length2d_on,
                                            "length2dcfg": _length2d_cfg,
                                            "opt2ddetail": _opt2d_on,
                                            "opt2dcfg": _opt2d_cfg,
                                            "compact2ddat": _compact2d_on,
                                            "res": _res2d}
            except Exception as _e:
                st.session_state.solve2d = None
                st.error(f"二维求解失败：{_e}")

    _s2d = st.session_state.get("solve2d")
    _s2d_lineage_bad = False
    if _s2d:
        _l2 = _s2d["res"].lineage_status()
        _s2d_lineage_bad = bool(_l2 and not _l2.get("verified"))
    if _s2d and (_s2d.get("dat_text") != _dat_now_2d
                 or str(_s2d.get("params_sha256", "")) != doc.content_sha256
                 or _s2d_lineage_bad
                 or str(_s2d.get("workbench_cfg", "")) != wc.dump_config(wb_cfg)
                 or bool(_s2d.get("modal2d", False)) != _modal2d_on
                 or bool(_s2d.get("modal2ddetail", False)) != _modal2d_detail_on
                 or bool(_s2d.get("strength2d", False)) != _strength2d_on
                 or bool(_s2d.get("loss2ddetail", False)) != _loss2d_on
                 or str(_s2d.get("loss2dcfg", "")) != _loss2d_cfg
                 or bool(_s2d.get("stagelossref2d", False)) != _stage_lossref2d_on
                 or bool(_s2d.get("stageloss2ddetail", False)) != _stage_loss2d_on
                 or bool(_s2d.get("stageforce2ddetail", False)) != _stage_force2d_on
                 or str(_s2d.get("profile2d", "")) != _tendon_profile_text
                 or bool(_s2d.get("profile2dautoloss", False)) != _tendon_profile_auto_loss
                 or bool(_s2d.get("newton2ddetail", False)) != _newton2d_on
                 or bool(_s2d.get("capacity2d", False)) != _capacity2d_on
                 or str(_s2d.get("capacity2dcfg", "")) != _capacity2d_cfg
                 or bool(_s2d.get("axialcapacity2d", False)) != _axial2d_on
                 or bool(_s2d.get("length2ddetail", False)) != _length2d_on
                 or str(_s2d.get("length2dcfg", "")) != _length2d_cfg
                 or bool(_s2d.get("opt2ddetail", False)) != _opt2d_on
                 or str(_s2d.get("opt2dcfg", "")) != _opt2d_cfg
                 or str(_s2d.get("fatigue_model", "")) != str(_fatigue_model_on or "")
                 or _s2d.get("fatigue_limit") != _fatigue_limit_on
                 or bool(_s2d.get("anticrack2d", False)) != _anticrack2d_on
                 or bool(_s2d.get("shearcrack2d", False)) != _shearcrack2d_on
                 or bool(_s2d.get("compact2ddat", False)) != _compact2d_on):
        st.warning("模型参数、求解开关或求解器/产物已变化，下方结果来自上一次求解，"
                   "已隐藏。请重新点上方按钮。")
        _s2d = None
    if _s2d:
        _r2d = _s2d["res"]
        _w = _r2d.max_vertical_deflection()
        _env_m = max((v.get("Mmax", 0.0) for v in _r2d.beam.values()), default=0.0)
        _c1, _c2, _c3, _c4 = st.columns(4)
        _c1.metric("成桥态最大挠度", f"{_w[1] * 1000:.2f} mm" if _w else "—")
        _c2.metric("施工阶段最大弯矩", f"{_env_m / 1e3:.1f} kN·m")
        _c3.metric("单元数", f"{_r2d.stats.get('elements', 0)}")
        _c4.metric("施工阶段数", f"{_r2d.stats.get('stages_solved', _r2d.stats.get('stages', 0))}")
        st.caption(f"内核：`{_r2d.solver}`")

        # 第十七次：写盘喂内核的 .dat 可直接下载 / 预览。默认逐行；勾选
        # 紧凑写法后 res.dat_text 就是 *FILL / *DO 版，指纹按它计算。
        _dat_show = str(getattr(_r2d, "dat_text", "") or "")
        if _dat_show:
            st.download_button(
                "下载本次写盘的 .dat", data=_dat_show.encode("utf-8"),
                file_name="gui_2d.dat", mime="text/plain",
                key="dat2d_download",
                help="默认逐行写出；勾选上方「紧凑写法」后规则节点/单元改为 "
                     "*FILL / *DO，由内核 preprocess 展开，模型与逐行版等价。")
            with st.expander("查看本次写盘的 .dat（FEM-Eigen new format）"):
                st.code(_dat_show[:20000], language="text")

        _cc = getattr(_r2d, "concurrent_combos", None) or {}
        if _cc.get("status") == "ok":
            st.markdown("**默认并发设计组合（同一车辆位置，γ_G 不利 1.2 / 有利 1.0）**")
            _sum_rows = []
            for _r in _cc.get("rules", []):
                _rk = str(_r["key"])
                _vals = [v[_rk] for v in _cc["sections"].values() if _rk in v]
                if not _vals:
                    continue
                _my = max(max(abs(v["max"]["My"]), abs(v["min"]["My"]))
                          for v in _vals)
                _n = max(max(abs(v["max"]["N"]), abs(v["min"]["N"]))
                         for v in _vals)
                _vz = max(max(abs(v["max"]["Vz"]), abs(v["min"]["Vz"]))
                          for v in _vals)
                _expr = ("1.2/1.0·S_G + 1.4·S_Q" if _rk == "ultimate"
                         else "S_G + 0.7·S_Q" if _rk == "frequent"
                         else "S_G + 0.4·S_Q")
                _sum_rows.append([_r["name"], _expr,
                                  f"{_my/1e3:,.0f}", f"{_n/1e3:,.0f}",
                                  f"{_vz/1e3:,.0f}"])
            if _sum_rows:
                st.markdown(
                    "| 组合 | 表达式 | 控制 \\|My\\| (kN·m) | 控制 \\|N\\| (kN) | "
                    "控制 \\|Vz\\| (kN) |\n|---|---|---|---|---|\n"
                    + "\n".join("| " + " | ".join(str(x) for x in _r) + " |"
                                for _r in _sum_rows))
            st.caption(str(_cc.get("note", "")))
            _cc_tables = _r2d.concurrent_combo_tables()
            if _cc_tables:
                with st.expander("逐截面并发设计内力明细（N / My / Vz）"):
                    for _tb in _cc_tables.values():
                        st.markdown(f"**{_tb['title']}**")
                        st.markdown(
                            "| " + " | ".join(_tb["headers"]) + " |\n|"
                            + "---|" * len(_tb["headers"]) + "\n"
                            + "\n".join("| " + " | ".join(str(x) for x in _r) + " |"
                                        for _r in _tb["rows"]))
                        st.caption(_tb["note"])
        elif _cc.get("status") in ("unavailable", "no_lanes", "no_common_sections"):
            st.caption(str(_cc.get("note", "")))

        _combos = _r2d.combinations()
        if _combos:
            _rows = []
            for _c in _combos:
                _my = _c.worst("My")
                _n = _c.worst("N")
                _mycell = "—" if _my is None else f"{_my[1]/1e3:,.0f}（单元 {_my[0][0]}·{_my[0][1]}）"
                _ncell = "—" if _n is None else f"{_n[1]/1e3:,.0f}"
                _rows.append([_c.spec.name, _c.spec.expr, _mycell, _ncell,
                              "含活载" if _c.has_live else "仅恒载"])
            st.caption("分量包络上界（非同一车辆位置的并发设计值）")
            st.markdown(
                "| 组合 | 表达式 | 控制弯矩 My (kN·m) | 控制轴力 N (kN) | 活载 |\n"
                "|---|---|---|---|---|\n"
                + "\n".join(f"| {r[0]} | {r[1]} | {r[2]} | {r[3]} | {r[4]} |"
                            for r in _rows))
        else:
            st.info("成桥态内力为空，无法组合（内核未产出）。")
        # 命名作用完整状态组合：复用既有 action_combinations_2d 工程链，
        # 当前模型作永久基准；不满足固定线性非阶段前提时由引擎中文拒绝。
        from ui_action_combinations import render_panel as _render_action_combos

        _render_action_combos(doc, "2d", state_prefix="ui_ac2d")
        if _modal2d_on:
            from modal_2d import status_text

            _m2 = getattr(_r2d, "modal", None) or {}
            _mt = getattr(_r2d, "modal_tables", lambda: {})()
            st.markdown("**2D 自振特性与线性屈曲**")
            for _t in _mt.values():
                st.markdown(
                    "| " + " | ".join(_t["headers"]) + " |\n|"
                    + "---|" * len(_t["headers"]) + "\n"
                    + "\n".join("| " + " | ".join(r) + " |" for r in _t["rows"]))
                st.caption(_t["note"])
            if _m2.get("status") != "ok" or "buckling_table" not in _mt:
                st.warning(status_text(_m2))
            _c2 = _m2.get("consistency") or {}
            if _c2.get("status") == "mismatch":
                st.error(str(_c2.get("note", "")))
            elif _c2.get("note"):
                st.caption(str(_c2["note"]))
            if _modal2d_detail_on:
                from modal_2d import detail_status_text

                _d2 = _m2.get("detail") or {"status": "no_detail_section"}
                if _d2.get("status") != "ok":
                    st.warning(detail_status_text(_d2))
                else:
                    st.caption(detail_status_text(_d2))
        if _strength2d_on:
            from strength_2d import capacity_note_for
            from strength_2d import status_text as strength_status_text

            _s2 = getattr(_r2d, "strength", None) or {}
            _st = getattr(_r2d, "strength_tables", lambda: {})()
            st.markdown("**2D 截面应力验算**")
            for _t in _st.values():
                st.markdown(
                    "| " + " | ".join(_t["headers"]) + " |\n|"
                    + "---|" * len(_t["headers"]) + "\n"
                    + "\n".join("| " + " | ".join(r) + " |" for r in _t["rows"]))
                st.caption(_t["note"])
            if _s2.get("status") != "ok" or not _st:
                st.warning(strength_status_text(_s2))
            st.caption(capacity_note_for(getattr(_r2d, "capacity", None)))
        if _loss2d_on:
            from prestress_loss_2d import status_text as loss2d_status_text

            _l2 = getattr(_r2d, "prestress_loss", None) or {}
            _lt = getattr(_r2d, "prestress_loss_tables", lambda: {})()
            if _l2.get("status") != "ok" or not _lt:
                st.markdown("**2D 分项预应力损失明细**")
                st.warning(loss2d_status_text(_l2))
            else:
                st.caption("2D 分项预应力损失：" + loss2d_status_text(_l2)
                           + " 明细表见下方「专业结果视图」。")
        if _stage_loss2d_on:
            from prestress_loss_2d import stage_status_text as stage_loss2d_status_text

            _psl2 = getattr(_r2d, "prestress_stage_loss", None) or {}
            _pst2 = getattr(_r2d, "prestress_stage_loss_tables", lambda: {})()
            if _psl2.get("status") != "stage_ok" or not _pst2:
                st.markdown("**2D 阶段分项预应力损失明细**")
                st.warning(stage_loss2d_status_text(_psl2))
            else:
                st.caption("2D 阶段分项预应力损失："
                           + stage_loss2d_status_text(_psl2)
                           + " 明细表见下方「专业结果视图」。")
        if _stage_force2d_on:
            from prestress_loss_2d import force_status_text as stage_force2d_status_text

            _psf2 = getattr(_r2d, "prestress_stage_force", None) or {}
            _pft2 = getattr(_r2d, "prestress_stage_force_tables", lambda: {})()
            if _psf2.get("status") != "force_ok" or not _pft2:
                st.markdown("**2D 阶段有效预加力明细**")
                st.warning(stage_force2d_status_text(_psf2))
            else:
                st.caption("2D 阶段有效预加力："
                           + stage_force2d_status_text(_psf2)
                           + " 明细表见下方「专业结果视图」。")
            _psp2 = getattr(_r2d, "prestress_stage_psc", None) or {}
            if _psp2.get("status") not in (None, "not_requested"):
                from psc_stage_2d import status_text as stage_psc2d_status_text

                if _psp2.get("status") != "ok":
                    st.warning(stage_psc2d_status_text(_psp2))
                else:
                    st.caption("2D 阶段 PSC 应力/伸长量："
                               + stage_psc2d_status_text(_psp2)
                               + " 明细表见下方「专业结果视图」。")
        _psst2 = getattr(_r2d, "prestress_stage_state", None) or {}
        if _psst2.get("status") not in (None, "state_not_requested"):
            from prestress_stage_state import status_text as stage_state2d_status_text

            if _psst2.get("status") != "state_ok":
                st.warning(stage_state2d_status_text(_psst2))
            else:
                st.caption("2D 阶段预应力龄期演化状态："
                           + stage_state2d_status_text(_psst2)
                           + " 明细表见下方「专业结果视图」。")
            _pspst = getattr(_r2d, "prestress_stage_state_psc", None) or {}
            if _pspst.get("status") not in (None, "not_requested"):
                from psc_stage_2d import state_status_text as state_psc_status

                if _pspst.get("status") != "ok":
                    st.warning(state_psc_status(_pspst))
                else:
                    st.caption("2D 最终状态 PSC 信息：" + state_psc_status(_pspst)
                               + " 辅助表见下方「专业结果视图」。")
        if _newton2d_on:
            from newton_2d import status_text as newton2d_status_text

            _nt2 = getattr(_r2d, "newton", None) or {}
            _ntt = getattr(_r2d, "newton_tables", lambda: {})()
            st.markdown("**2D 内层 Newton 逐迭代过程量**")
            for _t in _ntt.values():
                st.markdown(
                    "| " + " | ".join(_t["headers"]) + " |\n|"
                    + "---|" * len(_t["headers"]) + "\n"
                    + "\n".join("| " + " | ".join(r) + " |" for r in _t["rows"]))
                st.caption(_t["note"])
            if _nt2.get("status") != "ok":
                st.warning(newton2d_status_text(_nt2))
            else:
                st.caption(newton2d_status_text(_nt2))
        if _capacity2d_on:
            from capacity_2d import status_text as capacity2d_status_text

            _cap2 = getattr(_r2d, "capacity", None) or {}
            _capt = getattr(_r2d, "capacity_tables", lambda: {})()
            st.markdown("**2D 正截面抗弯 / 斜截面抗剪承载力**")
            for _t in _capt.values():
                st.markdown(
                    "| " + " | ".join(_t["headers"]) + " |\n|"
                    + "---|" * len(_t["headers"]) + "\n"
                    + "\n".join("| " + " | ".join(r) + " |" for r in _t["rows"]))
                st.caption(_t["note"])
            if _cap2.get("status") != "ok":
                st.warning(capacity2d_status_text(_cap2))
            else:
                st.caption(capacity2d_status_text(_cap2))
        if _length2d_on:
            from length_2d import status_text as length2d_status_text

            _lg2 = getattr(_r2d, "length", None) or {}
            _lgt = getattr(_r2d, "length_tables", lambda: {})()
            st.markdown("**2D 平面索长闭合（无应力下料长度）**")
            for _t in _lgt.values():
                st.markdown(
                    "| " + " | ".join(_t["headers"]) + " |\n|"
                    + "---|" * len(_t["headers"]) + "\n"
                    + "\n".join("| " + " | ".join(r) + " |" for r in _t["rows"]))
                st.caption(_t["note"])
            if _lg2.get("status") != "ok":
                st.warning(length2d_status_text(_lg2))
            else:
                st.caption(length2d_status_text(_lg2))
        if _opt2d_on:
            from opt_2d import status_text as opt2d_status_text

            _op2 = getattr(_r2d, "opt", None) or {}
            _optbl = getattr(_r2d, "opt_tables", lambda: {})()
            st.markdown("**2D 平面索力优化（MINMAXM · 过程量）**")
            for _t in _optbl.values():
                st.markdown(
                    "| " + " | ".join(_t["headers"]) + " |\n|"
                    + "---|" * len(_t["headers"]) + "\n"
                    + "\n".join("| " + " | ".join(r) + " |" for r in _t["rows"]))
                st.caption(_t["note"])
            if _op2.get("status") != "ok":
                st.warning(opt2d_status_text(_op2))
            else:
                st.caption(opt2d_status_text(_op2))
        for _d in _r2d.diagnostics:
            st.caption(f"· {_d}")

        # P1-UI 专业结果视图：动力/车辆/SFD-BMD/钢束等分组表只在此呈现，
        # 普通明细表区不重复摆同一批表。
        ui_workbench.render_advanced_results(doc, _r2d, wb_cfg)

        # 2D 同源四出口计算书（opt-in）：默认不勾，勾选后才出现按钮。
        # 与 3D 的 _report_block 同一套降级方式：pdf=False 出三件套，
        # PDF 单独打印，失败显式中文告警且保留另外三个下载按钮。
        _report2d_on = st.checkbox(
            "生成 2D 同源计算书四出口（HTML / DOCX / CSV / PDF，默认关闭）",
            value=False, key="report2d_opt",
            help="同一份 Report 中间结构出四种格式，数值与上方结果同源；"
                 "PDF 需本机 Edge / Chrome，失败只降级 PDF 这一个出口。"
                 "2D 报告不含振型与结构云图；承载力 Mu / Vu 只在勾选"
                 "「2D 正截面抗弯 / 斜截面抗剪承载力」并填了配筋后出现，"
                 "压弯 / 轴压只在勾选「2D 偏心受压 / 轴心受压承载力」并填了"
                 "配筋与 l0、且内核有活载轴力包络后出现；平面索长闭合章只在"
                 "勾选并填了逐索目标索力 T* 后出现，第十四次新增的平面索力"
                 "优化章只在勾选并填了显式索力箱后出现；[OPT]（3D 三层迭代 + 体系"
                 "守卫）那一层仍不做。")
        if _report2d_on and st.button("生成 2D 四出口计算书",
                                      key="report2d_btn"):
            from report_2d import build_and_write
            from report_3d import PDFExportError, write_pdf

            _raw2 = str(getattr(_r2d, "dat_path", "") or "")
            _rdir2 = ((Path(_raw2).resolve().parent / "report2d") if _raw2 else
                      (_run_storage_root() / "gui_2d_reports" / uuid.uuid4().hex))
            try:
                _rep2, _paths2 = build_and_write(
                    _r2d, doc.model, _rdir2, stem="report2d", pdf=False)
                _pdf_err2 = None
                try:
                    _paths2["pdf"] = write_pdf(_rep2, _rdir2 / "report2d.pdf")
                except PermissionError:
                    _paths2["pdf"] = write_pdf(
                        _rep2, _rdir2 / f"report2d_{_r2d.fingerprint}.pdf")
                except PDFExportError as _e:
                    _pdf_err2 = str(_e)
                st.session_state["report2d"] = {
                    "fingerprint": _r2d.fingerprint,
                    "paths": {k: str(v) for k, v in _paths2.items()},
                    "pdf_error": _pdf_err2,
                }
            except Exception as _e:
                st.session_state.pop("report2d", None)
                st.error(f"2D 计算书生成失败：{_e}")
        _got2 = st.session_state.get("report2d")
        if _got2:
            if _got2.get("fingerprint") != _r2d.fingerprint:
                st.warning("2D 计算书是上一次求解的结果，模型已变，请重新生成。")
            else:
                _dl_cols = st.columns(4)
                for _i, (_k2, _lbl2) in enumerate(
                        (("html", "HTML"), ("docx", "Word"),
                         ("zip", "CSV 数据包"), ("pdf", "PDF 计算书"))):
                    _p2 = Path(_got2["paths"].get(_k2, ""))
                    if _p2.is_file():
                        _dl_cols[_i].download_button(
                            f"下载 {_lbl2}", data=_p2.read_bytes(),
                            file_name=_p2.name, key=f"report2d_dl_{_k2}")
                if _got2.get("pdf_error"):
                    st.warning(
                        f"PDF 计算书未生成：{_got2['pdf_error']}；"
                        "其余三份可下载，没有生成占位 PDF。")


