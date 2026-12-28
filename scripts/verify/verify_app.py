"""界面回归测试（Streamlit AppTest，无头运行）。

C 方案把①的梁与③的桥合并成一个入口，最容易出现的回归不是崩溃，而是
"看起来在、其实数据没换"——所以断言要落在 session_state 的 doc.kind 上，
而不是只断言"页面没报错"。

接入三维之后又多一条：三维区块是**同一条管线的另一个分支**，回归必须证明
"二维区块不出现、三维区块出现、结果进的是同一个 SolveResult"。
"""

from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
from console_utf8 import setup_console

setup_console()          # 输出被重定向到管道/文件时，GBK 会崩（见模块说明）

import os
import sys
import time
from pathlib import Path

from streamlit.testing.v1 import AppTest

from result_3d import deck_node_ids

PASS: list[tuple[str, bool, str]] = []

# AppTest 的墙钟超时是**环境性**的：机器休眠、后台调度、首次冷启动都可能让
# 一次本来几秒的 script run 撞上 180 s 上限；单独重跑 104/104 通过，说明不是
# 功能回归。这里把阈值做成可配置，并只对"明确的超时异常"给一次带诊断的重试；
# 任何真实功能异常原样抛出，PASS/FAIL 断言一条都不放宽。
#   BRIDGESTUDIO_APP_TIMEOUT  超时秒数（默认 180）
#   BRIDGESTUDIO_APP_RETRY=0  关掉单次重试（诊断真实挂起时用）
APP_TIMEOUT = float(os.environ.get("BRIDGESTUDIO_APP_TIMEOUT", "180"))
APP_RETRY = os.environ.get("BRIDGESTUDIO_APP_RETRY", "1") != "0"
_T0 = time.monotonic()


def _ssget(at: AppTest, key: str, default=None):
    """读取 AppTest 的 session_state，**不放宽任何断言**。

    Streamlit >= 1.45 的 `AppTest.session_state` 是 `SafeSessionState`，
    只实现 `__contains__` / `__getitem__` / `__getattr__`，不再提供
    `dict.get()`——旧写法 `at.session_state.get(key)` 会被解释成
    「取名为 get 的 session 变量」并抛 `AttributeError`。
    这里用 `in` + `[]` 做严格等价的适配：key 在则取值，否则 default。
    2026-11-15 ③b 环境适配，与功能断言无关。
    """
    ss = at.session_state
    return ss[key] if key in ss else default


def _is_timeout(exc: BaseException) -> bool:
    name = type(exc).__name__.lower()
    text = str(exc).lower()
    # Streamlit 1.66 抛 RuntimeError("AppTest script run timed out after N(s)")，
    # 所以不能只看异常类型，也不能把所有 RuntimeError 都当成超时。
    return ("timeout" in name or "timed out" in text
            or "timeout" in text or "超时" in str(exc))


def _guard(at: AppTest) -> AppTest:
    """给 AppTest 实例装一个带超时诊断的 run，整个脚本最多重试一次。"""
    if getattr(at, "_bs_timeout_guard", False):
        return at
    orig_run = at.run
    state = {"n": 0}

    def run(*args, **kwargs):
        try:
            out = orig_run(*args, **kwargs)
        except Exception as e:
            if not _is_timeout(e) or not APP_RETRY or state["n"] >= 1:
                raise
            state["n"] += 1
            print(f"  [诊断] AppTest 超时（{type(e).__name__}: {str(e)[:110]}）。"
                  f"  多为机器休眠/后台调度造成的墙钟跳变；按同一状态重试一次，"
                  f"  功能断言不放宽。已运行 {time.monotonic() - _T0:.0f}s，"
                  f"  可用 BRIDGESTUDIO_APP_TIMEOUT 调大阈值。")
            out = orig_run(*args, **kwargs)
            print("  [诊断] 重试完成。")
        return _guard(out) if isinstance(out, AppTest) else out

    at.run = run
    at._bs_timeout_guard = True
    return at


def check(name: str, ok: bool, detail: str = "") -> None:
    PASS.append((name, ok, detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name:<34} {detail}")


def timeout_guard_checks() -> None:
    """③ 守卫自检：只重试明确的墙钟超时，真实功能异常原样抛出。"""
    class _FakeApp:
        def __init__(self, fail_times: int, exc: Exception):
            self.calls = 0
            self.fail_times = fail_times
            self.exc = exc

        def run(self, *args, **kwargs):
            self.calls += 1
            if self.calls <= self.fail_times:
                raise self.exc
            return self

    timeout = RuntimeError("AppTest script run timed out after 180(s)")
    real = RuntimeError("真实功能异常：widget 不存在")
    check("识别 AppTest 墙钟超时", _is_timeout(timeout))
    check("不把普通 RuntimeError 当超时", not _is_timeout(real))

    fake = _FakeApp(1, timeout)
    check("超时按同一状态重试一次后成功",
          _guard(fake).run() is fake and fake.calls == 2,
          f"run 调用 {fake.calls} 次")

    fake2 = _FakeApp(1, real)
    raised = ""
    try:
        _guard(fake2).run()
    except RuntimeError as e:
        raised = str(e)
    check("真实功能异常原样抛出且不重试",
          raised == "真实功能异常：widget 不存在" and fake2.calls == 1,
          f"run 调用 {fake2.calls} 次")


def _errors(at: AppTest) -> list[str]:
    return [f"{e.value}" for e in at.exception] if at.exception else []


def _subs(at: AppTest) -> str:
    return " ".join(s.value for s in at.subheader)


def _exbtn(at: AppTest, label: str):
    """按按钮文字找示例按钮。示例按钮的 key 是列表索引生成的（ex0/ex1/...），
    在 EXAMPLES 里插一个按钮就会整体漂移；按 label 找才不受顺序影响。"""
    return next(b for b in at.button if b.label == label)


def main() -> int:
    print("=" * 78)
    print("界面回归（AppTest）")
    print("=" * 78)
    print(f"  超时阈值 {APP_TIMEOUT:g}s（BRIDGESTUDIO_APP_TIMEOUT 可调）；"
          f"超时单次重试：{'开' if APP_RETRY else '关'}")

    print("\n[超时守卫自检]")
    timeout_guard_checks()

    at = _guard(AppTest.from_file(
        str(Path(__file__).resolve().parents[2] / "app.py"),  # B3a 迁入 scripts/verify/ 后给绝对路径
        default_timeout=APP_TIMEOUT)).run()

    print("\n[首次加载]")
    check("无异常", not _errors(at), _errors(at)[:1])
    _marks = "①②③④"
    check("区块①②③④齐全",
          all(any(m in s for s in [s.value for s in at.subheader]) for m in _marks),
          _subs(at)[:60])
    check("默认模型是单梁", at.session_state["doc"].kind == "beam",
          at.session_state["doc"].summary()["title"])
    check("默认不显示三维区块", "模型与求解" not in _subs(at))

    # SVG 编号开关 + 调试 JSON 展示块（前处理界面整改）
    _cb_labs = [c.label for c in at.checkbox]
    check("图中节点编号开关存在", any("图中显示节点编号" in s for s in _cb_labs),
          str(_cb_labs)[:80])
    check("图中单元编号开关存在", any("图中显示单元编号" in s for s in _cb_labs))
    _exp_labs = [e.label for e in at.expander]
    check("结构化模型 JSON 展示块已移除",
          not any("查看结构化模型" in s for s in _exp_labs))

    # ---- 建模后导出：单梁 ModelSpec 专用 APDL 链（旧契约链不再无出口）----
    _eb1 = next((b for b in at.button if b.key == "e2d_export_btn"), None)
    check("单梁建模后也有 ANSYS APDL 导出按钮", _eb1 is not None)
    if _eb1 is not None:
        _eb1.click().run()
        _ex1 = _ssget(at, "e2d_export") or {}
        _p1 = _ex1.get("paths", {})
        check("单梁 ANSYS 导出是 .ans（APDL）",
              bool(_p1.get("ansys")) and str(_p1["ansys"]).endswith(".ans"),
              str(_p1.get("ansys")))
        _apdl1 = (Path(_p1["ansys"]).read_text(encoding="utf-8")
                  if _p1.get("ansys") and Path(_p1["ansys"]).exists() else "")
        _solve_cmds = [ln for ln in _apdl1.splitlines()
                       if ln.strip().upper().startswith("SOLVE")]
        check("单梁 APDL 只建模（/PREP7 + BEAM3，无 SOLVE 命令）",
              "/PREP7" in _apdl1 and "BEAM3" in _apdl1 and not _solve_cmds)

    print("\n[点示例：拱桥]")
    _exbtn(at, "桥 · 拱桥").click().run()
    check("无异常", not _errors(at), _errors(at)[:1])
    check("类型切换为 arch", at.session_state["doc"].kind == "arch",
          at.session_state["doc"].summary()["lines"][0][:36])
    check("④区为 FEM-Eigen 求解",
          any("FEM-Eigen" in s.value for s in at.subheader),
          "桥型走 FEM-Eigen 单内核")

    # ---- 建模后导出：2D 桥型平行导出链 ----
    _eb2 = next((b for b in at.button if b.key == "e2d_export_btn"), None)
    check("2D 拱桥建模后有 ANSYS APDL 导出按钮", _eb2 is not None)
    if _eb2 is not None:
        _eb2.click().run()
        _ex2 = _ssget(at, "e2d_export") or {}
        _p2 = _ex2.get("paths", {})
        check("2D 导出三格式齐备（ANSYS/Abaqus/MIDAS）",
              {"ansys", "abaqus", "midas"} <= set(_p2), "、".join(sorted(_p2)))
        check("2D ANSYS 导出是 .ans（APDL）",
              bool(_p2.get("ansys")) and str(_p2["ansys"]).endswith(".ans"),
              str(_p2.get("ansys")))
        check("2D 导出有有损项告警（平面平行链如实登记）",
              bool(_ex2.get("warnings")), f"{len(_ex2.get('warnings', []))} 条")
        check("2D 导出无异常", not _errors(at), _errors(at)[:1])

    print("\n[改参数：吊杆数 9 → 15]")
    _doc = at.session_state["doc"]
    _n0 = len(_doc.model.nodes)
    at.number_input(key=f"parch{at.session_state['doc_version']}_n_hanger").set_value(15).run()
    check("无异常", not _errors(at), _errors(at)[:1])
    _n1 = len(at.session_state["doc"].model.nodes)
    check("拓扑按新吊杆数重建", _n1 > _n0, f"节点 {_n0} → {_n1}")

    print("\n[切到桁架：人工指定类型]")
    at.selectbox(key="kind_hint").select("桁架桥").run()
    at.text_area(key="nl_input").set_value("跨度80米桁架桥，10个节间，桁高7米").run()
    next(b for b in at.button if b.label == "解析并更新模型").click().run()
    check("无异常", not _errors(at), _errors(at)[:1])
    check("类型为 truss", at.session_state["doc"].kind == "truss",
          at.session_state["doc"].summary()["lines"][0][:36])
    check("跨度识别为 80", abs(at.session_state["doc"].params["span"] - 80) < 1e-6,
          f"span={at.session_state['doc'].params['span']}")

    print("\n[切回单梁：荷载编辑不串值]")
    at.selectbox(key="kind_hint").select("自动识别").run()
    at.text_area(key="nl_input").set_value(
        "一座跨度30米的简支钢梁，矩形截面高1.2米宽0.6米，承受50kN/m均布荷载").run()
    next(b for b in at.button if b.label == "解析并更新模型").click().run()
    check("无异常", not _errors(at), _errors(at)[:1])
    check("类型回到 beam", at.session_state["doc"].kind == "beam", "")
    check("荷载值 50 未被污染",
          abs(at.session_state["doc"].params["loads"][0]["value"] - 50.0) < 1e-6,
          f"value={at.session_state['doc'].params['loads'][0]['value']}")
    check("④二维求解按钮存在", bool([b for b in at.button if "FEM-Eigen" in b.label]))

    # ============================================================ 三维
    print("\n[三维 · 梁格]")
    _exbtn(at, "三维 · 梁格").click().run()
    check("无异常", not _errors(at), _errors(at)[:1])
    check("类型为 beam_bridge×3d",
          at.session_state["doc"].kind == "beam_bridge"
          and at.session_state["doc"].dimension == "3d", _subs(at)[:50])
    check("出现三维区块", "模型与求解 · 梁桥（三维）" in _subs(at), _subs(at)[:80])
    check("二维区块④不再出现", "FEM-Eigen 二维求解" not in _subs(at))

    _btn = next((b for b in at.button if b.key == "r3d_solve"), None)
    check("三维求解按钮存在", _btn is not None)
    if _btn is not None:
        if _btn.disabled:
            # 推断确认门（P1）：含推断字段时须显式勾选确认后才开放求解
            at.session_state["nl_infer_ack"] = True
            at.run()
            _btn = next((b for b in at.button if b.key == "r3d_solve"), None)
        _btn.click().run()
        _ui_err = _errors(at) + [str(e.value) for e in at.error]
        check("求解无异常", not _ui_err, _ui_err[:1])
        _r = _ssget(at, "r3d_result")
        check("结果是 SolveResult", type(_r).__name__ == "SolveResult",
              type(_r).__name__)
        if _r is not None:
            check("内核为梁格", _r.solver == "example_3d_grillage.exe", _r.solver)
            check("222 单元 / 3 阶段",
                  _r.stats.get("elements") == 222 and _r.stats.get("stages") == 3,
                  f"{_r.stats.get('elements')} / {_r.stats.get('stages')}")
            check("活载包络 3 阶段", len(_r.live) == 3, str(sorted(_r.live)))
            # ---- 建模后导出：3D 通用出口（梁格等非索承桥型）----
            _eb3 = next((b for b in at.button
                         if b.key == f"{at.session_state['doc'].kind}_export_btn"), None)
            check("梁格建模后有 ANSYS APDL 导出按钮", _eb3 is not None)
            if _eb3 is not None:
                _eb3.click().run()
                _ex3 = _ssget(at, f"{at.session_state['doc'].kind}_export") or {}
                _p3 = _ex3.get("paths", {})
                check("梁格导出三格式齐备（ANSYS/Abaqus/MIDAS）",
                      {"ansys", "abaqus", "midas"} <= set(_p3),
                      "、".join(sorted(_p3)))
                check("梁格 ANSYS 导出是 .ans（APDL）",
                      bool(_p3.get("ansys")) and str(_p3["ansys"]).endswith(".ans"),
                      str(_p3.get("ansys")))
                check("梁格导出无异常", not _errors(at), _errors(at)[:1])
            _mvd = _r.max_vertical_deflection()
            check("中跨跨中挠度合理", bool(_mvd) and -0.03 < _mvd[1] < -0.001,
                  f"{_mvd[1] * 1000:.2f} mm（节点 {_mvd[0]}）" if _mvd else "—")
            # 这条守的是"summary 只输出 Mz"那一版真 bug
            _mb = _r.max_bending()
            check("竖向弯矩 My 非零", bool(_mb) and _mb[1] > 1e6,
                  f"{_mb[1] / 1e3:.1f} kN·m（单元 {_mb[0]}）" if _mb else "—")
            _bad = [c.name for c in _r.checks(at.session_state["doc"].model)
                    if c.status in ("fail", "warning")]
            check("工程校核全通过", not _bad, "、".join(_bad))
            check("明细表含梁内力包络", "beam_envelope" in _r.tables(
                at.session_state["doc"].model))

            # ---- 荷载组合块：数据在、界面在、数字同源 ----
            _cb = _r.combinations()
            check("组合可用且含活载项",
                  len(_cb) == 3 and all(c.has_live for c in _cb),
                  f"{len(_cb)} 组 / has_live={_cb[0].has_live if _cb else '—'}")
            _w = _cb[0].worst("My") if _cb else None
            check("基本组合控制弯矩为负（跨中下缘受拉）",
                  _w is not None and _w[1] < 0,
                  f"{_w[1] / 1e3:,.0f} kN·m（单元 {_w[0][0]}·{_w[0][1]} 端）"
                  if _w else "—")
            _md = " ".join(str(m.value) for m in at.markdown)
            check("界面出现荷载组合块",
                  "荷载组合（JTG D60-2015）" in _md, _md[:40])
            _labs = [m.label for m in at.metric]
            check("指标卡含基本组合控制弯矩", "基本组合控制弯矩" in _labs,
                  "、".join(_labs))
            # 组合表已经单独成块，明细表页签里不该再重复一遍
            _tb = _r.tables(at.session_state["doc"].model)
            check("组合表齐全（系数/汇总/逐截面）",
                  {"combo_coef", "combo_summary", "combo_ultimate"} <= set(_tb),
                  "、".join(k for k in _tb if k.startswith("combo")))

            # ---- 三维交互视图：控件在、图在、场景与结果同源 ----
            _fp = _r.fingerprint
            _fld = next((s for s in at.selectbox
                         if s.key == f"v3d_field_{_fp}"), None)
            check("界面出现三维交互视图", "三维交互视图" in _md)
            check("着色场选择器存在", _fld is not None,
                  "、".join(str(x) for x in (_fld.options if _fld else [])))
            # 2026-11-10：接入 3D 活载包络结构云图后场数会随**内核实际
            # 给出的分量**变，写死「6 个」会误报。改与 view_3d.fields()
            # 对拍，并单独守住新增的两个活载场。
            _want = {f.label for f in __import__("view_3d").fields(
                _r, at.session_state["doc"].model)}
            check("梁格场与 view_3d.fields() 同源",
                  _fld is not None
                  and {str(x) for x in _fld.options} == _want,
                  f"{len(_fld.options) if _fld else 0} 个")
            check("梁格新增活载包络着色场（My / Vz 两个）",
                  _fld is not None
                  and sum("活载" in str(x) for x in _fld.options) == 2,
                  "、".join(str(x) for x in (_fld.options if _fld else [])))
            check("变形开关存在",
                  any(c.key == f"v3d_deform_{_fp}" for c in at.checkbox))
            _pc = at.get("plotly_chart")
            check("三维图已渲染", len(_pc) == 1, f"{len(_pc)} 张")
            _sc = _ssget(at, "v3d_scene")
            check("场景已缓存且与结果同源",
                  bool(_sc) and len(_sc[1].members) == _r.stats.get("elements"),
                  f"{len(_sc[1].members)} 构件" if _sc else "—")

            if _fld is not None:
                _fld.select("combo_My").run()
                check("切换着色场无异常", not _errors(at), _errors(at)[:1])
                _sc2 = _ssget(at, "v3d_scene")
                check("切到基本组合后场景换场",
                      bool(_sc2) and _sc2[1].field.key == "combo_My",
                      _sc2[1].field.key if _sc2 else "—")
                _cw = _cb[0].worst("My") if _cb else None
                check("切场后色标与组合值一致",
                      bool(_sc2) and _cw is not None
                      and abs(_sc2[1].vmax - abs(_cw[1]) / 1e3) < 1e-6,
                      f"{_sc2[1].vmax:,.1f} kN·m" if _sc2 else "—")
                check("说明里写明放大倍数（不藏参数）",
                      any("放大绘制" in n for n in _sc2[1].notes),
                      "；".join(n[:18] for n in _sc2[1].notes[:2]) if _sc2 else "—")

            # ---- MIDAS 互导：导出走界面一次，加载没丢 ----
            _xb = next((b for b in at.button if b.key == "mi_export_btn"), None)
            check("互导块出现导出按钮", _xb is not None)
            try:
                _fu = at.get("file_uploader")
            except Exception:                       # noqa: BLE001
                _fu = []
            # P1 工作台上线后，同页还有 4 个导入口（T–Sa / 时程 / 轴列 /
            # 完整配置）。旧判据 len(_fu)==2 只数总数，会把新增能力误判为
            # 回归；改为按 label 断言"互导两口仍在"，工作台 4 口单独守卫，
            # 语义只增不减。
            _fulabels = [str(getattr(x, "label", "")) for x in _fu]
            check("互导块 .mct + APDL 两个上传口均在",
                  any("MIDAS .mct" in s for s in _fulabels)
                  and any("ANSYS APDL" in s for s in _fulabels),
                  f"{len(_fu)} 个：" + "、".join(_fulabels[:2]))
            _wb_csv = sum("CSV" in s for s in _fulabels)
            _wb_cfg = sum("完整高级配置" in s for s in _fulabels)
            check("P1 工作台 4 个导入口均在",
                  _wb_csv == 3 and _wb_cfg == 1,
                  f"CSV={_wb_csv}，配置={_wb_cfg}")
            _u3src = (Path(__file__).resolve().parents[2] / "ui_3d.py").read_text(
                encoding="utf-8")
            if _u3src.startswith('"""兼容 shim：'):
                # B3c-3：根目录 shim → bridgestudio/ui/ 实现文件
                _t = _u3src.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
                _rt = Path(__file__).resolve().parents[2]
                if (_rt / _t).is_file():
                    _u3src = (_rt / _t).read_text(encoding="utf-8")
            check("ui_3d 含 APDL 只读导入面板（不覆盖 doc）",
                  'key="apdl_upload"' in _u3src
                  and "parse_apdl" in _u3src
                  and "不覆盖当前模型" in _u3src)
            if _xb is not None:
                _xb.click().run()
                _xp = (_ssget(at, "mi_export") or {}).get("path")
                check("界面导出 .mct 已落盘",
                      bool(_xp) and Path(_xp).exists()
                      and Path(_xp).stat().st_size > 10_000,
                      f"{Path(_xp).stat().st_size // 1024} KB"
                      if _xp and Path(_xp).exists() else "—")
                if _xp and Path(_xp).exists():
                    _xt = Path(_xp).read_text(encoding="utf-8")
                    check("导出的 .mct 带荷载工况（界面级回归：旧实现一条没写）",
                          "*STLDCASE" in _xt and _xt.count("\n") > 200,
                          f"{_xt.count('*CONLOAD')} 个 CONLOAD 段")
                    check("梁格导出的单元都是 BEAM（没有把梁写成索）",
                          _xt.count(", BEAM,") == _r.stats.get("elements"),
                          f"{_xt.count(', BEAM,')} 个")

            # 可旋转视图单独发出去的那份 html
            _hb = next((b for b in at.button if b.key == f"v3d_html_{_fp}"), None)
            check("生成可旋转视图按钮存在", _hb is not None)
            if _hb is not None:
                _hb.click().run()
                _hp = _ssget(at, "v3d_html_path")
                check("可旋转视图已落盘且内联引擎",
                      bool(_hp) and Path(_hp).exists()
                      and Path(_hp).stat().st_size > 1_000_000,
                      f"{Path(_hp).stat().st_size / 1024 / 1024:.1f} MB"
                      if _hp and Path(_hp).exists() else "—")

        # 报告：四出口一次落盘（缺任一份界面上就是死按钮；PDF 失败必须显式告警）
        _gb = next((b for b in at.button if b.key == "r3d_report_btn"), None)
        check("报告按钮存在（梁格）", _gb is not None)
        if _gb is not None:
            _gb.click().run()
            check("生成报告无异常", not _errors(at), _errors(at)[:1])
            _got = _ssget(at, "r3d_report")
            _paths = (_got or {}).get("paths", {})
            _perr = (_got or {}).get("pdf_error")
            check("PDF 出口未静默失败（无浏览器须显式告警）",
                  not _perr, str(_perr)[:100])
            _ok = bool(_paths) and "pdf" in _paths \
                and all(Path(p).exists() and Path(p).stat().st_size > 2000
                        for p in _paths.values())
            check("梁格报告四份已落盘", _ok,
                  "、".join(f"{Path(p).name}" for p in _paths.values()) or "—")
            if _ok:
                import zipfile as _zip
                from docx import Document as _Doc
                _d = _Doc(str(_paths["docx"]))
                _h = [x.text for x in _d.paragraphs if x.style.name == "Heading 1"]
                check("梁格报告章节齐全", len(_h) >= 5,
                      f"{len(_h)} 章：" + "、".join(_h))
                _html = Path(_paths["html"]).read_text(encoding="utf-8")
                check("HTML 图片内嵌（单文件可发）",
                      "data:image/png;base64" in _html
                      and 'src="http' not in _html)
                _zn = set(_zip.ZipFile(_paths["zip"]).namelist())
                check("CSV 包含指标与校核",
                      {"00_指标.csv", "01_校核.csv"} <= _zn, str(sorted(_zn))[:80])

        print("\n[梁格：改参数后结果过期]")
        _ver = at.session_state["doc_version"]
        at.number_input(key=f"pbeam_bridge{_ver}_sp2").set_value(60.0).run()
        check("无异常", not _errors(at), _errors(at)[:1])
        _warn = " ".join(str(w.value) for w in at.warning)
        check("提示结果已过期并隐藏", "已修改" in _warn or "上一次求解" in _warn,
              _warn[:50] or "无警告")

    print("\n[三维 · 斜拉桥]")
    _exbtn(at, "三维 · 斜拉桥").click().run()
    check("无异常", not _errors(at), _errors(at)[:1])
    check("类型为 cable_stayed", at.session_state["doc"].kind == "cable_stayed",
          _subs(at)[:50])
    check("出现斜拉桥区块", "模型与求解 · 斜拉桥（三维）" in _subs(at), _subs(at)[:80])

    _btn = next((b for b in at.button if b.key == "r3d_solve"), None)
    check("斜拉桥求解按钮存在", _btn is not None)
    if _btn is not None:
        if _btn.disabled:
            # 推断确认门（P1）：含推断字段时须显式勾选确认后才开放求解
            at.session_state["nl_infer_ack"] = True
            at.run()
            _btn = next((b for b in at.button if b.key == "r3d_solve"), None)
        _btn.click().run()
        _ui_err = _errors(at) + [str(e.value) for e in at.error]
        check("求解无异常", not _ui_err, _ui_err[:1])
        _r = _ssget(at, "r3d_result")
        check("结果是 SolveResult 且 kind 正确",
              _r is not None and _r.kind == "cable_stayed",
              getattr(_r, "kind", "—"))
        if _r is not None:
            _md = _r.meta
            check("收敛", bool(_r.converged),
                  f"{_r.iterations} 轮 / {_r.elapsed_ms:.0f} ms")
            check("闭合误差 < 1e-6 m", _md.get("closure_err", 1) < 1e-6,
                  f"{_md.get('closure_err'):.1e}")
            check("索数 = 48", len(_r.cables) == 48, f"{len(_r.cables)}")
            check("索承担桥面恒载 > 50%", _md.get("deck_share_pct", 0) > 50.0,
                  f"{_md.get('deck_share_pct'):.1f}%")
            _bad = [c.name for c in _r.checks(at.session_state["doc"].model)
                    if c.status in ("fail", "warning")]
            check("工程校核全通过", not _bad, "、".join(_bad))
            _deck_ids = deck_node_ids(at.session_state["doc"].model)
            _cam = [n for n in _r.camber if n in _deck_ids]
            check("预抬高含梁节点", len(_cam) > 40, f"{len(_cam)} 个节点")
            check("明细表含索表与制造线形",
                  {"cable_table", "camber_table"} <= set(_r.tables(
                      at.session_state["doc"].model)),
                  str(list(_r.tables(at.session_state["doc"].model))))

            # 换模型后控件 key 变（带指纹），旧的"基本组合"不会越界
            # 注意 options 里是**格式化后的标签**，不是 key
            _fld = next((s for s in at.selectbox
                         if s.key == f"v3d_field_{_r.fingerprint}"), None)
            _want = {f.label for f in __import__("view_3d").fields(
                _r, at.session_state["doc"].model)}
            check("斜拉桥也出交互视图且场随结果换",
                  _fld is not None
                  and {str(x) for x in _fld.options} == _want,
                  "、".join(str(x) for x in (_fld.options if _fld else [])))
            # 「成桥态内核不出梁内力」指**阶段包络 / 基本组合**那几个场；
            # 活载包络走 [GIRDER_LIVE]，是另一条链，标签里带 My 但不应被
            # 这条断言误杀。按标签前缀精确判，并守住活载场确实出现。
            check("斜拉桥不提供阶段/组合梁内力场，但提供活载场",
                  _fld is not None
                  and not any(str(x).startswith(("梁 My", "梁 Vz", "梁 N",
                                                 "基本组合"))
                              for x in _fld.options)
                  and any("活载 My" in str(x) for x in _fld.options),
                  str(len(_fld.options)) + " 个场" if _fld else "—")
            _sc3 = _ssget(at, "v3d_scene")
            check("斜拉桥场景仍可建（136 构件）",
                  bool(_sc3) and len(_sc3[1].members) == 136,
                  f"{len(_sc3[1].members)} 构件" if _sc3 else "—")

        # 计算书：点按钮 → 落盘 → 可下载（缺任一步界面上就是个死按钮）
        _rb = next((b for b in at.button if b.key == "cb_report_btn"), None)
        check("计算书按钮存在", _rb is not None)
        if _rb is not None:
            _rb.click().run()
            _rp = _ssget(at, "cb_report_path")
            check("计算书已生成", bool(_rp) and Path(_rp).exists(), str(_rp or "—"))
            if _rp and Path(_rp).exists():
                from docx import Document as _Doc

                _doc = _Doc(str(_rp))
                _heads = [p.text for p in _doc.paragraphs
                          if p.style.name == "Heading 1"]
                check("计算书章节齐全", len(_heads) >= 7,
                      f"{len(_heads)} 章：" + "、".join(h[:6] for h in _heads))
                check("计算书含关键表", len(_doc.tables) >= 10,
                      f"{len(_doc.tables)} 张表")

        # 三方复核：点按钮 → 三份文件落盘
        _eb = next((b for b in at.button if b.key == "cb_export_btn"), None)
        check("三方复核按钮存在", _eb is not None)
        if _eb is not None:
            _eb.click().run()
            _ex = _ssget(at, "cb_export")
            _paths = (_ex or {}).get("paths", {})
            _ok = bool(_paths) and all(Path(p).exists() and Path(p).stat().st_size > 500
                                       for p in _paths.values())
            check("ANSYS/Abaqus/MIDAS 三份已落盘", _ok,
                  "、".join(Path(p).name for p in _paths.values()) or "—")
            if _ok:
                _ans = Path(_paths["ansys"]).read_text(encoding="utf-8")
                _inp = Path(_paths["abaqus"]).read_text(encoding="utf-8")
                check("ANSYS 有单元且有 FILL 压缩",
                      _ans.count("\nEN,") > 100 and "FILL," in _ans,
                      f"{_ans.count(chr(10) + 'EN,')} 个单元")
                check("Abaqus 截面带方向向量", "0., 0., -1." in _inp)
                # 告警现在有三类（成桥态工况带不走、荷载已写入、不写自重），
                # 按条数卡"≤2"会误伤真告警；改为按内容判：
                #   · 不含异常文本（出现 Traceback/Error 说明是崩出来的字符串）
                #   · 必须提到自重双计这条——它对应"导出的模型能不能直接算"的关键坑
                _warns = list((_ex or {}).get("warnings", []))
                check("导出告警不含异常文本",
                      all(not any(t in x for t in ("Traceback", "Error", "None"))
                          for x in _warns), f"{len(_warns)} 条")
                check("MIDAS 导出带上了荷载工况（旧实现一条没写）",
                      "*CONLOAD" in Path(_paths["midas"]).read_text(encoding="utf-8")
                      and "*STLDCASE" in Path(_paths["midas"]).read_text(encoding="utf-8"))
                check("并说明自重的双计风险",
                      any("双计" in x for x in _warns),
                      str([x for x in _warns if "双计" in x])[:50])

    print("\n[三维 · 悬索桥（自锚式）]")
    _exbtn(at, "三维 · 自锚式悬索桥").click().run()
    check("无异常", not _errors(at), _errors(at)[:1])
    check("类型为 suspension", at.session_state["doc"].kind == "suspension",
          _subs(at)[:50])
    check("出现悬索桥区块", "悬索桥（三维）" in _subs(at), _subs(at)[:80])

    _btn = next((b for b in at.button if b.key == "r3d_solve"), None)
    if _btn is not None:
        if _btn.disabled:
            # 推断确认门（P1）：含推断字段时须显式勾选确认后才开放求解
            at.session_state["nl_infer_ack"] = True
            at.run()
            _btn = next((b for b in at.button if b.key == "r3d_solve"), None)
        _btn.click().run()
        _ui_err = _errors(at) + [str(e.value) for e in at.error]
        check("悬索桥求解无异常", not _ui_err, _ui_err[:1])
        _r = _ssget(at, "r3d_result")
        check("结果为 suspension",
              _r is not None and getattr(_r, "kind", "") == "suspension",
              getattr(_r, "kind", "—"))
        if _r is not None:
            check("收敛", bool(_r.converged),
                  f"{_r.iterations} 轮 / {_r.elapsed_ms:.0f} ms")
            _bad = [c.name for c in _r.checks(at.session_state["doc"].model)
                    if c.status in ("fail", "warning")]
            check("悬索桥校核全通过", not _bad, "、".join(_bad))

            # 两种桥型的导出按钮必须各是各的、各写各的目录。
            # 这一条是回归：上一版把斜拉桥的导出块整体错插进了悬索桥函数，
            # 结果斜拉桥的按钮消失、悬索桥则用 cable 的目录与文件名导出一份
            # 悬索桥——文件名叫 "cable"，还和斜拉桥互相覆盖。
            _sb = next((b for b in at.button if b.key == "susp_export_btn"), None)
            check("悬索桥有自己的导出按钮", _sb is not None)
            check("斜拉桥的导出按钮不在悬索桥里",
                  next((b for b in at.button if b.key == "cb_export_btn"), None) is None)
            if _sb is not None:
                _sb.click().run()
                _ex = _ssget(at, "susp_export")
                _paths = (_ex or {}).get("paths", {})
                check("悬索桥三份已落盘",
                      bool(_paths) and all(Path(p).exists()
                                           and Path(p).stat().st_size > 500
                                           for p in _paths.values()),
                      "、".join(Path(p).name for p in _paths.values()) or "—")
                check("导出到 out/susp/export、文件名 susp.*",
                      all(Path(p).parent.name == "export"
                          and "susp" in Path(p).parent.parent.name
                          and Path(p).stem == "susp" for p in _paths.values()),
                      str(sorted({str(Path(p).parent) for p in _paths.values()})))
                check("不与斜拉桥同名覆盖",
                      not any("cable" in Path(p).name for p in _paths.values()))

    print("\n[从三维切回单梁：两条链路不串味]")
    _exbtn(at, "梁 · 简支钢梁").click().run()
    check("无异常", not _errors(at), _errors(at)[:1])
    check("类型回到 beam", at.session_state["doc"].kind == "beam", _subs(at)[:50])
    check("④二维区块回来了", "FEM-Eigen 二维求解" in _subs(at), _subs(at)[:80])
    check("三维区块消失", "模型与求解" not in _subs(at))

    n_pass = sum(1 for _, ok, _ in PASS if ok)
    print("\n" + "=" * 78)
    print(f"  {n_pass}/{len(PASS)} 通过，总耗时 {time.monotonic() - _T0:.0f}s")
    return 0 if n_pass == len(PASS) else 1


if __name__ == "__main__":
    sys.exit(main())
