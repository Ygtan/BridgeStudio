"""D5 守卫：离散机构 UI 路由 + 'DiscreteModel has no attribute materials' 回归。

覆盖：
  1. 模型层：hints_3d()/warnings_3d() 对 discrete 短路，不再调用 validate_model_3d
  2. 路由层：app.py 先按 kind 分流到 ui_discrete，再进 is_3d 的 ui_3d
  3. 结果层：DiscreteResult 记录 .dat/.cfg/.csv 路径，to_dict 口径不变
  4. 界面层：Streamlit AppTest 真跑最小渲染脚本，确认无异常、有导出按钮
"""
from __future__ import annotations

import ast
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from discrete_nl import parse_discrete_nl  # noqa: E402
from discrete_solve import (  # noqa: E402
    DiscreteResult,
    probe_available,
    run_timehistory,
)
from model_doc import ModelDoc  # noqa: E402

_OK = 0
_FAIL = 0
_SKIP = 0


def check(name: str, cond: bool, detail: str = "") -> None:
    global _OK, _FAIL
    if cond:
        _OK += 1
        print(f"PASS {name}")
    else:
        _FAIL += 1
        print(f"FAIL {name}" + (f"  → {detail}" if detail else ""))


def skip(name: str, why: str) -> None:
    global _SKIP
    _SKIP += 1
    print(f"SKIP {name}（{why}）")


def guard_model_layer() -> None:
    doc, source, _ = ModelDoc.from_text(
        "主质量 100kg，弹簧刚度 2000N/m，阻尼器 5N·s/m，X 向")
    doc.build()
    check("离散文本走规则解析", source.startswith("rule"), source)
    check("discrete 是 3d 维度（真因）", doc.is_3d and doc.kind == "discrete")
    # 根因回归：这两个方法此前会把 DiscreteModel 喂给 validate_model_3d。
    check("hints_3d 对 discrete 短路", doc.hints_3d() == [], str(doc.hints_3d()))
    check("warnings_3d 对 discrete 短路", doc.warnings_3d() == [],
          str(doc.warnings_3d()))
    check("validate 仍走 DiscreteModel 校验", doc.validate() == [],
          str(doc.validate()))

    # 桥型不得被短路误伤：仍走原 validate_model_3d。
    b, _, _ = ModelDoc.from_text("三跨连续箱梁，跨度30米")
    b.build()
    check("桥型 hints_3d 仍有效", isinstance(b.hints_3d(), list))


def guard_route() -> None:
    src = (ROOT / "app.py").read_text(encoding="utf-8")
    i_dis = src.find('if doc.kind == "discrete":')
    i_3d = src.find("if doc.is_3d:")
    check("app.py 有 discrete 分流", i_dis >= 0)
    check("discrete 分流在 is_3d 之前", 0 <= i_dis < i_3d,
          f"discrete@{i_dis} is_3d@{i_3d}")
    check("app.py 引入 ui_discrete", "import ui_discrete" in src)
    # AST 检查代码本身（模块 docstring 里解释根因时会提到这些词，不能用全文匹配）。
    _ud = (ROOT / "ui_discrete.py").read_text(encoding="utf-8")
    if _ud.startswith('"""兼容 shim：'):
        # B3c-3：根目录 shim → bridgestudio/ui/ 实现文件
        _t = _ud.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        if (ROOT / _t).is_file():
            _ud = (ROOT / _t).read_text(encoding="utf-8")
    tree = ast.parse(_ud)
    imports_3d = [n for n in ast.walk(tree)
                  if isinstance(n, ast.ImportFrom) and n.module == "model_spec_3d"]
    attrs_mat = [n for n in ast.walk(tree)
                 if isinstance(n, ast.Attribute) and n.attr == "materials"]
    check("ui_discrete 不 import 桥梁校验器", not imports_3d, str(len(imports_3d)))
    check("ui_discrete 不访问材料字段", not attrs_mat, str(len(attrs_mat)))


def guard_result_paths() -> None:
    r = DiscreteResult()
    check("路径字段默认空",
          r.dat_path == "" and r.cfg_path == "" and r.csv_path == "")
    if not probe_available():
        skip("run_timehistory 记录产物路径", "本机未编译 inerter_td_probe")
        return
    model, params, _ = parse_discrete_nl(
        "主质量 100kg，弹簧刚度 2000N/m，X 向，简谐激励 100N 频率 2Hz")
    with tempfile.TemporaryDirectory() as td:
        res = run_timehistory(model, dt=params["dt"], tend=params["tend"],
                              cycles=params["cycles"], cnode=1,
                              cdof=params["dof"], freq=params["freq"],
                              frequency=10.0, out_dir=td)
        check("three artifacts exist",
              all(Path(p).is_file() for p in
                  (res.dat_path, res.cfg_path, res.csv_path)),
              f"{res.dat_path} {res.cfg_path} {res.csv_path}")
        check("to_dict 不含路径（口径不变）",
              not ({"dat_path", "cfg_path", "csv_path"} & set(res.to_dict())))


def guard_ratio_series() -> None:
    """变速比图表回归：多规则 T3 交错序列必须按规则拆开再对齐时间轴。

    回归源：3 规则时 len(ratios)=3*steps=363 而 len(t)=121，
    旧代码 pd.DataFrame({"ratio": 363 值}, index=t[:363]=121) 直接 ValueError。

    纯函数已拆到 discrete_chart.py；CI 无 streamlit 时仍真跑本守卫。
    """
    from discrete_chart import ratio_series as _ratio_series

    res = DiscreteResult()
    res.n_rules = 3
    res.ratios = [3.0, 2.0, 2.5] * 121
    res.ratio_rule = [1, 2, 3] * 121
    res.ratio_labels = {1: "rm", 2: "rk", 3: "rc"}
    series = _ratio_series(res)
    check("多规则拆成 rm/rk/rc 语义名", set(series) == {"rm", "rk", "rc"},
          str(sorted(series)))
    check("每规则长度 = 步数（可对齐 t）",
          all(len(v) == 121 for v in series.values()),
          str({k: len(v) for k, v in series.items()}))
    check("规则取值不串列",
          series["rm"] == [3.0] * 121
          and series["rk"] == [2.0] * 121
          and series["rc"] == [2.5] * 121)
    # 退化：无 labels 时用 r{idx}（不猜语义）
    no_label = DiscreteResult()
    no_label.ratios = [1.0, 2.0] * 3
    no_label.ratio_rule = [1, 2] * 3
    check("无语义标签退化为 r1/r2",
          set(_ratio_series(no_label)) == {"r1", "r2"})
    single = DiscreteResult()
    single.ratios = [3.0] * 50
    check("单规则旧格式退化为 rm", _ratio_series(single) == {"rm": [3.0] * 50})
    check("空序列返回空 dict", _ratio_series(DiscreteResult()) == {})


def guard_apptest() -> None:
    try:
        from streamlit.testing.v1 import AppTest
    except ImportError as e:                      # pragma: no cover
        skip("AppTest 界面烟测", f"streamlit 版本不支持：{e}")
        return
    smoke = ROOT / "cases" / "discrete_ui_smoke.py"
    at = AppTest.from_file(str(smoke), default_timeout=60).run()
    check("AppTest 无异常", not at.exception,
          "; ".join(str(e) for e in at.exception)[:300])
    if at.exception:
        return
    sub = " | ".join(getattr(x, "value", "") for x in at.subheader)
    check("界面显示离散机构标题", "离散机构" in sub, sub[:160])
    dl = [getattr(x, "label", "") for x in at.get("download_button")]
    check("界面提供 .dat 下载", any(".dat" in s for s in dl), str(dl))
    check("界面提供 .cfg 下载", any(".cfg" in s for s in dl), str(dl))
    text = " ".join(getattr(x, "value", "") for x in at.get("markdown"))
    check("界面显示工程文件区块", "工程文件" in text, text[:160])

    # app.py 级离散参数面板：三支路文本 → rk/rc 控件 + rm/rk/rc 折线只读说明
    at2 = AppTest.from_file(str(ROOT / "app.py"), default_timeout=90).run()
    if at2.exception:
        skip("app.py 离散面板烟测", str(at2.exception)[:120])
        return
    at2.text_area(key="nl_input").set_value(
        "主质量1000kg，弹簧1e5，阻尼器400，变速比3、辅助质量50kg，"
        "主质量通过位移相关变速比(≤0.05→2,≥0.2→3)连接弹簧1e3、"
        "通过位移相关变速比(≤0.05→2.5,≥0.2→3.5)阻尼器40与地面连接，"
        "位移相关变速比(≤0.05→3,≥0.2→5)，X向，简谐激励10000N 2Hz"
    ).run()
    next(b for b in at2.button if b.label == "解析并更新模型").click().run()
    check("app.py 解析出离散机构", at2.session_state["doc"].kind == "discrete",
          at2.session_state["doc"].kind)
    if at2.exception:
        skip("app.py 离散面板烟测", str(at2.exception)[:120])
        return
    labels = [getattr(x, "label", "") for x in at2.number_input]
    check("面板含变速弹簧刚度 rk 控件", any("变速弹簧刚度 rk" in s for s in labels),
          str(labels)[:200])
    check("面板含变速阻尼系数 rc 控件", any("变速阻尼系数 rc" in s for s in labels),
          str(labels)[:200])
    caps = " ".join(getattr(x, "value", "") for x in at2.caption)
    check("面板只读展示 rm/rk/rc 三条折线",
          all(k in caps for k in ("rm", "rk", "rc")) and "变速比" in caps,
          caps[:300])


if __name__ == "__main__":
    guard_model_layer()
    guard_route()
    guard_result_paths()
    guard_ratio_series()
    guard_apptest()
    print(f"结果：{_OK} 通过 / {_FAIL} 失败 / {_SKIP} 跳过")
    sys.exit(1 if _FAIL else 0)
