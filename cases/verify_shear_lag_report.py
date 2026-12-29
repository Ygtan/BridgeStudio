#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""箱梁翼缘有效宽度（剪力滞）可审查报告层守卫（可注册 CI）。

校验：
1. 规范公式唯一委托 shear_lag_jtg（ρ_f/ρ_s、五体系理论跨径、过渡段）；
2. 截面几何推导：单室 / 多室 / 悬挑顶板 / 自洽性 / 超范围拒绝；
3. 简支与连续梁跨中、中间支点、边支点、过渡段的逐值锚点；
4. 高度口径、ρ>1 截断、bi/li>0.25 超范围整章拒绝；
5. 报告对象 to_dict / as_report 往返、to_markdown / to_blocks 与 HTML 渲染；
6. 工作台配置默认零污染、非法配置显式拒绝、3D 报告与 UI opt-in 接线。
"""
from __future__ import annotations

import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import report_3d  # noqa: E402
import shear_lag_jtg as slj  # noqa: E402
import shear_lag_report as slr  # noqa: E402
import workbench_config as wc  # noqa: E402
from box_section_3d import BoxSection3D  # noqa: E402
from box_section_girder import GirderBoxSection3D  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def close(a: float, b: float, tol: float = 1e-9) -> bool:
    return abs(float(a) - float(b)) <= tol


def raises_value(fn, fragment: str = "") -> bool:
    try:
        fn()
    except ValueError as exc:
        return fragment in str(exc)
    return False


def main() -> int:
    # 1. 公式口径与规范常数锚点
    r = 0.06
    check("ρ_f 与 shear_lag_jtg 同源",
          close(slj.rho_mid(r), -6.44 * r**4 + 10.10 * r**3
                - 3.56 * r**2 - 1.44 * r + 1.08))
    check("ρ_s 与 shear_lag_jtg 同源",
          close(slj.rho_support(r), 21.86 * r**4 - 38.01 * r**3
                + 24.57 * r**2 - 7.67 * r + 1.27))
    check("表 4.3.4 五体系理论跨径",
          close(slj.theoretical_span(50, system="simple"), 50)
          and close(slj.theoretical_span(50, system="cantilever"), 75)
          and close(slj.theoretical_span(50, system="continuous_end"), 40)
          and close(slj.theoretical_span(50, system="continuous_mid"), 30)
          and close(slj.theoretical_span(50, system="continuous_support",
                                         l_left=50, l_right=60), 22))

    # 2. 截面几何推导
    s1 = BoxSection3D(h=2.5, tf=0.25, tw=0.4, n_cells=1, B=6.0)
    st1 = slr.flange_strips_from_section(s1)
    check("单室箱梁 b_i 划分与 B 自洽",
          st1["top"] == (3.0, 3.0) and st1["bottom"] == (3.0, 3.0)
          and close(sum(st1["top"]), 6.0) and close(st1["overhang_each"], 0.0)
          and st1["n_webs"] == 2)

    s2 = BoxSection3D(h=2.5, tf=0.25, tw=0.4, tw_mid=0.3, n_cells=2, B=10.0)
    st2 = slr.flange_strips_from_section(s2)
    check("双室箱梁三道腹板 b_i 自洽",
          len(st2["top"]) == 3 and st2["n_webs"] == 3
          and close(sum(st2["top"]), 10.0)
          and close(sum(st2["bottom"]), 10.0))

    g = GirderBoxSection3D(h=3.0, tf_top=0.28, tf_bot=0.22, tw=0.45,
                           n_cells=2, B_bot=10.0, B_top=14.0)
    stg = slr.flange_strips_from_section(g)
    check("悬挑顶板均分到两侧外腹板带",
          close(stg["overhang_each"], 2.0)
          and close(sum(stg["top"]), 14.0)
          and close(sum(stg["bottom"]), 10.0)
          and close(stg["top"][0] - stg["bottom"][0], 2.0)
          and close(stg["top"][-1] - stg["bottom"][-1], 2.0)
          and "悬挑" in stg["approx_note"])

    check("顶板窄于底板显式拒绝",
          raises_value(lambda: slr.flange_strips_from_section(
              {"h": 3.0, "tw": 0.4, "B_bot": 10.0, "B_top": 8.0, "n_cells": 1}),
              "顶板宽小于底板宽"))
    check("截面宽与划分不自洽显式拒绝",
          raises_value(lambda: slr.flange_strips_from_section(
              {"h": 3.0, "tw": 0.4, "B": 10.0, "cell_widths": (4.0,),
               "n_cells": 1}), "不自洽"))

    # 3. 简支工况逐值锚点
    rep_s = slr.build_shear_lag_report(s1, spans=[50.0], system="simple",
                                       positions=("mid", "support", "transition"))
    check("简支体系只出单跨且三位置/左右端齐全",
          len(rep_s.cases) == 10
          and {c.position for c in rep_s.cases}
          == {"mid", "support", "transition"}
          and {c.side for c in rep_s.cases} == {"", "left", "right"}
          and {c.flange for c in rep_s.cases} == {"top", "bottom"})
    mid = next(c for c in rep_s.cases if c.position == "mid" and c.flange == "top")
    expect = slj.effective_width(3.0, 50.0, zone="mid", h=2.5)
    check("简支跨中 ρ / b_mi 与规范公式逐值一致",
          close(mid.li, 50.0) and close(mid.rows[0]["rho"], expect["rho"])
          and close(mid.rows[0]["b_mi"], expect["b_mi"])
          and close(mid.b_eff_total, 2 * expect["b_mi"])
          and close(mid.ratio, 2 * expect["b_mi"] / 6.0))
    sup_left = next(c for c in rep_s.cases if c.position == "support"
                    and c.side == "left" and c.flange == "top")
    sup_right = next(c for c in rep_s.cases if c.position == "support"
                     and c.side == "right" and c.flange == "top")
    expect_s = slj.effective_width(3.0, 50.0, zone="support", h=2.5)
    check("简支左右支点段 ρ_s 与规范公式逐值一致",
          all(close(c.rows[0]["rho"], expect_s["rho"])
              and close(c.b_eff_total, 2 * expect_s["b_mi"])
              for c in (sup_left, sup_right)))
    tr_left = next(c for c in rep_s.cases if c.position == "transition"
                   and c.side == "left" and c.flange == "top")
    tr_right = next(c for c in rep_s.cases if c.position == "transition"
                    and c.side == "right" and c.flange == "top")
    expect_t = slj.effective_width_along_span(3.0, l=50.0, system="simple",
                                              x=5.0, h=2.5)
    check("左右过渡段 c=0.1l 与线性插值逐值一致",
          all(close(c.x, 5.0) and close(c.c, 5.0)
              and close(c.rows[0]["rho"], expect_t["rho"])
              and close(c.rows[0]["b_mi"], expect_t["b_mi"])
              and close(c.rows[0]["t"], 1.0)
              for c in (tr_left, tr_right)))

    # 4. 连续梁跨中 / 中间支点 / 过渡段理论跨径
    rep_2 = slr.build_shear_lag_report(
        s1, spans=[50.0, 60.0], system="continuous", positions=("mid",))
    check("两跨连续梁两跨均为边跨（0.8l，无中间跨）",
          all(close(c.li, 0.8 * l) and c.system == "continuous_end"
              for c, l in zip(rep_2.cases, (50.0, 50.0, 60.0, 60.0))))
    rep_c = slr.build_shear_lag_report(
        s1, spans=[50.0, 60.0, 70.0], system="continuous",
        positions=("mid", "support", "transition"), x_fraction=0.5)
    c1_mid = next(c for c in rep_c.cases
                  if c.span_index == 1 and c.position == "mid" and c.flange == "top")
    c2_mid = next(c for c in rep_c.cases
                  if c.span_index == 2 and c.position == "mid" and c.flange == "top")
    check("三跨连续梁边跨 / 中间跨跨中理论跨径",
          close(c1_mid.li, 0.8 * 50.0)
          and close(c2_mid.li, 0.6 * 60.0)
          and c1_mid.system == "continuous_end"
          and c2_mid.system == "continuous_mid")
    sup_cases = {(c.span_index, c.side): c for c in rep_c.cases
                 if c.position == "support" and c.flange == "top"}
    expect_li = {
        (1, "left"): 40.0, (1, "right"): 22.0,
        (2, "left"): 22.0, (2, "right"): 26.0,
        (3, "left"): 26.0, (3, "right"): 56.0,
    }
    check("三跨左右六个支点理论跨径逐点正确（含末跨右端 0.8l）",
          set(sup_cases) == set(expect_li)
          and all(close(sup_cases[k].li_support, v)
                  for k, v in expect_li.items()))
    c2_sup_left = sup_cases[(2, "left")]
    expect_sup = slj.effective_width(3.0, 22.0, zone="support", h=2.5)
    check("连续梁中间支点 ρ_s 逐值一致",
          close(c2_sup_left.rows[0]["rho"], expect_sup["rho"])
          and close(c2_sup_left.b_eff_total, 2 * expect_sup["b_mi"]))
    tr_cases = {(c.span_index, c.side): c for c in rep_c.cases
                if c.position == "transition" and c.flange == "top"}
    expect_c2_left = slj.effective_width_along_span(
        3.0, l=60.0, system="continuous_mid", x=3.0,
        l_left=50.0, l_right=60.0, h=2.5,
        support_system="continuous_support")
    expect_c2_right = slj.effective_width_along_span(
        3.0, l=60.0, system="continuous_mid", x=3.0,
        l_left=60.0, l_right=70.0, h=2.5,
        support_system="continuous_support")
    check("连续梁中间跨左右过渡段使用真实相邻跨且不降级",
          set(tr_cases) == set(expect_li)
          and all(close(tr_cases[k].li_support, v)
                  for k, v in expect_li.items())
          and close(tr_cases[(2, "left")].rows[0]["rho"], expect_c2_left["rho"])
          and close(tr_cases[(2, "right")].rows[0]["rho"], expect_c2_right["rho"])
          and close(tr_cases[(2, "left")].x, 3.0)
          and close(tr_cases[(2, "left")].c, 6.0)
          and not tr_cases[(2, "left")].degraded
          and not tr_cases[(2, "right")].degraded
          and not any(c.degraded for c in rep_c.cases))

    # 5. 高度口径 / ρ>1 截断 / 超范围拒绝
    rep_h = slr.build_shear_lag_report(
        {"h": 12.0, "tw": 0.4, "B": 6.0, "n_cells": 1},
        spans=[50.0], system="simple", positions=("mid",))
    check("h≥bi/0.3 取实际宽（govern=height）",
          rep_h.cases[0].rows[0]["govern"] == "height"
          and close(rep_h.cases[0].ratio, 1.0))
    rep_cap = slr.build_shear_lag_report(
        {"h": 2.0, "tw": 0.4, "B": 6.0, "n_cells": 1},
        spans=[500.0], system="simple", positions=("mid",))
    check("ρ>1 截到实际宽（govern=cap）",
          rep_cap.cases[0].rows[0]["govern"] == "cap"
          and close(rep_cap.cases[0].ratio, 1.0))
    check("bi/li>0.25 超出 §4.3.4 注1 整章拒绝",
          raises_value(lambda: slr.build_shear_lag_report(
              {"h": 2.0, "tw": 0.4, "B": 12.0, "n_cells": 1},
              spans=[10.0], system="simple", positions=("mid",)),
              "0.25"))
    check("非法体系 / 空跨径 / 多跨简支显式拒绝",
          raises_value(lambda: slr.build_shear_lag_report(
              s1, spans=[50.0], system="unknown"), "未知结构体系")
          and raises_value(lambda: slr.build_shear_lag_report(
              s1, spans=[], system="simple"), "非空")
          and raises_value(lambda: slr.build_shear_lag_report(
              s1, spans=[50.0, 60.0], system="simple"), "单跨"))
    check("非法 positions / x_fraction / flange 显式拒绝",
          raises_value(lambda: slr.build_shear_lag_report(
              s1, spans=[50.0], positions=("bad",)), "positions")
          and raises_value(lambda: slr.build_shear_lag_report(
              s1, spans=[50.0], x_fraction=1.5), "x_fraction")
          and raises_value(lambda: slr.build_shear_lag_report(
              s1, spans=[50.0], flange="side"), "flange"))

    # 6. 报告对象往返、Markdown / blocks / HTML 渲染
    d = rep_c.to_dict()
    back = slr.as_report(d)
    first = rep_c.cases[3]
    first_back = next(c for c in back.cases
                      if (c.span_index, c.position, c.side, c.flange)
                      == (first.span_index, first.position, first.side, first.flange))
    check("to_dict / as_report 往返一致",
          back is not None and len(back.cases) == len(rep_c.cases)
          and first_back.side == first.side
          and close(first_back.b_eff_total, first.b_eff_total)
          and back.spans == rep_c.spans)
    legacy = {"section_label": d["section_label"], "strips": d["strips"],
              "spans": d["spans"], "system": d["system"],
              "cases": [{k: v for k, v in c.items() if k != "side"}
                        for c in d["cases"]]}
    back_legacy = slr.as_report(legacy)
    check("旧版无 side 字典可回读并补空端标记",
          back_legacy is not None
          and all(c.side == "" for c in back_legacy.cases))
    md = rep_c.to_markdown()
    check("Markdown 含规范口径、有效宽比与边界",
          "JTG 3362-2018 §4.3.4" in md and "有效宽比" in md
          and "左端" in md and "右端" in md and "不含板梁耦合" in md)
    blocks = rep_c.to_blocks()
    check("blocks 结构与文案齐全",
          blocks[0]["type"] == "h1" and "§4.3.4" in str(blocks[0]["text"])
          and any(b["type"] == "bullets" for b in blocks)
          and any("右端" in str(b.get("text", "")) for b in blocks)
          and blocks[-1]["type"] == "note"
          and "0.25" in str(blocks[-1]["text"]))
    html = report_3d.render_html(report_3d.Report(
        title="有效宽度试渲染", subtitle="test", kind="grillage3d",
        blocks=blocks))
    check("报告块可经 report_3d.render_html 渲染",
          "箱梁翼缘有效宽度" in html and "b_eff" in html
          and "不含板梁耦合" in html)

    # 7. 配置与接线默认零污染
    cfg = wc.normalize_config({})
    sl_cfg = cfg["shear_lag_report"]
    check("高级配置默认关闭且无跨径",
          sl_cfg["enabled"] is False and sl_cfg["spans"] == []
          and sl_cfg["system"] == "continuous"
          and sl_cfg["positions"] == ["mid", "support", "transition"])
    base_dump = wc.dump_config({})
    check("配置模板含新段且旧配置不报错", '"shear_lag_report"' in base_dump)
    bad_cases = (
        {"shear_lag_report": {"enabled": 1}},
        {"shear_lag_report": {"system": "arch"}},
        {"shear_lag_report": {"spans": [-5]}},
        {"shear_lag_report": {"spans": "50"}},
        {"shear_lag_report": {"positions": []}},
        {"shear_lag_report": {"x_fraction": 0}},
        {"shear_lag_report": {"flange": "left"}},
    )
    check("非法配置逐项抛 WorkbenchConfigError",
          all(raises_value(lambda o=o: wc.normalize_config(o)) for o in bad_cases))
    src3 = (ROOT / "report_3d.py").read_text(encoding="utf-8")
    if src3.startswith('"""兼容 shim：'):
        # B3c-3：根目录 shim → bridgestudio/{result,report,ui}/ 实现文件
        _target = src3.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            src3 = _impl.read_text(encoding="utf-8")
    check("report_3d 默认 None 且 opt-in 追加附录",
          "shear_lag_report: Any | None = None" in src3
          and "if shear_lag_report is not None:" in src3
          and "slr.as_report(shear_lag_report)" in src3)
    ui_src = (ROOT / "ui_workbench.py").read_text(encoding="utf-8")
    if ui_src.startswith('"""兼容 shim：'):
        # B3c-3：根目录 shim → bridgestudio/{result,report,ui}/ 实现文件
        _target = ui_src.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            ui_src = _impl.read_text(encoding="utf-8")
    check("工作台 opt-in 展示且不补默认截面",
          "wb_shear_lag_report" in ui_src
          and "slr.build_shear_lag_report" in ui_src
          and "不推断、不补默认" in ui_src)
    mod_src = (ROOT / "shear_lag_report.py").read_text(encoding="utf-8")
    check("公式唯一委托 shear_lag_jtg，不写第二套多项式",
          "import shear_lag_jtg as slj" in mod_src
          and "slj.effective_width(" in mod_src
          and "slj.effective_width_along_span(" in mod_src
          and "-6.44" not in mod_src and "21.86" not in mod_src)

    failed = [name for name, ok, _ in CHECKS if not ok]
    for name, ok, detail in CHECKS:
        if not ok:
            print(f"FAIL  {name}  {detail}")
    print(f"\n{len(CHECKS) - len(failed)}/{len(CHECKS)} 剪力滞有效宽度报告守卫通过")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
