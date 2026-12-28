#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""能力判定诊断与斜拉桥 Word 结论口径守卫（外部审核 P2 细项，可注册 CI）。

对应外部第三方审核中两条 P2 缺陷：
1. ``model_doc.capability()`` 捕获全部异常后将三维求解标为不可用，界面看不到
   原始失败原因。修法保持 ``dict[str, bool]`` 返回契约不变，新增
   ``capability_diagnostics()`` 暴露异常阶段/类型/消息，并由 ``ui_3d`` 显示；
2. 斜拉桥 Word 结论以恒载成桥态最小索力安全系数写出「满足规范」，却同时声明
   本计算仅含恒载成桥态。修法把该指标限定为恒载成桥态单工况量级判据，
   明确不构成规范验算结论。

默认零污染：不调用任何内核 exe，不改默认 ``.dat``、计算书与能力矩阵。
"""
from __future__ import annotations

import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import model_doc as md  # noqa: E402
import report_docx as rd  # noqa: E402
import solver_3d as s3  # noqa: E402
from result_3d import CABLE_SAFETY_MIN  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def _sample_data(sf_min: float) -> dict:
    return {
        "iters": 6, "closure_err": 1e-7, "n_cable": 2,
        "Tmin": 1.0e6, "Tmax": 2.0e6, "deck_share_pct": 80.0,
        "sf_min": sf_min, "camber_min": -10.0, "camber_max": 10.0,
        "camber_ratio": 1200.0, "camber_rows": [],
        "elong_rate": 0.0005, "elong_min": 2.0, "elong_max": 4.0,
        "sigma_min": 100e6, "sigma_max": 450e6, "fpu": 1860.0,
        "area": 0.01, "break_load": 18.6e6, "uniformity": 2.0,
        "cables": [{
            "group": "中跨", "elem": 1, "x": 100.0, "Ltarget": 100.0,
            "L0": 99.9, "elong_mm": 3.0, "T": 2.0e6, "sigma": 200e6,
            "sf": sf_min,
        }],
    }


def _render_cable_report(sf_min: float) -> str:
    """用真实 _Writer 渲染第 5/7 章，核对 Word 实际落地文本。"""
    from docx import Document

    w = rd._Writer(Document())
    d = _sample_data(sf_min)
    rd._sec_5_cables(w, d)
    rd._sec_7_conclusion(w, d)
    lines = [p.text for p in w.doc.paragraphs]
    for tab in w.doc.tables:
        for row in tab.rows:
            lines.append(" ".join(c.text for c in row.cells))
    return "\n".join(lines)


def main() -> int:
    # ---- 1) capability() 契约与诊断基线 ----
    doc = md.ModelDoc("grillage3d", dimension="3d")
    baseline = doc.to_dat() if hasattr(doc.model, "nodes") else None
    cap = doc.capability()
    check("capability() 仍返回纯 bool 契约",
          all(isinstance(v, bool) for v in cap.values()), str(cap))
    diag = doc.capability_diagnostics()
    check("正常 3D 判定诊断 ok=True 且无错误文本",
          diag["ok"] is True and diag["error_type"] is None
          and diag["error"] is None, str(diag))
    check("诊断接口返回只读副本",
          isinstance(diag, dict) and diag is not doc.capability_diagnostics())

    # ---- 2) detect_kind 异常：保留阶段/类型/消息 ----
    orig_detect = s3.detect_kind
    s3.detect_kind = lambda _m: (_ for _ in ()).throw(
        RuntimeError("KILL_DETECT_KIND"))
    try:
        cap2 = doc.capability()
        d2 = doc.capability_diagnostics()
        check("detect_kind 异常时 capability 仍守 bool 契约",
              all(isinstance(v, bool) for v in cap2.values()), str(cap2))
        check("detect_kind 异常时 solve3d=False",
              cap2["solve3d"] is False)
        check("detect_kind 异常原因不被吞掉",
              d2["ok"] is False and d2["stage"] == "detect_kind"
              and d2["error_type"] == "RuntimeError"
              and "KILL_DETECT_KIND" in (d2["error"] or ""), str(d2))
        check("detail 含阶段与原始异常",
              "detect_kind" in (d2["detail"] or "")
              and "KILL_DETECT_KIND" in (d2["detail"] or ""))
    finally:
        s3.detect_kind = orig_detect

    # ---- 3) capabilities 异常：保留阶段/类型/消息 ----
    orig_caps = s3.capabilities
    s3.capabilities = lambda: (_ for _ in ()).throw(
        ValueError("KILL_CAPABILITIES"))
    try:
        cap3 = doc.capability()
        d3 = doc.capability_diagnostics()
        check("capabilities 异常时 solve3d=False",
              cap3["solve3d"] is False)
        check("capabilities 异常原因不被吞掉",
              d3["ok"] is False and d3["stage"] == "capabilities"
              and d3["error_type"] == "ValueError"
              and "KILL_CAPABILITIES" in (d3["error"] or ""), str(d3))
    finally:
        s3.capabilities = orig_caps

    # ---- 4) stage_nl 分支异常：保留阶段/类型/消息 ----
    nl_doc = md.ModelDoc("cable_stayed", dimension="3d",
                         params={"staged": True, "nonlinear_stages": True})
    s3.capabilities = lambda: (_ for _ in ()).throw(
        OSError("KILL_STAGE_NL"))
    try:
        cap4 = nl_doc.capability()
        d4 = nl_doc.capability_diagnostics()
        check("stage_nl 分支异常时 solve3d=False",
              cap4["solve3d"] is False)
        check("stage_nl 分支异常原因不被吞掉",
              d4["ok"] is False and d4["stage"] == "capabilities:stage_nl"
              and d4["error_type"] == "OSError"
              and "KILL_STAGE_NL" in (d4["error"] or ""), str(d4))
    finally:
        s3.capabilities = orig_caps

    # ---- 5) 异常恢复后诊断重置，不留旧污染 ----
    doc.capability()
    d5 = doc.capability_diagnostics()
    check("异常恢复后诊断重置",
          d5["ok"] is True and d5["error"] is None, str(d5))
    if baseline is not None:
        check("默认 .dat 不受诊断链影响", doc.to_dat() == baseline)

    # ---- 6) UI 接线：显示原始失败原因 ----
    ui_src = (ROOT / "ui_3d.py").read_text(encoding="utf-8")
    if ui_src.startswith('"""兼容 shim：'):
        # B3c-3：根目录 shim → bridgestudio/{result,report,ui}/ 实现文件
        _target = ui_src.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            ui_src = _impl.read_text(encoding="utf-8")
    block = ui_src.split('if not cap["fem_eigen"]:', 1)[1].split("return", 1)[0]
    check("ui_3d 内核不可用分支读取能力诊断",
          "capability_diagnostics()" in block, block[:200])
    check("ui_3d 显示原始失败类型与消息",
          "diag['error_type']" in block and "diag['error']" in block)

    # ---- 7) 斜拉桥 Word 结论口径（真实渲染文本） ----
    rd_src = (ROOT / "report_docx.py").read_text(encoding="utf-8")
    if rd_src.startswith('"""兼容 shim：'):
        # B3c-3：根目录 shim → bridgestudio/{result,report,ui}/ 实现文件
        _target = rd_src.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            rd_src = _impl.read_text(encoding="utf-8")
    check("源码不再出现旧「满足规范不小于」绝对结论",
          "满足规范不小于" not in rd_src)
    check("源码不再出现「安全系数满足 JTG」绝对结论",
          "安全系数满足 JTG" not in rd_src)
    check("源码不再出现「已满足全部校核」绝对结论",
          "已满足全部校核" not in rd_src)

    ok_txt = _render_cable_report(CABLE_SAFETY_MIN + 0.5)
    bad_txt = _render_cable_report(CABLE_SAFETY_MIN - 0.5)
    check("通过分支写明不构成规范验算结论",
          "不构成规范验算结论" in ok_txt and "恒载成桥态单工况" in ok_txt)
    check("通过分支表内写明恒载态通过",
          "恒载态通过" in ok_txt)
    check("通过分支不含旧规范满足表述",
          "满足规范" not in ok_txt and "已满足全部校核" not in ok_txt)
    check("不通过分支写明恒载态量级判据不满足",
          "恒载态不满足" in bad_txt and "恒载成桥态单工况" in bad_txt)
    check("不通过分支不含旧规范满足表述",
          "不满足规范要求" not in bad_txt)

    failed = [name for name, ok, _ in CHECKS if not ok]
    for name, ok, detail in CHECKS:
        if not ok:
            print(f"FAIL  {name}  {detail}")
    print(f"\n{len(CHECKS) - len(failed)}/{len(CHECKS)} 能力诊断与斜拉桥 Word 口径守卫通过")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
