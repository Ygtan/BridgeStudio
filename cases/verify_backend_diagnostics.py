#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""A-2 后端回退显式化守卫：请求/实际后端、回退原因、残差必须贯穿 JSON、计算书与界面。

评审 P1-8 的遗留尾巴是「内核摘要已写实际后端与回退原因，但 Python 出口未呈现」。
本守卫钉死：

  1. ``SolveResult.backend_diagnostics()`` 三态（fallback / recorded / unavailable）
     与请求后端推断（默认 LDLT / 显式 CHOLMOD）不臆造；
  2. ``to_dict()`` 结果 JSON 包含 ``backend_diagnostics`` 且可 JSON 化；
  3. ``fem_eigen_3d.parse_summary`` 解析内核 ``solver info`` 段 → Python meta
     → 诊断出口全链路一致；
  4. ``report_3d.build_document`` 把后端写进封面并让回退告警进入 HTML/DOCX
     共用的正文块（不是只进 ``Report.diagnostics``）；未回退时零告警；
  5. ``ui_3d`` 在回退时给出可见 ``st.warning``；
  6. ``Check.passed`` 已标弃用，判定只认 ``status``，``info`` 不计通过。
"""

from __future__ import annotations

import json
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import fem_eigen_3d  # noqa: E402
import report_3d  # noqa: E402
from result_3d import Check, SolveResult  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


DAT = "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT\n1,1,1,2\n"
SUMMARY = (
    "solver info\n"
    "backend=SparseLU fallback=1 residual=2.5e-12 solves=7\n"
    "fallback_reason=SimplicialLDLT 分解失败，回退 SparseLU\n"
)


def make(**meta) -> SolveResult:
    return SolveResult(kind="grillage3d", solver="example_3d_grillage.exe",
                       dat_text=DAT, meta=dict(meta))


def minimal_model():
    from model_spec_3d import (Boundary3D, ElemTypeDef3D, Element3D,
                               Material3D, ModelSpec3D, Node3D, RealConst3D)
    return ModelSpec3D(
        title="backend_probe",
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=5, y=0, z=0)],
        materials=[Material3D(id=1, E=2.06e11, dens=2500.0)],
        reals=[RealConst3D(id=1, A=0.18, IY=0.4, IZ=0.6, J=0.3, G=7.9e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
    )


def diagnostics_guards() -> None:
    print("\n[1] 后端诊断三态与请求后端推断")
    fb = make(solver_backend="SparseLU", solver_fallback=True,
              solver_fallback_reason="SimplicialLDLT 分解失败，回退 SparseLU",
              solver_residual=2.5e-12, solver_solves=7)
    d = fb.backend_diagnostics()
    check("回退态：status=fallback，请求/实际后端/原因/残差齐全",
          d["status"] == "fallback" and d["fallback"] is True
          and d["requested_backend"] == "SimplicialLDLT（内核默认）"
          and d["used_backend"] == "SparseLU"
          and "回退 SparseLU" in d["fallback_reason"]
          and d["residual"] == 2.5e-12 and d["solves"] == 7, str(d))
    chol = make(solver_backend="SparseLU", solver_fallback=True,
                solver_fallback_reason="CHOLMOD 分解失败")
    check("显式 CHOLMOD 回退：请求后端推断为 CHOLMOD",
          chol.backend_diagnostics()["requested_backend"] == "CHOLMOD（显式请求）")
    ok = make(solver_backend="SimplicialLDLT", solver_fallback=False,
              solver_residual=1e-13)
    d_ok = ok.backend_diagnostics()
    check("记录态：status=recorded，请求=实际，无回退告警",
          d_ok["status"] == "recorded" and d_ok["fallback"] is False
          and d_ok["requested_backend"] == d_ok["used_backend"] == "SimplicialLDLT"
          and not d_ok["fallback_reason"])
    none = make()
    check("无内核摘要：status=unavailable，不伪造后端",
          none.backend_diagnostics()["status"] == "unavailable"
          and none.backend_diagnostics()["used_backend"] == "未记录")
    explicit = make(solver_backend="SparseLU", solver_fallback=True,
                    solver_requested_backend="CHOLMOD（用户指定）",
                    solver_fallback_reason="CHOLMOD 失败")
    check("显式请求后端优先于原因推断",
          explicit.backend_diagnostics()["requested_backend"] == "CHOLMOD（用户指定）")

    print("\n[2] 结果 JSON 出口")
    payload = fb.to_dict()
    check("to_dict 含 backend_diagnostics 且与属性一致",
          payload["backend_diagnostics"] == d
          and payload["run_key"] == fb.run_key_payload())
    check("结果 JSON 可序列化", bool(json.dumps(payload, ensure_ascii=False, default=str)))


def chain_guards() -> None:
    print("\n[3] 内核摘要 → Python meta → 诊断 全链路")
    with tempfile.TemporaryDirectory(prefix="bs_backend_") as td:
        p = Path(td) / "result.txt"
        p.write_text(SUMMARY, encoding="utf-8")
        raw = fem_eigen_3d.parse_summary(p)
    si = raw.get("solver_info") or {}
    check("parse_summary 解析 solver info 段",
          si.get("backend") == "SparseLU" and si.get("fallback") == 1
          and "SimplicialLDLT" in str(si.get("fallback_reason", ""))
          and si.get("residual") == 2.5e-12, str(si))
    res = make(solver_backend=si.get("backend", ""),
               solver_fallback=bool(si.get("fallback", 0)),
               solver_fallback_reason=si.get("fallback_reason", ""),
               solver_residual=si.get("residual"),
               solver_solves=si.get("solves"))
    bd = res.backend_diagnostics()
    check("摘要字段进入诊断出口且回退可见",
          bd["used_backend"] == "SparseLU" and bd["fallback"] is True
          and bd["requested_backend"] == "SimplicialLDLT（内核默认）")


def report_and_ui_guards() -> None:
    print("\n[4] 计算书与界面出口")
    model = minimal_model()
    fb = make(solver_backend="SparseLU", solver_fallback=True,
              solver_fallback_reason="SimplicialLDLT 分解失败，回退 SparseLU",
              solver_residual=2.5e-12)
    rep = report_3d.build_document(fb, model, project="backend_probe")
    html = report_3d.render_html(rep)
    meta_text = " ".join(v for _, v in rep.meta)
    blocks_text = " ".join(str(b.get("text") or "") for b in rep.blocks
                           if isinstance(b, dict))
    check("计算书封面写明求解后端与运行键指纹",
          "求解后端" in dict(rep.meta)
          and "SparseLU" in meta_text and "SimplicialLDLT" in meta_text
          and fb.fingerprint in meta_text)
    check("回退告警进入正文块与 HTML（HTML/DOCX/PDF 共用）",
          "求解后端回退告警" in blocks_text and "求解后端回退告警" in html,
          "fallback note in blocks")
    check("Report.diagnostics 同步保留回退告警",
          any("求解后端回退告警" in x for x in rep.diagnostics))
    ok = make(solver_backend="SimplicialLDLT", solver_fallback=False,
              solver_residual=1e-13)
    rep_ok = report_3d.build_document(ok, model, project="backend_ok")
    html_ok = report_3d.render_html(rep_ok)
    check("未回退时计算书不产生回退告警",
          "求解后端回退告警" not in html_ok
          and "未回退" in " ".join(v for _, v in rep_ok.meta))
    ui_src = (ROOT / "bridgestudio/ui/ui_3d.py").read_text(encoding="utf-8")
    check("UI 回退时给出可见 st.warning 并展示后端/残差",
          'if _bd["fallback"]:' in ui_src
          and "st.warning(" in ui_src
          and "后端 {_bd['used_backend']}" in ui_src)


def status_guards() -> None:
    print("\n[5] Check.passed 弃用与 status 唯一判定")
    src = (ROOT / "bridgestudio/result/result_3d.py").read_text(encoding="utf-8")
    c_info = Check(name="未验", ok=False, level="info")
    c_pass = Check(name="通过", ok=True)
    c_fail = Check(name="不通过", ok=False)
    check("info 项的 passed 兼容值不再用于合格判定",
          c_info.status == "info" and c_info.label == "说明"
          and c_pass.status == "pass" and c_fail.status == "fail")
    check("Check.passed 已明确标注弃用并指向 status",
          "**已弃用" in src and "一律以 :attr:`status` 为准" in src)
    check("Check.to_dict 同时输出 status 与兼容 passed",
          c_info.to_dict()["status"] == "info"
          and c_info.to_dict()["passed"] is True)


def main() -> int:
    diagnostics_guards()
    chain_guards()
    report_and_ui_guards()
    status_guards()
    n_pass = sum(ok for _, ok, _ in CHECKS)
    print(f"\n汇总: {n_pass}/{len(CHECKS)} PASS")
    return 0 if n_pass == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
