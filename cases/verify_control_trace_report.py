#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""B-8 控制结果血缘进计算书守卫（HTML / DOCX / CSV 五出口共用报告层）。

钉死：
  1. ``report_3d.build_document(..., control_traces=...)`` 仅在显式传入或
     ``res.meta['control_trace_bundle_path']`` 指向合法审计包时追加血缘表；
     默认零污染（既有报告逐字节不变）；
  2. 审计包逐条列出控制结果、结论、规范条款、定位与缺口；「未校核完成」
     不冒充通过，且 ``ready_for_conclusion=False`` 明确写进表注；
  3. HTML 与 DOCX 两种渲染出口都能读到同一份表与结论；
  4. 非法 schema/版本一律拒绝追加，不把坏包写进计算书；
  5. 有内核时验证 ``batch_solve.py --trace`` → result.json → 计算书端到端血缘。
"""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import fem_eigen_3d as F  # noqa: E402
import report_2d  # noqa: E402
import report_3d  # noqa: E402
from bridgestudio.result.result_json import load_result_json  # noqa: E402
from bridgestudio.result.result_trace import (CONCLUSION_COMPLETE,  # noqa: E402
                                              CONCLUSION_INCOMPLETE,
                                              TRACE_SCHEMA, TRACE_VERSION,
                                              ControlTrace, bundle,
                                              write_trace_bundle)
from result_3d import SolveResult  # noqa: E402
from solve_2d import Solve2DResult  # noqa: E402
from bridge_spec import BridgeSpec  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


DAT = "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT\n1,1,1,2\n"
BASE_META = {"solver_exe_sha256": "a" * 64, "solver_backend": "SimplicialLDLT"}


def make_res(**meta) -> SolveResult:
    return SolveResult(kind="grillage3d", solver="example_3d_grillage.exe",
                       dat_text=DAT, meta={**BASE_META, **meta})


def minimal_model():
    from model_spec_3d import (Boundary3D, ElemTypeDef3D, Element3D,
                               Material3D, ModelSpec3D, Node3D, RealConst3D)
    return ModelSpec3D(
        title="trace_report_probe",
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=5, y=0, z=0)],
        materials=[Material3D(id=1, E=2.06e11, dens=2500.0)],
        reals=[RealConst3D(id=1, A=0.18, IY=0.4, IZ=0.6, J=0.3, G=7.9e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
    )


def sample_bundle() -> dict:
    good = ControlTrace(
        check_name="正截面抗弯", status="pass",
        location={"stage": 3, "load_case": "基本组合", "element": 12,
                  "end": "j", "fiber": "bottom"},
        code_version="JTG 3362-2018", code_clause="§5.2.1",
        parameter_sources=[{"name": "fck", "value": 26.8, "source": "材料表"}],
        value=1200.0, limit=1500.0, unit="kN*m")
    gaps = ControlTrace(
        check_name="并发汽车设计内力 ULS E2/i", status="pass",
        location={"load_case": "汽车并发", "combination": "ULS", "element": 2, "end": "i"},
        code_version="JTG D60-2015", code_clause="§4.3.1",
        parameter_sources=[{"name": "My", "value": 8e5, "source": "concurrent_3d#ULS#1"}],
        value=8e5, unit="N*m",
        unverified=["控制车辆位置未追溯（state_id 无轮位映射）",
                    "应力纤维与截面验算输入未追溯"])
    return bundle([good, gaps])


def docx_text(path: Path) -> str:
    with zipfile.ZipFile(path) as z:
        xml = z.read("word/document.xml").decode("utf-8", errors="replace")
    return xml.replace("</w:t>", "").replace("<w:t>", "")


def report_guards() -> None:
    print("\n[1] 控制血缘表进报告层（ opt-in / 零污染）")
    model = minimal_model()
    data = sample_bundle()
    res = make_res()
    plain = report_3d.build_document(res, model, project="trace_probe")
    check("默认不追加血缘表（既有报告零污染）",
          "control_trace_table" not in plain.tables
          and not any("控制结果血缘审计" == b.get("text") for b in plain.blocks))

    rep = report_3d.build_document(res, model, project="trace_probe",
                                   control_traces=data)
    tb = rep.tables.get("control_trace_table")
    check("血缘表列名与逐条内容完整",
          tb is not None and tb["headers"][0] == "控制结果"
          and len(tb["rows"]) == 2
          and any(r[0] == "正截面抗弯" and r[1] == CONCLUSION_COMPLETE
                  and "JTG 3362-2018 §5.2.1" in r[2] and "fiber=bottom" in r[3]
                  for r in tb["rows"])
          and any(r[1] == CONCLUSION_INCOMPLETE and "控制车辆位置未追溯" in r[4]
                  for r in tb["rows"]))
    check("表注写明结论门与不可汇总结论",
          "ready_for_conclusion" not in tb["note"]
          and "不可汇总结论" in tb["note"]
          and "未校核完成" in tb["note"] and "不冒充通过" in tb["note"],
          tb["note"])

    with tempfile.TemporaryDirectory(prefix="bs_trace_rep_") as td:
        td = Path(td)
        hp = report_3d.write_html(rep, td / "report.html")
        ht = hp.read_text(encoding="utf-8")
        check("HTML 出口含血缘章、结论与缺口",
              "控制结果血缘审计" in ht and "正截面抗弯" in ht
              and CONCLUSION_INCOMPLETE in ht and "控制车辆位置未追溯" in ht
              and "不可汇总结论" in ht)
        dp = report_3d.write_docx(rep, td / "report.docx")
        dt = docx_text(dp)
        check("DOCX 出口含同一血缘表与缺口",
              "控制结果血缘审计" in dt and "正截面抗弯" in dt
              and CONCLUSION_INCOMPLETE in dt and "控制车辆位置未追溯" in dt)
        hp0 = report_3d.write_html(plain, td / "plain.html")
        check("默认 HTML 出口不含血缘章", "控制结果血缘审计" not in hp0.read_text(encoding="utf-8"))

        # 通过 res.meta 自动消费 --trace 落盘包
        p = write_trace_bundle(data, td / "control_traces.json")
        auto = report_3d.build_document(
            make_res(control_trace_bundle_path=str(p)), model, project="trace_auto")
        check("res.meta.control_trace_bundle_path 自动消费",
              "control_trace_table" in auto.tables
              and len(auto.tables["control_trace_table"]["rows"]) == 2)
        bad = td / "bad_traces.json"
        bad.write_text('{"schema":"bad","schema_version":1,"traces":[]}', encoding="utf-8")
        ignored = report_3d.build_document(
            make_res(control_trace_bundle_path=str(bad)), model, project="trace_bad")
        check("非法 schema/版本审计包不进报告",
              "control_trace_table" not in ignored.tables)
        check("schema 标识固定", data["schema"] == TRACE_SCHEMA
              and data["schema_version"] == TRACE_VERSION)


def batch_guards() -> None:
    print("\n[2] batch_solve --trace → result.json → 计算书端到端（无内核 SKIP）")
    if not F.fem_eigen_3d_available():
        print("  SKIP  未检出 FEM-Eigen 3D 内核（报告层契约已全跑）")
        return
    from model_spec_3d import (Boundary3D, ElemTypeDef3D, Element3D,
                               Material3D, ModelSpec3D, Node3D, RealConst3D,
                               Stage3D)
    with tempfile.TemporaryDirectory(prefix="bs_trace_e2e_") as td:
        td = Path(td)
        model = ModelSpec3D(
            title="trace_e2e",
            nodes=[Node3D(id=i + 1, x=1.25 * i, y=0.0, z=0.0) for i in range(4)],
            materials=[Material3D(id=1, E=2.06e11, dens=2500.0)],
            reals=[RealConst3D(id=1, A=0.18, IY=0.4, IZ=0.6, J=0.3, G=7.9e10)],
            etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
            elements=[Element3D(id=i + 1, etype=1, n1=i + 1, n2=i + 2)
                      for i in range(3)],
            boundaries=[Boundary3D(node=1, dofs=(1, 6))],
            stages=[Stage3D(id=1, activate=[1, 2, 3], loads=[])],
        )
        proj = td / "bare.json"
        proj.write_text(json.dumps(model.model_dump(mode="json")), encoding="utf-8")
        tb = td / "traces.json"
        write_trace_bundle(sample_bundle(), tb)
        r = subprocess.run(
            [sys.executable, str(ROOT / "batch_solve.py"),
             "--project", str(proj), "--out", str(td / "out"),
             "--run-id", "e2e1", "--trace", str(tb)],
            capture_output=True, text=True, cwd=str(ROOT))
        check("批处理 --trace 实机成功", r.returncode == 0, r.stderr.strip()[:160])
        if r.returncode != 0:
            return
        run_dir = td / "out" / "e2e1"
        env = load_result_json(run_dir / "result.json")
        ct_path = env["result"]["meta"].get("control_trace_bundle_path", "")
        check("result.json 记录血缘包路径且文件已归档",
              ct_path and Path(ct_path).is_file()
              and (run_dir / "control_traces.json").is_file())
        rep = report_3d.build_document(
            make_res(control_trace_bundle_path=ct_path), model, project="trace_e2e")
        check("端到端计算书自动带出控制血缘表",
              "control_trace_table" in rep.tables
              and len(rep.tables["control_trace_table"]["rows"]) == 2)


def report_2d_guards() -> None:
    print("\n[3] 2D 计算书接入同一血缘表（opt-in / 零污染）")
    spec = BridgeSpec()
    data = sample_bundle()
    plain = report_2d.build_2d_document(Solve2DResult(), spec)
    check("2D 默认不追加血缘表（既有报告零污染）",
          "control_trace_table" not in plain.tables
          and not any("控制结果血缘审计" == b.get("text") for b in plain.blocks))

    rep = report_2d.build_2d_document(Solve2DResult(), spec, control_traces=data)
    tb = rep.tables.get("control_trace_table")
    check("2D 血缘表与 3D 同表同源（结论/条款/定位/缺口）",
          tb is not None and tb["headers"] == report_3d._control_trace_table(data)[0]["headers"]
          and len(tb["rows"]) == 2
          and any(r[0] == "正截面抗弯" and r[1] == CONCLUSION_COMPLETE
                  and "fiber=bottom" in r[3] for r in tb["rows"])
          and any(r[1] == CONCLUSION_INCOMPLETE and "控制车辆位置未追溯" in r[4]
                  for r in tb["rows"])
          and "不可汇总结论" in tb["note"])

    with tempfile.TemporaryDirectory(prefix="bs_trace_2d_") as td:
        td = Path(td)
        hp = report_3d.write_html(rep, td / "report2d.html")
        ht = hp.read_text(encoding="utf-8")
        dp = report_3d.write_docx(rep, td / "report2d.docx")
        dt = docx_text(dp)
        check("2D HTML / DOCX 出口含同一血缘表与缺口",
              "控制结果血缘审计" in ht and CONCLUSION_INCOMPLETE in ht
              and "控制车辆位置未追溯" in ht
              and "控制结果血缘审计" in dt and CONCLUSION_INCOMPLETE in dt
              and "控制车辆位置未追溯" in dt)
        hp0 = report_3d.write_html(plain, td / "plain2d.html")
        check("2D 默认 HTML 出口不含血缘章",
              "控制结果血缘审计" not in hp0.read_text(encoding="utf-8"))
        p = write_trace_bundle(data, td / "control_traces.json")
        r_auto = Solve2DResult()
        r_auto.meta = {"control_trace_bundle_path": str(p)}
        auto = report_2d.build_2d_document(r_auto, spec)
        check("2D res.meta.control_trace_bundle_path 自动消费",
              "control_trace_table" in auto.tables
              and len(auto.tables["control_trace_table"]["rows"]) == 2)
        bad = td / "bad_traces.json"
        bad.write_text('{"schema":"bad","schema_version":1,"traces":[]}', encoding="utf-8")
        r_bad = Solve2DResult()
        r_bad.meta = {"control_trace_bundle_path": str(bad)}
        ignored = report_2d.build_2d_document(r_bad, spec)
        check("2D 非法 schema/版本审计包不进报告",
              "control_trace_table" not in ignored.tables)
        _, paths = report_2d.build_and_write(
            Solve2DResult(), spec, td / "out", control_traces=data, pdf=False)
        check("2D build_and_write 透传 control_traces",
              "控制结果血缘审计" in paths["html"].read_text(encoding="utf-8"))


def main() -> int:
    report_guards()
    report_2d_guards()
    batch_guards()
    n_pass = sum(ok for _, ok, _ in CHECKS)
    print(f"\n汇总: {n_pass}/{len(CHECKS)} PASS")
    return 0 if n_pass == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
