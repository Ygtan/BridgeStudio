#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""B-5 稳定批处理 CLI 与结构化结果契约守卫。

钉死：
  1. ``bridgestudio.solve_result`` v1 信封的 schema/版本/结果哈希/运行键校验；
  2. 三种版本化工程输入（ModelDoc v2 / ImportedProject v1 / 裸 ModelSpec3D）
     均走同一批处理入口，且损坏内容哈希一律拒绝；
  3. 唯一 run_id 目录、规范化 project.json、result.json、run_manifest.json
     与 ``--check-lineage`` 闭环；结果或输入被篡改时血缘校验必失败；
  4. 有内核时真跑 3D 批处理，确认同模型运行键确定且后端诊断进结果 JSON。
"""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import batch_solve as BS  # noqa: E402
import fem_eigen_3d as F  # noqa: E402
from bridgestudio.result.result_json import (RESULT_JSON_SCHEMA,
                                             RESULT_JSON_VERSION,
                                             build_envelope, dump_result_json,
                                             load_result_json,
                                             verify_result_json)  # noqa: E402
from result_3d import SolveResult  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def cli(*args: str) -> subprocess.CompletedProcess:
    return subprocess.run([sys.executable, str(ROOT / "batch_solve.py"), *args],
                          capture_output=True, text=True, cwd=str(ROOT))


DAT = "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT\n1,1,1,2\n"
BASE_META = {"solver_exe_sha256": "a" * 64, "solver_backend": "SimplicialLDLT",
             "solver_residual": 1e-12}


def make_res(**kw) -> SolveResult:
    meta = {**BASE_META, **kw.pop("meta", {})}
    return SolveResult(kind="grillage3d", solver="example_3d_grillage.exe",
                       dat_text=DAT, meta=meta, **kw)


def minimal_model():
    from model_spec_3d import (Boundary3D, ElemTypeDef3D, Element3D,
                               Material3D, ModelSpec3D, Node3D, RealConst3D,
                               Stage3D)
    n = 3
    return ModelSpec3D(
        title="batch_probe",
        nodes=[Node3D(id=i + 1, x=1.25 * i, y=0.0, z=0.0) for i in range(n + 1)],
        materials=[Material3D(id=1, E=2.06e11, dens=2500.0)],
        reals=[RealConst3D(id=1, A=0.18, IY=0.4, IZ=0.6, J=0.3, G=7.9e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=i + 1, etype=1, n1=i + 1, n2=i + 2)
                  for i in range(n)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
        stages=[Stage3D(id=1, activate=[1, 2, 3], loads=[])],
    )


def result_json_guards() -> None:
    print("\n[1] 结构化结果 JSON 契约")
    res = make_res()
    env = build_envelope(res, run_id="r1", project_sha256="f" * 64)
    check("信封 schema/版本/运行键/结果哈希齐全",
          env["schema"] == RESULT_JSON_SCHEMA
          and env["schema_version"] == RESULT_JSON_VERSION
          and env["fingerprint"] == res.fingerprint
          and env["run_key_sha256"] == res.run_key_sha256
          and len(env["result_sha256"]) == 64
          and env["backend_diagnostics"] == res.backend_diagnostics())
    with tempfile.TemporaryDirectory(prefix="bs_result_json_") as td:
        p, _ = dump_result_json(res, Path(td) / "result.json",
                                run_id="r1", project_sha256="f" * 64)
        ok, errs, data = verify_result_json(p, expected_project_sha256="f" * 64)
        check("落盘往返与 load_result_json 一致",
              ok and load_result_json(p)["result_sha256"] == env["result_sha256"])
        check("运行键/工程哈希不匹配会被检出",
              not verify_result_json(p, expected_run_key="0" * 64)[0]
              and not verify_result_json(p, expected_project_sha256="0" * 64)[0])
        d = json.loads(p.read_text(encoding="utf-8"))
        d["result"]["stats"] = {"nodes": 999}
        (Path(td) / "tampered.json").write_text(json.dumps(d), encoding="utf-8")
        check("篡改 result 内容 → result_sha256 校验失败",
              not verify_result_json(Path(td) / "tampered.json")[0])
        d2 = json.loads(p.read_text(encoding="utf-8"))
        d2["schema_version"] = 99
        (Path(td) / "badver.json").write_text(json.dumps(d2), encoding="utf-8")
        check("未知版本 → 拒绝", not verify_result_json(Path(td) / "badver.json")[0])


def project_adapter_guards() -> None:
    print("\n[2] 三类版本化工程输入与负例")
    with tempfile.TemporaryDirectory(prefix="bs_batch_input_") as td:
        td = Path(td)
        model = minimal_model()
        bare = td / "bare.json"
        bare.write_text(json.dumps(model.model_dump(mode="json")), encoding="utf-8")
        r = cli("--project", str(bare), "--out", str(td / "out"),
                "--dry-run", "--run-id", "bare1")
        check("裸 ModelSpec3D → dry-run 成功", r.returncode == 0, r.stderr.strip()[:120])
        check("规范化 project.json 带内容哈希",
              (td / "out" / "bare1" / "project.json").is_file()
              and len(json.loads((td / "out" / "bare1" / "project.json")
                                 .read_text(encoding="utf-8"))["control_sha256"]) == 64)

        from imported_project import ImportedProject
        imp = ImportedProject.from_model(model, source_format="native3d",
                                         source_name="probe.json")
        imp_p = td / "imported.json"
        imp.save(imp_p)
        r = cli("--project", str(imp_p), "--out", str(td / "out"),
                "--dry-run", "--run-id", "imp1")
        check("ImportedProject v1 → dry-run 成功", r.returncode == 0,
              r.stderr.strip()[:120])

        from model_doc import ModelDoc
        doc, _, _ = ModelDoc.from_text(
            "跨度30米的简支钢梁，矩形截面高1.2米宽0.6米，承受20kN/m均布荷载")
        doc_p = td / "doc.json"
        doc.save(doc_p)
        r = cli("--project", str(doc_p), "--out", str(td / "out"),
                "--dry-run", "--run-id", "doc1")
        check("ModelDoc v2 → dry-run 成功", r.returncode == 0,
              r.stderr.strip()[:120])
        bad = json.loads(doc_p.read_text(encoding="utf-8"))
        bad["content_sha256"] = "0" * 64
        bad_p = td / "doc_bad.json"
        bad_p.write_text(json.dumps(bad), encoding="utf-8")
        r = cli("--project", str(bad_p), "--out", str(td / "out"), "--dry-run")
        check("ModelDoc v2 内容哈希损坏 → 退出码 2", r.returncode == BS.EXIT_INPUT)
        unknown = td / "unknown.json"
        unknown.write_text('{"schema":"unknown","schema_version":1}', encoding="utf-8")
        r = cli("--project", str(unknown), "--out", str(td / "out"), "--dry-run")
        check("未知 schema → 退出码 2", r.returncode == BS.EXIT_INPUT)
        r = cli("--project", str(td / "missing.json"), "--out", str(td / "out"),
                "--dry-run")
        check("缺失文件 → 退出码 2", r.returncode == BS.EXIT_INPUT)


def offline_lineage_guards(bare: Path, out: Path) -> None:
    """不依赖内核的清单/血缘/追踪契约（云端 CI 同样必须真跑）。"""
    from bridgestudio.result.result_trace import (TRACE_SCHEMA,
                                                  TRACE_VERSION, bundle)
    r = cli("--project", str(bare), "--out", str(out),
            "--dry-run", "--run-id", "off1")
    mf = out / "off1" / "run_manifest.json"
    c = cli("--check-lineage", str(mf))
    check("dry-run 清单 --check-lineage 通过",
          r.returncode == 0 and c.returncode == 0,
          (c.stdout + c.stderr).strip()[-160:])
    pp = mf.parent / "project.json"
    orig_p = pp.read_text(encoding="utf-8")
    pp.write_text(orig_p.replace("batch_probe", "tampered"), encoding="utf-8")
    c_bad = cli("--check-lineage", str(mf))
    check("篡改规范化工程输入 → 离线血缘校验退出码 4",
          c_bad.returncode == BS.EXIT_LINEAGE)
    pp.write_text(orig_p, encoding="utf-8")
    tb = bare.parent / "traces.json"
    tb.write_text(json.dumps(bundle([])), encoding="utf-8")
    r2 = cli("--project", str(bare), "--out", str(out),
             "--dry-run", "--run-id", "off2", "--trace", str(tb))
    check("dry-run --trace 合法血缘包随运行归档并进入清单",
          r2.returncode == 0
          and (out / "off2" / "control_traces.json").is_file()
          and any(a.get("path", "").endswith("control_traces.json")
                  for a in json.loads((out / "off2" / "run_manifest.json")
                                      .read_text(encoding="utf-8"))["artifacts"]),
          f"schema={TRACE_SCHEMA} v{TRACE_VERSION}")
    tb.write_text('{"schema":"bad","schema_version":1,"traces":[]}',
                  encoding="utf-8")
    r3 = cli("--project", str(bare), "--out", str(out),
             "--dry-run", "--run-id", "off3", "--trace", str(tb))
    check("dry-run --trace 非法 schema → 退出码 2",
          r3.returncode == BS.EXIT_INPUT)


def live_guards() -> None:
    print("\n[3] 批处理血缘闭环（离线必跑 / 实机有内核时真跑）")
    with tempfile.TemporaryDirectory(prefix="bs_batch_live_") as td:
        td = Path(td)
        bare = td / "bare.json"
        bare.write_text(json.dumps(minimal_model().model_dump(mode="json")),
                        encoding="utf-8")
        out = td / "out"
        offline_lineage_guards(bare, out)
        if not F.fem_eigen_3d_available():
            print("  SKIP  未检出 FEM-Eigen 3D 内核（实机求解/后端诊断真跑跳过）")
            return
        r1 = cli("--project", str(bare), "--out", str(out), "--run-id", "live1")
        r2 = cli("--project", str(bare), "--out", str(out), "--run-id", "live2")
        ok = r1.returncode == 0 and r2.returncode == 0
        if not ok:
            check("真跑批处理 CLI（两次）", False,
                  (r1.stderr + r2.stderr).strip()[:200])
            return
        j1, j2 = json.loads(r1.stdout), json.loads(r2.stdout)
        check("真跑批处理写 result.json / run_manifest.json",
              Path(j1["result_json"]).is_file()
              and Path(j1["run_manifest"]).is_file())
        check("同模型运行键确定、run_id 独立",
              j1["run_key_sha256"] == j2["run_key_sha256"]
              and j1["run_id"] != j2["run_id"])
        mf = Path(j1["run_manifest"])
        c = cli("--check-lineage", str(mf))
        check("--check-lineage 通过", c.returncode == 0,
              (c.stdout + c.stderr).strip()[-160:])
        env = json.loads(Path(j1["result_json"]).read_text(encoding="utf-8"))
        check("结构化结果含后端诊断与真 exe 哈希",
              "backend_diagnostics" in env
              and len(env["backend_diagnostics"]["used_backend"]) > 0
              and len(env["result"]["meta"].get("solver_exe_sha256", "")) == 64)
        # 篡改 result.json 必须被血缘校验抓住
        rp = Path(j1["result_json"])
        orig = rp.read_text(encoding="utf-8")
        d = json.loads(orig)
        d["result"]["fingerprint"] = "0" * 12
        rp.write_text(json.dumps(d), encoding="utf-8")
        c_bad = cli("--check-lineage", str(mf))
        check("篡改 result.json → --check-lineage 退出码 4",
              c_bad.returncode == BS.EXIT_LINEAGE)
        rp.write_text(orig, encoding="utf-8")
        # 篡改规范化工程输入必须被清单哈希抓住
        pp = mf.parent / "project.json"
        orig_p = pp.read_text(encoding="utf-8")
        pp.write_text(orig_p.replace("batch_probe", "tampered"), encoding="utf-8")
        c_bad2 = cli("--check-lineage", str(mf))
        check("篡改 project.json → --check-lineage 退出码 4",
              c_bad2.returncode == BS.EXIT_LINEAGE)
        pp.write_text(orig_p, encoding="utf-8")
        # B-8 血缘包随运行归档，非法 schema 拒绝
        from bridgestudio.result.result_trace import (TRACE_SCHEMA,
                                                      TRACE_VERSION, bundle)
        tb = td / "traces.json"
        tb.write_text(json.dumps(bundle([])), encoding="utf-8")
        r3 = cli("--project", str(bare), "--out", str(out),
                 "--run-id", "live3", "--trace", str(tb))
        check("--trace 合法血缘包随运行归档并进入清单",
              r3.returncode == 0
              and (out / "live3" / "control_traces.json").is_file()
              and any(a.get("path", "").endswith("control_traces.json")
                      for a in json.loads((out / "live3" / "run_manifest.json")
                                          .read_text(encoding="utf-8"))["artifacts"]),
              f"schema={TRACE_SCHEMA} v{TRACE_VERSION}")
        tb.write_text('{"schema":"bad","schema_version":1,"traces":[]}',
                      encoding="utf-8")
        r4 = cli("--project", str(bare), "--out", str(out),
                 "--run-id", "live4", "--trace", str(tb))
        check("--trace 非法 schema → 退出码 2", r4.returncode == BS.EXIT_INPUT)


def main() -> int:
    result_json_guards()
    project_adapter_guards()
    live_guards()
    n_pass = sum(ok for _, ok, _ in CHECKS)
    print(f"\n汇总: {n_pass}/{len(CHECKS)} PASS")
    return 0 if n_pass == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
