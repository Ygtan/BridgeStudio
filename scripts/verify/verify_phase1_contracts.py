"""阶段 1 第一批契约：版本化工程文件、结果模式与运行清单可复核。"""

from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
import copy
import json
import tempfile
from pathlib import Path

from console_utf8 import setup_console
setup_console()

from artifact_lineage import (PROJECT_INPUT_UNITS, PROJECT_SCHEMA,
                              PROJECT_SCHEMA_VERSION, RESULT_SCHEMA,
                              RESULT_SCHEMA_VERSION, build_run_manifest,
                              verify_run_manifest, write_run_manifest)
from model_doc import ModelDoc

PASS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    PASS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def expect_value_error(fn) -> bool:
    try:
        fn()
    except ValueError:
        return True
    return False


def project_tests() -> None:
    print("\n[1] 版本化工程文件：v2、v1 迁移、防误改与原子保存")
    doc, source, _ = ModelDoc.from_text(
        "跨度30米的简支钢梁，矩形截面高1.2米宽0.6米，承受20kN/m均布荷载")
    d = doc.to_dict()
    check("工程对象写 schema/version",
          d["schema"] == PROJECT_SCHEMA
          and d["schema_version"] == PROJECT_SCHEMA_VERSION == 2)
    check("工程对象声明输入单位并固定", d["units"] == PROJECT_INPUT_UNITS)
    check("工程对象有 64 位内容哈希", len(d["content_sha256"]) == 64)
    check("自然语言来源和输入哈希进入 provenance",
          d["provenance"].get("source") == source
          and len(d["provenance"].get("input_sha256", "")) == 64)

    with tempfile.TemporaryDirectory(prefix="bs_project_v2_") as td:
        p = Path(td) / "nested" / "project.json"
        doc.save(p)
        back = ModelDoc.load(p)
        check("v2 保存/读取往返保持 dat 与内容哈希",
              back.to_dat() == doc.to_dat()
              and back.content_sha256 == doc.content_sha256
              and back.provenance == doc.provenance)

        v1 = {"version": 1, "kind": doc.kind, "dimension": doc.dimension,
              "params": copy.deepcopy(doc.params)}
        migrated = ModelDoc.from_dict(v1)
        migrated_d = migrated.to_dict()
        check("v1 自动迁移为 v2 且数值模型不变",
              migrated.to_dat() == doc.to_dat()
              and migrated_d["schema_version"] == 2
              and migrated.provenance.get("migrated_from_version") == 1)

        tampered = copy.deepcopy(d)
        tampered["params"]["h"] = float(tampered["params"]["h"]) + 0.1
        check("v2 内容被改但哈希未改时默认拒绝",
              expect_value_error(lambda: ModelDoc.from_dict(tampered)))
        manual = ModelDoc.from_dict(tampered, verify_integrity=False)
        check("人工编辑可显式绕过校验读取",
              abs(float(manual.params["h"]) - float(tampered["params"]["h"])) < 1e-12)

        wrong_units = copy.deepcopy(d)
        wrong_units["units"]["length"] = "mm"
        check("单位声明不一致拒绝猜测换算",
              expect_value_error(
                  lambda: ModelDoc.from_dict(wrong_units, verify_integrity=False)))
        future = copy.deepcopy(d)
        future["schema_version"] = 99
        check("未知未来版本明确拒绝",
              expect_value_error(lambda: ModelDoc.from_dict(future)))
        missing = copy.deepcopy(d)
        missing.pop("params")
        check("缺 params 不静默补默认模型",
              expect_value_error(
                  lambda: ModelDoc.from_dict(missing, verify_integrity=False)))

        bad = ModelDoc("beam", {"h": float("nan")})
        bad_path = Path(td) / "bad.json"
        failed = expect_value_error(lambda: bad.save(bad_path))
        leftover = list(Path(td).glob("bad.json.*.tmp"))
        check("非有限参数原子写盘失败且不留半文件",
              failed and not bad_path.exists() and not leftover)

        parent = doc.to_dict()
        child, _, _ = ModelDoc.from_text(
            "跨度改为40米", prev=doc)
        check("上下文修改记录父工程内容哈希",
              child.to_dict()["provenance"].get("parent_content_sha256")
              == parent["content_sha256"])


def manifest_tests() -> None:
    print("\n[2] 运行清单：统一模式、全文件哈希与篡改检测")
    with tempfile.TemporaryDirectory(prefix="bs_manifest_contract_") as td:
        root = Path(td)
        inp = root / "case.dat"; inp.write_text("*END\n", encoding="utf-8")
        exe = root / "solver.bin"; exe.write_bytes(b"fake-solver-v1")
        result = root / "case.result"; result.write_text("result-v1\n", encoding="utf-8")
        artifact = root / "case.svg"; artifact.write_text("<svg></svg>\n", encoding="utf-8")
        manifest = build_run_manifest(
            status="success", input_path=inp, solver_path=exe,
            result_path=result, artifacts=[artifact],
            fields={"analysis_options": {"mode": "test"}})
        mp = write_run_manifest(root, manifest)
        ok, errors, loaded = verify_run_manifest(mp)
        check("新建清单模式与运行 ID 可校验",
              ok and not errors and loaded["schema_version"] == 1
              and len(loaded["run_id"]) == 32)
        artifact.write_text("tampered\n", encoding="utf-8")
        ok2, errors2, _ = verify_run_manifest(mp)
        check("任一清单产物变化都可定位哈希失败",
              not ok2 and any("artifacts[0]" in e and "SHA-256" in e for e in errors2))


def imported_project_tests() -> None:
    print("\n[3] MCT/APDL 导入网格工程包：显式模型往返、来源与防误改")
    from grillage_3d import build_box_grillage_3d
    from imported_project import ImportedProject, IMPORTED_PROJECT_SCHEMA

    model = build_box_grillage_3d()
    p = ImportedProject.from_model(
        model, source_format="mct", source_name="bridge.mct",
        source_bytes=b"*NODE\n1 0 0 0\n",
        report={"warnings": ["测试告警"]})
    d = p.to_dict()
    check("导入工程有独立 schema/version/单位/来源",
          d["schema"] == IMPORTED_PROJECT_SCHEMA and d["schema_version"] == 1
          and d["model_type"] == "ModelSpec3D" and d["source_format"] == "mct"
          and len(d["source_sha256"]) == 64 and len(d["content_sha256"]) == 64)
    with tempfile.TemporaryDirectory(prefix="bs_imported_project_") as td:
        fp = Path(td) / "imported.bridge-import.json"
        p.save(fp)
        check("导入工程包落盘后可被默认完整性校验读取", load_ok(fp))
        q = ImportedProject.load(fp)
        check("导入网格保存/恢复保持完整 .dat",
              q.model.to_dat() == model.to_dat()
              and q.content_sha256 == p.content_sha256)
        raw = json.loads(fp.read_text(encoding="utf-8"))
        raw["model"]["nodes"][0]["x"] += 1.0
        check("导入网格被改但哈希未更新时默认拒绝",
              expect_value_error(lambda: ImportedProject.from_dict(raw)))
        edited = ImportedProject.from_dict(raw, verify_integrity=False)
        edited.save(fp)
        check("显式编辑后可重新规范化哈希并加载",
              ImportedProject.load(fp).model.nodes[0].x == raw["model"]["nodes"][0]["x"])
        wrong = copy.deepcopy(d); wrong["units"]["length"] = "mm"
        check("导入工程单位不一致拒绝",
              expect_value_error(
                  lambda: ImportedProject.from_dict(wrong, verify_integrity=False)))

        # 经过真实 MCT 导出→重读，再保存导入工程，覆盖“导入适配器输出可直接归档”。
        import mct_io
        mct_path = Path(td) / "bridge.mct"
        mct_io.write_mct(model, mct_path)
        imported = mct_io.read_mct(mct_path.read_bytes(), title="phase1_mct")
        mcp = ImportedProject.from_model(
            imported.model, source_format="mct", source_name=mct_path.name,
            source_bytes=mct_path.read_bytes(), report={"warnings": imported.warnings})
        restored = ImportedProject.loads(mcp.to_bytes())
        check("MCT 导入模型可直接归档并原样恢复 .dat",
              imported.ok and restored.model.to_dat() == imported.model.to_dat())


def load_ok(path: Path) -> bool:
    try:
        from imported_project import ImportedProject
        ImportedProject.load(path)
        return True
    except Exception:  # noqa: BLE001
        return False


def live_contracts() -> None:
    print("\n[4] 真实 2D/3D 求解结果模式与清单回验（有内核时运行）")
    try:
        from bridge_spec import build_beam_bridge
        from solve_2d import (solve_2d, static_solver_available,
                              stage_solver_available, influence_solver_available)
    except Exception as exc:  # noqa: BLE001
        check("2D 模块导入", False, str(exc))
        static_solver_available = lambda: False
        stage_solver_available = lambda: False
        influence_solver_available = lambda: False
    if not static_solver_available():
        print("  [跳过] 2D 内核未编译")
    else:
        with tempfile.TemporaryDirectory(prefix="bs_phase1_2d_") as td:
            # 第一条主线：30 m×3 跨钢筋混凝土连续梁；有阶段/影响线内核时
            # 同时开启逐跨施工和 JTG D60 车道，验证完整 2D 主链的清单。
            full_chain = stage_solver_available() and influence_solver_available()
            model = build_beam_bridge(
                span=30.0, n_spans=3 if full_chain else 1,
                staged=full_chain, lane=full_chain)
            res = solve_2d(model,
                           out_dir=td, dat_name="phase1.dat", compact_dat=True)
            d = res.to_dict()
            check("2D 结果写 schema/version 与 lineage",
                  d["schema"] == RESULT_SCHEMA
                  and d["schema_version"] == RESULT_SCHEMA_VERSION == 2
                  and d["lineage"]["verified"] is True)
            check("2D 清单记录 compact_dat 分析选项",
                  json.loads((Path(td) / "run_manifest.json").read_text(encoding="utf-8"))
                  ["analysis_options"]["compact_dat"] is True)
            _m2 = json.loads((Path(td) / "run_manifest.json").read_text(encoding="utf-8"))
            check("2D 分析选项与清单一致才回验通过",
                  res.lineage_status(
                      expected_analysis_options=_m2["analysis_options"])["verified"] is True
                  and res.lineage_status(
                      expected_analysis_options={"compact_dat": False})["verified"] is False)
            if full_chain:
                check("钢筋混凝土三跨连续梁含施工阶段与活载组合",
                      len(res.final_beam) > 0 and len(res.live_beam) > 0
                      and len(res.combinations()) == 3)

    try:
        from grillage_3d import build_box_grillage_3d
        from solver_3d import solve
        from fem_eigen_3d import fem_eigen_3d_available
        available = fem_eigen_3d_available()
    except Exception as exc:  # noqa: BLE001
        check("3D 模块导入", False, str(exc))
        available = False
    if not available:
        print("  [跳过] 3D 内核未编译")
    else:
        with tempfile.TemporaryDirectory(prefix="bs_phase1_3d_") as td:
            res = solve(build_box_grillage_3d(), out_dir=td)
            d = res.to_dict()
            check("3D 结果写 schema/version 与 lineage",
                  d["schema"] == RESULT_SCHEMA
                  and d["schema_version"] == RESULT_SCHEMA_VERSION == 2
                  and d["lineage"]["verified"] is True)
            check("3D 分析选项变化使旧结果缓存失效",
                  res.lineage_status(expected_analysis_options={
                      "diagram_tables": False})["verified"] is True
                  and res.lineage_status(expected_analysis_options={
                      "diagram_tables": True})["verified"] is False)
            artifact = Path(res.result_path)
            artifact.write_text(artifact.read_text(encoding="utf-8") + "\n# tampered\n",
                                encoding="utf-8")
            check("3D 结果文件变化后按本会话不信任旧结果",
                  not res.lineage_status()["verified"])


def main() -> int:
    project_tests()
    manifest_tests()
    imported_project_tests()
    live_contracts()
    failed = [n for n, ok, _ in PASS if not ok]
    print(f"\n{len(PASS) - len(failed)}/{len(PASS)} 通过")
    if failed:
        print("失败项：" + "、".join(failed))
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
