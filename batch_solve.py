#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""B-5 稳定批处理 CLI：版本化工程文件 → 结构化结果 JSON + 运行清单。

统一入口，消除 2D / 3D / 导入工程各自拼参数与各自写结果的影子路径::

    python batch_solve.py --project project.json --out out/batch [--dry-run]
    python batch_solve.py --check-lineage out/batch/<run_id>/run_manifest.json

支持的工程输入（按 ``schema`` 自动识别）：
  * ``bridgestudio.project`` v1/v2（``ModelDoc``，参数化工程）；
  * ``bridgestudio.imported_model`` v1（``ImportedProject``，显式导入网格）；
  * 裸 ``ModelSpec3D`` 对象（含 nodes/elements/materials/reals/etypes）。

每次运行分配唯一 ``run_id`` 目录，写出：
  * ``project.json``：规范化工程输入（带内容哈希）；
  * ``result.json``：``bridgestudio.solve_result`` v1 结构化结果；
  * ``run_manifest.json``：输入 / 求解器 / 结果的 SHA-256 血缘清单。

退出码：0 成功；2 输入/模式错误；3 求解失败；4 血缘校验失败。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from artifact_lineage import (ENGINE_UNITS, PROJECT_SCHEMA, atomic_write_text,
                              build_run_manifest, canonical_json_bytes,
                              new_run_id, sha256_bytes, verify_run_manifest,
                              write_run_manifest)
from bridgestudio.result.result_json import (RESULT_JSON_SCHEMA,
                                             RESULT_JSON_VERSION,
                                             dump_result_json,
                                             verify_result_json)

EXIT_OK, EXIT_INPUT, EXIT_SOLVE, EXIT_LINEAGE = 0, 2, 3, 4


class InputError(ValueError):
    """工程文件不存在、模式不支持或内容哈希损坏。"""


def load_project(path: Path) -> tuple[Any, dict[str, Any], str]:
    """返回 (模型对象, 规范化工程信封, 模型种类 '3d'/'2d')。"""
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError) as exc:
        raise InputError(f"工程文件无法读取：{type(exc).__name__}: {exc}") from exc
    if not isinstance(raw, dict):
        raise InputError("工程文件根节点必须是 JSON 对象")
    schema = str(raw.get("schema") or "")
    if schema == PROJECT_SCHEMA:
        from model_doc import ModelDoc
        try:
            doc = ModelDoc.from_dict(raw)
        except ValueError as exc:
            raise InputError(str(exc)) from exc
        model = doc.model
        kind = "3d" if doc.is_3d else "2d"
        envelope = {
            "schema": PROJECT_SCHEMA, "schema_version": raw["schema_version"],
            "model_type": "ModelDoc", "units": raw.get("units"),
            "content_sha256": raw.get("content_sha256"),
            "kind": doc.kind, "dimension": doc.dimension,
        }
    elif schema == "bridgestudio.imported_model":
        from imported_project import (IMPORTED_PROJECT_SCHEMA,
                                      IMPORTED_PROJECT_VERSION, ImportedProject)
        if raw.get("schema_version") != IMPORTED_PROJECT_VERSION:
            raise InputError(f"不支持的导入工程版本：{raw.get('schema_version')!r}")
        try:
            proj = ImportedProject.from_dict(raw)
        except ValueError as exc:
            raise InputError(str(exc)) from exc
        model = proj.model
        kind = "3d"
        envelope = {
            "schema": IMPORTED_PROJECT_SCHEMA,
            "schema_version": IMPORTED_PROJECT_VERSION,
            "model_type": "ModelSpec3D", "units": ENGINE_UNITS,
            "content_sha256": raw.get("content_sha256"),
            "source_format": proj.source_format,
            "source_sha256": proj.source_sha256,
        }
    elif all(k in raw for k in ("nodes", "elements", "materials", "reals", "etypes")):
        from model_spec_3d import ModelSpec3D, validate_model_3d
        try:
            model = ModelSpec3D.model_validate(raw)
        except Exception as exc:  # noqa: BLE001
            raise InputError(f"ModelSpec3D 校验失败：{type(exc).__name__}: {exc}") from exc
        errs, _ = validate_model_3d(model)
        if errs:
            raise InputError("ModelSpec3D 非法：" + "；".join(errs[:5]))
        kind = "3d"
        envelope = {
            "schema": "bridgestudio.model_spec_3d", "schema_version": 1,
            "model_type": "ModelSpec3D", "units": ENGINE_UNITS,
        }
    else:
        raise InputError(f"不支持的工程 schema：{schema!r}（期望 "
                         f"{PROJECT_SCHEMA!r} / bridgestudio.imported_model / ModelSpec3D）")
    envelope["input_sha256"] = sha256_bytes(canonical_json_bytes(raw))
    envelope["model"] = model.model_dump(mode="json") if hasattr(model, "model_dump") else raw
    envelope["control_sha256"] = sha256_bytes(canonical_json_bytes(envelope))
    return model, envelope, kind


def run_solve(model: Any, kind: str, out_dir: Path, dat_name: str) -> Any:
    if kind == "3d":
        from bridgestudio.solve.solver_3d import solve as solve_3d
        return solve_3d(model, out_dir=out_dir, dat_name=dat_name)
    from bridgestudio.solve.solve_2d import solve_2d as solve_2d_fn
    return solve_2d_fn(model, out_dir=out_dir, dat_name=dat_name)


def check_lineage(manifest_path: Path) -> int:
    ok, errors, manifest = verify_run_manifest(manifest_path)
    print(f"  {'PASS' if ok else 'FAIL'}  运行清单血缘校验")
    for e in errors:
        print(f"    - {e}")
    res_json = manifest_path.parent / "result.json"
    if res_json.is_file():
        ok_r, errors_r, data = verify_result_json(res_json)
        rk = (data.get("result") or {}).get("run_key_sha256")
        if ok_r and rk and manifest.get("run_key_sha256") and rk != manifest["run_key_sha256"]:
            ok_r, errors_r = False, ["result.json 运行键与 run_manifest 不一致"]
        print(f"  {'PASS' if ok_r else 'FAIL'}  结构化结果 JSON 校验")
        for e in errors_r:
            print(f"    - {e}")
        ok = ok and ok_r
    print(f"汇总: {'PASS' if ok else 'FAIL'}  {manifest_path}")
    return EXIT_OK if ok else EXIT_LINEAGE


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--project", help="版本化工程 JSON 路径")
    ap.add_argument("--out", help="运行归档根目录")
    ap.add_argument("--run-id", default="", help="显式 run_id（默认随机唯一）")
    ap.add_argument("--kind", choices=("auto", "2d", "3d"), default="auto")
    ap.add_argument("--dry-run", action="store_true", help="只校验并写规范化工程与清单，不调内核")
    ap.add_argument("--check-lineage", metavar="RUN_MANIFEST_JSON",
                    help="校验既有运行目录的清单与结构化结果")
    ap.add_argument("--trace", metavar="CONTROL_TRACES_JSON",
                    help="可选的 B-8 控制结果血缘审计包，随运行归档")
    args = ap.parse_args(argv)

    if args.check_lineage:
        return check_lineage(Path(args.check_lineage))
    if not args.project or not args.out:
        ap.error("批处理需要 --project 与 --out（或使用 --check-lineage）")

    try:
        model, envelope, kind = load_project(Path(args.project))
    except InputError as exc:
        print(f"输入错误：{exc}", file=sys.stderr)
        return EXIT_INPUT
    trace_bundle = None
    if args.trace:
        try:
            from bridgestudio.result.result_trace import (TRACE_SCHEMA,
                                                          TRACE_VERSION)
            trace_bundle = json.loads(Path(args.trace).read_text(encoding="utf-8"))
            if (not isinstance(trace_bundle, dict)
                    or trace_bundle.get("schema") != TRACE_SCHEMA
                    or trace_bundle.get("schema_version") != TRACE_VERSION
                    or not isinstance(trace_bundle.get("traces"), list)):
                raise InputError("控制结果血缘包 schema/版本非法")
        except (OSError, UnicodeError, json.JSONDecodeError, InputError) as exc:
            print(f"血缘包错误：{exc}", file=sys.stderr)
            return EXIT_INPUT
    if args.kind != "auto":
        kind = args.kind
    run_id = args.run_id or new_run_id()
    run_dir = Path(args.out) / run_id
    run_dir.mkdir(parents=True, exist_ok=True)
    canonical = atomic_write_text(
        run_dir / "project.json",
        json.dumps(envelope, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    project_sha = sha256_bytes(canonical_json_bytes(envelope))

    def write_manifest(status: str, *, solver_path: str = "",
                       result_path: str = "", artifacts: tuple[Path, ...] = (),
                       **fields: Any) -> Path:
        return write_run_manifest(run_dir, build_run_manifest(
            status=status, input_path=canonical, run_id=run_id,
            solver_path=solver_path or None, result_path=result_path or None,
            artifacts=artifacts,
            fields={"project_envelope_sha256": project_sha, **fields}))

    if args.dry_run:
        artifacts: list[Path] = []
        if trace_bundle is not None:
            artifacts.append(atomic_write_text(
                run_dir / "control_traces.json",
                json.dumps(trace_bundle, ensure_ascii=False, indent=2,
                           allow_nan=False) + "\n"))
        write_manifest("dry_run", model_kind=kind,
                       result_json_schema=RESULT_JSON_SCHEMA,
                       result_json_version=RESULT_JSON_VERSION,
                       artifacts=tuple(artifacts))
        print(json.dumps({"run_id": run_id, "status": "dry_run", "kind": kind,
                          "project_sha256": project_sha,
                          "run_dir": str(run_dir)}, ensure_ascii=False))
        return EXIT_OK

    try:
        res = run_solve(model, kind, run_dir, "batch.dat")
    except Exception as exc:  # noqa: BLE001
        write_manifest("failed", model_kind=kind,
                       error=f"{type(exc).__name__}: {exc}")
        print(f"求解失败：{type(exc).__name__}: {exc}", file=sys.stderr)
        return EXIT_SOLVE

    if trace_bundle is None:
        # B-8 自动派生：显式 --trace 优先；未提供时从真实结果消费 PSC
        # 阶段状态与并发车辆状态，缺项进 unverified，绝不冒充完整。
        from bridgestudio.result.result_trace import (
            bundle as trace_bundle_of, derive_traces_from_result)
        _derived = derive_traces_from_result(res)
        if _derived:
            trace_bundle = trace_bundle_of(_derived)
    trace_path: Path | None = None
    if trace_bundle is not None:
        trace_path = atomic_write_text(
            run_dir / "control_traces.json",
            json.dumps(trace_bundle, ensure_ascii=False, indent=2,
                       allow_nan=False) + "\n")
        res.meta["control_trace_bundle_path"] = str(trace_path)
    result_json, _ = dump_result_json(res, run_dir / "result.json",
                                      run_id=run_id, project_sha256=project_sha)
    artifacts = [result_json]
    if res.dat_path and Path(res.dat_path).is_file():
        artifacts.append(res.dat_path)
    if res.result_path and Path(res.result_path).is_file():
        artifacts.append(res.result_path)
    if trace_path is not None:
        artifacts.append(trace_path)
    solver_path = res.meta.get("solver_exe_path") or ""
    manifest = write_manifest(
        "success", model_kind=kind,
        fingerprint=res.fingerprint,
        run_key_sha256=res.run_key_sha256,
        backend_diagnostics=res.backend_diagnostics(),
        solver_path=solver_path,
        result_path=res.result_path or "",
        artifacts=tuple(artifacts))
    ok_m, err_m, _ = verify_run_manifest(manifest)
    ok_r, err_r, _ = verify_result_json(result_json,
                                        expected_project_sha256=project_sha)
    if not (ok_m and ok_r):
        print("血缘校验失败：" + "；".join(err_m + err_r), file=sys.stderr)
        return EXIT_LINEAGE
    print(json.dumps({"run_id": run_id, "status": "success", "kind": kind,
                      "fingerprint": res.fingerprint,
                      "run_key_sha256": res.run_key_sha256,
                      "result_json": str(result_json),
                      "run_manifest": str(manifest)}, ensure_ascii=False))
    return EXIT_OK


if __name__ == "__main__":
    raise SystemExit(main())
