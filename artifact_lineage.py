"""工程文件、结果与运行清单的模式版本和血缘校验。

本模块不参与力学计算。它只提供全项目共用的版本常量、规范 JSON/SHA-256、
原子写盘和运行清单校验，避免单梁、2D、3D 各写一套无法互验的元数据。
"""

from __future__ import annotations

import hashlib
import json
import os
import uuid
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable

PROJECT_SCHEMA = "bridgestudio.project"
PROJECT_SCHEMA_VERSION = 2
RESULT_SCHEMA = "bridgestudio.result"
RESULT_SCHEMA_VERSION = 2
RUN_MANIFEST_SCHEMA = "bridgestudio.run_manifest"
RUN_MANIFEST_VERSION = 1

#: 工程文件公共引擎单位；离散机构等的特殊参数字段另按其元数据解释。
ENGINE_UNITS: dict[str, str] = {
    "length": "m",
    "force": "N",
    "moment": "N*m",
    "stress": "Pa",
    "density": "kg/m^3",
    "temperature": "degC",
}

#: UI/自然语言参数文件中声明的常用输入单位（不把 kN/m 静默当成 N/m）。
PROJECT_INPUT_UNITS: dict[str, str] = {
    "length": "m",
    "section_dimension": "m",
    "concentrated_load": "kN",
    "distributed_load": "kN/m",
    "elastic_modulus": "Pa",
    "density": "kg/m^3",
    "temperature": "degC",
}


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def new_run_id() -> str:
    return uuid.uuid4().hex


def canonical_json_bytes(obj: Any) -> bytes:
    """稳定 JSON 字节：排序键、紧凑分隔符，并拒绝 NaN/Infinity。"""
    return json.dumps(
        obj, ensure_ascii=False, sort_keys=True, separators=(",", ":"),
        allow_nan=False,
    ).encode("utf-8")


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def sha256_text(text: str) -> str:
    return sha256_bytes(text.encode("utf-8"))


def sha256_file(path: str | Path) -> str:
    h = hashlib.sha256()
    with Path(path).open("rb") as fh:
        for block in iter(lambda: fh.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def file_meta(path: str | Path | None) -> dict[str, Any] | None:
    if path is None:
        return None
    p = Path(path).resolve()
    if not p.is_file():
        return None
    return {"path": str(p), "size": p.stat().st_size,
            "sha256": sha256_file(p)}


def atomic_write_text(path: str | Path, text: str, *, encoding: str = "utf-8") -> Path:
    """同目录临时文件 + ``os.replace``；失败时不留下半个目标文件。"""
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    # 用 O_EXCL 一次打开随机文件名。不能用 tempfile.mkstemp：在 Windows
    # 权限拒绝目录里它会按 TMP_MAX 反复尝试上万个候选名，失败清单本身因此
    # 长时间占 CPU；O_EXCL 遇到 PermissionError 会立即抛出。
    fd: int | None = None
    tmp: Path | None = None
    open_flags = (os.O_WRONLY | os.O_CREAT | os.O_EXCL
                  | getattr(os, "O_BINARY", 0)
                  | getattr(os, "O_NOINHERIT", 0))
    for _ in range(8):
        candidate = target.parent / f".{target.name}.{uuid.uuid4().hex}.tmp"
        try:
            fd = os.open(candidate, open_flags, 0o600)
            tmp = candidate
            break
        except FileExistsError:
            continue
    if fd is None or tmp is None:
        raise FileExistsError(f"无法分配原子写盘临时文件：{target}")
    try:
        fh = os.fdopen(fd, "w", encoding=encoding, newline="\n")
        fd = None
        with fh:
            fh.write(text)
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp, target)
    except Exception:
        if fd is not None:
            try:
                os.close(fd)
            except OSError:
                pass
        try:
            tmp.unlink(missing_ok=True)
        except OSError:
            pass
        raise
    return target


def build_run_manifest(
    *,
    status: str,
    input_path: str | Path,
    solver_path: str | Path | None = None,
    result_path: str | Path | None = None,
    artifacts: Iterable[str | Path] = (),
    fields: dict[str, Any] | None = None,
    run_id: str | None = None,
) -> dict[str, Any]:
    """构造统一运行清单；``fields`` 只供各分析器附加自己的状态字段。"""
    manifest: dict[str, Any] = {
        "schema": RUN_MANIFEST_SCHEMA,
        "schema_version": RUN_MANIFEST_VERSION,
        "run_id": run_id or new_run_id(),
        "created_at": utc_now(),
        "status": str(status),
        "input": file_meta(input_path),
        "solver": file_meta(solver_path),
        "result": file_meta(result_path),
        "artifacts": [m for m in (file_meta(p) for p in artifacts) if m is not None],
    }
    if fields:
        manifest.update(fields)
    return manifest


def write_run_manifest(directory: str | Path,
                       manifest: dict[str, Any]) -> Path:
    return atomic_write_text(
        Path(directory) / "run_manifest.json",
        json.dumps(manifest, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
    )


def _verify_meta_entry(meta: Any, label: str) -> list[str]:
    if meta is None:
        return []
    if not isinstance(meta, dict):
        return [f"{label} 元数据不是对象"]
    path = meta.get("path")
    digest = meta.get("sha256")
    size = meta.get("size")
    if not isinstance(path, str) or not isinstance(digest, str):
        return [f"{label} 缺少 path/sha256"]
    p = Path(path)
    if not p.is_file():
        return [f"{label} 文件不存在：{p}"]
    errors: list[str] = []
    if size is not None and p.stat().st_size != size:
        errors.append(f"{label} 大小改变：期望 {size}，实际 {p.stat().st_size}")
    got = sha256_file(p)
    if got != digest:
        errors.append(f"{label} SHA-256 不匹配：期望 {digest[:12]}…，实际 {got[:12]}…")
    return errors


def verify_run_manifest(path: str | Path) -> tuple[bool, list[str], dict[str, Any]]:
    """校验清单模式及所有记录文件的哈希；返回 ``(ok, errors, manifest)``。"""
    errors: list[str] = []
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError) as exc:
        return False, [f"清单无法读取：{type(exc).__name__}: {exc}"], {}
    if not isinstance(data, dict):
        return False, ["清单根节点不是对象"], {}
    if data.get("schema") not in (None, RUN_MANIFEST_SCHEMA):
        errors.append(f"未知清单 schema：{data.get('schema')!r}")
    if data.get("schema_version") != RUN_MANIFEST_VERSION:
        errors.append(f"不支持的清单版本：{data.get('schema_version')!r}")
    if not data.get("run_id") or not data.get("status"):
        errors.append("清单缺少 run_id/status")
    for label in ("input", "solver", "result", "visualizer"):
        errors.extend(_verify_meta_entry(data.get(label), label))
    for list_label in ("artifacts", "svgs"):
        items = data.get(list_label) or []
        if not isinstance(items, list):
            errors.append(f"{list_label} 不是数组")
            continue
        for i, item in enumerate(items):
            errors.extend(_verify_meta_entry(item, f"{list_label}[{i}]"))
    return not errors, errors, data


def result_lineage_summary(
    dat_path: str | Path | None,
    *,
    expected_analysis_options: dict[str, Any] | None = None,
) -> dict[str, Any] | None:
    """按结果 `.dat` 定位同目录清单并回验；UI 在每次重绘时可调用。"""
    if not dat_path:
        return None
    mp = Path(dat_path).resolve().parent / "run_manifest.json"
    if not mp.is_file():
        return None
    verified, errors, manifest = verify_run_manifest(mp)
    out: dict[str, Any] = {
        "path": str(mp), "verified": verified, "errors": list(errors),
        "run_id": manifest.get("run_id"),
        "manifest_status": manifest.get("status"),
    }
    if expected_analysis_options is not None:
        stored = manifest.get("analysis_options")
        options_match = stored == expected_analysis_options
        out["options_match"] = options_match
        out["stored_analysis_options"] = stored
        if not options_match:
            out["errors"].append("分析选项与运行清单不一致")
            out["verified"] = False
    return out


def _cli() -> int:
    import argparse

    ap = argparse.ArgumentParser(description="校验 BridgeStudio 运行清单与文件哈希")
    ap.add_argument("manifest", help="run_manifest.json 路径")
    args = ap.parse_args()
    ok, errors, data = verify_run_manifest(args.manifest)
    if ok:
        print(f"OK run={data['run_id']} status={data['status']}")
        return 0
    print("FAILED")
    for err in errors:
        print("- " + err)
    return 1


if __name__ == "__main__":
    raise SystemExit(_cli())
