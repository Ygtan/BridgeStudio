"""版本化结构化结果 JSON 契约（B-5）。

文本段回读仍是内核结果来源，但 Python 各出口之间需要一份**唯一、可校验、
模式化**的结果 JSON：它把 ``SolveResult.to_dict()`` 包进带 schema/版本、
运行键、后端诊断与内容哈希的信封，替代各模块各自拼 JSON 的影子路径。

本模块不参与力学计算，只负责序列化、完整性与血缘校验。
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from artifact_lineage import (RESULT_SCHEMA, RESULT_SCHEMA_VERSION,
                              atomic_write_text, canonical_json_bytes,
                              sha256_bytes, utc_now)

RESULT_JSON_SCHEMA = "bridgestudio.solve_result"
RESULT_JSON_VERSION = 1


def build_envelope(res: Any, *, run_id: str = "",
                   project_sha256: str = "") -> dict[str, Any]:
    """把 ``SolveResult`` 包成可审计的结构化结果信封。"""
    payload = res.to_dict()
    envelope: dict[str, Any] = {
        "schema": RESULT_JSON_SCHEMA,
        "schema_version": RESULT_JSON_VERSION,
        "run_id": str(run_id or ""),
        "created_at": utc_now(),
        "result_schema": RESULT_SCHEMA,
        "result_schema_version": RESULT_SCHEMA_VERSION,
        "fingerprint": res.fingerprint,
        "run_key_sha256": res.run_key_sha256,
        "backend_diagnostics": res.backend_diagnostics(),
        "project_sha256": str(project_sha256 or ""),
        "result": payload,
    }
    envelope["result_sha256"] = sha256_bytes(canonical_json_bytes(payload))
    return envelope


def dump_result_json(res: Any, path: str | Path, *, run_id: str = "",
                     project_sha256: str = "") -> tuple[Path, dict[str, Any]]:
    envelope = build_envelope(res, run_id=run_id, project_sha256=project_sha256)
    p = atomic_write_text(path, json.dumps(envelope, ensure_ascii=False,
                                           indent=2, allow_nan=False) + "\n")
    return p, envelope


def verify_result_json(
    path: str | Path, *,
    expected_run_key: str | None = None,
    expected_project_sha256: str | None = None,
) -> tuple[bool, list[str], dict[str, Any]]:
    """校验结果 JSON 的模式、版本、内容哈希与可选运行键/工程哈希。"""
    errors: list[str] = []
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError) as exc:
        return False, [f"结果 JSON 无法读取：{type(exc).__name__}: {exc}"], {}
    if not isinstance(data, dict):
        return False, ["结果 JSON 根节点不是对象"], {}
    if data.get("schema") != RESULT_JSON_SCHEMA:
        errors.append(f"未知结果 schema：{data.get('schema')!r}")
    if data.get("schema_version") != RESULT_JSON_VERSION:
        errors.append(f"不支持的结果 JSON 版本：{data.get('schema_version')!r}")
    if data.get("result_schema") != RESULT_SCHEMA:
        errors.append(f"内部结果 schema 不一致：{data.get('result_schema')!r}")
    if data.get("result_schema_version") != RESULT_SCHEMA_VERSION:
        errors.append(f"内部结果版本不一致：{data.get('result_schema_version')!r}")
    payload = data.get("result")
    if not isinstance(payload, dict):
        errors.append("缺少 result 对象")
    else:
        digest = data.get("result_sha256")
        if not isinstance(digest, str) or digest != sha256_bytes(canonical_json_bytes(payload)):
            errors.append("result_sha256 与规范化结果字节不一致")
        rk = payload.get("run_key_sha256")
        if not isinstance(rk, str) or len(rk) != 64:
            errors.append("结果缺少完整 64 位 run_key_sha256")
        elif data.get("run_key_sha256") != rk:
            errors.append("信封 run_key_sha256 与结果对象不一致")
        elif data.get("fingerprint") != rk[:12]:
            errors.append("信封 fingerprint 与运行键前 12 位不一致")
        if expected_run_key and rk != expected_run_key:
            errors.append(f"运行键不匹配：期望 {expected_run_key[:12]}…，实际 {str(rk)[:12]}…")
    if expected_project_sha256 and data.get("project_sha256") != expected_project_sha256:
        errors.append("工程输入哈希不匹配")
    return not errors, errors, data


def load_result_json(path: str | Path, *, verify_integrity: bool = True
                     ) -> dict[str, Any]:
    ok, errors, data = verify_result_json(path)
    if verify_integrity and not ok:
        raise ValueError("结构化结果不可信：" + "；".join(errors))
    return data
