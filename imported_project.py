"""MCT/APDL 导入后显式网格的版本化工程包。

与参数化 ``ModelDoc`` 分开：导入模型没有原软件跨径/桥型参数，只有显式节点、
单元、实常数、边界和荷载。本格式保留这些语义，不把它们伪造成可重建的参数。
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from artifact_lineage import (ENGINE_UNITS, atomic_write_text, canonical_json_bytes,
                              sha256_bytes)
from model_spec_3d import ModelSpec3D, validate_model_3d
import mct_semantics

IMPORTED_PROJECT_SCHEMA = "bridgestudio.imported_model"
IMPORTED_PROJECT_VERSION = 1


def _payload(model_json: dict[str, Any], *, source_format: str,
             source_name: str, source_sha256: str,
             report: dict[str, Any],
             mct_semantics_payload: dict[str, Any] | None = None) -> dict[str, Any]:
    return {
        "schema": IMPORTED_PROJECT_SCHEMA,
        "schema_version": IMPORTED_PROJECT_VERSION,
        "model_type": "ModelSpec3D",
        "units": ENGINE_UNITS,
        "source_format": source_format,
        "source_name": source_name,
        "source_sha256": source_sha256,
        "report": report,
        "model": model_json,
        "mct_semantics": mct_semantics_payload or {},
    }


@dataclass
class ImportedProject:
    model: ModelSpec3D
    source_format: str
    source_name: str = ""
    source_sha256: str = ""
    report: dict[str, Any] | None = None
    content_sha256: str = ""
    mct_semantics: dict[str, Any] | None = None

    @classmethod
    def from_model(cls, model: ModelSpec3D, *, source_format: str,
                   source_name: str = "", source_bytes: bytes | None = None,
                   report: dict[str, Any] | None = None) -> "ImportedProject":
        fmt = str(source_format or "unknown").lower()
        if fmt not in ("mct", "apdl", "native3d", "unknown"):
            raise ValueError(f"不支持的导入来源格式：{fmt!r}")
        if source_bytes is not None:
            src_hash = sha256_bytes(source_bytes)
        else:
            src_hash = ""
        model_json = model.model_dump(mode="json")
        errs, warnings = validate_model_3d(model)
        if errs:
            raise ValueError("导入模型不能保存：" + "；".join(errs[:5]))
        supplied = dict(report or {})
        supplied["load_warnings"] = list(warnings)
        supplied["saved_from"] = fmt
        semantics = mct_semantics.capture(model)
        payload = _payload(model_json, source_format=fmt, source_name=str(source_name),
                           source_sha256=src_hash, report=supplied,
                           mct_semantics_payload=semantics)
        digest = sha256_bytes(canonical_json_bytes(payload))
        return cls(model=model, source_format=fmt, source_name=str(source_name),
                   source_sha256=src_hash, report=supplied, content_sha256=digest,
                   mct_semantics=semantics)

    def solve_model(self) -> "ModelSpec3D":
        """solve-ready 拷贝：MCT 单阶段契约下清空顶层荷载。

        MCT 没有施工阶段，导入层把全部荷载装进「全激活单阶段」
        （Stage3D.loads / elem_loads / gravity / 温度），同时保留
        ``model.loads`` 等顶层字段供回读保真（MCT 往返逐字段一致）。
        但 3D 阶段求解内核显式拒绝顶层荷载与阶段混用（防静默失效），
        因此 solve 前用本方法取清空顶层的深拷贝；原 ``self.model``
        不变，回读 / 保存 / 再导出语义不受影响。
        """
        m = self.model.model_copy(deep=True)
        if m.stages:
            m.loads = []
            m.elem_loads = []
            m.self_weights = []
            m.gravity = (0.0, 0.0, 0.0)
            m.uniform_temperature = None
            m.element_temperatures = []
            m.temp_profiles = []
        return m

    def to_dict(self) -> dict[str, Any]:
        semantics = (self.mct_semantics
                     if self.mct_semantics is not None
                     else mct_semantics.capture(self.model))
        payload = _payload(
            self.model.model_dump(mode="json"), source_format=self.source_format,
            source_name=self.source_name, source_sha256=self.source_sha256,
            report=dict(self.report or {}), mct_semantics_payload=semantics)
        digest = sha256_bytes(canonical_json_bytes(payload))
        if self.content_sha256 and self.content_sha256 != digest:
            self.content_sha256 = digest
        elif not self.content_sha256:
            self.content_sha256 = digest
        payload["content_sha256"] = digest
        return payload

    def to_bytes(self) -> bytes:
        return (json.dumps(self.to_dict(), ensure_ascii=False, indent=2,
                           allow_nan=False) + "\n").encode("utf-8")

    def save(self, path: str | Path) -> Path:
        return atomic_write_text(path, self.to_bytes().decode("utf-8"))

    @classmethod
    def from_dict(cls, d: dict[str, Any], *,
                  verify_integrity: bool = True) -> "ImportedProject":
        if not isinstance(d, dict):
            raise ValueError("导入工程根节点必须是 JSON 对象")
        if d.get("schema") != IMPORTED_PROJECT_SCHEMA:
            raise ValueError(f"导入工程 schema 应为 {IMPORTED_PROJECT_SCHEMA!r}")
        if d.get("schema_version") != IMPORTED_PROJECT_VERSION:
            raise ValueError(f"不支持的导入工程版本：{d.get('schema_version')!r}")
        if d.get("model_type") != "ModelSpec3D":
            raise ValueError(f"不支持的导入模型类型：{d.get('model_type')!r}")
        if d.get("units") != ENGINE_UNITS:
            raise ValueError("导入工程单位声明与当前版本不一致，拒绝猜测换算")
        model_json = d.get("model")
        if not isinstance(model_json, dict):
            raise ValueError("导入工程缺少对象 model")
        semantics = d.get("mct_semantics") or {}
        if not isinstance(semantics, dict):
            raise ValueError("导入工程 mct_semantics 必须是对象")
        payload = _payload(
            model_json, source_format=str(d.get("source_format", "unknown")),
            source_name=str(d.get("source_name", "")),
            source_sha256=str(d.get("source_sha256", "")),
            report=dict(d.get("report") or {}),
            mct_semantics_payload=semantics)
        digest = sha256_bytes(canonical_json_bytes(payload))
        if verify_integrity and d.get("content_sha256") != digest:
            raise ValueError("导入工程内容哈希不匹配：文件被修改或损坏；"
                             "人工编辑后可显式 verify_integrity=False 读取并重存")
        try:
            model = ModelSpec3D.model_validate(model_json)
        except Exception as exc:
            raise ValueError(f"导入模型字段校验失败：{exc}") from exc
        errs, _warnings = validate_model_3d(model)
        if errs:
            raise ValueError("导入模型的引用/边界校验失败：" + "；".join(errs[:5]))
        mct_semantics.restore(model, semantics)
        return cls(
            model=model, source_format=str(d.get("source_format", "unknown")),
            source_name=str(d.get("source_name", "")),
            source_sha256=str(d.get("source_sha256", "")),
            report=dict(d.get("report") or {}), content_sha256=digest,
            mct_semantics=semantics)

    @classmethod
    def load(cls, path: str | Path, *, verify_integrity: bool = True
             ) -> "ImportedProject":
        try:
            d = json.loads(Path(path).read_text(encoding="utf-8"))
        except (OSError, UnicodeError, json.JSONDecodeError) as exc:
            raise ValueError(f"导入工程无法读取：{type(exc).__name__}: {exc}") from exc
        return cls.from_dict(d, verify_integrity=verify_integrity)

    @classmethod
    def loads(cls, data: bytes | str, *, verify_integrity: bool = True
              ) -> "ImportedProject":
        try:
            text = data.decode("utf-8") if isinstance(data, bytes) else data
            d = json.loads(text)
        except (UnicodeError, json.JSONDecodeError) as exc:
            raise ValueError(f"导入工程无法读取：{type(exc).__name__}: {exc}") from exc
        return cls.from_dict(d, verify_integrity=verify_integrity)
