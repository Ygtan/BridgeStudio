"""MCT 导入工程 JSON 的刚域 / 单向连接语义持久化层。

背景：审核意见指出 ``model_spec_3d.py`` 中 ``source``、
``mct_tenscomp_links`` 标 ``exclude=True``，工程 JSON 往返后刚域/单向连接
语义丢失。直接取消 ``exclude=True`` 会改变 ``model_dump()`` 与既有 MCT
往返守卫的逐位契约；本模块把语义作为**顶层独立字段**纳入
``ImportedProject`` 的版本化工程包，既保持 ``model_dump()`` 不变，又让
保存 → 打开 → 回写 MCT 的全链可追溯。

约束：TENS/COMP 单向连接与 ``*STAGE`` 不可同用（``solver_3d.py`` 已有
硬拒绝）；本模块在采集时显式记录 ``stage_conflict``，恢复时不静默丢弃。
"""

from __future__ import annotations

import copy
from typing import Any

MCT_SEMANTICS_SCHEMA = "bridgestudio.mct_semantics"
MCT_SEMANTICS_VERSION = 1
STAGE_CONFLICT_NOTE = (
    "MCT TENS/COMP 单向连接与 *STAGE 施工阶段不可同用；"
    "求解器会拒绝，回写 MCT 时须去掉阶段或改为成桥线性工况。")


def capture(model: Any) -> dict[str, Any]:
    """从内存模型采集 MCT 语义元数据；无语义时返回空包（不污染既有工程）。"""
    elem_sources = [
        {"element_id": int(e.id), "source": copy.deepcopy(dict(e.source))}
        for e in getattr(model, "elements", []) or []
        if isinstance(getattr(e, "source", None), dict) and e.source
    ]
    ce_sources = [
        {"ce_id": int(c.id), "source": copy.deepcopy(dict(c.source))}
        for c in getattr(model, "ces", []) or []
        if isinstance(getattr(c, "source", None), dict) and c.source
    ]
    links = copy.deepcopy(list(getattr(model, "mct_tenscomp_links", []) or []))
    placeholder_ids = [
        int(e.id) for e in getattr(model, "elements", []) or []
        if str(getattr(e, "role", "") or "") == "dof_placeholder"
    ]
    has_stage = bool(getattr(model, "stages", []) or [])
    semantic_count = len(elem_sources) + len(ce_sources) + len(links) + len(placeholder_ids)
    if semantic_count == 0:
        return {
            "schema": MCT_SEMANTICS_SCHEMA,
            "schema_version": MCT_SEMANTICS_VERSION,
            "status": "empty",
            "element_sources": [], "ce_sources": [],
            "mct_tenscomp_links": [], "placeholder_element_ids": [],
            "stage_conflict": False, "note": "",
        }
    return {
        "schema": MCT_SEMANTICS_SCHEMA,
        "schema_version": MCT_SEMANTICS_VERSION,
        "status": "unsupported_with_stage" if (links and has_stage) else "captured",
        "element_sources": elem_sources,
        "ce_sources": ce_sources,
        "mct_tenscomp_links": links,
        "placeholder_element_ids": placeholder_ids,
        "stage_conflict": bool(links and has_stage),
        "note": STAGE_CONFLICT_NOTE if (links and has_stage) else (
            "已保存 MCT 刚域/单向连接来源元数据；工程 JSON 打开后自动恢复，"
            "导出器仅在坐标/CE 引用一致时据此回写。"),
    }


def restore(model: Any, semantics: dict[str, Any] | None, *, strict: bool = True) -> dict[str, Any]:
    """把工程 JSON 中的 MCT 语义恢复到内存模型；无效引用默认报错。

    返回恢复计数；幂等（同一语义重复恢复结果一致）。
    """
    if not semantics:
        return {"restored": 0, "status": "empty"}
    if semantics.get("schema") != MCT_SEMANTICS_SCHEMA:
        raise ValueError("MCT 语义 schema 不匹配")
    if semantics.get("schema_version") != MCT_SEMANTICS_VERSION:
        raise ValueError(f"不支持的 MCT 语义版本：{semantics.get('schema_version')!r}")
    by_elem = {int(e.id): e for e in getattr(model, "elements", []) or []}
    by_ce = {int(c.id): c for c in getattr(model, "ces", []) or []}
    restored = 0
    for row in semantics.get("element_sources") or []:
        eid = int(row["element_id"])
        if eid not in by_elem:
            if strict:
                raise ValueError(f"MCT 刚域语义引用了不存在的单元 {eid}")
            continue
        by_elem[eid].source = copy.deepcopy(dict(row["source"]))
        restored += 1
    for row in semantics.get("ce_sources") or []:
        cid = int(row["ce_id"])
        if cid not in by_ce:
            if strict:
                raise ValueError(f"MCT 刚域语义引用了不存在的约束方程 {cid}")
            continue
        by_ce[cid].source = copy.deepcopy(dict(row["source"]))
        restored += 1
    for eid in semantics.get("placeholder_element_ids") or []:
        if eid not in by_elem:
            if strict:
                raise ValueError(f"MCT 占位单元引用了不存在的单元 {eid}")
            continue
        by_elem[eid].role = "dof_placeholder"
        restored += 1
    links = copy.deepcopy(list(semantics.get("mct_tenscomp_links") or []))
    if links:
        model.mct_tenscomp_links = links
        restored += len(links)
    return {
        "restored": restored,
        "status": str(semantics.get("status") or "captured"),
        "stage_conflict": bool(semantics.get("stage_conflict")),
        "note": str(semantics.get("note") or ""),
    }
