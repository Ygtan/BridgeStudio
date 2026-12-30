#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""C-9 AI 生成可审查变更方案契约（明确 / 推断 / 默认 / 缺失 + 影响范围 + 采纳记录）。

`bridge_llm.fill_defaults()` 已把 LLM 参数补齐并记录 notes，但 notes 是散装
文本、没有逐字段来源分类，也没有影响范围与人工采纳记录。本模块把一次
「自然语言 → 参数」变更封装为可审查方案：

  * 每个适用字段标注 ``explicit``（原文明确）/ ``inferred``（由其他参数折算/
    按矢跨比推导）/ ``default``（经验默认）/ ``missing``（未提供且未补）；
  * 逐字段列出下游影响范围（几何、`.dat`、报告、校核）与补齐依据；
  * 方案正文锚定 ``body_sha256``，采纳/驳回记录单独存放且必须写明决策理由，
    不能静默改字段；
  * 只要存在非 explicit 字段，``review_required=True``。

纯离线契约层，不调用 LLM API；可直接消费 `bridge_llm.parse_bridge_with_llm`
的 ``data / params / notes`` 输出。
"""

from __future__ import annotations

import copy
import datetime as _dt
import hashlib
import json
from typing import Any

PLAN_SCHEMA = "bridgestudio.ai_change_plan"
PLAN_VERSION = 1
ORIGINS = ("explicit", "inferred", "default", "missing")
ORIGIN_LABEL = {"explicit": "明确", "inferred": "推断",
                "default": "默认", "missing": "缺失"}
ADOPTION_STATUS = ("pending_review", "adopted", "rejected")

KIND_FIELDS = {
    "beam_bridge": ("span", "n_spans", "h", "b", "udl", "point", "material"),
    "arch": ("span", "rise", "n_hanger", "hanger_kind", "udl", "point", "material"),
    "truss": ("span", "n_panel", "depth", "node_load", "udl", "point", "material"),
}
FIELD_NOTE_KEY = {
    "span": "跨度", "rise": "矢高", "n_hanger": "吊杆数",
    "n_panel": "节间数", "depth": "桁高", "node_load": "节点荷载",
    "n_spans": "跨数", "h": "梁高", "b": "桥宽", "material": "材料",
    "udl": "均布荷载", "point": "集中荷载", "hanger_kind": "吊杆类型",
}
FIELD_IMPACT = {
    "span": ("ModelDoc.build 跨径与节点坐标", "FEM-Eigen .dat *NODE", "计算书结构规模"),
    "n_spans": ("ModelDoc.build 跨数/支座布置", "FEM-Eigen .dat *BOUNDARY", "计算书工程概要"),
    "h": ("ModelDoc.build 截面高度与惯性矩", "FEM-Eigen .dat *R", "应力/挠度校核"),
    "b": ("ModelDoc.build 截面宽度与惯性矩", "FEM-Eigen .dat *R", "应力/挠度校核"),
    "rise": ("ModelDoc.build 拱轴线形", "FEM-Eigen .dat *NODE", "计算书工程概要"),
    "n_hanger": ("ModelDoc.build 吊杆数量与锚点", "FEM-Eigen .dat *EN", "索力/内力表"),
    "hanger_kind": ("ModelDoc.build 吊杆单元类型", "FEM-Eigen .dat *ET", "单元语义说明"),
    "n_panel": ("ModelDoc.build 节间划分", "FEM-Eigen .dat *NODE/*EN", "计算书结构规模"),
    "depth": ("ModelDoc.build 桁高与弦杆坐标", "FEM-Eigen .dat *NODE", "计算书工程概要"),
    "node_load": ("ModelDoc.build 节点荷载", "FEM-Eigen .dat *CLOAD", "反力/内力校核"),
    "udl": ("ModelDoc.build 均布荷载", "FEM-Eigen .dat *ELEMENT_LOAD", "反力/内力校核"),
    "point": ("ModelDoc.build 集中荷载", "FEM-Eigen .dat *CLOAD", "反力/内力校核"),
    "material": ("ModelDoc.build 材料牌号与弹性模量", "FEM-Eigen .dat *MP/*MAT",
                 "强度与应力校核"),
}
_INFERRED_MARK = ("折算", "按 1/", "按常用矢跨比")


def _canonical(data: Any) -> bytes:
    return json.dumps(data, ensure_ascii=False, sort_keys=True,
                      separators=(",", ":"), allow_nan=False).encode("utf-8")


def _sha(data: Any) -> str:
    return hashlib.sha256(_canonical(data)).hexdigest()


def _matching_note(field: str, notes: list[str]) -> str:
    key = FIELD_NOTE_KEY.get(field, "")
    if not key:
        return ""
    for n in notes or []:
        if key in str(n):
            return str(n)
    return ""


def _classify(field: str, raw: dict, params: dict, note: str) -> str:
    if field in raw and raw.get(field) is not None:
        return "explicit"
    if params.get(field) is None:
        return "missing"
    if any(mark in note for mark in _INFERRED_MARK):
        return "inferred"
    return "default"


def build_plan(raw: dict[str, Any], params: dict[str, Any], notes: list[str], *,
               kind: str, source_text: str = "") -> dict[str, Any]:
    """把一次 LLM 参数解析结果封装成可审查变更方案。"""
    if kind not in KIND_FIELDS:
        raise ValueError(f"未知桥型：{kind!r}")
    raw = raw or {}
    params = params or {}
    notes = [str(n) for n in (notes or [])]
    fields: list[dict[str, Any]] = []
    for name in KIND_FIELDS[kind]:
        note = _matching_note(name, notes)
        origin = _classify(name, raw, params, note)
        fields.append({
            "field": name,
            "origin": origin,
            "origin_label": ORIGIN_LABEL[origin],
            "value": params.get(name),
            "basis": note or ("原文明确给出" if origin == "explicit" else "未提供且未补默认值"),
            "impact": list(FIELD_IMPACT[name]),
            "adoption": "pending_review",
        })
    body = {"kind": kind, "source_text": source_text, "fields": fields}
    review_required = any(f["origin"] != "explicit" for f in fields)
    return {
        "schema": PLAN_SCHEMA,
        "schema_version": PLAN_VERSION,
        "body_sha256": _sha(body),
        "kind": kind,
        "source_text": source_text,
        "fields": fields,
        "review_required": review_required,
        "adoption": {
            "status": "pending_review",
            "decision_note": "",
            "decided_at": "",
            "result_fingerprint": "",
        },
    }


def verify_plan(plan: Any) -> tuple[bool, list[str]]:
    errors: list[str] = []
    if not isinstance(plan, dict):
        return False, ["方案根节点不是对象"]
    if plan.get("schema") != PLAN_SCHEMA:
        errors.append(f"未知方案 schema：{plan.get('schema')!r}")
    if plan.get("schema_version") != PLAN_VERSION:
        errors.append(f"不支持的方案版本：{plan.get('schema_version')!r}")
    kind = plan.get("kind")
    fields = plan.get("fields")
    if kind not in KIND_FIELDS or not isinstance(fields, list):
        errors.append("方案缺少合法 kind 或 fields")
        return False, errors
    want = list(KIND_FIELDS[kind])
    got = [f.get("field") for f in fields if isinstance(f, dict)]
    if got != want:
        errors.append(f"适用字段集合与桥型 {kind} 不一致：{got}")
    body_sha = plan.get("body_sha256")
    want_sha = _sha({"kind": kind, "source_text": plan.get("source_text", ""),
                     "fields": fields})
    if body_sha != want_sha:
        errors.append("方案正文 SHA-256 与字段内容不一致（禁止静默改字段）")
    for f in fields:
        if not isinstance(f, dict):
            errors.append("存在非对象字段条目")
            continue
        name = f.get("field")
        origin = f.get("origin")
        if origin not in ORIGINS:
            errors.append(f"{name}: 未知来源分类 {origin!r}")
        if f.get("origin_label") != ORIGIN_LABEL.get(origin):
            errors.append(f"{name}: 中文来源标签不一致")
        if not isinstance(f.get("impact"), list) or not f["impact"]:
            errors.append(f"{name}: 缺少影响范围")
        if not str(f.get("basis") or "").strip():
            errors.append(f"{name}: 缺少依据说明")
        if f.get("adoption") != "pending_review":
            errors.append(f"{name}: 字段级采纳状态只能为 pending_review")
    if bool(plan.get("review_required")) != any(
            isinstance(f, dict) and f.get("origin") != "explicit" for f in fields):
        errors.append("review_required 与字段来源不一致")
    ad = plan.get("adoption") or {}
    if not isinstance(ad, dict) or ad.get("status") not in ADOPTION_STATUS:
        errors.append("采纳状态非法")
    elif ad["status"] in ("adopted", "rejected"):
        if not str(ad.get("decision_note") or "").strip():
            errors.append("采纳/驳回必须填写决策理由")
        if not str(ad.get("decided_at") or "").strip():
            errors.append("采纳/驳回必须记录决策时间")
    return (not errors, errors)


def record_adoption(plan: dict[str, Any], status: str, decision_note: str, *,
                    result_fingerprint: str = "") -> dict[str, Any]:
    """只改采纳记录，不触碰正文与 body_sha256。"""
    if status not in ("adopted", "rejected"):
        raise ValueError("采纳状态须为 adopted / rejected")
    if not str(decision_note or "").strip():
        raise ValueError("采纳/驳回必须填写决策理由")
    out = copy.deepcopy(plan)
    out["adoption"] = {
        "status": status,
        "decision_note": str(decision_note).strip(),
        "decided_at": _dt.datetime.now(_dt.timezone.utc).isoformat(timespec="seconds"),
        "result_fingerprint": str(result_fingerprint or ""),
    }
    return out


def to_markdown(plan: dict[str, Any]) -> str:
    lines = [
        f"# AI 变更方案（{plan.get('kind', '')}）",
        "",
        "| 字段 | 来源 | 值 | 依据 | 影响范围 | 采纳状态 |",
        "| --- | --- | --- | --- | --- | --- |",
    ]
    for f in plan.get("fields") or []:
        lines.append("| " + " | ".join([
            str(f.get("field", "")), str(f.get("origin_label", "")),
            str(f.get("value", "")), str(f.get("basis", "")).replace("|", "/"),
            "；".join(f.get("impact") or []), str(f.get("adoption", "")),
        ]) + " |")
    ad = plan.get("adoption") or {}
    lines += ["", f"结论门：{'需人工审查' if plan.get('review_required') else '字段全明确'}；"
              f"采纳状态：{ad.get('status', '')}；决策理由：{ad.get('decision_note') or '—'}",
              f"正文指纹：`{plan.get('body_sha256', '')}`"]
    return "\n".join(lines) + "\n"
