#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""C-10 商业对拍证据账本（版本化 schema + 生成 + 防伪造校验）。

评审要求：「每个商业对拍记录软件版本、求解设置、容差、最大误差位置和差异解释」。
本模块把归档的 ANSYS / Midas 对拍报告逐项抽取成结构化证据账本
``cases/comparison_evidence.json``，并钉死：

  * 六个必填字段缺一不可；缺失字段如实列入 ``gaps``、``evidence_complete=False``，
    绝不臆造软件版本或容差；
  * 每个非空声明值必须能在其 ``evidence_path`` 原文中找到（防账本与证据脱节）；
  * 归档目录所有 ``*/compare_report.txt`` 与 ``midas_validation_report.md``
    必须覆盖，无遗漏；
  * 账本汇总统计与条目逐条一致，供 CI 如实呈现证据完整度。
"""

from __future__ import annotations

import argparse
import json
import re
from collections import Counter
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent
CASES = ROOT / "cases"
LEDGER = CASES / "comparison_evidence.json"

EVIDENCE_SCHEMA = "bridgestudio.comparison_evidence"
EVIDENCE_VERSION = 1
REQUIRED_FIELDS = ("software_version", "solver_settings", "tolerance",
                   "max_error_location", "max_error_value", "difference_explanation")
FIELD_LABEL = {
    "software_version": "软件版本",
    "solver_settings": "求解设置",
    "tolerance": "容差",
    "max_error_location": "最大误差位置",
    "max_error_value": "最大误差值",
    "difference_explanation": "差异解释",
}


def _norm(text: str) -> str:
    return re.sub(r"\s+", " ", str(text or "")).strip()


def _first(patterns: tuple[str, ...], text: str, *, flags: int = 0) -> str:
    for pat in patterns:
        m = re.search(pat, text, flags)
        if m:
            return _norm(m.group(1) if m.lastindex else m.group(0))
    return ""


def _version(text: str) -> str:
    # 只认带主次版本号的 ANSYS / Midas 声明，避免把 1.6460905 之类的量级误当版本
    return _first((
        r"ANSYS\s+18\.0(?:\.\d+)?",
        r"Midas\s+Civil\s+NX\s+\d+(?:\.\d+)+",
        r"ANSYS\s+\d{2}\.\d(?:\.\d+)?",
    ), text)


def _solver_settings(text: str) -> str:
    lines = [l.strip() for l in text.splitlines() if l.strip()]
    picks: list[str] = []
    for l in lines:
        if any(k in l for k in ("单元 / 节点", "模型:", "荷载:", "etype ",
                                "NLGEOM,ON", "建模端点", "MATL →", "求解通道:")):
            s = _norm(l.lstrip("* "))
            if s and s not in picks:
                picks.append(s)
        if len(picks) >= 3:
            break
    return "；".join(picks)


def _tolerance(text: str) -> str:
    return _first((
        r"判定容差\s*[:：]\s*([^\n]+)",
        r"容差\s*[:：]\s*(相对误差\s*<=\s*[0-9.eE+-]+[^\n]*)",
        r"(相对误差\s*<=\s*[0-9.eE+-]+)",
        r"(判据\s*[:：][^\n]*(?:<=|≤|rtol|tol)[^\n]*)",
        r"(rtol\s*=\s*[0-9.eE+-]+)",
    ), text)


def _max_rel_line(text: str) -> tuple[str, str]:
    """逐值对拍表中相对误差最大的一行（位置 + 数值），避免猜最大误差位置。

    同时兼容 ``rel=...`` / ``相对 ...`` 标记与「... 相对差数值 PASS」的
    列式对拍表；只从原文逐字取行，不推算或补造数值。
    """
    best: tuple[float, str, str] = (-1.0, "", "")
    for line in text.splitlines():
        s = line.strip()
        if not s or ("PASS" not in s and "FAIL" not in s):
            continue
        m = re.search(r"(?:rel\s*=|相对\s+|相对差\s+)([0-9.eE+-]+)", s)
        if m:
            val_str = m.group(1)
        elif re.match(r"节点\d+\s+(?:DOF\d+|[A-Z]{2,4})\b", s):
            # 列式逐值对拍表：最后一列数值为相对差，位置与数值均逐字取自原文
            before = re.split(r"\b(?:PASS|FAIL)\b", s)[0]
            cand = re.findall(r"[0-9]+\.[0-9]+(?:[eE][+-]?\d+)?", before)
            if not cand:
                continue
            val_str = cand[-1]
        else:
            continue
        try:
            val = float(val_str)
        except ValueError:
            continue
        if val > best[0]:
            best = (val, _norm(s), val_str)
    return (best[1], best[2]) if best[1] else ("", "")


def _max_error_location(text: str) -> str:
    got = _first((
        r"(最大绝对差节点:[^\n]+)",
        r"(最大绝对偏差[^\n]*x=\s*[\d.]+\s*m[^\n]*)",
        r"(最大绝对差节点\s*\d+[^\n]*)",
        r"(\[\d+\]\s*节点位移[^\n]*最大绝对差[^\n]*)",
        r"(\d+\s*BEAM\s*x\s*\d+\s*分量[^\n]*最大绝对差[^\n]*)",
        r"(\d+\s*节点\s*x\s*\d+\s*DOF[^\n]*最大绝对差[^\n]*)",
        r"(\d+\s*节点:\s*最大绝对差[^\n]*)",
        r"(位移[^\n]*最大绝对差[^\n]*相对[^\n]*)",
        r"(3D 最差相对误差约[^\n]+)",
    ), text)
    return got or _max_rel_line(text)[0]


def _max_error_value(text: str) -> str:
    got = _first((
        r"3D 最差相对误差约\s*`([0-9.eE+-]+)`",
        r"2D 位移最差相对误差约\s*`([0-9.eE+-]+)`",
        r"最大差\s*/\s*最大位移\s+([0-9.eE+-]+)",
        r"最大绝对偏差\s+([0-9.eE+-]+)\s*m",
        r"最大绝对差\s+([0-9.eE+-]+)",
        r"比值\s+([0-9.eE+-]+)",
    ), text)
    return got or _max_rel_line(text)[1]


def _commercial(text: str) -> bool:
    """区分商业软件对拍与解析/内核自洽对拍，不对后者强加商业证据字段。"""
    head = "\n".join(text.splitlines()[:6])
    if "无 ANSYS" in head or "无商业" in head:
        return False
    return bool(re.search(r"ANSYS\s+(?:18\.0|BEAM4|BEAM188|NLGEOM|LINK180)"
                          r"|Midas\s+Civil", text))


def _difference_explanation(text: str) -> str:
    return _first((
        r"(注\s*[:：]\s*[^\n]+)",
        r"(剪力符号约定\s*[:：]\s*[^\n]+)",
        r"(本构口径\s*[:：]\s*[^\n]+)",
        r"(单元语义\s*[:：]\s*[^\n]+)",
        r"(解析备注\s*[:：]\s*[^\n]+)",
        r"(差异来源\s*[:：]\s*[^\n]+)",
        r"(受其\s*8\s*位有效数字输出精度限制[^\n]*)",
        r"(建模约定差异[^\n]+)",
        r"(口径\s*:\s*[^\n]*\n[^\n]*)",
        r"(口径\s*:\s*[^\n]+)",
        r"(口径声明\s*[:：][^\n]+)",
        r"(口径声明[^\n]*\n[^\n]+)",
    ), text)


def _verdict(text: str) -> str:
    m = re.search(r"总判定\s*[:：]\s*(PASS|FAIL)", text)
    return m.group(1) if m else "UNVERIFIED"


def build_entry(case_id: str, rel_path: str, text: str, *,
                reference_software: str = "") -> dict[str, Any]:
    fields = {
        "software_version": _version(text),
        "solver_settings": _solver_settings(text),
        "tolerance": _tolerance(text),
        "max_error_location": _max_error_location(text),
        "max_error_value": _max_error_value(text),
        "difference_explanation": _difference_explanation(text),
    }
    commercial = _commercial(text)
    required = REQUIRED_FIELDS if commercial else ()
    gaps = [FIELD_LABEL[k] for k in required if not fields[k]]
    return {
        "case_id": case_id,
        "comparison_kind": "commercial" if commercial else "non_commercial",
        "reference_software": reference_software or fields["software_version"] or "未标注",
        "evidence_path": rel_path,
        **fields,
        "verdict": _verdict(text),
        "gaps": gaps,
        "evidence_complete": not gaps,
    }


def build_ledger(root: Path = ROOT) -> dict[str, Any]:
    cases = root / "cases"
    entries: list[dict[str, Any]] = []
    for f in sorted(cases.glob("*/compare_report.txt")):
        text = f.read_text(encoding="utf-8", errors="replace")
        entries.append(build_entry(f.parent.name, f.relative_to(root).as_posix(), text))
    midas = cases / "midas_validation_report.md"
    if midas.is_file():
        text = midas.read_text(encoding="utf-8", errors="replace")
        entries.append(build_entry("MIDAS_NX_2026_BATCH",
                                   midas.relative_to(root).as_posix(), text,
                                   reference_software="Midas Civil NX 9.8.0.1 / NX 2026 云端 API"))
    complete = sum(1 for e in entries if e["evidence_complete"])
    commercial = [e for e in entries if e.get("comparison_kind") == "commercial"]
    gap_counts: Counter[str] = Counter(g for e in entries for g in e["gaps"])
    return {
        "schema": EVIDENCE_SCHEMA,
        "schema_version": EVIDENCE_VERSION,
        "summary": {
            "total": len(entries),
            "commercial_total": len(commercial),
            "commercial_complete": sum(1 for e in commercial if e["evidence_complete"]),
            "commercial_incomplete": sum(1 for e in commercial if not e["evidence_complete"]),
            "non_commercial_total": len(entries) - len(commercial),
            "gap_field_counts": dict(sorted(gap_counts.items())),
        },
        "entries": entries,
    }


def verify_ledger(data: Any, root: Path = ROOT) -> tuple[bool, list[str]]:
    errors: list[str] = []
    if not isinstance(data, dict):
        return False, ["账本根节点不是对象"]
    if data.get("schema") != EVIDENCE_SCHEMA:
        errors.append(f"未知账本 schema：{data.get('schema')!r}")
    if data.get("schema_version") != EVIDENCE_VERSION:
        errors.append(f"不支持的账本版本：{data.get('schema_version')!r}")
    entries = data.get("entries")
    if not isinstance(entries, list) or not entries:
        return False, ["账本缺少 entries"]
    seen: set[str] = set()
    covered: set[str] = set()
    gap_counts: Counter[str] = Counter()
    commercial = 0
    commercial_complete = 0
    for e in entries:
        if not isinstance(e, dict):
            errors.append("存在非对象条目")
            continue
        cid = str(e.get("case_id") or "")
        rel = str(e.get("evidence_path") or "")
        if not cid or cid in seen:
            errors.append(f"case_id 缺失或重复：{cid!r}")
        seen.add(cid)
        p = (root / rel).resolve()
        try:
            p.relative_to(root.resolve())
        except ValueError:
            errors.append(f"证据路径越界：{rel}")
            continue
        if not p.is_file():
            errors.append(f"证据文件不存在：{rel}")
            continue
        if rel.startswith("cases/") and rel.endswith("compare_report.txt"):
            covered.add(rel)
        if rel == "cases/midas_validation_report.md":
            covered.add(rel)
        raw = p.read_text(encoding="utf-8", errors="replace")
        text = _norm(raw)
        kind = str(e.get("comparison_kind") or "")
        if kind not in ("commercial", "non_commercial"):
            errors.append(f"{cid}: 未知 comparison_kind {kind!r}")
        if kind != ("commercial" if _commercial(raw) else "non_commercial"):
            errors.append(f"{cid}: comparison_kind 与证据原文不符")
        required = REQUIRED_FIELDS if kind == "commercial" else ()
        if kind == "commercial":
            commercial += 1
        for k in REQUIRED_FIELDS:
            v = e.get(k)
            if not isinstance(v, str):
                errors.append(f"{cid}: 字段 {FIELD_LABEL[k]} 不是字符串")
                continue
            if v:
                parts = v.split("；") if k == "solver_settings" else [v]
                if not all(_norm(part) in text for part in parts if _norm(part)):
                    errors.append(f"{cid}: {FIELD_LABEL[k]} 声明值与证据原文不符：{v[:60]}")
        gaps = [FIELD_LABEL[k] for k in required if not str(e.get(k) or "").strip()]
        if list(e.get("gaps") or []) != gaps:
            errors.append(f"{cid}: gaps 与必填字段缺失不一致")
        if bool(e.get("evidence_complete")) != (not gaps):
            errors.append(f"{cid}: evidence_complete 与 gaps 不一致")
        if kind == "commercial" and not gaps:
            commercial_complete += 1
        gap_counts.update(gaps)
        verdict = str(e.get("verdict") or "")
        if verdict not in ("PASS", "FAIL", "UNVERIFIED"):
            errors.append(f"{cid}: 未知判定 {verdict!r}")
        m = re.search(r"总判定\s*[:：]\s*(PASS|FAIL)", text)
        if m and verdict != m.group(1):
            errors.append(f"{cid}: 判定与证据原文不一致")
    expected = {f.relative_to(root).as_posix()
                for f in (root / "cases").glob("*/compare_report.txt")}
    if (root / "cases" / "midas_validation_report.md").is_file():
        expected.add("cases/midas_validation_report.md")
    missing = sorted(expected - covered)
    if missing:
        errors.append(f"账本漏收 {len(missing)} 份商业对拍证据：{missing[:5]}")
    summary = data.get("summary") or {}
    want = {
        "total": len(entries),
        "commercial_total": commercial,
        "commercial_complete": commercial_complete,
        "commercial_incomplete": commercial - commercial_complete,
        "non_commercial_total": len(entries) - commercial,
        "gap_field_counts": dict(sorted(gap_counts.items())),
    }
    if {k: summary.get(k) for k in want} != want:
        errors.append("账本 summary 与条目统计不一致")
    return (not errors, errors)


def dump_ledger(data: dict[str, Any], path: Path = LEDGER) -> Path:
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2,
                               allow_nan=False) + "\n", encoding="utf-8")
    return path


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--write", action="store_true", help="重生成账本 JSON")
    ap.add_argument("--check", action="store_true", help="校验账本 JSON")
    args = ap.parse_args(argv)
    if args.write:
        data = build_ledger()
        dump_ledger(data)
        print(f"已生成 {LEDGER.relative_to(ROOT).as_posix()}：{data['summary']}")
    if args.check or not args.write:
        data = json.loads(LEDGER.read_text(encoding="utf-8"))
        ok, errors = verify_ledger(data)
        for e in errors:
            print("  FAIL ", e)
        print(f"账本校验：{'PASS' if ok else 'FAIL'}  "
              f"商业对拍全字段证据 {data['summary']['commercial_complete']}/"
              f"{data['summary']['commercial_total']}；"
              f"非商业参考 {data['summary']['non_commercial_total']} 项")
        return 0 if ok else 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
