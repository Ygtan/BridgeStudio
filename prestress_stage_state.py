"""施工阶段预应力龄期演化状态表（STAGEEVOL=1，只读结果消费）。

2D 读 `<stem>.stage.state.txt` 的 `[PRESTRESSSTATE2D]`，3D 读
`<stem>_summary.txt` 的 `stage prestress state` 段。两者行格式相同：
`STAGE<s> T<t0阶段> P<束号> SIGMA_CON= T0= T= P= LOSS= PE= SPE= SL6=`
（生命周期放张期间行末可带 `ACTIVE=0`，缺省视为 `ACTIVE=1`）。
本模块只解析内核已算出的当前状态并格式化表格，不调用力学公式、不重算
σl6/σpe/Pe，也不构成规范承载力或裂缝合格判定。
"""

from __future__ import annotations

import math
import re
from typing import Any

SECTION = "[PRESTRESSSTATE2D]"
BASIS_2D = "2d_stage"
BASIS_3D = "3d_stage"
FIELDS = ("SIGMA_CON", "T0", "T", "P", "LOSS", "PE", "SPE", "SL6")
SOURCE_2D = ("FEM-Eigen example_stage.exe --stage-prestress-state → "
             "<stem>.stage.state.txt")
SOURCE_3D = ("FEM-Eigen example_3d_grillage.exe → "
             "<stem>_summary.txt stage prestress state")
SOURCE_STAGE_NL = ("FEM-Eigen example_3d_stage_nl.exe → "
                   "<stem>.nlstage.txt [PRESTRESSSTATE]")

_ROW_RE = re.compile(r"^STAGE(\d+)\s+T(\d+)\s+P(\d+)\s+(.*)$")
_KV_RE = re.compile(r"([A-Z][A-Z0-9_]*)=([^\s]+)")
_HDR_RE = re.compile(r"^NSTATE=(\d+)\s+BASIS=(\S+)$")

STATUS_TEXT = {
    "state_ok": "施工阶段预应力龄期演化状态已从内核结果段读取。",
    "state_not_requested": "本次模型未启用 STAGEEVOL=1，未请求阶段预应力演化状态表。",
    "state_no_section": "结果中没有施工阶段预应力龄期演化状态段。",
    "state_no_rows": "演化状态段存在但没有记录任何阶段束，不输出空表。",
    "state_no_output": "内核未写出阶段预应力演化状态文件，不补零。",
    "state_kernel_error": "内核明确报告没有可用的阶段预应力演化状态。",
    "state_bad_header": "演化状态段头缺失或格式不符。",
    "state_bad_basis": "演化状态段的 BASIS 不是预期的阶段口径。",
    "state_bad_row": "演化状态段存在无法解析或字段不完整的数据行。",
    "state_row_count_mismatch": "演化状态段 NSTATE 与数据行数不一致。",
    "state_inconsistent_pe": "演化状态行 PE 与 P·LOSS 不一致。",
    "state_inconsistent_ratio": "演化状态行 LOSS 与 SPE/SIGMA_CON 不一致。",
    "state_invalid_value": "演化状态行含非有限数或越界的时间/有效比。",
    "state_duplicate_row": "演化状态段存在重复的 (阶段, 张拉阶段, 束号) 行。",
}


def status_text(d: dict[str, Any] | None) -> str:
    if not d:
        return STATUS_TEXT["state_no_section"]
    st = str(d.get("status") or "state_no_section")
    base = STATUS_TEXT.get(st, "施工阶段预应力龄期演化状态解析拒绝。")
    reason = str(d.get("reason") or "")
    return base + (f"（{reason}）" if reason else "")


def _empty(status: str, source: str, basis: str = "") -> dict[str, Any]:
    return {"status": status, "source": source, "basis": basis,
            "np": 0, "rows": [], "note": ""}


def parse_rows(lines: list[str], *, source: str, basis: str,
               expected: int | None = None) -> dict[str, Any]:
    """解析同一行格式；2D 文件与 3D summary 共用，任一坏行都不返回半表。"""
    out = _empty("state_ok" if lines else "state_no_rows", source, basis)
    rows: list[dict[str, Any]] = []
    seen: set[tuple[int, int, int]] = set()
    for raw in lines:
        s = raw.strip()
        if not s:
            continue
        m = _ROW_RE.match(s)
        if not m:
            out["status"] = "state_bad_row"
            out["reason"] = s[:120]
            return out
        stage, tension_stage, pid = (int(m.group(1)), int(m.group(2)), int(m.group(3)))
        kv = dict(_KV_RE.findall(m.group(4)))
        if not all(k in kv for k in FIELDS):
            out["status"] = "state_bad_row"
            out["reason"] = f"STAGE{stage} T{tension_stage} P{pid} 缺字段"
            return out
        if "ACTIVE" in kv and kv["ACTIVE"] not in ("0", "1"):
            out["status"] = "state_invalid_value"
            out["reason"] = (f"STAGE{stage} T{tension_stage} P{pid} "
                              f"ACTIVE={kv['ACTIVE']} 非法（仅允许 0 或 1）")
            return out
        try:
            vals = {k: float(kv[k]) for k in FIELDS}
        except (TypeError, ValueError):
            out["status"] = "state_bad_row"
            out["reason"] = f"STAGE{stage} T{tension_stage} P{pid} 有非数值字段"
            return out
        if not all(math.isfinite(v) for v in vals.values()):
            out["status"] = "state_invalid_value"
            out["reason"] = f"STAGE{stage} T{tension_stage} P{pid} 含非有限数"
            return out
        if (vals["SIGMA_CON"] <= 0.0 or vals["P"] <= 0.0
                or vals["T0"] <= 0.0 or vals["T"] <= 0.0
                or vals["T"] < vals["T0"] - 1e-12
                or not (0.0 < vals["LOSS"] <= 1.0)
                or stage < tension_stage or tension_stage <= 0 or pid <= 0):
            out["status"] = "state_invalid_value"
            out["reason"] = f"STAGE{stage} T{tension_stage} P{pid} 的龄期/有效比越界"
            return out
        key = (stage, tension_stage, pid)
        if key in seen:
            out["status"] = "state_duplicate_row"
            out["reason"] = f"STAGE{stage} T{tension_stage} P{pid}"
            return out
        seen.add(key)
        want_pe = vals["P"] * vals["LOSS"]
        if abs(vals["PE"] - want_pe) > 5e-9 * max(1.0, abs(want_pe)):
            out["status"] = "state_inconsistent_pe"
            out["reason"] = (f"STAGE{stage} T{tension_stage} P{pid} "
                              f"PE={vals['PE']} 与 P·LOSS={want_pe} 不符")
            return out
        want_ratio = vals["SPE"] / vals["SIGMA_CON"]
        if abs(vals["LOSS"] - want_ratio) > 5e-9 * max(1.0, abs(want_ratio)):
            out["status"] = "state_inconsistent_ratio"
            out["reason"] = (f"STAGE{stage} T{tension_stage} P{pid} "
                              f"LOSS={vals['LOSS']} 与 SPE/SIGMA_CON={want_ratio} 不符")
            return out
        row = {"stage": stage, "tension_stage": tension_stage, "id": pid,
               **vals, "active": kv.get("ACTIVE", "1") == "1"}
        rows.append(row)
    if not rows:
        out["status"] = "state_no_rows"
        return out
    if expected is not None and len(rows) != expected:
        out["status"] = "state_row_count_mismatch"
        out["reason"] = f"NSTATE={expected}，实际 {len(rows)} 行"
        return out
    out["np"] = len(rows)
    out["rows"] = rows
    return out


def parse_state_txt(txt: str | None) -> dict[str, Any]:
    """解析 2D `<stem>.stage.state.txt`；状态异常一律不给半表。"""
    if not txt or SECTION not in txt:
        return _empty("state_no_section", SOURCE_2D, BASIS_2D)
    lines = txt.splitlines()
    try:
        start = next(i for i, s in enumerate(lines) if s.strip() == SECTION)
    except StopIteration:
        return _empty("state_no_section", SOURCE_2D, BASIS_2D)
    nstate: int | None = None
    basis = ""
    note = ""
    rows_raw: list[str] = []
    for raw in lines[start + 1:]:
        s = raw.strip()
        if not s:
            continue
        if s.startswith("["):
            break
        if s.startswith("ERROR="):
            d = _empty("state_kernel_error", SOURCE_2D, basis)
            d["reason"] = s[len("ERROR="):]
            return d
        if s.startswith("NOTE="):
            note = s[len("NOTE="):]
            continue
        m = _HDR_RE.match(s)
        if m:
            nstate, basis = int(m.group(1)), m.group(2)
            continue
        if nstate is None:
            return _empty("state_bad_header", SOURCE_2D, basis)
        rows_raw.append(s)
    if nstate is None:
        return _empty("state_bad_header", SOURCE_2D, basis)
    if basis != BASIS_2D:
        d = _empty("state_bad_basis", SOURCE_2D, basis)
        d["reason"] = f"BASIS={basis}"
        return d
    out = parse_rows(rows_raw, source=SOURCE_2D, basis=basis, expected=nstate)
    out["note"] = note
    return out


def parse_summary_lines(lines: list[str] | None) -> dict[str, Any]:
    """解析 3D summary 的 `stage prestress state` 段数据行。"""
    clean = [s.strip() for s in (lines or []) if str(s).strip()]
    if not clean:
        return _empty("state_no_section", SOURCE_3D, BASIS_3D)
    return parse_rows(clean, source=SOURCE_3D, basis=BASIS_3D)


def table(d: dict[str, Any] | None) -> dict[str, Any] | None:
    """状态表 `title/headers/rows/note`；非 state_ok 或空表返回 None。"""
    if not d or d.get("status") != "state_ok" or not d.get("rows"):
        return None
    def _r(v: float, digits: int = 2) -> str:
        return f"{float(v):.{digits}f}"
    has_inactive = any(not bool(r.get("active", True)) for r in d["rows"])
    rows: list[list[str]] = []
    for r in d["rows"]:
        row = [
            str(r["stage"]),
            f"T{r['tension_stage']} / P{r['id']}",
            f"{r['T0']:.6g}",
            f"{r['T']:.6g}",
            _r(r["SIGMA_CON"] / 1e6),
            _r(r["P"] / 1e3),
            _r(r["LOSS"], 6),
            _r(r["PE"] / 1e3),
            _r(r["SPE"] / 1e6),
            _r(r["SL6"] / 1e6, 3),
        ]
        if has_inactive:
            row.append("有效" if r.get("active", True) else "放张（ACTIVE=0）")
        rows.append(row)
    headers = ["阶段", "张拉阶段 / 束", "t0 (d)", "t (d)",
               "σcon (MPa)", "P (kN)", "有效系数", "Pe (kN)",
               "σpe (MPa)", "σl6 (MPa)"]
    if has_inactive:
        headers.append("状态")
    note = (
        "只读消费内核 STAGEEVOL=1 逐阶段状态：行首阶段为当前阶段，"
        "T<t0阶段> / P<束号> 为首次张拉时的稳定束键；T0 为首次张拉"
        "龄期，T 为当前龄期，LOSS=σpe/σcon，Pe=P·LOSS，"
        "SPE/SL6 为当前龄期分项结果。本表不重新求解，不构成规范"
        "承载力或裂缝合格判定。")
    if has_inactive:
        note += (" ACTIVE=0 表示该束在本阶段结构上已放张（结构不再追加"
                 "预应力增量荷载），但理论龄期状态 LOSS/PE/σpe/σl6 仍保留；"
                 "ACTIVE 缺省视为 1。")
    return {
        "title": "施工阶段预应力龄期演化状态（STAGEEVOL=1）",
        "headers": headers,
        "rows": rows,
        "note": note + (" 来源：" + str(d.get("source", ""))),
    }
