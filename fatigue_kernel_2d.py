"""2D 施工阶段循环退化明细（opt-in，只读内核结果段消费）。

2D 读 ``<stem>.stage.fatigue.txt`` 的 ``[FATIGUE2D]``：内核在
``*STAGE ... FATIGUE=1`` + ``*FATIGUE2D`` 下按 Miner 线性损伤
``D = Σ n_i / N_i`` 折减 ``E_eff = E·(1−D)``，逐阶段逐单元写出
``STAGE<s> E<elem> DAMAGE_STAGE= DAMAGE_TOTAL= E_BASE= E_EFF=``。
本模块只解析内核已算出的明细并格式化表格，不重算 S-N 曲线 / N_i / D，
也不构成规范疲劳验算合格判定——内核侧是唯象刚度折减（未含平均应力
修正、次序效应、裂纹扩展与钢筋连接细节），如实披露不升格。
"""

from __future__ import annotations

import math
import re
from typing import Any

SECTION = "[FATIGUE2D]"
SCHEMA = "bridgestudio.fatigue_kernel_2d"
BASIS = "2d_stage"
FIELDS = ("DAMAGE_STAGE", "DAMAGE_TOTAL", "E_BASE", "E_EFF")
SOURCE_2D = ("FEM-Eigen example_stage.exe --fatigue-detail → "
             "<stem>.stage.fatigue.txt")
SOURCE_CABI = ("FEM-Eigen fem_eigen_c_solve_2d_stage (C ABI v1.3) → "
               "<stem>.stage.fatigue.txt")

_ROW_RE = re.compile(r"^STAGE(\d+)\s+E(\d+)\s+(.*)$")
_KV_RE = re.compile(r"([A-Z][A-Z0-9_]*)=([^\s]+)")
_HDR_RE = re.compile(r"^SCHEMA=(\S+)\s+BASIS=(\S+)\s+NROW=(\d+)$")

STATUS_TEXT = {
    "ok": "2D 施工阶段循环退化明细已从内核结果段读取（唯象刚度折减，"
          "不构成规范疲劳验算合格判定）。",
    "not_requested": "本次模型未启用 *STAGE FATIGUE=1 + *FATIGUE2D，"
                     "未请求内核侧循环退化明细。",
    "no_output": "内核未写出 2D 施工阶段疲劳退化明细文件，不补零。",
    "no_section": "明细文件中没有 [FATIGUE2D] 段。",
    "no_stage_fatigue": "内核明确报告本次没有任何 FATIGUE=1 阶段，"
                        "不输出零值行。",
    "bad_header": "疲劳明细段头缺失或格式不符。",
    "bad_schema": "疲劳明细段 SCHEMA 不是预期的内核疲劳口径。",
    "bad_basis": "疲劳明细段 BASIS 不是预期的阶段口径。",
    "bad_row": "疲劳明细段存在无法解析或字段不完整的数据行。",
    "bad_value": "疲劳明细行含非有限数或越界值。",
    "inconsistent_modulus": "疲劳明细行 E_EFF 与 E_BASE·(1−DAMAGE_TOTAL) 不一致。",
    "row_count_mismatch": "疲劳明细段 NROW 与数据行数不一致。",
    "duplicate_row": "疲劳明细段存在重复的 (阶段, 单元) 行。",
}


def status_text(d: dict[str, Any] | None) -> str:
    if not d:
        return STATUS_TEXT["no_section"]
    st = str(d.get("status") or "no_section")
    base = STATUS_TEXT.get(st, "2D 施工阶段疲劳退化明细解析拒绝。")
    reason = str(d.get("reason") or "")
    return base + (f"（{reason}）" if reason else "")


def _empty(status: str, source: str) -> dict[str, Any]:
    return {"status": status, "source": source, "schema": "", "basis": "",
            "nrow": 0, "rows": [], "note": "", "reason": ""}


def parse_rows(lines: list[str], *, source: str,
               expected: int | None = None) -> dict[str, Any]:
    """解析明细行；任一坏行都不返回半表，不补零。"""
    out = _empty("ok" if lines else "bad_row", source)
    rows: list[dict[str, Any]] = []
    seen: set[tuple[int, int]] = set()
    for raw in lines:
        s = raw.strip()
        if not s:
            continue
        m = _ROW_RE.match(s)
        if not m:
            out["status"] = "bad_row"
            out["reason"] = s[:120]
            return out
        stage, elem = int(m.group(1)), int(m.group(2))
        kv = dict(_KV_RE.findall(m.group(3)))
        if not all(k in kv for k in FIELDS):
            out["status"] = "bad_row"
            out["reason"] = f"STAGE{stage} E{elem} 缺字段"
            return out
        try:
            vals = {k: float(kv[k]) for k in FIELDS}
        except (TypeError, ValueError):
            out["status"] = "bad_row"
            out["reason"] = f"STAGE{stage} E{elem} 有非数值字段"
            return out
        if not all(math.isfinite(v) for v in vals.values()):
            out["status"] = "bad_value"
            out["reason"] = f"STAGE{stage} E{elem} 含非有限数"
            return out
        d_stage, d_total = vals["DAMAGE_STAGE"], vals["DAMAGE_TOTAL"]
        e_base, e_eff = vals["E_BASE"], vals["E_EFF"]
        if (stage <= 0 or elem <= 0 or d_stage < 0.0
                or not (0.0 <= d_total < 1.0) or e_base <= 0.0
                or not (0.0 < e_eff <= e_base)):
            out["status"] = "bad_value"
            out["reason"] = (f"STAGE{stage} E{elem} 损伤/模量越界"
                             f"（D_total={d_total:g}, E_base={e_base:g}, "
                             f"E_eff={e_eff:g}）")
            return out
        key = (stage, elem)
        if key in seen:
            out["status"] = "duplicate_row"
            out["reason"] = f"STAGE{stage} E{elem}"
            return out
        seen.add(key)
        want = e_base * (1.0 - d_total)
        if abs(e_eff - want) > 1e-9 * max(1.0, abs(want)):
            out["status"] = "inconsistent_modulus"
            out["reason"] = (f"STAGE{stage} E{elem} E_EFF={e_eff:g} 与 "
                             f"E_BASE·(1−D)={want:g} 不符")
            return out
        rows.append({"stage": stage, "elem": elem,
                     "damage_stage": d_stage, "damage_total": d_total,
                     "e_base": e_base, "e_eff": e_eff})
    if not rows:
        out["status"] = "bad_row"
        out["reason"] = "空明细段"
        return out
    if expected is not None and len(rows) != expected:
        out["status"] = "row_count_mismatch"
        out["reason"] = f"NROW={expected}，实际 {len(rows)} 行"
        return out
    out["nrow"] = len(rows)
    out["rows"] = rows
    return out


def parse_stage_fatigue_txt(txt: str | None, *,
                            source: str = SOURCE_2D) -> dict[str, Any]:
    """解析 ``<stem>.stage.fatigue.txt``；状态异常一律不给半表。"""
    if not txt or SECTION not in txt:
        return _empty("no_section", source)
    lines = txt.splitlines()
    try:
        start = next(i for i, s in enumerate(lines)
                     if s.strip() == SECTION)
    except StopIteration:
        return _empty("no_section", source)
    schema = ""
    basis = ""
    nrow: int | None = None
    note = ""
    rows_raw: list[str] = []
    for raw in lines[start + 1:]:
        s = raw.strip()
        if not s:
            continue
        if s.startswith("["):
            break
        if s.startswith("ERROR="):
            err = s[len("ERROR="):].strip()
            if err == "no_stage_fatigue":
                d = _empty("no_stage_fatigue", source)
                d["reason"] = err
                return d
            d = _empty("bad_row", source)
            d["reason"] = f"ERROR={err}"
            return d
        if s.startswith("NOTE="):
            note = s[len("NOTE="):]
            continue
        m = _HDR_RE.match(s)
        if m:
            schema, basis, nrow = m.group(1), m.group(2), int(m.group(3))
            continue
        if nrow is None:
            return _empty("bad_header", source)
        rows_raw.append(s)
    if nrow is None:
        return _empty("bad_header", source)
    if schema != SCHEMA:
        d = _empty("bad_schema", source)
        d["schema"] = schema
        d["reason"] = f"SCHEMA={schema}"
        return d
    if basis != BASIS:
        d = _empty("bad_basis", source)
        d["schema"] = schema
        d["basis"] = basis
        d["reason"] = f"BASIS={basis}"
        return d
    out = parse_rows(rows_raw, source=source, expected=nrow)
    out["schema"] = schema
    out["basis"] = basis
    out["note"] = note
    return out


def table(d: dict[str, Any] | None) -> dict[str, Any] | None:
    """明细表 ``title/headers/rows/note``；非 ok 或空表返回 None。"""
    if not d or d.get("status") != "ok" or not d.get("rows"):
        return None
    rows: list[list[str]] = []
    for r in d["rows"]:
        rows.append([
            str(r["stage"]),
            str(r["elem"]),
            f"{r['damage_stage']:.6g}",
            f"{r['damage_total']:.6g}",
            f"{r['e_base'] / 1e6:.2f}",
            f"{r['e_eff'] / 1e6:.2f}",
            f"{1.0 - r['damage_total']:.6g}",
        ])
    headers = ["阶段", "单元", "本阶段损伤 D", "累计损伤 D",
               "E_base (MPa)", "E_eff (MPa)", "剩余刚度系数"]
    note = (
        "只读消费内核 [FATIGUE2D] 段（*STAGE FATIGUE=1 + *FATIGUE2D，"
        "opt-in）：DAMAGE_STAGE=本阶段 Σn_i/N_i，DAMAGE_TOTAL=累计损伤，"
        "E_eff=E_base·(1−D)。S-N 曲线与应力谱档均由输入显式给出，"
        "本表不重算 N_i，不含平均应力修正、加载次序效应、裂纹扩展与"
        "钢筋连接细节；属于唯象刚度折减，不构成规范疲劳验算合格判定。")
    return {"title": "2D 施工阶段疲劳循环退化（opt-in）",
            "headers": headers, "rows": rows, "note": note}
