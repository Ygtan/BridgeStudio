# -*- coding: utf-8 -*-
"""读取当前 Midas 文档的施工阶段结果表（只读）。"""
from __future__ import annotations

import json
import sys
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from midas_api_client import MidasAPI  # noqa: E402

OUT = Path(__file__).resolve().parent.parent / "out"


def table(api: MidasAPI, case: str, ttype: str, comps: list[str]) -> dict:
    arg = {"TABLE_NAME": "cmp", "TABLE_TYPE": ttype,
           "LOAD_CASE_NAMES": [case],
           "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
           "COMPONENTS": comps,
           "UNIT": {"DIST": "M", "FORCE": "N"}}
    r = api._req("POST", "/post/table", {"Argument": arg}, timeout=90)
    return {"case": case, "type": ttype, "status": r["status"], "data": r["data"]}


def rows_of(tab: dict) -> list[dict]:
    data = tab.get("data") or {}
    for val in (data.values() if isinstance(data, dict) else []):
        if isinstance(val, dict) and "HEAD" in val and "DATA" in val:
            return [dict(zip(val["HEAD"], row)) for row in val["DATA"]]
    return []


def main() -> int:
    api = MidasAPI(timeout=90)
    disp_comps = ["Node", "DX", "DY", "DZ", "RX", "RY", "RZ"]
    probe = [
        ("P1(ST)", "DISPLACEMENTG", disp_comps),
        ("P2(ST)", "DISPLACEMENTG", disp_comps),
        ("P1(ST)", "TRUSSFORCE", ["Elem", "Load", "Part", "Force"]),
        ("P2(ST)", "TRUSSFORCE", ["Elem", "Load", "Part", "Force"]),
        ("P2(ST)", "REACTIONG", ["Node", "Load", "FX", "FY", "FZ", "MX", "MY", "MZ"]),
        ("P1(ST)", "REACTIONG", ["Node", "Load", "FX", "FY", "FZ", "MX", "MY", "MZ"]),
    ]
    all_tabs = []
    for case, ttype, comps in probe:
        t = table(api, case, ttype, comps)
        rows = rows_of(t)
        all_tabs.append({"case": case, "type": ttype,
                         "status": t["status"], "rows": rows,
                         "raw_keys": list((t["data"] or {}).keys())
                         if isinstance(t["data"], dict) else str(t["data"])[:200]})
        print(f"== {case} / {ttype}  status={t['status']}  rows={len(rows)}")
        for r in rows:
            print("   " + json.dumps(r, ensure_ascii=False))
    (OUT / "midas_nl_cable_tables.json").write_text(
        json.dumps(all_tabs, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\n[saved] {OUT / 'midas_nl_cable_tables.json'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
