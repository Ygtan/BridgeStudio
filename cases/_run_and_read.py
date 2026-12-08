# -*- coding: utf-8 -*-
"""saveas → anal → 读施工阶段位移/索力，并回报模型自由度核对。"""
from __future__ import annotations

import json
import re
import sys
import time
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from midas_api_client import MidasAPI  # noqa: E402

MCB = ROOT / "out" / "midas_live" / "nl_cable_stage.mcb"
OUT = MCB.with_suffix(".OUT")


def rows_of(data) -> list[dict]:
    rows = []
    if isinstance(data, dict):
        for v in data.values():
            if isinstance(v, dict) and "DATA" in v:
                rows = [dict(zip(v["HEAD"], x)) for x in v["DATA"]]
    return rows


def main() -> int:
    api = MidasAPI(timeout=240)
    t = time.perf_counter()
    r = api._req("POST", "/doc/saveas", {"Argument": str(MCB)}, timeout=90)
    print(f"[saveas] {r['status']} {time.perf_counter() - t:.1f}s {str(r['data'])[:120]}")
    t = time.perf_counter()
    r = api._req("POST", "/doc/anal", {}, timeout=240)
    print(f"[anal]   {r['status']} {time.perf_counter() - t:.1f}s {str(r['data'])[:120]}")

    if OUT.exists():
        txt = OUT.read_text(encoding="utf-8", errors="replace")
        for m in re.finditer(r"NUMBER OF [^\n]*", txt):
            print("  " + m.group(0).strip())
        warns = [m.group(0).strip() for m in re.finditer(r"WARNING[^\n]*", txt)]
        for w in warns[:6]:
            print("  " + w)

    def table(case: str, ttype: str, comps: list[str]) -> list[dict]:
        arg = {"TABLE_NAME": "cmp", "TABLE_TYPE": ttype,
               "LOAD_CASE_NAMES": [case],
               "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
               "COMPONENTS": comps,
               "UNIT": {"DIST": "M", "FORCE": "N"}}
        rr = api._req("POST", "/post/table", {"Argument": arg}, timeout=90)
        return rows_of(rr["data"])

    res = {}
    for case in ("P1(ST)", "PT(ST)"):
        rows = table(case, "DISPLACEMENTG", ["Node", "DX", "DY", "DZ", "RX", "RY", "RZ"])
        print(f"== {case} DISP rows={len(rows)}")
        for row in rows:
            print("   " + json.dumps(row, ensure_ascii=False))
            if str(int(float(row.get("Node", 0)))) == "2":
                res[f"uz_{case}"] = float(row["DZ"])
    for case in ("P1(ST)", "PT(ST)"):
        rows = table(case, "TRUSSFORCE", ["Elem", "Load", "Part", "Force"])
        print(f"== {case} TRUSSFORCE rows={len(rows)}")
        for row in rows:
            print("   " + json.dumps(row, ensure_ascii=False))
            if str(int(float(row.get("Elem", 0)))) == "2" and "Force" in row:
                res[f"T_{case}"] = float(row["Force"])
    print("\n[summary] " + json.dumps(res, ensure_ascii=False))
    (ROOT / "out" / "midas_nl_cable_live_values.json").write_text(
        json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
