# -*- coding: utf-8 -*-
"""只重编号、不改几何：让两个约束节点变成 #1/#2 连续 key。

原编号                 新编号
  1 (0,0,0)  固定   ->  1 (0,0,0)   固定
  2 (10,0,0) 悬臂   ->  3 (10,0,0)  悬臂（自由）
  3 (10,0,6) 塔锚   ->  2 (10,0,6)  塔锚（固定）

单元 1 BEAM 1-3、单元 2 TRUSS 2-3；索单元仍是 2 号，荷载挂在 3 号节点。
"""
from __future__ import annotations

import json
import sys
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from midas_api_client import MidasAPI  # noqa: E402

TONF = 9806.65
MCB = ROOT / "out" / "midas_live" / "nl_cable_stage.mcb"


def main() -> int:
    api = MidasAPI(timeout=180)

    for name in ("NODE", "ELEM", "GRUP", "CONS", "CNLD", "PTNS"):
        for k in ("1", "2", "3"):
            api.delete(name, k)

    steps = [
        ("/db/NODE", {"Assign": {
            "1": {"X": 0.0, "Y": 0.0, "Z": 0.0},
            "2": {"X": 10.0, "Y": 0.0, "Z": 6.0},
            "3": {"X": 10.0, "Y": 0.0, "Z": 0.0}}}),
        ("/db/ELEM", {"Assign": {
            "1": {"TYPE": "BEAM", "MATL": 1, "SECT": 1, "NODE": [1, 3], "ANGLE": 0.0},
            "2": {"TYPE": "TRUSS", "MATL": 2, "SECT": 2, "NODE": [2, 3], "ANGLE": 0.0}}}),
        ("/db/GRUP", {"Assign": {
            "1": {"NAME": "SG1", "P_TYPE": 0, "N_LIST": [1, 3], "E_LIST": [1]},
            "2": {"NAME": "SG2", "P_TYPE": 0, "N_LIST": [2, 3], "E_LIST": [2]}}}),
        # 约束 key = 节点号，1/2 连续
        ("/db/CONS", {"Assign": {
            "1": {"ITEMS": [{"ID": 1, "GROUP_NAME": "BG1", "CONSTRAINT": "0111111"}]},
            "2": {"ITEMS": [{"ID": 2, "GROUP_NAME": "BG1", "CONSTRAINT": "0111111"}]}}}),
        # 荷载 key = 节点号：悬臂端现在是 3
        ("/db/CNLD", {"Assign": {
            "3": {"ITEMS": [{"ID": 1, "LCNAME": "P1", "GROUP_NAME": "LG1",
                             "FX": 0, "FY": 0, "FZ": round(-1.0e5 / TONF, 6),
                             "MX": 0, "MY": 0, "MZ": 0}]}}}),
        # 张拉 key = 单元号：索仍是 2
        ("/db/PTNS", {"Assign": {
            "2": {"ITEMS": [{"ID": 1, "LCNAME": "PT",
                             "TENSION": round(1.5e6 / TONF, 6)}]}}}),
    ]
    for path, body in steps:
        r = api._req("POST", path, body, timeout=90)
        bad = "error" in str(r["data"]).lower()
        print(f"{path:10s} {r['status']} {'FAIL' if bad else 'ok'} {str(r['data'])[:90]}")

    for n in ("NODE", "ELEM", "CONS", "CNLD", "PTNS"):
        print(f"  {n}: {json.dumps(api.get(n)['data'], ensure_ascii=False)[:230]}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
