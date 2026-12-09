# -*- coding: utf-8 -*-
"""探针：对**当前已存在的文档**单独跑一次 /doc/anal 并立刻读表。"""
import sys
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from midas_api_client import MidasAPI

api = MidasAPI(timeout=300)
r = api._req("POST", "/doc/anal", {}, timeout=300)
print("anal status", r["status"], "→", str(r["data"])[:400])

for name in ("P1(ST)", "P1(ST)+CS1", "ST:CS1", "CS1"):
    raw = api._req("POST", "/post/table", {"Argument": {
        "TABLE_NAME": "cmp", "TABLE_TYPE": "DISPLACEMENTG",
        "LOAD_CASE_NAMES": [name],
        "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
        "COMPONENTS": ["Node", "DX", "DY", "DZ", "RX", "RY", "RZ"],
        "UNIT": {"DIST": "M", "FORCE": "N"}}}, timeout=180)["data"]
    print(f"  LC={name:<12} → {str(raw)[:300]}")
