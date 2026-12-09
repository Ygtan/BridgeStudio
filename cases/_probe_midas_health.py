# -*- coding: utf-8 -*-
"""探针：Midas 云端会话健康检查（确认 client 在、当前文档、分析状态）。"""
import sys
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from midas_api_client import MidasAPI

api = MidasAPI(timeout=120)
for path in ("/doc", "/doc/info", "/db/UNIT", "/db/NODE", "/db/STAG", "/db/CONS"):
    try:
        r = api._req("GET", path, None, timeout=60)
        print(f"GET {path:<14} {r['status']}  {str(r['data'])[:220]}")
    except Exception as exc:                            # noqa: BLE001
        print(f"GET {path:<14} 异常 {type(exc).__name__}: {exc}")
