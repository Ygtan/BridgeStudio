# -*- coding: utf-8 -*-
"""探针：确认 /db/{table} 的 DELETE 能否清表（为"复用单一文档"探路）。

背景：一个 Midas 会话里连续 `/doc/new` + `/doc/anal` 约 5~6 次之后，
`/post/table` 就一律报 "no analysis result"，即使 `.OUT`/`.CA1` 已被写出来。
探针批量做对照需要几十次分析，所以必须先解决"文档不能无限新建"这件事。
"""

from __future__ import annotations

import sys
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from midas_api_client import MidasAPI

api = MidasAPI(timeout=120)

print("清表前：")
for t in ("/db/NODE", "/db/ELEM", "/db/CONS", "/db/CNLD"):
    print("  ", t, {k: len(v) if isinstance(v, dict) else v
                    for k, v in (api._req("GET", t)["data"] or {}).items()})

for t in ("/db/CNLD", "/db/CONS", "/db/ELEM", "/db/NODE", "/db/SECT",
          "/db/MATL", "/db/GRUP", "/db/BNGR", "/db/STLD", "/db/LDGR", "/db/STAG"):
    r = api._req("DELETE", t, None, timeout=60)
    print(f"DELETE {t:<12} {r['status']} {str(r['data'])[:70]}")

print("清表后：")
for t in ("/db/NODE", "/db/ELEM", "/db/CONS", "/db/CNLD", "/db/STAG"):
    r = api._req("GET", t, None, timeout=60)
    print("  ", t, r["status"], str(r["data"])[:100])

r = api._req("POST", "/doc/anal", {}, timeout=300)
print("空模型分析：", r["status"], str(r["data"])[:150])
