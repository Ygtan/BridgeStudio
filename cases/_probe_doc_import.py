"""探针：Midas API 有没有"直接打开 .mct"的能力。

为什么值得探
------------
所有外部 `.mct` 案例（尤其缆索结构：悬索桥主缆/吊杆、斜拉索）都要靠 API 逐表
重建，而索的初拉力 / 无应力长度字段在 `/db/ELEM` 里不可知（TENSTR 报"发现错误"
而非 Wrong Field，说明名字对、缺字段）。如果 API 能直接打开 `.mct`，这条路
整个不需要了。

试的端点（都是 GET/POST 空或最小 body，失败代价低）
--------------------------------------------------
``/doc/import``、``/doc/open``、``/doc/load``、``/doc/mct``、``/doc/read``

注意：只发**最小 body**，不传文件路径猜测，避免触发 GUI 弹窗卡住会话。
结果只用于判断"端点是否存在"，不用于证明"能导入"。

运行：``python cases/_probe_doc_import.py``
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


def main() -> int:
    api = MidasAPI(timeout=45)
    info = api.get("UNIT")
    if "client does not exist" in str(info.get("data")):
        print("[ABORT] 云端未挂 client")
        return 4
    print("UNIT ok\n")

    for ep in ("/doc/import", "/doc/open", "/doc/load", "/doc/mct",
               "/doc/read", "/doc/new"):
        for method in ("GET", "POST"):
            try:
                r = api._req(method, ep, {} if method == "POST" else None,
                             timeout=45)
                print(f"{method:5} {ep:<14} {r['status']}  {str(r['data'])[:90]}")
            except Exception as e:               # noqa: BLE001
                print(f"{method:5} {ep:<14} 异常 {str(e)[:70]}")
    print("\n判读：只有 /doc/new 应该 200；其余若 404 且 message 是"
          "'check your request url' 说明端点不存在。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
