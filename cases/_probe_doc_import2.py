"""探针：`POST /doc/import` 的 payload 到底是什么（端点已确认存在）。

上一轮：``POST /doc/import`` 空 body 返回 200 + "path is wrong (the file can't
open)" —— 不是 404，说明**端点存在**，只是没给对路径。这条如果打通，外部
`.mct`（含整座悬索桥/斜拉桥）可以整体导入 Midas，对拍就从"逐表重建"升级为
"两侧打开同一个文件"，证据强度完全不同。

试的写法（`/doc/saveas` 用的是 ``{"Argument": "<path>"}``，所以先按这个来）
------------------------------------------------------------------------
A ``{"Argument": "D:/.../frame_a.mct"}``     正斜杠绝对路径
B ``{"Argument": "D:////...////frame_a.mct"}`` 反斜杠绝对路径
C ``{"Argument": {"PATH": "..."}}``
D ``{"path": "..."}``

判据：返回里出现 "complete" 或不再出现 "path is wrong"；随后 ``GET /db/NODE``
应能读到节点（说明真的导进来了，而不是只回了一句成功）。

运行：``python cases/_probe_doc_import2.py``
目标文件用仓库里已有的 ``out/midas_ext/frame_a.mct``（5 节点 4 单元，最小）。
"""
from __future__ import annotations
import sys
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from midas_api_client import MidasAPI  # noqa: E402

TARGET = ROOT / "out" / "midas_ext" / "frame_a.mct"


def node_count(api) -> int:
    d = api.get("NODE").get("data") or {}
    nd = (d.get("NODE") or {})
    return len(nd)


def try_payload(api, tag: str, body: dict) -> bool:
    api._req("POST", "/doc/new", {}, timeout=60)
    try:
        r = api._req("POST", "/doc/import", body, timeout=180)
    except Exception as e:                       # noqa: BLE001
        print(f"  {tag:<22} 异常 {str(e)[:70]}")
        return False
    msg = str(r["data"])[:100]
    print(f"  {tag:<22} {r['status']}  {msg}")
    if "path is wrong" in msg.lower():
        return False
    n = node_count(api)
    print(f"  {'':<22} 导入后节点数 = {n}")
    return n > 0


def main() -> int:
    if not TARGET.is_file():
        print(f"[ABORT] 目标不存在：{TARGET}")
        return 2
    api = MidasAPI(timeout=120)
    if "client does not exist" in str(api.get("UNIT").get("data")):
        print("[ABORT] 云端未挂 client")
        return 4
    p = TARGET.resolve()
    print(f"目标：{p}\n")
    win = str(p).replace("/", "\\")

    cands = [
        ("A 正斜杠绝对", {"Argument": str(p)}),
        ("B 反斜杠绝对", {"Argument": win}),
        ("C PATH 对象", {"Argument": {"PATH": str(p)}}),
        ("D path 小写", {"path": str(p)}),
        ("E Argument+key", {"Argument": {"SAVE_PATH": str(p)}}),
    ]
    for tag, body in cands:
        if try_payload(api, tag, body):
            print("\n[命中] 用这个写法。")
            print(f"  payload = {body}")
            return 0
    print("\n全部失败：/doc/import 存在但 payload 无法确认（可能只接受 .mcb 而非 .mct，"
          "或路径相对于 Midas 自己的工作目录）。")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
