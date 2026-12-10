"""探针：`/doc/import` 返回 complete 但节点为 0 —— 到底是异步、还是要先 saveas、
还是只认 .mcb。

已知事实
--------
* ``{"Argument": "<绝对路径>"}`` 返回 ``MIDAS CIVIL NX command complete``（路径被接受）；
* 紧接着 ``GET /db/NODE`` 读到 **0 个节点**；
* 换成对象/小写键形式则返回 ``path is wrong``（说明键名就是要 ``Argument`` + 字符串）。

三种待排除的解释
----------------
1. **异步**：Midas 在后台读文件，读表要等 → 加 sleep 重试几次；
2. **新建了另一个文档**：import 可能开了新文档，而 ``/db`` 读的是旧（空）文档
   → import 之后 ``/doc/saveas`` 到新文件，再读 ``/db/NODE``；
3. **只认 .mcb 不认 .mct**：拿 ``/doc/saveas`` 产出的 ``.mcb`` 当输入再试一次。

每条都打印节点数，判据是"哪个分支能读到非 0 节点"。

运行：``python cases/_probe_doc_import3.py``
"""
from __future__ import annotations
import sys
import time
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from midas_api_client import MidasAPI  # noqa: E402

MCT = ROOT / "out" / "midas_ext" / "frame_a.mct"
MCB_REF = ROOT / "out" / "midas_ext" / "frame_a_verify.mcb"


def ncount(api) -> int:
    d = api.get("NODE").get("data") or {}
    return len(d.get("NODE") or {})


def imp(api, path: Path, tag: str) -> None:
    api._req("POST", "/doc/new", {}, timeout=60)
    r = api._req("POST", "/doc/import", {"Argument": str(path.resolve())},
                 timeout=240)
    print(f"  {tag:<28} {str(r['data'])[:70]}")

    # 1) 异步？
    for wait in (0.0, 1.5, 4.0):
        if wait:
            time.sleep(wait)
        n = ncount(api)
        print(f"  {'':<28} +{wait:.1f}s 节点数={n}")
        if n:
            return

    # 2) 先 saveas 再读（防"新文档"情形）
    dst = ROOT / "out" / "midas_ext" / f"_imp_{tag.replace(' ', '_')}.mcb"
    if dst.exists():
        dst.unlink()
    s = api._req("POST", "/doc/saveas", {"Argument": str(dst)}, timeout=180)
    print(f"  {'':<28} saveas→ {str(s['data'])[:50]}  节点数={ncount(api)}")


def main() -> int:
    api = MidasAPI(timeout=120)
    if "client does not exist" in str(api.get("UNIT").get("data")):
        print("[ABORT] 云端未挂 client")
        return 4
    if not MCT.is_file():
        print("[ABORT] 缺 .mct：", MCT)
        return 2

    print(f".mct 目标：{MCT}\n")
    imp(api, MCT, "mct 字符串路径")

    if MCB_REF.is_file():
        print(f"\n.mcb 目标：{MCB_REF}")
        imp(api, MCB_REF, "mcb 字符串路径")
    else:
        print(f"\n[skip] 没有参考 .mcb：{MCB_REF}")

    print("\n判读：某一分支能读到 5 个节点 → 这就是可用写法；全 0 → import 只把文件"
          "塞进 GUI 而没应用（大概率有确认弹窗，需人工点一次）。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
