"""诊断：C1 单索在 Midas 侧为什么位移与轴力全 0。

对比对象：`cases/_probe_midas_tensr.py` 的 TRUSS 基准**是成功的**
（DX=5.263157762e-03，容差 2.5e-08）。两者差异只有：
* 探针 E=1.9e11，这里 E=2.0e11（闭式因此是 5.000e-3）；
* 探针 node2 **没有任何约束**，这里给 node2 加了 DY/DZ/RX..RZ 的铰接约束；
* 探针手写 payload，这里走 `build_midas`。

所以要么 `build_midas` 的某一步在 TRUSS 模型上失效，要么约束串内容不对。
本脚本把每张表**回读**出来核对，并打印 `/doc/anal`、`/post/table` 的原始返回。

运行：``python cases/_diag_c1.py``
"""
from __future__ import annotations
import json
import sys
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from midas_api_client import MidasAPI  # noqa: E402
from midas_verify_external_mct import build_midas  # noqa: E402
from midas_verify_cable import c1_single_cable  # noqa: E402


def dump(api, table: str, limit: int = 400) -> None:
    d = api.get(table).get("data")
    s = json.dumps(d, ensure_ascii=False)
    print(f"  {table:<6} {s[:limit]}")


def main() -> int:
    api = MidasAPI(timeout=240)
    unit = api.get("UNIT").get("data")
    print("UNIT:", json.dumps(unit, ensure_ascii=False))
    if "not opened" in str(unit):
        print("[ABORT] 需要先在 Midas 里新建项目")
        return 4

    m = c1_single_cable()
    print(f"\n模型：节点 {len(m.nodes)}、单元 {len(m.elements)}、"
          f"约束 {len(m.boundaries)} 条、荷载 {len(m.stages[0].loads)} 条")
    for b in m.boundaries:
        print(f"  boundary node {b.node}: dofs {b.dofs}")

    mcb = ROOT / "out" / "midas_ext" / "diag_c1.mcb"
    for ext in (".mcb", ".OUT", ".CA1"):
        p = mcb.with_suffix(ext)
        if p.exists():
            p.unlink()

    got, notes = build_midas(api, m, mcb)
    print(f"\n写入 {len(got['log'])} 步：")
    for x in got["log"]:
        flag = "BAD" if x["bad"] else "ok "
        print(f"  {flag} {x['step']:<12} {x['status']}  {x['data'][:70]}")

    print("\n=== 回读 ===")
    for t in ("NODE", "ELEM", "CONS", "CNLD", "STAG", "STLD", "LDGR", "MATL", "SECT"):
        dump(api, t)

    print("\n=== 分析 ===")
    r = api._req("POST", "/doc/anal", {}, timeout=600)
    print("  /doc/anal:", json.dumps(r["data"], ensure_ascii=False)[:300])

    print("\n=== 结果表（原始）===")
    arg = {"TABLE_NAME": "d", "TABLE_TYPE": "DISPLACEMENTG",
           "LOAD_CASE_NAMES": ["P1(ST)"],
           "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
           "COMPONENTS": ["Node", "DX", "DY", "DZ"],
           "UNIT": {"DIST": "M", "FORCE": "N"}}
    t = api._req("POST", "/post/table", {"Argument": arg}, timeout=180)
    print("  DISPLACEMENTG:", json.dumps(t["data"], ensure_ascii=False)[:500])

    arg2 = dict(arg, TABLE_NAME="tf", TABLE_TYPE="TRUSSFORCE",
                COMPONENTS=["Elem", "Force-I"])
    t2 = api._req("POST", "/post/table", {"Argument": arg2}, timeout=180)
    print("  TRUSSFORCE:", json.dumps(t2["data"], ensure_ascii=False)[:300])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
