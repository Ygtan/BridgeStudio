#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""实证「自然语言 -> 建模参数」这一环已通，并明确标出尚未自动化的环节。

本脚本只做只读对拍：
    自然语言描述 --nl_parser.parse_full--> ModelSpec（规则通道，不联网）
    CB01 归档 .model.json -------------> BridgeSpec 的实际节点/支座/荷载
两者在长度、支座位置、均布荷载三个维度应逐项一致。

端到端已由 `run_nl_cases.py` 实证；阶段 K 起 CB01~CB04 走同一条
`ModelSpec -> BridgeSpec` 映射链；阶段 B4 起 CB05 弹性支座由
`ModelSpec.Support.k` 表达后也并入该链（见 run_cases.py::CASES 与
verify_unified_entry.py 的逐位归档比对），不再有手写入口。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

from nl_parser import parse_full  # noqa: E402

TEXT = "40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 均布荷载 20kN/m"
CB01 = HERE / "CB01_two_span_continuous_beam" / "cb01_2span.model.json"


def dofs_of(b: dict) -> set[str]:
    raw = str(b.get("dofs", ""))
    if "-" in raw:
        a, z = raw.split("-", 1)
        return set(range(int(a), int(z) + 1))
    return {int(v) for v in raw.split(",") if v}


def main() -> int:
    print("=" * 92)
    print("自然语言 -> 建模参数 对拍（只读；规则通道，不调用 LLM）")
    print("=" * 92)
    notes: list[str] = []
    nl = parse_full(TEXT, notes)
    data = json.loads(CB01.read_text(encoding="utf-8"))
    nodes = {int(n["id"]): float(n["x"]) for n in data["nodes"]}

    nl_length = float(nl.length)
    json_length = max(nodes.values()) - min(nodes.values())

    nl_sup_x = sorted(float(s.position) for s in nl.supports)
    json_sup_x = sorted(nodes[int(b["node"])] for b in data["boundaries"]
                        if 2 in dofs_of(b))

    nl_q = [float(ld.value) for ld in nl.loads if ld.type == "udl"]
    json_q = abs(float(data["elem_loads"][0]["q"])) / 1000.0  # N/m -> kN/m

    checks = [
        ("总长 (m)", nl_length, json_length),
        ("竖向支座位置 (m)", nl_sup_x, json_sup_x),
        ("均布荷载 (kN/m)", nl_q[0] if nl_q else -1.0, json_q),
    ]
    failed = 0
    for label, a, b in checks:
        ok = a == b if isinstance(a, list) else abs(a - b) <= 1e-9
        failed += (not ok)
        print("  {:<26s} 自然语言 {:>22s}  CB01归档 {:>22s}  {}".format(
            label, str(a), str(b), "PASS" if ok else "FAIL"))

    # ---- 阶段 J：剩余工况的解析/映射断言 ----
    from nl_to_bridge import model_spec_to_bridge

    n_extra = 0

    def extra(label: str, got, expect) -> None:
        nonlocal failed, n_extra
        n_extra += 1
        ok = got == expect
        failed += (not ok)
        print("  {:<26s} 实测 {:>22s}  期望 {:>22s}  {}".format(
            label, str(got), str(expect), "PASS" if ok else "FAIL"))

    print("-" * 92)
    print("阶段 J：剩余工况（多集中力 / 混合支座 / 降级登记）")

    # 多集中力：每个力独立定位，不再全局串位
    ms = parse_full("40m 两跨连续梁 10m处集中力100kN 30m处集中力200kN")
    extra("多集中力位置 (m)", [l.position for l in ms.loads if l.type == "point"],
          [10.0, 30.0])
    extra("多集中力值 (kN)", [l.value for l in ms.loads if l.type == "point"],
          [100.0, 200.0])
    mn: list[str] = []
    spj, _ = model_spec_to_bridge(ms, notes=mn)
    extra("多集中力落点 node", [l.node for l in spj.nodal_loads], [6, 16])
    # 跨中 + 定点：旧版两个力都会落到跨中
    ms2 = parse_full("40m 简支梁 跨中集中力100kN 10米处集中力50kN")
    extra("跨中+定点位置 (m)", [l.position for l in ms2.loads if l.type == "point"],
          [20.0, 10.0])

    # 无位置集中力：不静默丢弃，按跨中默认落点
    n3: list[str] = []
    ms3 = parse_full("40m 梁 集中力100kN", n3)
    sp3, _ = model_spec_to_bridge(ms3, notes=n3)
    extra("无位置力默认落点 node", [l.node for l in sp3.nodal_loads], [6])
    extra("无位置力默认提示", any("默认值" in n for n in n3), True)

    # 混合支座：fixed 在竖向弯曲下退化为 pinned（边界不含转角 dof 3）
    ms4 = parse_full("40m 一端固支一端铰支 均布荷载20kN/m")
    extra("混合支座类型", [(s.position, s.type) for s in ms4.supports],
          [(0.0, "fixed"), (40.0, "pinned")])

    # 阶段 N：非等跨支座 / 局部 UDL 从「降级 note」升级为正向落地。
    # 反向仍保留兜底：写法不被识别时必须登记 note，不静默按默认算。
    n5: list[str] = []
    ms5 = parse_full("40m 两跨连续梁 支座0m 15m 40m 均布荷载20kN/m", n5)
    extra("非等跨支座位置 (m)", [s.position for s in ms5.supports], [0.0, 15.0, 40.0])
    sp5, _ = model_spec_to_bridge(ms5, notes=n5)
    extra("非等跨支座落点 node", [b.node for b in sp5.boundaries], [1, 10, 25])
    extra("非等跨支座无降级 note", any("非等跨支座需另建" in x for x in n5), False)

    n6: list[str] = []
    ms6 = parse_full("40m 两跨连续梁 0~20m 均布荷载 20kN/m", n6)
    extra("局部UDL区间 (m)", [(l.start, l.end) for l in ms6.loads if l.type == "udl"],
          [(0.0, 20.0)])
    sp6, _ = model_spec_to_bridge(ms6, notes=n6)
    extra("局部UDL落点单元区间",
          [(g.e_from, g.e_to) for g in sp6.elem_loads], [(1, 10)])
    extra("局部UDL无降级 note", any("局部 UDL 需另建" in x for x in n6), False)

    print("-" * 92)
    print("  {} : {}".format(TEXT, "; ".join(notes[:2]) or "规则解析无备注"))
    print("  边界: 本守卫覆盖参数一致性 + 工况解析/映射；端到端见 NL03~NL06 算例。")
    print("  汇总: {}/{} 通过  ({})".format(
        len(checks) + n_extra - failed, len(checks) + n_extra,
        "PASS" if failed == 0 else "FAIL"))
    print("=" * 92)
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
