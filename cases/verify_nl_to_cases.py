#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""实证「自然语言 -> 建模参数」这一环已通，并明确标出尚未自动化的环节。

本脚本只做只读对拍：
    自然语言描述 --nl_parser.parse_full--> ModelSpec（规则通道，不联网）
    CB01 归档 .model.json -------------> BridgeSpec 的实际节点/支座/荷载
两者在长度、支座位置、均布荷载三个维度应逐项一致。

**它不证明**「自然语言 -> APDL -> ANSYS 校核」已自动打通：现有 CB 系列
仍由手写 kwargs 驱动（见 run_cases.py::CASES），自动编排尚未实现。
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

    print("-" * 92)
    print("  {} : {}".format(TEXT, "; ".join(notes[:2]) or "规则解析无备注"))
    print("  边界: 本守卫只覆盖参数一致性；自然语言 -> APDL/ANSYS 的自动编排")
    print("        尚未实现，CB 系列仍由 run_cases*.py 的手写 kwargs 驱动。")
    print("  汇总: {}/{} 通过  ({})".format(len(checks) - failed, len(checks),
                                        "PASS" if failed == 0 else "FAIL"))
    print("=" * 92)
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
