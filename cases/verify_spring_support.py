#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""阶段 B4 守卫：弹簧刚度 k 由 ModelSpec 表达并落地到 BridgeSpec/FEM/ANSYS。

验证内容（只读断言 + 内存生成 .dat/.inp，不写归档）：
  * Support.k 字段默认为 0、负数被 pydantic 拒绝、to_zh 显示弹性；
  * 规则解析：N/m 记数（2e6）、kN/m 换算、位置重合才落地、无重合登记 note；
  * 弹簧刚度不被误读成均布荷载（「刚度2000kN/m」不是 2020 kN/m 荷载）；
  * 映射层：等跨支座 k 落到 node 11；非等跨支座 k 透传；
  * CB05 的 nl_text 逐位复现归档 .dat/.inp；
  * 默认零污染：无弹簧描述时所有支座 k=0、CB01 .dat 逐位不变。

CI 可运行（依赖 pydantic，与 verify_unified_entry.py 同）。
"""
from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(HERE))
if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

from pydantic import ValidationError  # noqa: E402
from model_spec import Support  # noqa: E402
from nl_parser import parse_full, _spring_support  # noqa: E402
from nl_to_bridge import model_spec_to_bridge  # noqa: E402
from ansys_bridge import spec_to_apdl  # noqa: E402
from run_cases import CASES  # noqa: E402


def main() -> int:
    print("=" * 92)
    print("阶段 B4 守卫：弹簧刚度 k 自然语言入口（ModelSpec -> BridgeSpec -> FEM/ANSYS）")
    print("=" * 92)
    checks = 0
    failed = 0

    def ck(cond: bool, label: str) -> None:
        nonlocal checks, failed
        checks += 1
        if not cond:
            failed += 1
        print("  {:<6s} {}".format("PASS" if cond else "FAIL", label))

    # ---- Support 字段契约 ----
    ck(Support(position=20.0).k == 0.0, "Support.k 默认 0（刚性支座）")
    ck(Support(position=20.0, k=2e6).k == 2e6, "Support.k 正数接受")
    try:
        Support(position=20.0, k=-1.0)
        ck(False, "Support.k 负数被拒绝")
    except ValidationError:
        ck(True, "Support.k 负数被拒绝")
    ck("弹性" in Support(position=20.0, k=2e6).to_zh(), "to_zh 显示弹性 K=")
    ck("弹性" not in Support(position=20.0).to_zh(), "to_zh 刚性支座无弹性字样")

    # ---- 规则解析：数值与单位 ----
    ck(_spring_support("20m处弹簧支座刚度2e6N/m", 40.0) == (20.0, 2e6),
       "N/m 记数 2e6 解析")
    ck(_spring_support("20m处弹性支座刚度2000kN/m", 40.0) == (20.0, 2e6),
       "kN/m 换算 ×1000")
    ck(_spring_support("20m处弹簧支座刚度2e6", 40.0) == (20.0, 2e6),
       "缺省单位按 N/m")
    ck(_spring_support("40m 两跨 均布20kN/m", 40.0) is None,
       "无弹簧描述返回 None")
    ck(_spring_support("50m处弹簧支座刚度2e6N/m", 40.0) is None,
       "位置超范围拒绝")

    text = "40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 20m处弹簧支座刚度2e6N/m 均布荷载 20kN/m"
    ms = parse_full(text, [])
    ck([s.k for s in ms.supports] == [0.0, 2e6, 0.0],
       "解析：中支座 k=2e6、两端 0")
    ck(len(ms.loads) == 1 and abs(ms.loads[0].value - 20.0) < 1e-9,
       "解析：均布荷载仍为 20kN/m（弹簧值未混入）")

    # 刚度不被误读成荷载
    text_kn = "40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 20m处弹簧支座刚度2000kN/m 均布荷载 20kN/m"
    ms_kn = parse_full(text_kn, [])
    ck([s.k for s in ms_kn.supports] == [0.0, 2e6, 0.0],
       "kN/m 刚度解析为 2e6 N/m")
    ck(len(ms_kn.loads) == 1 and abs(ms_kn.loads[0].value - 20.0) < 1e-9,
       "kN/m 刚度未变成额外均布荷载")

    # 位置不重合 → 登记 note 且不落地
    nt: list[str] = []
    ms_off = parse_full(
        "40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 15m处弹簧支座刚度2e6N/m 均布荷载 20kN/m",
        nt)
    ck(all(s.k == 0.0 for s in ms_off.supports), "位置不重合不静默落地")
    ck(any("无重合支座" in n for n in nt), "位置不重合登记 note")

    # ---- 映射层落地 ----
    spec, _ = model_spec_to_bridge(parse_full(text, []), notes=[])
    b11 = next((b for b in spec.boundaries if b.node == 11), None)
    ck(b11 is not None and abs(b11.k - 2e6) < 1e-6, "等跨：弹簧落到 node 11 K=2e6")
    ck(all(abs(b.k) < 1e-9 for b in spec.boundaries if b.node != 11),
       "等跨：其余支座 k=0")
    dat = spec.to_dat()
    ck("11 2 0 K=2e+06" in dat, "FEM .dat 含 K=2e+06")

    # 非等跨：k 透传
    ms_uneq = parse_full(
        "40m 两跨 支座 0m 15m 40m 矩形截面 h=1.2m b=0.6m "
        "15m处弹簧支座刚度2e6N/m 均布荷载 20kN/m",
        [])
    spec_u, _ = model_spec_to_bridge(ms_uneq, notes=[])
    ck(any(abs(b.k - 2e6) < 1e-6 for b in spec_u.boundaries),
       "非等跨：弹簧刚度透传到对应节点")

    # ---- CB05 逐位归档 ----
    cb5 = CASES["CB05"]
    spec5, _ = model_spec_to_bridge(parse_full(cb5["nl_text"], []), notes=[])
    pdat = HERE / cb5["folder"] / (cb5["stem"] + ".dat")
    pinp = HERE / cb5["folder"] / (cb5["stem"] + ".inp")
    ck(spec5.to_dat() == pdat.read_text(encoding="utf-8"), "CB05 .dat 逐位一致")
    inp = spec_to_apdl(spec5, jobname=cb5["stem"], title=cb5["title"])
    ck(inp == pinp.read_text(encoding="utf-8"), "CB05 .inp 逐位一致")

    # ---- 默认零污染 ----
    plain = "40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 均布荷载 20kN/m"
    ms0 = parse_full(plain, [])
    ck(all(s.k == 0.0 for s in ms0.supports), "无弹簧描述：k 全 0")
    spec0, _ = model_spec_to_bridge(ms0, notes=[])
    ck(all(abs(b.k) < 1e-9 for b in spec0.boundaries), "无弹簧描述：边界无 K=")
    pdat1 = HERE / "CB01_two_span_continuous_beam" / "cb01_2span.dat"
    ck(spec0.to_dat() == pdat1.read_text(encoding="utf-8"),
       "CB01 .dat 逐位不变（默认零污染）")

    print("-" * 92)
    print("  汇总: {}/{} 通过 ({})".format(
        checks - failed, checks, "PASS" if failed == 0 else "FAIL"))
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
