#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""阶段 K 统一入口守卫：CB01~CB04 由自然语言映射生成，逐位复现冻结归档。

只读守卫，不调用求解器、不写归档。对齐真源是 ``run_cases.CASES`` 中的
``nl_text`` —— 守卫测的就是驱动实际使用的文本，不另写一份副本。

验证内容：
  * CB01~CB05：parse_full -> model_spec_to_bridge -> .dat/.inp，
    与归档文本逐位一致（归档为 CRLF，read_text 统一为 LF 后比对）。
    阶段 B4 起 CB05 弹性支座由 ModelSpec.Support.k 表达并纳入统一入口；
  * CB3D 系列：不在 2D 统一入口范围，作为边界如实登记，不伪装成已统一。

CI 可运行（依赖 pydantic，与 verify_nl_to_cases.py 同）。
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

from nl_parser import parse_full  # noqa: E402
from nl_to_bridge import model_spec_to_bridge  # noqa: E402
from ansys_bridge import spec_to_apdl  # noqa: E402
from run_cases import CASES  # noqa: E402

UNIFIED = ("CB01", "CB02", "CB03", "CB04", "CB05")


def main() -> int:
    print("=" * 92)
    print("统一自然语言入口守卫（只读；CB01~CB05 与冻结归档前处理输出逐位比对）")
    print("=" * 92)
    failed = 0
    checks = 0

    for name in UNIFIED:
        cfg = CASES[name]
        notes: list[str] = []
        spec, notes = model_spec_to_bridge(
            parse_full(cfg["nl_text"], notes),
            self_weight=bool(cfg.get("self_weight", False)), notes=notes)
        dat = spec.to_dat()
        inp = spec_to_apdl(spec, jobname=cfg["stem"], title=cfg["title"])
        pdat = HERE / cfg["folder"] / (cfg["stem"] + ".dat")
        pinp = HERE / cfg["folder"] / (cfg["stem"] + ".inp")
        ok_dat = pdat.is_file() and dat == pdat.read_text(encoding="utf-8")
        ok_inp = pinp.is_file() and inp == pinp.read_text(encoding="utf-8")
        checks += 2
        failed += (not ok_dat) + (not ok_inp)
        print("  {:<5s} .dat {:<4s} .inp {:<4s}  {}".format(
            name, "PASS" if ok_dat else "FAIL", "PASS" if ok_inp else "FAIL",
            "自重={}".format(bool(cfg.get("self_weight", False)))
            if cfg.get("self_weight") else ""))
        print("        NL: {}".format(cfg["nl_text"]))
        print("        备注: {}".format("；".join(notes) or "无"))

    # CB05：阶段 B4 起弹簧刚度由 ModelSpec.Support.k 表达，必须落到
    # node 11 的竖向边界 K=2e6（而不是留在手写入口）。
    cb5 = CASES["CB05"]
    ok5 = ("nl_text" in cb5 and "弹簧" in cb5["nl_text"]
           and "entry_note" not in cb5 and "kwargs" not in cb5)
    checks += 1
    failed += (not ok5)
    print("  {:<5s} 统一入口 {:<4s} {}".format(
        "CB05", "PASS" if ok5 else "FAIL", cb5.get("nl_text", "缺 nl_text")))

    # 边界：3D 系列由各自 builder 驱动，不进 2D 统一入口
    cb3d = sorted(p.name for p in HERE.iterdir()
                  if p.is_dir() and p.name.startswith("CB3D"))
    in_cases = [n for n in CASES if n.startswith("CB3D")]
    ok3d = not in_cases
    checks += 1
    failed += (not ok3d)
    print("  {:<5s} 范围边界 {:<4s} 3D 算例目录 {} 个，统一入口内 {} 个".format(
        "CB3D", "PASS" if ok3d else "FAIL", len(cb3d), len(in_cases)))

    print("-" * 92)
    print("  汇总: {}/{} 通过 ({})".format(
        checks - failed, checks, "PASS" if failed == 0 else "FAIL"))
    print("=" * 92)
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
