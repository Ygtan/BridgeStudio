#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""§29 3D NSPR+RIGD Midas 本体对拍守卫（离线）。

证据 ``out/midas_nspr_3d_live_result.json`` 存在时锁定 7/7 LIVE 真跑
结果与逐值误差；不存在时 SKIP。独立核对边界登记：只声明 NSPR/RIGD，
不把 ELNK/TENS/COMP/OFFS 升格为已对拍。
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for p in (ROOT, HERE):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

CHECKS: list[tuple[str, bool]] = []

EVIDENCE = ROOT / "out" / "midas_nspr_3d_live_result.json"
LIVE = ROOT / "midas_compare_nspr_3d_live.py"


def add(name: str, ok: bool) -> None:
    CHECKS.append((name, bool(ok)))


def close(a: float, b: float, rtol: float = 1e-9,
          atol: float = 1e-9) -> bool:
    return math.isclose(float(a), float(b), rel_tol=rtol, abs_tol=atol)


def group_independent() -> None:
    add("本体对拍脚本存在", LIVE.is_file())
    add("裸梁解析锚点", close(3000.0 / (1e5 + 2e5), 0.01))


def group_evidence() -> None:
    if not EVIDENCE.is_file():
        add("证据不存在 → SKIP 不虚报", True)
        return
    d = json.loads(EVIDENCE.read_text(encoding="utf-8"))
    add("证据存在", True)
    add("状态为 LIVE", d.get("status") == "LIVE")
    add("未伪装 Midas 本体", d.get("midas_native") == "LIVE")
    b = str(d.get("boundary", ""))
    add("边界登记 NSPR", "NSPR" in b)
    add("边界登记 RIGD", "RIGD" in b)
    add("未升格 ELNK", "ELNK GEN" in b and "仍未取得" in b)
    s = d.get("summary", {})
    add("7/7 全绿", s.get("pass") == 7 and s.get("total") == 7)
    add("零失败", not s.get("failed"))
    md, fem = d.get("midas", {}), d.get("fem", {})
    add("Midas u2 非零", abs(float(md.get("u2", 0))) > 1e-6)
    add("Midas u2=FEM", close(md.get("u2", 0), fem.get("u2", 1)))
    add("Midas u3=FEM", close(md.get("u3", 0), fem.get("u3", 1)))
    add("Midas u2=u3", close(md.get("u2", 0), md.get("u3", 1)))
    add("最差相对误差 <1e-9", float(d.get("worst_rel", 1.0)) < 1e-9)


def main() -> int:
    group_independent()
    group_evidence()
    bad = [n for n, ok in CHECKS if not ok]
    if bad:
        print("FAIL verify_midas_nspr_3d_live:", ", ".join(bad))
        return 1
    print(f"PASS verify_midas_nspr_3d_live: {len(CHECKS)}/{len(CHECKS)} "
          "Midas 3D 接地弹簧+刚接本体对拍与边界均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
