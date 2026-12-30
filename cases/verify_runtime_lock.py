#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""A-3 依赖锁定与 runtime 裁剪守卫。

复用 ``cases/runtime_build.py`` 的只读核对，并做两项负向突变验证：
锁版本被改错 / runtime 清单缺少直接依赖时守卫必须报错。
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "cases"))

import runtime_build as RB  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def main() -> int:
    print("[1] 锁文件 / 清单 / 独立包 runtime 一致性")
    for name, ok, detail in RB.check_all():
        check(name, ok, detail)

    print("\n[2] 负向突变：锁版本漂移与清单缺项必须被检出")
    old_lock_bytes = RB.LOCK.read_bytes()
    old_man_bytes = RB.MANIFEST.read_bytes()
    old_lock = old_lock_bytes.decode("utf-8")
    old_man = old_man_bytes.decode("utf-8")
    try:
        RB.LOCK.write_text(old_lock.replace("pydantic==2.10.3", "pydantic==2.9.0"),
                           encoding="utf-8", newline="\n")
        rows_bad_lock = dict((n, ok) for n, ok, _ in RB.check_all())
        check("锁版本漂移 → 清单与 CI 一致性同时失败",
              not rows_bad_lock["runtime_manifest 直接依赖与锁版本逐一一致"]
              and not rows_bad_lock["CI 安装项均来自锁版本或受控开发工具"])
    finally:
        RB.LOCK.write_bytes(old_lock_bytes)

    try:
        man = json.loads(old_man)
        man["direct"].pop("pypdf")
        RB.MANIFEST.write_text(json.dumps(man, ensure_ascii=False, indent=2) + "\n",
                               encoding="utf-8", newline="\n")
        rows_bad_man = dict((n, ok) for n, ok, _ in RB.check_all())
        check("清单缺直接依赖 → 一致性守卫失败",
              not rows_bad_man["runtime_manifest 直接依赖与锁版本逐一一致"])
    finally:
        RB.MANIFEST.write_bytes(old_man_bytes)

    check("负向突变后原文件逐字节恢复",
          RB.LOCK.read_bytes() == old_lock_bytes
          and RB.MANIFEST.read_bytes() == old_man_bytes)

    n_pass = sum(ok for _, ok, _ in CHECKS)
    print(f"\n汇总: {n_pass}/{len(CHECKS)} PASS")
    return 0 if n_pass == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
