#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""连续梁 Midas 施工图级对拍入口（阶段 B，需 Midas Civil GUI/API 在线）。

选定 3 座连续梁算例（CB01 两跨 / CB02 三跨 / CB03 自重），复用已验证的
`midas_batch_compare.compare_case` 对位移、支座反力、梁端内力逐值对拍。
**不注册进 CI**：Midas 云端 API 依赖本机 GUI 客户端连接，离线时返回退出码 2
（BLOCKED），绝不写成 PASS，也不把「Midas 没算出来」写成「已对齐」。

当前覆盖：内力、位移、支座反力（线弹性静力单工况 DL）。
设计组合（基本组合 γ_G=1.2/1.0、γ_Q=1.4，频遇组合）与活载挠度 L₁/600 的
逐值对拍由配套在线入口 `cases/verify_midas_design_combination.py` 承担。
"""
from __future__ import annotations

import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "cases"))

CASES = ("CB01", "CB02", "CB03")


def main() -> int:
    import midas_batch_compare as mbc

    api = mbc.MidasAPI(timeout=120)
    try:
        status, data = api.get_raw("/db/NODE", timeout=30)
        err = str(data.get("error", {}).get("message", "")) if isinstance(data, dict) else ""
        if status >= 400 or "client does not exist" in err:
            raise RuntimeError(f"HTTP {status} {err}")
    except Exception as exc:  # noqa: BLE001
        print(f"BLOCKED: Midas 云端 API 客户端未连接或不可用：{type(exc).__name__}: {exc}")
        print("请先启动 Midas Civil NX GUI，并在「工具 → API 设置」确认状态=已连接。")
        return 2

    failed = []
    for case in CASES:
        r = mbc.compare_case(case, api)
        ok = bool(r.get("ok", r)) if isinstance(r, dict) else bool(r)
        print(f"{'PASS' if ok else 'FAIL'}  {case}  {r if isinstance(r, dict) else ''}")
        if not ok:
            failed.append(case)
    print(f"\n{len(CASES) - len(failed)}/{len(CASES)} 连续梁对拍通过；失败：{failed or '无'}")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
