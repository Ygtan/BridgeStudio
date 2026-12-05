#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MIDAS 功能差距报告守卫（纯离线、只读）。

锁定：
1. cases/midas_feature_gap.md 存在；
2. 对标基线为 Midas Civil NX 2026 功能表 A0-A8 / M1-M5，并引用官方来源；
3. 明确区分功能实现状态、第三方对拍状态与规范设计闭环；
4. 15 组差距条目 G01~G15 均存在；
5. P0/P1/P2 优先级与对标纪律均保留；
6. 不把 Midas 未对拍误写成 FEM 未实现，也不把可比子集写成整例通过。
"""
from __future__ import annotations

import re
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPORT = HERE / "midas_feature_gap.md"
GAP_IDS = [f"G{i:02d}" for i in range(1, 16)]


def main() -> int:
    if not REPORT.exists():
        print("FAIL 缺少 Midas 功能差距报告:", REPORT)
        return 1
    text = REPORT.read_text(encoding="utf-8")

    checks = [
        ("基线 A0-A8", "A0-A8" in text),
        ("基线 M1-M5", "M1-M5" in text),
        ("官方中文来源", "product.midasit.cn" in text),
        ("官方英文来源", "midasuser.com" in text),
        ("已对拍结果", "21/21 PASS、6465 项" in text),
        ("功能实现状态", "功能实现状态" in text),
        ("第三方对拍状态", "第三方对拍状态" in text),
        ("规范设计闭环", "规范/工程设计闭环" in text),
        ("禁止全量宣称", "不能写成“所有 Midas 功能均已实现”" in text),
        ("P0 优先级", "### P0" in text),
        ("P1 优先级", "### P1" in text),
        ("P2 优先级", "### P2" in text),
        ("未对拍不等于未实现", "功能缺 ≠ 未验证" in text),
        ("可比子集不等于整例", "可比子集 ≠ 整例通过" in text),
        ("P/N 不自动升格", "P/N 不自动升格" in text),
        ("对拍口径固定", "每一项新对标先定义口径" in text),
        ("P0-1 已完成", "P0-1 已完成" in text and "`/db/ETMP`" in text),
        ("P0-2 已完成", "P0-2 已完成" in text and "`/db/FRLS`" in text),
        ("P0-3 已完成", "P0-3 已完成" in text and "φ" in text
         and "126 项" in text and "翘曲正应力" in text),
        ("P1-1 已完成", "P1-1 已完成" in text
         and "spectrum_response" in text and "_newmark_mode" in text
         and "Midas 动力对拍" in text and "不查 JTG 表" in text),
        ("P1-2 已完成", "P1-2 已完成" in text
         and "vehicle_load_2d.py" in text and "移动荷载 Tracer" in text
         and "二维影响面" in text),
        ("P1-3 已完成", "P1-3 已完成" in text
         and "diagram_tables.py" in text and "calcbook_regen.regenerate()" in text
         and "Midas M3" in text),
        ("P1-4 已完成", "P1-4 已完成" in text
         and "construction_wizard.py" in text and "ILM/FCM/MSS/FSM" in text
         and "组合截面阶段激活" in text),
        ("P1-5 已完成", "P1-5 已完成" in text
         and "tendon_geometry.py" in text and "generate_tendons" in text
         and "psc_check_table" in text and "Tendon Profile Converter" in text
         and "不构成规范合格判定" in text),
        ("G08 GUI 复核边界", "当前 Midas API / GUI 对拍不可用" in text
         and "CB3D14 `.mcb`" in text and "20 步/50 迭代" in text
         and "cases/midas_validation_report.md` §10.3" in text),
        ("G08 §38 口径层已补", "§38 已补（2026-12-05" in text
         and "g08_nonlinear.py" in text and "amp=3(tan a−a)/a³" in text
         and "20.33138507 vs 内核 20.33138614" in text
         and "不升 Y/P/N" in text and "不宣称 FEM≡Midas" in text
         and "回退荷载控制" in text),
        ("P1-6 已完成", "P1-6 已完成" in text
         and "performance_benchmark.py" in text and "scale_scan" in text
         and "不与 Midas 比性能" in text and "exe SHA256" in text),
        ("P1-UI 已完成", "P1-UI 已完成" in text
         and "workbench_config.py" in text and "ui_workbench.py" in text
         and "diagram_tables" in text and "JSON/CSV" in text
         and "不等同 Midas GUI" in text and "50/50" in text),
    ]
    for gid in GAP_IDS:
        checks.append((f"{gid} 差距条目",
                       bool(re.search(rf"^### {gid}\b", text, re.M))))

    bad = [name for name, ok in checks if not ok]
    if bad:
        print("FAIL verify_midas_feature_gap:", ", ".join(bad))
        return 1
    print(f"PASS verify_midas_feature_gap: {len(checks)}/{len(checks)} "
          "Midas 功能差距、官方基线、优先级与口径边界均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
