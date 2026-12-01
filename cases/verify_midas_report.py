#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MIDAS 对拍报告与密钥卫生守卫（纯离线、只读）。

检查：
1. cases/midas_validation_report.md 存在且声明 10/10 PASS、3121 项、0 失败；
2. 10 个算例逐行均 PASS；
3. 全量盘点 A/B/C/D 四类计数分别为 10/10/16/10；
4. 当前源码不含 JWT 形式明文密钥，且 .gitignore 已忽略 midas_api_config.json。

本守卫不调用 Midas API，不要求云端密钥，适合 CI 运行。
"""
from __future__ import annotations

import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
REPORT = HERE / "midas_validation_report.md"
SCRIPTS = [
    ROOT / "midas_api_client.py",
    ROOT / "midas_batch_compare.py",
    ROOT / "midas_compare_cb01.py",
]
CASES = ["CB01", "CB02", "CB03", "CB04", "CB05", "NL01", "NL03",
         "NL04", "NL05", "NL06"]
JWT = re.compile(r"\beyJ[A-Za-z0-9_-]{20,}\.[A-Za-z0-9_-]{20,}")


def main() -> int:
    if not REPORT.exists():
        print("FAIL 缺少 MIDAS 对拍报告:", REPORT)
        return 1
    text = REPORT.read_text(encoding="utf-8")

    checks = [
        ("10/10 PASS", "**10/10 PASS**" in text),
        ("3121 项", "**3121 项逐值检查，0 失败**" in text),
        ("未扩大结论", "不应写成“所有桥梁算例均已完成 Midas 对拍”" in text),
    ]
    for c in CASES:
        checks.append((f"{c} 行 PASS",
                       bool(re.search(rf"^\|\s*{c}\s*\|.*\|\s*PASS\s*\|$",
                                      text, re.M))))

    for tag, want in (("A", 10), ("B", 10), ("C", 16), ("D", 10)):
        m = re.search(rf"^### {tag}\.[^\n]*（(\d+)）", text, re.M)
        checks.append((f"{tag} 类计数 {want}", bool(m and int(m.group(1)) == want)))

    checks.extend((
        ("专项章节", "## 7. 预应力 / 徐变 / 车道荷载专项复核" in text),
        ("预应力 640/640", "**640/640 PASS**" in text),
        ("徐变 54/54", "**54/54 PASS**" in text),
        ("徐变 θ2 锚点", "0.2926502" in text and "1153501.1 Pa" in text),
        ("车道 50/50 + 3366", "**50/50 PASS + 3366 项真跑值**" in text),
        ("Pk 两口径", "`Pk=340 kN`" in text and "`Pk=300 kN`" in text),
        ("前处理整改章节", "## 8. 前处理 MCT 直接可读性整改（CB05）" in text),
        ("MCT SPRING 字段口径",
         "NODE_LIST, LINEAR, SDx, SDy, SDz, SRx, SRy, SRz, GROUP, FROMTYPE, "
         "EFFAREA, Kx, Ky, Kz" in text),
        ("CB05 SPRING 行",
         "11, LINEAR, 0, 2000000, 0, 0, 0, 0, Default, 0, 0, 0, 0, 0" in text),
        ("弹簧项 2 项 PASS", "弹簧项 2 项 PASS" in text),
    ))

    gitignore = (ROOT / ".gitignore").read_text(encoding="utf-8")
    checks.append(("密钥配置已忽略", "midas_api_config.json" in gitignore))
    for p in SCRIPTS:
        src = p.read_text(encoding="utf-8")
        checks.append((f"{p.name} 无明文密钥", not JWT.search(src)))

    bad = [name for name, ok in checks if not ok]
    if bad:
        print("FAIL verify_midas_report:", ", ".join(bad))
        return 1
    print(f"PASS verify_midas_report: {len(checks)}/{len(checks)} "
          "10/10 对拍结果、盘点计数与密钥卫生均通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
