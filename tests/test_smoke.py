# -*- coding: utf-8 -*-
"""冒烟测试骨架（阶段 A）：把既有守卫体系接进 pytest，得到统一报告。

定位（与 cases/run_all.py 分工）：
  * 本文件只做「编译 + 关键守卫 subprocess 冒烟」，证明代码可编译、
    关键守卫在当前环境可运行并通过；
  * 数值归档判定仍由 cases/run_all.py check 负责（45/45），不在这里重复。
后续阶段 B 再逐步把 verify_* 原生迁移为 pytest 用例。
"""
from __future__ import annotations

import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def test_all_root_py_compile():
    """根目录全部 .py 必须可编译（与 CI 编译守卫同口径）。"""
    bad = []
    for f in sorted(ROOT.glob("*.py")):
        src = f.read_text(encoding="utf-8", errors="ignore")
        try:
            compile(src, str(f), "exec")
        except SyntaxError as e:  # pragma: no cover - 失败即测试失败
            bad.append(f"{f.name}: {e}")
    assert not bad, "\n".join(bad)


def _run_guard(argv: list[str], timeout: int = 900) -> None:
    p = subprocess.run(
        [sys.executable, *argv],
        cwd=ROOT, capture_output=True, text=True, timeout=timeout,
        encoding="utf-8", errors="replace",
    )
    assert p.returncode == 0, (
        f"{' '.join(argv)} 退出码 {p.returncode}\n"
        f"--- stdout 尾 ---\n{p.stdout[-2000:]}\n"
        f"--- stderr 尾 ---\n{p.stderr[-2000:]}"
    )


def test_guard_archive_check():
    """归档字节守卫（45 项），零污染纪律的第一道门。"""
    _run_guard(["cases/run_all.py", "check"])


def test_guard_capability_matrix():
    """能力边界矩阵逐格守卫（477 项）。"""
    _run_guard(["scripts/verify/verify_capability_matrix.py"])
