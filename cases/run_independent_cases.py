#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""独立手写 APDL 建模算例：用 independent_apdl 生成 .inp，真跑 ANSYS。

与 CB01 的 .inp 出自不同生成器（spec_to_apdl vs independent_apdl），
物理参数相同。产物写到 IND01 新目录，不覆盖任何 CB 归档。

用法（需 ANSYS 18.0 许可）::
    python cases/run_independent_cases.py
"""
from __future__ import annotations

import os
import subprocess
import sys
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(HERE))

from env_config import ENV  # noqa: E402
from independent_apdl import build_independent_inp  # noqa: E402

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

CASE_DIR = HERE / "IND01_independent_apdl"
JOBNAME = "ind01_cb01"
TITLE = "IND01 independent hand-written APDL - same physics as CB01"


def main() -> int:
    CASE_DIR.mkdir(parents=True, exist_ok=True)
    inp = CASE_DIR / (JOBNAME + ".inp")
    out = CASE_DIR / (JOBNAME + "_ansys.out")
    inp.write_text(build_independent_inp(JOBNAME, TITLE), encoding="utf-8")
    print("独立 APDL : {} ({} 行)".format(inp.name, len(inp.read_text(encoding='utf-8').splitlines())))

    for suffix in ("_disp.csv", "_reac.csv", "_elem.csv"):
        p = CASE_DIR / (JOBNAME + suffix)
        if p.exists():
            p.unlink()

    env = os.environ.copy()
    msys_bin = str(ENV.msys_bin) if ENV.msys_bin else ""
    msys_usr = str(ENV.msys_usr) if ENV.msys_usr else ""
    env["PATH"] = msys_bin + os.pathsep + msys_usr + os.pathsep + env.get("PATH", "")
    cmd = [str(ENV.ansys_exe), "-b", "-j", JOBNAME, "-i", inp.name, "-o", out.name]
    t0 = datetime.now()
    r = subprocess.run(cmd, cwd=str(CASE_DIR), env=env,
                       capture_output=True, text=True, encoding="utf-8",
                       errors="replace", timeout=600)
    log = ["运行时间: " + t0.strftime("%Y-%m-%d %H:%M:%S"),
           "建模入口: independent_apdl.py::build_independent_inp（不经 spec_to_apdl）",
           "命令: " + " ".join(map(str, cmd)),
           "exit = {}  elapsed = {:.1f}s".format(
               r.returncode, (datetime.now() - t0).total_seconds())]
    if r.stderr.strip():
        log.append("stderr:\n" + r.stderr.strip()[:2000])
    missing = [JOBNAME + s for s in ("_disp.csv", "_reac.csv", "_elem.csv")
               if not (CASE_DIR / (JOBNAME + s)).exists()]
    log.append("缺失 CSV: " + (", ".join(missing) if missing else "无"))
    (CASE_DIR / "run_log.txt").write_text("\n".join(log) + "\n", encoding="utf-8")
    print("\n".join(log))
    if r.returncode != 0 or missing:
        print("[FAIL] 独立 APDL 未产出结果")
        return 1
    for suffix in ("_disp.csv", "_reac.csv", "_elem.csv"):
        p = CASE_DIR / (JOBNAME + suffix)
        print("  {} ({} 行)".format(p.name, len(p.read_text(encoding='utf-8').splitlines())))
    print("独立 APDL 真跑 PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
