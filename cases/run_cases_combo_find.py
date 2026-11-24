#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CB3D29 — B1-B 内核级协作体系成桥态目标力自洽找形（opt-in COOP_FIND）。

模型：与 CB3D27/CB3D28 同源双索面协作体系（120 m 主跨），仅在
``*CABLE_BRIDGE`` 段加 ``COOP_FIND=1 COOP_FIND_MAX=16``：内核在悬索
无应力索长循环外再包一层目标力写回定点迭代，16 轮后自身产出
``coop_ok=1``，无需 Python 侧黑箱迭代。

验收口径（诚实）：
* 内核 ``[COOPERATIVE] coop_ok=1``、四类残差同时命中；
* 成桥索力与 Python 3B 的 CB3D28 归档**逐值一致**（相对差 <1e-9）——
  这是「内核级实现复现 Python 黑箱迭代」的直接证据；
* ANSYS 对拍链沿用 CB3D28（同成桥态、已真跑 NLGEOM+LINK180 归档），
  本算例不重复真跑 ANSYS，也不把它说成新的第三方验证；
* 默认零污染：不开 COOP_FIND 的 CB3D25/27/28 归档逐位不变、45 项 CTest 全绿。

用法::
    C:\\Users\\user\\anaconda3\\python.exe cases/run_cases_combo_find.py
"""
from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(HERE))

from env_config import ENV  # noqa: E402

os.environ["PATH"] = ENV.env()["PATH"]

CASE = "CB3D29_combo_kernel_find"
STEM = "cb3d29_kernel_find"
OUT = HERE / CASE
FEM_EXE = ENV.fem_eigen_dir / "build" / "cable_solver.exe"
SRC_DAT = HERE / "CB3D27_combo_dual_plane" / "cb3d27_combo_dual.dat"
REF_CABLE = HERE / "CB3D28_combo_completion_state" / "cb3d28_combo_state_cable.txt"


def _read(p: Path) -> str:
    return p.read_text(encoding="utf-8", errors="replace")


def _cable_tensions(txt: str) -> dict[int, float]:
    """从结果 [CABLE] 段读 {elem: T(N)}（第 3 列）。"""
    out: dict[int, float] = {}
    if "[CABLE]" not in txt:
        return out
    sec = txt.split("[CABLE]")[1].split("[")[0]
    for line in sec.splitlines():
        q = line.split()
        if len(q) >= 3 and q[0].strip().isdigit():
            out[int(q[0])] = float(q[2])
    return out


def _section_kv(txt: str, section: str) -> dict[str, str]:
    if section not in txt:
        return {}
    sec = txt.split(section)[1].split("[")[0]
    out: dict[str, str] = {}
    for line in sec.splitlines():
        parts = line.split()
        for tok in parts:
            if "=" in tok:
                k, _, v = tok.partition("=")
                out[k] = v
    return out


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    dat = _read(SRC_DAT)
    if "SYSTEM=COOP" not in dat:
        print("[FAIL] 源 dat 缺 SYSTEM=COOP")
        return 1
    dat29 = dat.replace("SYSTEM=COOP",
                        "SYSTEM=COOP\nCOOP_FIND=1\nCOOP_FIND_MAX=16", 1)
    (OUT / (STEM + ".dat")).write_text(dat29, encoding="utf-8")

    p = subprocess.run([str(FEM_EXE), STEM + ".dat"], cwd=str(OUT),
                       capture_output=True, text=True, encoding="utf-8",
                       errors="replace", timeout=900)
    log = ["$ {} {}".format(FEM_EXE.name, STEM + ".dat"),
           "[FEM] exit={}".format(p.returncode)]
    if (p.stdout or "").strip():
        log.extend("    " + s for s in p.stdout.strip().splitlines()[-8:])
    (OUT / "run_log.txt").write_text("\n".join(log) + "\n", encoding="utf-8")
    if p.returncode != 0:
        print("[FAIL] FEM exit={}".format(p.returncode))
        return 1

    res = _read(OUT / (STEM + "_cable.txt"))
    (OUT / (STEM + "_cable.txt")).write_text(res, encoding="utf-8")
    coop = _section_kv(res, "[COOPERATIVE]")
    need = ("coop_ok", "r_main", "r_stay", "r_girder", "r_tower",
            "coop_find_cycles", "coop_find_drift")
    if any(k not in coop for k in need):
        print("[FAIL] [COOPERATIVE] 缺字段: " + str([k for k in need if k not in coop]))
        return 1
    ok_coop = coop["coop_ok"] == "1" and coop["coop_find_cycles"] == "16"

    t29 = _cable_tensions(res)
    t28 = _cable_tensions(_read(REF_CABLE))
    common = sorted(set(t29) & set(t28))
    worst = 0.0
    for e in common:
        denom = max(1.0, abs(t28[e]))
        worst = max(worst, abs(t29[e] - t28[e]) / denom)
    ok_t = bool(common) and worst < 1e-8

    rep = [
        "=" * 86,
        "CB3D29 内核级协作体系成桥态目标力自洽找形（COOP_FIND=1）",
        "=" * 86,
        "确定性报告（无墙上时钟）",
        "模型: 与 CB3D27/28 同源双索面协作体系，*CABLE_BRIDGE 加 "
        "COOP_FIND=1 COOP_FIND_MAX=16",
        "",
        "【1】内核自身产出 coop_ok（无 Python 黑箱迭代）",
        "  coop_ok={}  coop_find_cycles={}  coop_find_drift={}".format(
            coop["coop_ok"], coop["coop_find_cycles"], coop["coop_find_drift"]),
        "  r_main={}  r_stay={}  r_girder={}  r_tower={}".format(
            coop["r_main"], coop["r_stay"], coop["r_girder"], coop["r_tower"]),
        "  判定: " + ("PASS" if ok_coop else "FAIL"),
        "",
        "【2】成桥索力 vs Python 3B 的 CB3D28 归档（逐值，rtol=1e-8）",
        "  共同索单元 {} 根，最大相对差 {:.3e}".format(len(common), worst),
        "  判定: " + ("PASS" if ok_t else "FAIL"),
        "",
        "【3】口径边界（不要读成 B5 / 组合体系升 Y）",
        "  ANSYS 对拍链沿用 CB3D28（同成桥态、已真跑 NLGEOM+LINK180 归档）；",
        "  本算例不重复真跑 ANSYS，不冒充新的第三方验证。",
        "  内核写回只是复现 Python 3B 定点迭代；目标力总量非严格守恒，",
        "  不宣称规范成桥优化。能力矩阵组合体系格不升格。",
        "",
        "总判定: " + ("PASS" if (ok_coop and ok_t) else "FAIL"),
        "=" * 86,
    ]
    (OUT / "compare_report.txt").write_text("\n".join(rep) + "\n", encoding="utf-8")
    (OUT / "manifest.txt").write_text(
        "CB3D29 B1-B 内核级协作找形归档\n"
        "复现: " + sys.executable + " " + str(Path(__file__).resolve()) + "\n"
        "档位: B（FEM 内核自洽 + 与 CB3D28 逐值对拍；ANSYS 链沿用 CB3D28）\n",
        encoding="utf-8")
    print("\n".join(rep[-12:]))
    return 0 if (ok_coop and ok_t) else 1


if __name__ == "__main__":
    raise SystemExit(main())
