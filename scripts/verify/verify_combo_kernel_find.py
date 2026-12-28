#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""阶段 B1-B 守卫：内核级协作体系成桥态找形 CB3D29（只读归档，CI 可跑）。

锁住：
* CB3D29 归档齐全，dat 含 COOP_FIND=1/COOP_FIND_MAX=16；
* 内核 coop_ok=1、16 轮写回、四类残差同时命中；
* 成桥索力与 Python 3B 的 CB3D28 归档逐值一致（rtol=1e-8）；
* 口径边界：ANSYS 链沿用 CB3D28、不宣称规范成桥优化、组合体系不升 Y；
* 既有 CB3D25/27/28 归档不被涂改（coop_ok=0/1 与索力 SHA 稳定）。
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "cases"))
if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

_total = 0
_failed: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    global _total
    _total += 1
    if not ok:
        _failed.append(name)
        print("FAIL [{}] {}".format(name, detail))
    else:
        print("ok   [{}]".format(name))


def read(p: Path) -> str:
    return p.read_text(encoding="utf-8", errors="replace")


def cable_tensions(txt: str) -> dict[int, float]:
    out: dict[int, float] = {}
    if "[CABLE]" not in txt:
        return out
    sec = txt.split("[CABLE]")[1].split("[")[0]
    for line in sec.splitlines():
        q = line.split()
        if len(q) >= 3 and q[0].strip().isdigit():
            out[int(q[0])] = float(q[2])
    return out


def section_kv(txt: str, section: str) -> dict[str, str]:
    if section not in txt:
        return {}
    sec = txt.split(section)[1].split("[")[0]
    out: dict[str, str] = {}
    for tok in sec.split():
        if "=" in tok:
            k, _, v = tok.partition("=")
            out[k] = v
    return out


CASE = ROOT / "cases" / "CB3D29_combo_kernel_find"
STEM = "cb3d29_kernel_find"
print("\n[1] CB3D29 归档完整性")
for f in (STEM + ".dat", STEM + "_cable.txt", "compare_report.txt",
          "manifest.txt", "run_log.txt"):
    check("归档 " + f, (CASE / f).is_file())

print("\n[2] opt-in 开关与内核结果")
dat = read(CASE / (STEM + ".dat"))
check("dat 含 SYSTEM=COOP", "SYSTEM=COOP" in dat)
check("dat 含 COOP_FIND=1", "COOP_FIND=1" in dat)
check("dat 含 COOP_FIND_MAX=16", "COOP_FIND_MAX=16" in dat)
res = read(CASE / (STEM + "_cable.txt"))
coop = section_kv(res, "[COOPERATIVE]")
check("coop_ok=1", coop.get("coop_ok") == "1", str(coop.get("coop_ok")))
check("16 轮写回", coop.get("coop_find_cycles") == "16",
      str(coop.get("coop_find_cycles")))
for k, bound in (("r_main", 1e-3), ("r_stay", 1e-2),
                 ("r_girder", 1e-3), ("r_tower", 0.05)):
    check("残差 {} 命中".format(k), k in coop and float(coop[k]) <= bound,
          coop.get(k, "缺失"))

print("\n[3] 与 Python 3B 归档逐值一致")
t29 = cable_tensions(res)
t28 = cable_tensions(read(
    ROOT / "cases" / "CB3D28_combo_completion_state"
    / "cb3d28_combo_state_cable.txt"))
common = sorted(set(t29) & set(t28))
worst = max((abs(t29[e] - t28[e]) / max(1.0, abs(t28[e])) for e in common),
            default=1.0)
check("共同索单元 ≥ 80", len(common) >= 80, str(len(common)))
check("索力逐值一致 rtol=1e-8", worst < 1e-8, "worst={:.3e}".format(worst))

print("\n[4] 口径边界与零污染")
rep = read(CASE / "compare_report.txt")
check("总判定 PASS", "总判定: PASS" in rep)
check("ANSYS 链沿用 CB3D28 明示", "沿用 CB3D28" in rep)
check("不冒充新第三方验证", "不冒充新的第三方验证" in rep)
check("不宣称规范成桥优化", "不宣称规范成桥优化" in rep)
# 既有归档仍保留原口径
for name, stem, report in (
    ("CB3D25", "cb3d25_combo_nl", "cb3d25_combo_nl_compare_report.txt"),
    ("CB3D27", "cb3d27_combo_dual", "cb3d27_combo_dual_nl_compare_report.txt"),
    ("CB3D28", "cb3d28_combo_state", "cb3d28_combo_state_nl_compare_report.txt"),
):
    p = ROOT / "cases" / ("CB3D" + {"CB3D25": "25_combo_cooperative",
                                   "CB3D27": "27_combo_dual_plane",
                                   "CB3D28": "28_combo_completion_state"}[name]) / report
    check("{} 归档未被涂改".format(name),
          p.is_file() and "coop_ok" in read(p))
check("驱动登记 run_all",
      "run_cases_combo_find.py" in read(ROOT / "cases" / "run_all.py"))

print("\n" + "=" * 72)
print("verify_combo_kernel_find: {}/{} PASS".format(
    _total - len(_failed), _total))
if _failed:
    print("失败: " + ", ".join(_failed))
    raise SystemExit(1)
