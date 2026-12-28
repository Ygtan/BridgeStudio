#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""阶段 B2b 守卫：全桥阶梯 κ0 → ANSYS 对拍归档（只读，CI 可跑）。

锁住：
* CB3D30 归档齐全（.dat/.inp/.model.json/.report/.curvature.txt/CSV/out）；
* .dat 逐单元 K0Z 阶梯与驱动常量同源；
* .inp 含等效节点力矩 F,MZ，节点共享处累加；
* compare_report.txt 判定 PASS、0 error/0 warning、逐值相对差全在容差内；
* 曲率明细 NELEM=12 且 status=ok；
* 口径声明保留（不宣称 B5 升 Y / 不是真实 My 反算）；
* 驱动默认零污染：不改其他算例归档、CB3D24 常量未动。
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "cases"))
if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

from curvature_3d import parse_curvature_txt  # noqa: E402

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


CASE = ROOT / "cases" / "CB3D30_fullbridge_curvature"
STEM = "cb3d30_fullbridge_k0"
print("\n[1] CB3D30 归档完整性")
required = [
    STEM + ".dat", STEM + ".inp", STEM + ".model.json",
    STEM + ".report.txt", STEM + ".curvature.txt",
    STEM + "_ansys_disp.csv", STEM + "_ansys_reac.csv",
    STEM + "_ansys.out", "compare_report.txt", "manifest.txt", "run_log.txt",
]
for f in required:
    check("归档 " + f, (CASE / f).is_file())

print("\n[2] .dat 阶梯 κ0 与驱动同源")
from run_cases_curvature_fullbridge import K0_STAIRS, N_ELEM  # noqa: E402

dat = read(CASE / (STEM + ".dat"))
k0_lines = re.findall(r"^\*EN,\d+,\d+,\d+\s+K0Z=([^\s]+)", dat, re.M)
# 内核只对非零 κ0 写 K0Z=（ModelSpec3D.to_dat 同口径），
# 故行数 = 阶梯中非零个数，不是总单元数。
nz = [k for k in K0_STAIRS if k != 0.0]
check("K0Z 行数 = 非零阶梯数", len(k0_lines) == len(nz),
      "lines={} nonzero={}".format(len(k0_lines), len(nz)))
check("K0Z 数值与非零阶梯同源",
      all(abs(float(a) - b) < 1e-12 for a, b in zip(k0_lines, nz)),
      str(k0_lines[:3]))
check("κ0 非零单元数与阶梯一致",
      sum(1 for v in k0_lines if abs(float(v)) > 0) == len(nz))

print("\n[3] .inp 等效节点力矩")
inp = read(CASE / (STEM + ".inp"))
mz = re.findall(r"^F,(\d+),MZ,([-\d.eE+]+)", inp, re.M)
check("F,MZ 力矩存在", len(mz) > 0, str(len(mz)))
check("节点共享处力矩累加（条数<2×单元数）", len(mz) < 2 * N_ELEM,
      "n_eq={} n_elem={}".format(len(mz), N_ELEM))
# 节点 5 是单元 4、5 共享支座，力矩应累加（不是覆盖）
node5 = [float(v) for n, v in mz if int(n) == 5]
check("共享节点 5 力矩累加", len(node5) == 1 and abs(node5[0]) > 1e6,
      str(node5))

print("\n[4] 对拍报告与曲率明细")
rep = read(CASE / "compare_report.txt")
check("总判定 PASS", "总判定: PASS" in rep)
check("0 error / 0 warning", "errors=0 warnings=0" in rep,
      next((l for l in rep.splitlines() if "errors=" in l), ""))
check("FEM/ANSYS exit=0", "FEM exit=0 ANSYS exit=0" in rep)
check("最大相对差为 0", "最大相对差 0.00e+00" in rep)
check("逐值项数 ≥ 70", len(re.findall(r"rel=[\d.e+-]+", rep)) >= 70,
      str(len(re.findall(r"rel=[\d.e+-]+", rep))))
cvd = parse_curvature_txt(read(CASE / (STEM + ".curvature.txt")))
check("曲率明细 status=ok", cvd.get("status") == "ok", str(cvd.get("status")))
check("曲率明细 NELEM=非零阶梯数", cvd.get("nelem") == len(nz),
      "nelem={} nonzero={}".format(cvd.get("nelem"), len(nz)))

print("\n[5] 口径边界与零污染")
check("声明不升 Y", "B5 仍 P" in rep)
check("声明非真实 My 反算", "非真实全桥 My 反算" in rep)
check("声明端内力需扣 EI·κ0", "EI(κ−κ0)" in rep or "EI(κ-κ0)" in rep)
src24 = read(ROOT / "cases" / "run_cases_curvature.py")
check("CB3D24 驱动未改", "k0z=0.001" in src24 and "10.0" in src24)
check("新算例由 run_all 登记",
      "run_cases_curvature_fullbridge.py" in read(ROOT / "cases" / "run_all.py"))
check("新算例由 recompute 登记",
      "run_cases_curvature_fullbridge.py" in read(ROOT / "cases" / "recompute.py"))

print("\n" + "=" * 72)
print("verify_curvature_fullbridge: {}/{} PASS".format(
    _total - len(_failed), _total))
if _failed:
    print("失败: " + ", ".join(_failed))
    raise SystemExit(1)
