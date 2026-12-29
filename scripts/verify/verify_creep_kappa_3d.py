#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CB3D31 / B2c 归档守卫（只读，不重跑求解器）。

覆盖：归档完整性、opt-in 零污染、两步闭式逐值、默认 Δφ 口径边界、
前处理单一真源、负例、算例登记、FEM 第 48 项 CTest 与内核源码契约。
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
import json
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[2]
ROOT = HERE
_VERIFY_DIR = Path(__file__).resolve().parent
if str(_VERIFY_DIR) not in sys.path:
    sys.path.insert(0, str(_VERIFY_DIR))
from _source_locator import read_fem_headers  # noqa: E402

CASE = HERE / "cases" / "CB3D31_creep_kappa"
FE = HERE.parent / "FEM-Eigen"

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

CHECKS: list[tuple[bool, str]] = []


def check(first, second) -> None:
    # 兼容两种自然写法：check(ok, name) 与 check(name, ok)。
    if isinstance(first, bool) and not isinstance(second, bool):
        ok, name = first, second
    else:
        ok, name = second, first
    CHECKS.append((bool(ok), name))
    print("{} [{}]".format("ok  " if ok else "FAIL", name))


def read(rel: Path) -> str:
    p = rel if rel.is_absolute() else ROOT / rel
    if not p.exists():
        return ""
    return p.read_text(encoding="utf-8", errors="replace")


print("[1] 归档完整性")
for name in ("cb3d31_creep_kappa.dat", "cb3d31_creep_kappa_off.dat",
             "cb3d31_creep_kappa.model.json", "cb3d31_creep_kappa.probe.txt",
             "cb3d31_creep_kappa_off.probe.txt", "compare_report.txt",
             "compare_report_calcbook.html", "manifest.txt", "run_log.txt"):
    check((CASE / name).is_file(), "归档 " + name)

print("\n[2] opt-in 与零污染")
dat = read(CASE / "cb3d31_creep_kappa.dat")
off = read(CASE / "cb3d31_creep_kappa_off.dat")
check("K0COUPLE=1 写入主 .dat", "K0COUPLE=1" in dat)
check("κ0 龄期 K0T=7 写入 *EN", "K0T=7" in dat)
check("模型级 K0T=7 写入 *CREEP", bool(re.search(r"\*CREEP[^\n]*K0T=7", dat)))
check("默认 off 基线不写 K0COUPLE", "K0COUPLE" not in off)
check("默认 off 基线仍写 K0T 单元龄期但开关缺席",
      "K0T=7" in off and "K0COUPLE" not in off)
snap = read(CASE / "cb3d31_creep_kappa.model.json")
try:
    js = json.loads(snap)
except ValueError:
    js = {}
check("模型快照 k0_creep_couple=true", js.get("k0_creep_couple") is True)
check("模型快照 k0_creep_t=7", abs(float(js.get("k0_creep_t", -1)) - 7.0) < 1e-12)

print("\n[3] 两步闭式与默认口径边界")
rep = read(CASE / "compare_report.txt")
check("总判定 PASS", "总判定: PASS" in rep)
check("8 项逐值锚点", "8 项逐值对拍" in rep)
check("两步解析解行在场", "两步解析解" in rep and "rel=" in rep)
check("φκ 龄期闭式行在场", "φκ(28)=0.917314754642" in rep)
check("Eeff 随龄期折减行在场", "Eeff(28)=1153501.12144" in rep)
check("默认口径仍走旧 Δφ", "默认口径阶段2仍走旧 Δφ" in rep and "FAIL" not in rep)
probe = read(CASE / "cb3d31_creep_kappa.probe.txt")
check("探针两阶段均收敛", probe.startswith("CONVERGED=1 NSTAGES=2"))
check("阶段2 Eeff 明细在场", bool(re.search(r"^2 1 PHI=0\.91731475.*EEFF=1153501", probe, re.M)))
offprobe = read(CASE / "cb3d31_creep_kappa_off.probe.txt")
check("默认口径 Eeff 仍为 E", bool(re.search(r"^2 1 PHI=0 DPHI=0 EEFF=2000000", offprobe, re.M)))
check("档位 C 且无 ANSYS 产物", "档位: C" in read(CASE / "manifest.txt")
      and not list(CASE.glob("*.inp")))

print("\n[4] 前处理单一真源与负例")
sys.path.insert(0, str(ROOT))
from model_spec_3d import (  # noqa: E402
    ModelSpec3D, Node3D, ElemTypeDef3D, Material3D, RealConst3D,
    Element3D, Boundary3D,
)


def tiny(*, coupled: bool, k0: bool = True) -> ModelSpec3D:
    return ModelSpec3D(
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=1, y=0, z=0)],
        materials=[Material3D(id=1, E=2e6)],
        reals=[RealConst3D(id=1, A=1, IY=1, IZ=1, J=1, G=1e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2,
                            k0z=0.01 if k0 else 0.0, k0_age=7.0)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
        creep_phi0=1.0, creep_chi=0.8, creep_t0=7.0,
        creep_beta_h=7.0, creep_power=0.3,
        k0_creep_couple=coupled, k0_creep_t=7.0,
    )


d0 = tiny(coupled=False).to_dat(compact=False)
d1 = tiny(coupled=True).to_dat(compact=False)
check("默认 ModelSpec3D 不写 K0COUPLE", "K0COUPLE" not in d0)
check("opt-in ModelSpec3D 写 K0COUPLE", "K0COUPLE=1" in d1)
check("单元 K0T 由 k0_age 派生", "K0T=7" in d1)
try:
    tiny(coupled=True, k0=False)
    no_k0_rejected = False
except ValueError:
    no_k0_rejected = True
check("开耦合但无 κ0 单元在 Python 侧显式拒绝", no_k0_rejected)

print("\n[5] 登记与内核契约")
check("run_all 已登记 CB3D31", "run_cases_creep_kappa.py" in read(ROOT / "cases/run_all.py"))
check("recompute 已登记 CB3D31", "run_cases_creep_kappa.py" in read(ROOT / "cases/recompute.py"))
check("INDEX 已登记 CB3D31 且档位 C", "| CB3D31 |" in read(ROOT / "cases/INDEX.md")
      and "run_cases_creep_kappa.py" in read(ROOT / "cases/INDEX.md"))
check("merge_calcbook 档位 C", '"CB3D31": "C"' in read(ROOT / "cases/merge_calcbook.py"))
check("CI 守卫已登记", "verify_creep_kappa_3d.py" in read(ROOT / ".github/workflows/guards.yml"))
check("golden 已追加 CB3D31 行",
      "CB3D31_creep_kappa" in read(ROOT / "cases/.regression/golden.csv"))
cml = read(FE / "CMakeLists.txt")
check("FEM creep_kappa_probe 已编译", "fem_add_executable(creep_kappa_probe" in cml)
check("FEM 第 48 项 CTest 已注册", "creep_kappa_3d_benchmark" in cml)
check("完成稳定性守卫同步 48 个 CTest",
      "48 个 CTest" in read(ROOT / "scripts" / "verify" / "verify_completion_stability_3d.py"))
hpp = read_fem_headers(FE)
nl = hpp
check("内核解析 K0COUPLE/K0T", "K0COUPLE=" in hpp and "K0T=" in hpp)
check("唯一 Eeff 入口", "effectiveModulus3D(m, e)" in hpp)
check("共转链 κ0 固端矩同源", "double m0z = ed.Eeff * ed.Iz * ed.k0z" in nl)
check("耦合下旧 DPHI 荷载关闭（不双计）",
      "m.k0CreepCouple ? 0.0" in hpp and "m.k0CreepCouple ? 0.0" in nl)
check("阶段模型传递徐变曲线参数", "mc.creepPhi0 = m.creepPhi0" in hpp
      and "mc.creepPhi0 = m.creepPhi0" in nl)
check("无 κ0 单元显式拒绝", "K0COUPLE=1 要求至少有一个 BEAM" in hpp)
check("能力矩阵不升 Y 的边界声明",
      "不升能力矩阵" in rep or "能力矩阵" in rep)

bad = [n for ok, n in CHECKS if not ok]
print("\n" + "=" * 72)
print("verify_creep_kappa_3d: {}/{} PASS".format(len(CHECKS) - len(bad), len(CHECKS)))
if bad:
    for n in bad:
        print("  FAIL " + n)
print("=" * 72)
raise SystemExit(1 if bad else 0)
