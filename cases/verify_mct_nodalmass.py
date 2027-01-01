#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 102 批：Midas MCT *NODALMASS 节点质量 → FEM MASS 单元守卫。

覆盖 NODE_LIST,mX,mY,mZ,rmX,rmY,rmZ 的平动 kg / 转动 kg·m² 单位换算，
验证 MASS 单元与类型生成、范围节点列表、负值/非有限/未知节点/冲突重复 errors、
无质量段零污染；有 FEM-Eigen 3D 内核时用单自由度 TRUSS+点质量的模态频率
f=sqrt(EA/L/m)/(2π) 检验真实动态主链。
"""
from __future__ import annotations

import math
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from console_utf8 import setup_console  # noqa: E402

setup_console()

import mct_io  # noqa: E402
from model_spec_3d import validate_model_3d  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  [{detail}]" if detail else ""))


def _mass_mct(*, mm: bool = False, mass_lines: str | None = None,
              include_mass: bool = True) -> str:
    if mm:
        unit, E, A, J, I = "KN, MM", 200.0, 1.0e4, 2.0e8, 1.0e8
        x2 = 1000.0
        default = "2, 0.001, 0, 0, 0, 0, 0"
    else:
        unit, E, A, J, I = "N, M", 2.0e11, 0.01, 2.0e-4, 1.0e-4
        x2 = 1.0
        default = "2, 1000, 0, 0, 0, 0, 0"
    lines = [
        "*VERSION", "8.8.5", "*UNIT", unit, "*STRUCTYPE",
        "0, 0, 9.806, 0, NO, NO", "*MATERIAL",
        f"1, USER, MAT1, 0, 0, 0, 0, NO, 0, 2, {E!r}, 0.3, 1e-5, 0, 0",
        "*SECTION", "1, VALUE, SEC1, CC, 0, 0, 0, 0, 0, 0",
        f"{A!r}, {A!r}, {A!r}, {J!r}, {I!r}, {I!r}",
        "0, 0, 0, 0, 0, 0, 0, 0, 0, 0",
        "*NODE", "1, 0, 0, 0", f"2, {x2!r}, 0, 0",
        "*ELEMENT", "1, TRUSS, 1, 1, 1, 2, 0, 0, 0",
        "*CONSTRAINT", "1, 111000,", "2, 011000,",
    ]
    if include_mass:
        lines += ["*NODALMASS"] + (
            default if mass_lines is None else mass_lines).splitlines()
    lines += ["*ENDDATA"]
    return "\n".join(lines) + "\n"


def _masses(model) -> list[tuple[int, int, int, float]]:
    kinds = {t.id: t.kind for t in model.etypes}
    return sorted((int(e.n1), int(e.edof), int(e.id), float(e.point_mass))
                  for e in model.elements if kinds.get(e.etype) == "MASS")


def group_offline() -> None:
    print("[1] MCT *NODALMASS 质量解析、单位换算与负例（离线）")
    imp = mct_io.read_mct_text(_mass_mct())
    errs, _ = validate_model_3d(imp.model)
    ms = _masses(imp.model)
    check("N,M 的 mX=1000 生成节点 2 DOF1 MASS=1000 kg 且不再列 losses",
          imp.ok and len(ms) == 1 and ms[0][:2] == (2, 1)
          and math.isclose(ms[0][3], 1000.0, rel_tol=1e-12)
          and not errs and not any("NODALMASS" in x for x in imp.losses),
          f"masses={ms} errs={errs[:1]} losses={imp.losses[:1]}")

    imp_mm = mct_io.read_mct_text(_mass_mct(mm=True))
    mm = _masses(imp_mm.model)
    check("KN,MM 的 mX=0.001 换算为 1000 kg",
          imp_mm.ok and len(mm) == 1 and mm[0][:2] == (2, 1)
          and math.isclose(mm[0][3], 1000.0, rel_tol=1e-12), str(mm))

    imp_r = mct_io.read_mct_text(_mass_mct(
        mass_lines="2, 0, 0, 0, 2000, 0, 0"))
    imp_rmm = mct_io.read_mct_text(_mass_mct(
        mm=True, mass_lines="2, 0, 0, 0, 2000, 0, 0"))
    mr, mrmm = _masses(imp_r.model), _masses(imp_rmm.model)
    check("rmX=2000 在 N,M 与 KN,MM 下均为 2000 kg·m²（节点 DOF4）",
          imp_r.ok and imp_rmm.ok and len(mr) == len(mrmm) == 1
          and mr[0][:2] == (2, 4) and mrmm[0][:2] == (2, 4)
          and math.isclose(mr[0][3], 2000.0, rel_tol=1e-12)
          and math.isclose(mrmm[0][3], 2000.0, rel_tol=1e-12),
          f"N/M={mr} KN/MM={mrmm}")

    imp_range = mct_io.read_mct_text(_mass_mct(
        mass_lines="1to2, 100, 0, 0, 0, 0, 0"))
    rr = _masses(imp_range.model)
    check("NODE_LIST=1to2 展开为两个节点各一个 MASS 单元",
          imp_range.ok and [(x[0], x[1]) for x in rr] == [(1, 1), (2, 1)]
          and all(math.isclose(x[3], 100.0) for x in rr), str(rr))

    bad = [
        "2, -1, 0, 0, 0, 0, 0",
        "2, nan, 0, 0, 0, 0, 0",
        "99, 1000, 0, 0, 0, 0, 0",
        "2, 1000, 0, 0",
        "2, 1000, 0, 0, 0, 0, 0\n2, 2000, 0, 0, 0, 0, 0",
    ]
    bad_ok = True
    for line in bad:
        x = mct_io.read_mct_text(_mass_mct(mass_lines=line))
        bad_ok = bad_ok and (not x.ok) and any("NODALMASS" in e for e in x.errors)
    check("负值/nan/未知节点/缺字段/冲突重复均显式 errors", bad_ok)

    imp0 = mct_io.read_mct_text(_mass_mct(include_mass=False))
    check("无 *NODALMASS 的 MCT 不生成 MASS 单元（默认零污染）",
          imp0.ok and not _masses(imp0.model)
          and not any(t.kind == "MASS" for t in imp0.model.etypes))


def group_real_kernel() -> None:
    print("\n[2] 真实 FEM-Eigen 3D：TRUSS+点质量模态频率闭式解（无内核时 SKIP）")
    try:
        from fem_eigen_3d import fem_eigen_3d_available
        from solver_3d import solve
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实节点质量（{exc}）")
        return
    if not fem_eigen_3d_available():
        print("  SKIP 真实节点质量（缺 example_3d_grillage.exe）")
        return
    want = math.sqrt(2.0e9 / 1000.0) / (2.0 * math.pi)
    for mm in (False, True):
        imp = mct_io.read_mct_text(_mass_mct(mm=mm))
        with tempfile.TemporaryDirectory(prefix="bs_mct_mass_") as td:
            res = solve(imp.solve_model(), out_dir=Path(td))
            modes = (res.modal or {}).get("modes") or []
            f1 = float(modes[0].get("f", math.nan)) if modes else math.nan
            label = "KN,MM" if mm else "N,M"
            check(f"{label} MASS 模态频率命中 sqrt(EA/L/m)/(2π)",
                  math.isclose(f1, want, rel_tol=1e-5, abs_tol=1e-6),
                  f"f={f1:.9g} want={want:.9g}")


def main() -> int:
    group_offline()
    group_real_kernel()
    passed = sum(1 for _, ok, _ in CHECKS if ok)
    print("\n" + "=" * 74)
    print(f"  {passed}/{len(CHECKS)} 通过")
    print("=" * 74)
    return 0 if passed == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
