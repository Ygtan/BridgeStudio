#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 100 批：Midas MCT *SPRING 点弹簧支座 → FEM *BOUNDARY K= 守卫。

覆盖 Midas 常见导出 `NODE, LINEAR, SDx..SRz, GROUP, FROMTYPE, EFFAREA, Kx,
Ky, Kz` 与旧无类型格式，核对平动/转动刚度单位分开换算；非 LINEAR、负值/
非有限、非零附加参数、新 F_SD 旗标格式、未知节点、冲突重复定义均显式拒绝。

有 FEM-Eigen 3D 内核时追加 TRUSS(EA/L=2e9)+接地弹簧(2e9) 的闭式解。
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


def _spring_mct(*, mm: bool = False, beam: bool = False,
                spring_lines: str | None = None,
                include_spring: bool = True) -> str:
    if mm:
        unit, E, A, J, I = "KN, MM", 200.0, 1.0e4, 2.0e8, 1.0e8
        x2, force = 1000.0, 1.0
        default = ("2, LINEAR, 2000, 0, 0, 0, 0, 0, Default, "
                   "0, 0, 0, 0, 0")
        rot = ("2, LINEAR, 0, 0, 0, 3e9, 0, 0, Default, "
               "0, 0, 0, 0, 0")
    else:
        unit, E, A, J, I = "N, M", 2.0e11, 0.01, 2.0e-4, 1.0e-4
        x2, force = 1.0, 1000.0
        default = ("2, LINEAR, 2e9, 0, 0, 0, 0, 0, Default, "
                   "0, 0, 0, 0, 0")
        rot = ("2, LINEAR, 0, 0, 0, 3e9, 0, 0, Default, "
               "0, 0, 0, 0, 0")
    et = "BEAM" if beam else "TRUSS"
    constraints = (["1, 111111,"] if beam else
                   ["1, 111000,", "2, 011000,"])
    lines = [
        "*VERSION", "8.8.5", "*UNIT", unit, "*STRUCTYPE",
        "0, 0, 9.806, 0, NO, NO", "*MATERIAL",
        f"1, USER, MAT1, 0, 0, 0, 0, NO, 0, 2, {E!r}, 0.3, 1e-5, 0, 0",
        "*SECTION", "1, VALUE, SEC1, CC, 0, 0, 0, 0, 0, 0",
        f"{A!r}, {A!r}, {A!r}, {J!r}, {I!r}, {I!r}",
        "0, 0, 0, 0, 0, 0, 0, 0, 0, 0",
        "*NODE", "1, 0, 0, 0", f"2, {x2!r}, 0, 0",
        "*ELEMENT", f"1, {et}, 1, 1, 1, 2, 0, 0, 0",
        "*CONSTRAINT", *constraints,
    ]
    if include_spring:
        txt = spring_lines if spring_lines is not None else (rot if beam else default)
        lines += ["*SPRING"] + txt.splitlines()
    lines += [
        "*STLDCASE", "DL, D, 恒载", "*USE-STLD, DL",
        "*CONLOAD", f"2, {force!r}, 0, 0, 0, 0, 0,", "*ENDDATA",
    ]
    return "\n".join(lines) + "\n"


def _springs(model) -> list[tuple[int, int, int, float]]:
    return [(int(b.node), int(b.dofs[0]), int(b.dofs[1]), float(b.k))
            for b in model.boundaries if b.k > 0]


def group_offline() -> None:
    print("[1] MCT *SPRING 点弹簧解析、单位换算与负例（离线）")
    imp = mct_io.read_mct_text(_spring_mct())
    errs, _ = validate_model_3d(imp.model)
    sp = _springs(imp.model)
    check("LINEAR 14 字段解析为节点 2 DOF1 接地弹簧 k=2e9 N/m",
          imp.ok and len(sp) == 1 and sp[0][:3] == (2, 1, 1)
          and math.isclose(sp[0][3], 2e9, rel_tol=1e-12)
          and not errs and not any("SPRING" in x for x in imp.losses),
          f"springs={sp} errs={errs[:1]} losses={imp.losses[:1]}")
    dat = imp.model.to_dat()
    check("弹性支承写入 *BOUNDARY K= 且默认模型不产生 SPRING 单元",
          "*BOUNDARY" in dat and "K=" in dat
          and not any(t.kind == "SPRING" for t in imp.model.etypes))

    imp_mm = mct_io.read_mct_text(_spring_mct(mm=True))
    sp_mm = _springs(imp_mm.model)
    check("KN,MM 平动弹簧按 force/length 换算为 2e9 N/m",
          imp_mm.ok and len(sp_mm) == 1
          and math.isclose(sp_mm[0][3], 2e9, rel_tol=1e-12),
          str(sp_mm))

    imp_rot = mct_io.read_mct_text(_spring_mct(beam=True))
    imp_rot_mm = mct_io.read_mct_text(_spring_mct(mm=True, beam=True))
    sp_rot, sp_rot_mm = _springs(imp_rot.model), _springs(imp_rot_mm.model)
    check("SRx 转动弹簧在 N,M 与 KN,MM 下均换算为 3e9 N·m/rad",
          imp_rot.ok and imp_rot_mm.ok and len(sp_rot) == len(sp_rot_mm) == 1
          and sp_rot[0][:3] == (2, 4, 4) and sp_rot_mm[0][:3] == (2, 4, 4)
          and math.isclose(sp_rot[0][3], 3e9, rel_tol=1e-12)
          and math.isclose(sp_rot_mm[0][3], 3e9, rel_tol=1e-12),
          f"N/M={sp_rot} KN/MM={sp_rot_mm}")

    legacy = "2, 2e9, 0, 0, 0, 0, 0, Default"
    imp_old = mct_io.read_mct_text(_spring_mct(spring_lines=legacy))
    check("旧无类型格式 NODE, SDx..SRz, GROUP 也可解析",
          imp_old.ok and len(_springs(imp_old.model)) == 1
          and math.isclose(_springs(imp_old.model)[0][3], 2e9, rel_tol=1e-12),
          str(_springs(imp_old.model)))

    range_line = "1to2, LINEAR, 2e9, 0, 0, 0, 0, 0, Default, 0, 0, 0, 0, 0"
    imp_range = mct_io.read_mct_text(_spring_mct(spring_lines=range_line))
    rng = sorted(_springs(imp_range.model))
    check("NODE_LIST=1to2 展开为两个节点弹性支承 DOF1",
          imp_range.ok and [(x[0], x[1], x[2]) for x in rng] == [
              (1, 1, 1), (2, 1, 1)], str(rng))

    bad_lines = [
        ("2, TENS, 2e9, 0, 0, 0, 0, 0, Default, 0, 0, 0, 0, 0"),
        ("2, LINEAR, -2e9, 0, 0, 0, 0, 0, Default, 0, 0, 0, 0, 0"),
        ("2, LINEAR, nan, 0, 0, 0, 0, 0, Default, 0, 0, 0, 0, 0"),
        ("99, LINEAR, 2e9, 0, 0, 0, 0, 0, Default, 0, 0, 0, 0, 0"),
        ("2, LINEAR, 2e9, 0, 0, 0, 0, 0, Default, 1, 0, 0, 0, 0"),
        ("2, LINEAR, YES, NO, NO, NO, NO, NO, 2e9, 0, 0, 0, 0, 0"),
        ("2, LINEAR, 2e9, 0, 0, 0, 0, 0, Default, 0, 0, 0, 0, 0\n"
         "2, LINEAR, 3e9, 0, 0, 0, 0, 0, Default, 0, 0, 0, 0, 0"),
    ]
    bad_ok = True
    for line in bad_lines:
        x = mct_io.read_mct_text(_spring_mct(spring_lines=line))
        bad_ok = bad_ok and (not x.ok) and any("SPRING" in e for e in x.errors)
    check("非 LINEAR/负值/nan/未知节点/非零附加/NEW旗标/冲突重复均拒绝", bad_ok)

    imp0 = mct_io.read_mct_text(_spring_mct(include_spring=False))
    check("无 *SPRING 的 MCT 不生成弹性支承（默认零污染）",
          imp0.ok and not _springs(imp0.model)
          and "K=" not in imp0.model.to_dat())


def group_real_kernel() -> None:
    print("\n[2] 真实 FEM-Eigen 3D：TRUSS + 接地弹簧闭式解（无内核时 SKIP）")
    try:
        from fem_eigen_3d import fem_eigen_3d_available
        from solver_3d import solve
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实点弹簧（{exc}）")
        return
    if not fem_eigen_3d_available():
        print("  SKIP 真实点弹簧（缺 example_3d_grillage.exe）")
        return
    imp = mct_io.read_mct_text(_spring_mct())
    with tempfile.TemporaryDirectory(prefix="bs_mct_spring_") as td:
        res = solve(imp.solve_model(), out_dir=Path(td))
        ux = res.final_disp.get((2, 1), math.nan)
        want = 1000.0 / (2.0e9 + 2.0e9)
        check("TRUSS(EA/L=2e9)+接地弹簧(2e9) 真跑命中 P/(2e9+k)",
              math.isclose(ux, want, rel_tol=1e-5, abs_tol=1e-12),
              f"got={ux:.8g} want={want:.8g}")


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
