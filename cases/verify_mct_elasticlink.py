#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 99 批：Midas MCT *ELASTICLINK GEN/RIGID → SPRING/*CE 守卫。

覆盖真实 Midas 导出格式（首列 iLINK + 6 个 R_SD 旗标 + 6 个刚度 + bSHEAR/
DRy/DRz/GROUP）与旧文档省略 iLINK 的格式；核对平动/转动刚度单位分别换算
（force/length vs force×length），并验证 GEN 刚度弹簧、RIGID 等自由度 CE、
短格式 TENS/COMP（缺完整 21 字段）、ANGLE/bSHEAR/非法数值显式拒绝；
完整 TENS/COMP 21 字段活动集与导出见 verify_mct_tenscomp.py。

有 FEM-Eigen 3D 内核时追加真实闭式解：TRUSS+GEN 轴簧并联与 RIGID ELNK 悬臂。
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


def _gen_mct(*, mm: bool = False, link_line: str | None = None,
             include_link: bool = True) -> str:
    if mm:
        unit, E, A, J, I = "KN, MM", 200.0, 1.0e4, 2.0e8, 1.0e8
        x = (0.0, 1000.0, 2000.0)
        row = ("101, 2, 3, GEN, 0, NO, NO, NO, NO, NO, NO, "
               "2000, 0, 0, 3e9, 0, 0, NO, 0.5, 0.5, GRP")
        force = 1.0
    else:
        unit, E, A, J, I = "N, M", 2.0e11, 0.01, 2.0e-4, 1.0e-4
        x = (0.0, 1.0, 2.0)
        row = ("101, 2, 3, GEN, 0, NO, NO, NO, NO, NO, NO, "
               "2e9, 0, 0, 3e9, 0, 0, NO, 0.5, 0.5, GRP")
        force = 1000.0
    lines = [
        "*VERSION", "8.8.5", "*UNIT", unit, "*STRUCTYPE",
        "0, 0, 9.806, 0, NO, NO", "*MATERIAL",
        f"1, USER, MAT1, 0, 0, 0, 0, NO, 0, 2, {E!r}, 0.3, 1e-5, 0, 0",
        "*SECTION", "1, VALUE, SEC1, CC, 0, 0, 0, 0, 0, 0",
        f"{A!r}, {A!r}, {A!r}, {J!r}, {I!r}, {I!r}",
        "0, 0, 0, 0, 0, 0, 0, 0, 0, 0",
        "*NODE", f"1, {x[0]!r}, 0, 0", f"2, {x[1]!r}, 0, 0",
        f"3, {x[2]!r}, 0, 0", "*ELEMENT",
        "1, TRUSS, 1, 1, 1, 2, 0, 0, 0",
        "*CONSTRAINT", "1, 111111,", "2, 011111,", "3, 111111,",
    ]
    if include_link:
        lines += ["*ELASTICLINK", row if link_line is None else link_line]
    lines += [
        "*STLDCASE", "DL, D, 恒载", "*USE-STLD, DL",
        "*CONLOAD", f"2, {force!r}, 0, 0, 0, 0, 0,", "*ENDDATA",
    ]
    return "\n".join(lines) + "\n"


def _rigid_beam_mct() -> str:
    E, A, I, J = 2.0e11, 0.01, 1.0e-4, 2.0e-4
    lines = [
        "*VERSION", "8.8.5", "*UNIT", "N, M", "*STRUCTYPE",
        "0, 0, 9.806, 0, NO, NO", "*MATERIAL",
        f"1, USER, MAT1, 0, 0, 0, 0, NO, 0, 2, {E!r}, 0.3, 1e-5, 0, 0",
        "*SECTION", "1, VALUE, SEC1, CC, 0, 0, 0, 0, 0, 0",
        f"{A!r}, {A!r}, {A!r}, {J!r}, {I!r}, {I!r}",
        "0, 0, 0, 0, 0, 0, 0, 0, 0, 0",
        "*NODE", "1, 0, 0, 0", "2, 10, 0, 0", "3, 10, 0, 0",
        "*ELEMENT", "1, BEAM, 1, 1, 1, 2, 0, 0, 0",
        "*CONSTRAINT", "1, 111111,",
        "*ELASTICLINK", "201, 2, 3, RIGID, 0, NO, 0.5, 0.5, GRP",
        "*STLDCASE", "DL, D, 恒载", "*USE-STLD, DL",
        "*CONLOAD", "3, 0, 0, -1000, 0, 0, 0,", "*ENDDATA",
    ]
    return "\n".join(lines) + "\n"


def _springs(model) -> list[tuple[int, float]]:
    kinds = {t.id: t.kind for t in model.etypes}
    out = []
    for e in model.elements:
        if kinds.get(e.etype) == "SPRING":
            out.append((int(e.edof), float(e.spring_k)))
    return sorted(out)


def group_offline() -> None:
    print("[1] MCT *ELASTICLINK GEN/RIGID 离线解析、单位换算与负例")
    imp = mct_io.read_mct_text(_gen_mct())
    errs, _ = validate_model_3d(imp.model)
    check("真实 GEN 21 字段格式解析为 SDx/SRx 两个 SPRING且不再列 losses",
          imp.ok and _springs(imp.model) == [(1, 2.0e9), (4, 3.0e9)]
          and not any("ELASTICLINK" in x for x in imp.losses) and not errs,
          f"springs={_springs(imp.model)} errs={errs[:1]}")
    imp_mm = mct_io.read_mct_text(_gen_mct(mm=True))
    check("KN,MM 平动按 force/length、转动按 force×length 换算到 N/m 与 N·m/rad",
          imp_mm.ok and _springs(imp_mm.model) == [(1, 2.0e9), (4, 3.0e9)],
          str(_springs(imp_mm.model)))

    imp_rig = mct_io.read_mct_text(_rigid_beam_mct())
    check("ELASTICLINK RIGID 转 6 条等自由度 CE（不占弹簧编号）",
          imp_rig.ok and len(imp_rig.model.ces) == 6
          and not _springs(imp_rig.model),
          f"ces={len(imp_rig.model.ces)} springs={_springs(imp_rig.model)}")

    per_dof = ("102, 2, 3, GEN, 0, YES, NO, NO, NO, NO, NO, "
               "0, 0, 0, 0, 0, 0, NO, 0.5, 0.5, GRP")
    imp_one = mct_io.read_mct_text(_gen_mct(link_line=per_dof))
    check("GEN 的 R_SDx=YES 生成单自由度等值 CE",
          imp_one.ok and len(imp_one.model.ces) == 1
          and not _springs(imp_one.model),
          f"ces={len(imp_one.model.ces)} spring={_springs(imp_one.model)}")

    bad_lines = [
        "103, 2, 3, TENS, 0, 1000, NO, 0.5, 0.5, GRP",
        "103, 2, 3, COMP, 0, 1000, NO, 0.5, 0.5, GRP",
        ("103, 2, 3, GEN, 30, NO, NO, NO, NO, NO, NO, "
         "2e9, 0, 0, 0, 0, 0, NO, 0.5, 0.5, GRP"),
        ("103, 2, 3, GEN, 0, NO, NO, NO, NO, NO, NO, "
         "-2e9, 0, 0, 0, 0, 0, NO, 0.5, 0.5, GRP"),
        ("103, 2, 3, GEN, 0, NO, NO, NO, NO, NO, NO, "
         "2e9, 0, 0, 0, 0, 0, YES, 0.5, 0.5, GRP"),
        ("103, 99, 3, GEN, 0, NO, NO, NO, NO, NO, NO, "
         "2e9, 0, 0, 0, 0, 0, NO, 0.5, 0.5, GRP"),
    ]
    rejected = True
    for line in bad_lines:
        x = mct_io.read_mct_text(_gen_mct(link_line=line))
        rejected = rejected and (not x.ok) and any(
            "ELASTICLINK" in e for e in x.errors)
    check("短格式 TENS/COMP/非零 ANGLE/负刚度/bSHEAR=YES/未知节点均显式拒绝", rejected)

    imp0 = mct_io.read_mct_text(_gen_mct(include_link=False))
    check("无 *ELASTICLINK 的 MCT 不生成 SPRING/CE（默认零污染）",
          imp0.ok and not _springs(imp0.model) and not imp0.model.ces
          and "*CE" not in imp0.model.to_dat())


def group_real_kernel() -> None:
    print("\n[2] 真实 FEM-Eigen 3D：GEN 弹簧与 RIGID ELNK 闭式解（无内核时 SKIP）")
    try:
        from fem_eigen_3d import fem_eigen_3d_available
        from solver_3d import solve
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实 ELNK（{exc}）")
        return
    if not fem_eigen_3d_available():
        print("  SKIP 真实 ELNK（缺 example_3d_grillage.exe）")
        return
    imp = mct_io.read_mct_text(_gen_mct())
    imp_rig = mct_io.read_mct_text(_rigid_beam_mct())
    with tempfile.TemporaryDirectory(prefix="bs_mct_elnk_") as td:
        rg = solve(imp.solve_model(), out_dir=Path(td) / "gen")
        ux = rg.final_disp.get((2, 1), math.nan)
        want_gen = 1000.0 / (2.0e9 + 2.0e9)
        check("TRUSS+GEN 轴簧并联真跑命中 P/(EA/L+k)",
              math.isclose(ux, want_gen, rel_tol=1e-5, abs_tol=1e-12),
              f"got={ux:.8g} want={want_gen:.8g}")
        rr = solve(imp_rig.solve_model(), out_dir=Path(td) / "rigid")
        uz2 = rr.final_disp.get((2, 3), math.nan)
        uz3 = rr.final_disp.get((3, 3), math.nan)
        want_rig = -1000.0 * 10.0 ** 3 / (3.0 * 2.0e11 * 1.0e-4)
        check("RIGID ELNK 悬臂真跑命中 -PL³/(3EI)",
              math.isclose(uz2, want_rig, rel_tol=1e-5, abs_tol=1e-9),
              f"got={uz2:.8g} want={want_rig:.8g}")
        check("RIGID ELNK 主从节点全部 6 DOF 位移一致",
              all(math.isfinite(rr.final_disp.get((2, k), math.nan))
                  and abs(rr.final_disp.get((2, k), 0.0)
                          - rr.final_disp.get((3, k), 0.0)) < 1e-8
                  for k in range(1, 7)) and abs(uz3 - uz2) < 1e-8,
              f"u2z={uz2:.8g} u3z={uz3:.8g}")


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
