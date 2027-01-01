#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 98 批：Midas MCT *FRAME-RLS 梁端释放 → FEM *RELEASE 守卫。

离线部分验证：
1. *FRAME-RLS 两行记录（ELEM_LIST, FLAG-i / FLAG-j）解析为 Release3D；
2. 六位旗标按局部 N/VY/VZ/T/MY/MZ 映射，支持 1to2 元素列表与重复合并；
3. 部分刚接非零数值、非法旗标、未知/非 BEAM 单元、奇数行显式报错；
4. 无 *FRAME-RLS 的 MCT 零污染（不写 *RELEASE）。

有 FEM-Eigen 3D 内核时追加真实闭式解：两跨 5 m 悬臂在跨中双 MY 铰，
跨中挠度 = -P·L³/(6EI)，释放端 My 归零，并与无释放固结梁闭式解对比。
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


DEFAULT_RLS = """1, 000000, 0, 0, 0, 0, 0, 0
   000010, 0, 0, 0, 0, 0, 0,
2, 000010, 0, 0, 0, 0, 0, 0
   000000, 0, 0, 0, 0, 0, 0,"""


def _release_mct(*, frame_lines: str | None = DEFAULT_RLS,
                 etype1: str = "BEAM") -> str:
    E, A, I, J = 2.0e11, 0.01, 1.0e-4, 2.0e-4
    lines = [
        "*VERSION", "8.8.5", "*UNIT", "N, M", "*STRUCTYPE",
        "0, 0, 9.806, 0, NO, NO", "*MATERIAL",
        f"1, USER, MAT1, 0, 0, 0, 0, NO, 0, 2, {E!r}, 0.3, 1e-5, 0, 0",
        "*SECTION", "1, VALUE, SEC1, CC, 0, 0, 0, 0, 0, 0",
        f"{A!r}, {A!r}, {A!r}, {J!r}, {I!r}, {I!r}",
        "0, 0, 0, 0, 0, 0, 0, 0, 0, 0",
        "0, 0, 0, 0, 0, 0, 0, 0, 0, 0",
        "*NODE", "1, 0, 0, 0", "2, 5, 0, 0", "3, 10, 0, 0",
        "*ELEMENT",
        f"1, {etype1}, 1, 1, 1, 2, 0, 0, 0",
        "2, BEAM, 1, 1, 2, 3, 0, 0, 0",
        "*CONSTRAINT", "1, 111111,", "3, 111111,",
    ]
    if frame_lines is not None:
        lines += ["*FRAME-RLS"] + frame_lines.splitlines()
    lines += [
        "*STLDCASE", "DL, D, 恒载", "*USE-STLD, DL",
        "*CONLOAD", "2, 0, 0, -10000, 0, 0, 0,", "*ENDDATA",
    ]
    return "\n".join(lines) + "\n"


def _rows(model) -> list[tuple[int, str, list[str]]]:
    return [(int(r.elem), r.end_code, list(r.types)) for r in model.releases]


def group_offline() -> None:
    print("[1] MCT *FRAME-RLS → *RELEASE 离线解析与契约")
    imp = mct_io.read_mct_text(_release_mct())
    errs, _ = validate_model_3d(imp.model)
    check("*FRAME-RLS 解析为 1J/2I 的 MY 全释放且不再列 losses",
          imp.ok and _rows(imp.model) == [(1, "J", ["MY"]),
                                          (2, "I", ["MY"])]
          and not any("FRAME-RLS" in x for x in imp.losses),
          f"errors={imp.errors[:1]} losses={imp.losses[:1]}")
    dat = imp.model.to_dat()
    check("写出标准 *RELEASE 段且 ModelSpec 校验通过",
          "*RELEASE\n1 J MY\n2 I MY\n" in dat and not errs,
          f"errs={errs[:1]}")

    all6 = """1to2, 111111, 0, 0, 0, 0, 0, 0
       000000, 0, 0, 0, 0, 0, 0,"""
    imp_all = mct_io.read_mct_text(_release_mct(frame_lines=all6))
    all_types = ["N", "VY", "VZ", "T", "MY", "MZ"]
    check("六位旗标 111111 映射 N/VY/VZ/T/MY/MZ 且元素列表 1to2 逐单元生效",
          imp_all.ok and _rows(imp_all.model) == [
              (1, "I", all_types), (2, "I", all_types)],
          str(_rows(imp_all.model)))

    merge = """1, 000010, 0, 0, 0, 0, 0, 0
       000000, 0, 0, 0, 0, 0, 0,
1, 000000, 0, 0, 0, 0, 0, 0
       010000, 0, 0, 0, 0, 0, 0,"""
    imp_merge = mct_io.read_mct_text(_release_mct(frame_lines=merge))
    check("同一元素端重复声明按局部自由度并集合并（I MY / J VY）",
          imp_merge.ok and _rows(imp_merge.model) == [
              (1, "I", ["MY"]), (1, "J", ["VY"])],
          str(_rows(imp_merge.model)))

    partial = """1, 000010, 0.25, 0, 0, 0, 0, 0
       000000, 0, 0, 0, 0, 0, 0,"""
    imp_partial = mct_io.read_mct_text(_release_mct(frame_lines=partial))
    check("非零部分刚接/半刚接数值显式进入 errors，不静默当全释放",
          not imp_partial.ok
          and any("部分刚接" in e for e in imp_partial.errors),
          str(imp_partial.errors[:1]))

    bad_cases = [
        "1, 0000x0, 0, 0, 0, 0, 0, 0\n   000000, 0, 0, 0, 0, 0, 0,",
        "99, 000010, 0, 0, 0, 0, 0, 0\n   000000, 0, 0, 0, 0, 0, 0,",
        "1, 000010, 0, 0, 0, 0, 0, 0",              # 奇数行
    ]
    bad_ok = True
    for txt in bad_cases:
        x = mct_io.read_mct_text(_release_mct(frame_lines=txt))
        bad_ok = bad_ok and (not x.ok)
    imp_nonbeam = mct_io.read_mct_text(_release_mct(etype1="TRUSS"))
    bad_ok = bad_ok and not imp_nonbeam.ok and any(
        "仅支持 BEAM" in e for e in imp_nonbeam.errors)
    check("非法旗标/未知单元/非 BEAM 单元/奇数行均被显式拒绝", bad_ok)

    imp0 = mct_io.read_mct_text(_release_mct(frame_lines=None))
    check("无 *FRAME-RLS 的 MCT 不生成 *RELEASE（默认零污染）",
          imp0.ok and not imp0.model.releases
          and "*RELEASE" not in imp0.model.to_dat())


def group_real_kernel() -> None:
    print("\n[2] 真实 FEM-Eigen 3D：跨中双 MY 铰闭式解验证（无内核时 SKIP）")
    try:
        from fem_eigen_3d import fem_eigen_3d_available
        from solver_3d import solve
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实释放（{exc}）")
        return
    if not fem_eigen_3d_available():
        print("  SKIP 真实释放（缺 example_3d_grillage.exe）")
        return
    imp = mct_io.read_mct_text(_release_mct())
    imp_f = mct_io.read_mct_text(_release_mct(frame_lines=None))
    with tempfile.TemporaryDirectory(prefix="bs_mct_rel_") as td:
        rh = solve(imp.solve_model(), out_dir=Path(td) / "hinge")
        rf = solve(imp_f.solve_model(), out_dir=Path(td) / "fixed")
        E, I, Lh, P = 2.0e11, 1.0e-4, 5.0, 10000.0
        want_h = -P * Lh ** 3 / (6.0 * E * I)
        want_f = -P * (2.0 * Lh) ** 3 / (192.0 * E * I)
        uz_h = rh.final_disp.get((2, 3), math.nan)
        uz_f = rf.final_disp.get((2, 3), math.nan)
        check("MCT 释放模型真跑跨中挠度命中铰接梁闭式解",
              math.isclose(uz_h, want_h, rel_tol=1e-5, abs_tol=1e-9),
              f"got={uz_h:.8g} want={want_h:.8g}")
        check("MCT 无释放模型真跑命中固结梁闭式解（对照）",
              math.isclose(uz_f, want_f, rel_tol=1e-5, abs_tol=1e-9),
              f"got={uz_f:.8g} want={want_f:.8g}")
        my1 = rh.final_beam.get((1, "j"), {}).get("My", math.nan)
        my2 = rh.final_beam.get((2, "i"), {}).get("My", math.nan)
        check("真实内核释放端 My 归零且与无释放模型响应不同",
              abs(my1) < 1e-4 and abs(my2) < 1e-4
              and abs(uz_h - uz_f) > 1e-4,
              f"My1J={my1:.3e} My2I={my2:.3e} du={uz_h - uz_f:.4g}")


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
