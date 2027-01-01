#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 101 批：Midas MCT *OFFSET 梁端刚域/节点偏心导入守卫。

覆盖 GLOBAL 六分量与 ELEMENT/LOCAL 标量偏移，验证：
1. 原梁端节点保留为主节点，偏移点新建为从节点，BEAM 单元改接偏移点，
   原节点与偏移点之间生成 6 条刚体 *CE；
2. ELEMENT 型按局部 +x/-x 内移、梁长 L=L0-RGDi-RGDj；GLOBAL 型按节点到
   偏移点的全局向量；KN/MM 单位正确换算为米；
3. 负偏移、零/负长度、TRUSS/CABLE、未知单元、坏类型、冲突重复定义显式 errors；
4. 无 *OFFSET 零污染；可与 *FRAME-RLS 共存；真实 FEM 内核悬臂闭式解。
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


DEFAULT_OFFSET = "1, ELEMENT, 2, 0, GRP"


def _offset_mct(*, mm: bool = False, etype: str = "BEAM",
                offset_lines: str | None = DEFAULT_OFFSET,
                include_offset: bool = True,
                release_lines: str | None = None) -> str:
    if mm:
        unit, E, A, J, I = "KN, MM", 200.0, 1.0e4, 2.0e8, 1.0e8
        x2, force = 10000.0, 1.0
    else:
        unit, E, A, J, I = "N, M", 2.0e11, 0.01, 2.0e-4, 1.0e-4
        x2, force = 10.0, 1000.0
    lines = [
        "*VERSION", "8.8.5", "*UNIT", unit, "*STRUCTYPE",
        "0, 0, 9.806, 0, NO, NO", "*MATERIAL",
        f"1, USER, MAT1, 0, 0, 0, 0, NO, 0, 2, {E!r}, 0.3, 1e-5, 0, 0",
        "*SECTION", "1, VALUE, SEC1, CC, 0, 0, 0, 0, 0, 0",
        f"{A!r}, {A!r}, {A!r}, {J!r}, {I!r}, {I!r}",
        "0, 0, 0, 0, 0, 0, 0, 0, 0, 0",
        "*NODE", "1, 0, 0, 0", f"2, {x2!r}, 0, 0",
        "*ELEMENT", f"1, {etype}, 1, 1, 1, 2, 0, 0, 0",
        "*CONSTRAINT", "1, 111111,",
    ]
    if include_offset:
        txt = offset_lines if offset_lines is not None else DEFAULT_OFFSET
        lines += ["*OFFSET"] + txt.splitlines()
    if release_lines is not None:
        lines += ["*FRAME-RLS"] + release_lines.splitlines()
    lines += [
        "*STLDCASE", "DL, D, 恒载", "*USE-STLD, DL",
        "*CONLOAD", f"2, 0, 0, {-force!r}, 0, 0, 0,", "*ENDDATA",
    ]
    return "\n".join(lines) + "\n"


def _beam(model):
    kinds = {t.id: t.kind for t in model.etypes}
    return next(e for e in model.elements if kinds.get(e.etype) == "BEAM")


def group_offline() -> None:
    print("[1] MCT *OFFSET GLOBAL/ELEMENT 解析、节点/CE 与负例（离线）")
    imp = mct_io.read_mct_text(_offset_mct())
    errs, _ = validate_model_3d(imp.model)
    node_by_id = {n.id: n for n in imp.model.nodes}
    beam = _beam(imp.model)
    check("ELEMENT RGDi=2 建偏移节点 x=2、梁改接 (3→2) 并生成 6 条刚体 CE",
          imp.ok and len(imp.model.nodes) == 3
          and math.isclose(node_by_id[3].x, 2.0, abs_tol=1e-12)
          and (beam.n1, beam.n2) == (3, 2) and len(imp.model.ces) == 6
          and not errs and not any("OFFSET" in x for x in imp.losses),
          f"nodes={[(n.id,n.x) for n in imp.model.nodes]} beam=({beam.n1},{beam.n2}) ces={len(imp.model.ces)} errs={errs[:1]}")

    imp_g = mct_io.read_mct_text(_offset_mct(
        offset_lines="1, GLOBAL, 2, 0, 0, 0, 0, 0, GRP"))
    bg = _beam(imp_g.model)
    check("GLOBAL (2,0,0) 与 ELEMENT RGDi=2 等价：节点 x=2、梁 (3→2)、6 CE",
          imp_g.ok and len(imp_g.model.nodes) == 3
          and math.isclose({n.id: n.x for n in imp_g.model.nodes}[3], 2.0,
                           abs_tol=1e-12)
          and (bg.n1, bg.n2) == (3, 2) and len(imp_g.model.ces) == 6)

    imp_both = mct_io.read_mct_text(_offset_mct(
        offset_lines="1, ELEMENT, 1, 2, GRP"))
    bb = _beam(imp_both.model)
    nb = {n.id: n for n in imp_both.model.nodes}
    check("ELEMENT 两端偏移 RGDi=1/RGDj=2：新端 x=1/x=8、梁长 7、12 条 CE",
          imp_both.ok and (bb.n1, bb.n2) == (3, 4)
          and math.isclose(nb[3].x, 1.0, abs_tol=1e-12)
          and math.isclose(nb[4].x, 8.0, abs_tol=1e-12)
          and math.isclose(abs(nb[4].x - nb[3].x), 7.0, abs_tol=1e-12)
          and len(imp_both.model.ces) == 12)

    imp_mm = mct_io.read_mct_text(_offset_mct(
        mm=True, offset_lines="1, ELEMENT, 2000, 0, GRP"))
    bm = _beam(imp_mm.model)
    nmm = {n.id: n for n in imp_mm.model.nodes}
    check("KN,MM 的 RGDi=2000 换算为 2 m 偏移节点",
          imp_mm.ok and math.isclose(nmm[3].x, 2.0, abs_tol=1e-12)
          and (bm.n1, bm.n2) == (3, 2) and len(imp_mm.model.ces) == 6)

    check("*OFFSET 可与 *FRAME-RLS 共存（刚域 CE 与端部释放同时保留）",
          _parse_coexist())

    bad = [
        ("TRUSS", "1, ELEMENT, 2, 0, GRP"),
        ("BEAM", "1, ELEMENT, -1, 0, GRP"),
        ("BEAM", "1, ELEMENT, 10, 0, GRP"),
        ("BEAM", "99, ELEMENT, 2, 0, GRP"),
        ("BEAM", "1, FOO, 2, 0, 0, 0, 0, 0, GRP"),
        ("BEAM", "1, ELEMENT, 2, 0, GRP\n1, ELEMENT, 3, 0, GRP"),
        ("BEAM", "1, ELEMENT, 1, 2, GRP"),  # 与默认重复会由下一项单独验
    ]
    rejected = True
    for et, line in bad[:-1]:
        x = mct_io.read_mct_text(_offset_mct(etype=et, offset_lines=line))
        rejected = rejected and (not x.ok) and any("OFFSET" in e for e in x.errors)
    conflict = mct_io.read_mct_text(_offset_mct(
        offset_lines="1, ELEMENT, 2, 0, GRP\n1, ELEMENT, 3, 0, GRP"))
    rejected = rejected and not conflict.ok and any("OFFSET" in e for e in conflict.errors)
    check("TRUSS/负偏移/超长/未知单元/坏类型/冲突重复均显式拒绝", rejected)

    imp0 = mct_io.read_mct_text(_offset_mct(include_offset=False))
    imp_zero = mct_io.read_mct_text(_offset_mct(
        offset_lines="1, ELEMENT, 0, 0, GRP"))
    check("零偏移或无 *OFFSET 不新增节点/CE（默认零污染）",
          imp0.ok and imp_zero.ok
          and len(imp0.model.nodes) == len(imp_zero.model.nodes) == 2
          and not imp0.model.ces and not imp_zero.model.ces)


def _parse_coexist() -> bool:
    rel = "1, 000000, 0, 0, 0, 0, 0, 0\n   000010, 0, 0, 0, 0, 0, 0,"
    x = mct_io.read_mct_text(_offset_mct(release_lines=rel))
    return (x.ok and len(x.model.ces) == 6
            and [(r.elem, r.end_code, list(r.types)) for r in x.model.releases]
            == [(1, "J", ["MY"])])


def group_real_kernel() -> None:
    print("\n[2] 真实 FEM-Eigen 3D：偏移梁端刚域闭式解（无内核时 SKIP）")
    try:
        from fem_eigen_3d import fem_eigen_3d_available
        from solver_3d import solve
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实 OFFSET（{exc}）")
        return
    if not fem_eigen_3d_available():
        print("  SKIP 真实 OFFSET（缺 example_3d_grillage.exe）")
        return
    imp_e = mct_io.read_mct_text(_offset_mct())
    imp_g = mct_io.read_mct_text(_offset_mct(
        offset_lines="1, GLOBAL, 2, 0, 0, 0, 0, 0, GRP"))
    with tempfile.TemporaryDirectory(prefix="bs_mct_offset_") as td:
        re = solve(imp_e.solve_model(), out_dir=Path(td) / "element")
        rg = solve(imp_g.solve_model(), out_dir=Path(td) / "global")
        want = -1000.0 * 8.0 ** 3 / (3.0 * 2.0e11 * 1.0e-4)
        ue = re.final_disp.get((2, 3), math.nan)
        ug = rg.final_disp.get((2, 3), math.nan)
        check("ELEMENT/GLOBAL 偏移真跑挠度均命中 -P(L-2)³/(3EI)",
              math.isclose(ue, want, rel_tol=2e-5, abs_tol=1e-8)
              and math.isclose(ug, want, rel_tol=2e-5, abs_tol=1e-8),
              f"element={ue:.8g} global={ug:.8g} want={want:.8g}")
        my_j = re.final_beam.get((1, "j"), {}).get("My", math.nan)
        my_i = re.final_beam.get((1, "i"), {}).get("My", math.nan)
        check("偏移刚域后梁自由端 My≈0、固定端 My=8000 N·m",
              abs(my_j) < 1e-3 and math.isclose(my_i, 8000.0, rel_tol=2e-5, abs_tol=1.0),
              f"i={my_i:.6g} j={my_j:.3e}")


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
