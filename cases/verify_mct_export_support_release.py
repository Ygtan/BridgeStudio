#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 103 批：MCT 导出 *SPRING / *FRAME-RLS 与 canonical 弹性支承分离守卫。

修复此前 to_canonical 把 Boundary3D(k>0) 混入硬约束、MCT 误写成 *CONSTRAINT
且 releases/elastic supports 无导出的缺陷。覆盖：
1. canonical 分离 boundary_conditions / spring_boundaries / releases；
2. 通用 write_mct 与 write_midas_file(canonical) 均可写出并回读 *SPRING、*FRAME-RLS；
3. export_all 对 ANSYS/Abaqus 不发散为硬约束，并在文件与 warnings 明示边界；
4. 非零弹簧基准位移不与零基准 *SPRING 混淆、无相关项零污染；
5. 有 FEM 内核时原模型与 MCT 往返模型数值一致并命中闭式解。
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

import export_formats as EF  # noqa: E402
import mct_io  # noqa: E402
from model_spec_3d import (  # noqa: E402
    Boundary3D, Element3D, ElemTypeDef3D, Material3D, ModelSpec3D,
    NodalLoad3D, Node3D, RealConst3D, Release3D, validate_model_3d,
)

CHECKS: list[tuple[str, bool, str]] = []
E, I, L, K_SPRING, P = 2.0e11, 1.0e-4, 10.0, 6.0e4, -1000.0


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  [{detail}]" if detail else ""))


def _model(*, base_value: float = 0.0, with_spring: bool = True,
           with_release: bool = True) -> ModelSpec3D:
    boundaries = [Boundary3D(node=1, dofs=(1, 6))]
    if with_spring:
        boundaries.append(Boundary3D(
            node=2, dofs=(3, 3), k=K_SPRING, value=base_value))
    return ModelSpec3D(
        title="mct_export_support_release",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=L, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=E, dens=0.0)],
        reals=[RealConst3D(id=1, A=0.01, IY=1.0e-4, IZ=1.0e-4,
                           J=2.0e-4, G=E / 2.6)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=boundaries,
        releases=([Release3D(elem=1, end="J", types=["MY"])]
                  if with_release else []),
        loads=[NodalLoad3D(node=2, dof=3, value=P)],
    )


def _springs(model) -> list[tuple[int, int, int, float]]:
    return [(b.node, b.dofs[0], b.dofs[1], b.k)
            for b in model.boundaries if b.k > 0]


def _rels(model) -> list[tuple[int, str, list[str]]]:
    return [(r.elem, r.end_code, list(r.types)) for r in model.releases]


def group_offline() -> None:
    print("[1] canonical 分离与 MCT *SPRING/*FRAME-RLS 往返（离线）")
    m = _model()
    canonical, warns = EF.to_canonical(m)
    bc_nodes = {b["node_id"] for b in canonical["boundary_conditions"]}
    sp = canonical.get("spring_boundaries") or []
    rl = canonical.get("releases") or []
    check("canonical 将弹性支承与释放独立保存，硬约束不含节点 2 弹簧",
          bc_nodes == {1} and len(sp) == 1
          and sp[0]["node_id"] == 2 and sp[0]["dofs"] == [3]
          and math.isclose(sp[0]["stiffness"], K_SPRING)
          and rl == [{"elem": 1, "end": "J", "types": ["MY"]}]
          and not any("无法导出" in w and "弹性支承" in w for w in warns),
          f"bc={bc_nodes} sp={sp} rl={rl}")

    with tempfile.TemporaryDirectory(prefix="bs_mct_exp_") as td:
        p = Path(td) / "model.mct"
        w1 = mct_io.write_mct(m, p)
        txt = p.read_text(encoding="utf-8")
        imp = mct_io.read_mct_text(txt)
        check("write_mct 写出 *SPRING/LINEAR 与两行 *FRAME-RLS，并能原样回读",
              "*SPRING" in txt and "*FRAME-RLS" in txt
              and imp.ok and _springs(imp.model) == [
                  (2, 3, 3, K_SPRING)]
              and _rels(imp.model) == [(1, "J", ["MY"])]
              and not any("FRAME-RLS" in x for x in imp.losses)
              and not any("SPRING" in x for x in imp.losses),
              f"writes={len(w1)} errs={imp.errors[:1]}")

        p2 = Path(td) / "canonical.mct"
        EF.write_midas_file(canonical, str(p2))
        imp2 = mct_io.read_mct_text(p2.read_text(encoding="utf-8"))
        check("write_midas_file(canonical) 同样写出并可回读弹簧/释放",
              imp2.ok and _springs(imp2.model) == [(2, 3, 3, K_SPRING)]
              and _rels(imp2.model) == [(1, "J", ["MY"])],
              f"errs={imp2.errors[:1]}")

        out = EF.export_all(m, str(Path(td) / "all"), stem="m")
        ans = Path(out["paths"]["ansys"]).read_text(encoding="utf-8")
        abq = Path(out["paths"]["abaqus"]).read_text(encoding="utf-8")
        check("export_all 明确告警，ANSYS/Abaqus 不再把弹簧误写成硬约束",
              any("弹性支承" in w and "MCT" in w for w in out["warnings"])
              and any("梁端释放" in w and "MCT" in w for w in out["warnings"])
              and "WARNING" in ans and "WARNING" in abq
              and "D,2,3" not in ans,
              f"warns={len(out['warnings'])}")

        mb = _model(base_value=0.01)
        cb, wb = EF.to_canonical(mb)
        pb = Path(td) / "base.mct"
        mct_io.write_mct(mb, pb)
        tb = pb.read_text(encoding="utf-8")
        check("非零基准位移弹簧不被误导出为 *SPRING（warning 明示未导出）",
              not (cb.get("spring_boundaries") or [])
              and "*SPRING" not in tb
              and any("非零基准位移" in w for w in wb),
              str([w for w in wb if "非零" in w][:1]))

        m0 = _model(with_spring=False, with_release=False)
        p0 = Path(td) / "plain.mct"
        mct_io.write_mct(m0, p0)
        t0 = p0.read_text(encoding="utf-8")
        check("无弹簧/无释放模型不写 *SPRING/*FRAME-RLS（默认零污染）",
              "*SPRING" not in t0 and "*FRAME-RLS" not in t0)


def group_real_kernel() -> None:
    print("\n[2] 真实 FEM-Eigen 3D：MCT 往返数值与弹簧-悬臂闭式解（无内核时 SKIP）")
    try:
        from fem_eigen_3d import fem_eigen_3d_available
        from solver_3d import solve
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实导出往返（{exc}）")
        return
    if not fem_eigen_3d_available():
        print("  SKIP 真实导出往返（缺 example_3d_grillage.exe）")
        return
    m = _model()
    base_valid = validate_model_3d(m)[0] == []
    with tempfile.TemporaryDirectory(prefix="bs_mct_exp_real_") as td:
        p = Path(td) / "round.mct"
        mct_io.write_mct(m, p)
        imp = mct_io.read_mct_text(p.read_text(encoding="utf-8"))
        r_orig = solve(m, out_dir=Path(td) / "orig")
        r_round = solve(imp.solve_model(), out_dir=Path(td) / "round")
        kb = 3.0 * E * I / (L ** 3)
        u_want = P / (kb + K_SPRING)
        u0 = r_orig.final_disp.get((2, 3), math.nan)
        u1 = r_round.final_disp.get((2, 3), math.nan)
        check("弹簧+梁并联闭式挠度 P/(3EI/L³+k) 命中",
              base_valid and math.isclose(u0, u_want, rel_tol=1e-5, abs_tol=1e-9),
              f"u={u0:.8g} want={u_want:.8g}")
        same_disp = all(abs(r_orig.final_disp.get(k, 0.0)
                            - r_round.final_disp.get(k, 0.0)) < 1e-8
                        for k in set(r_orig.final_disp) & set(r_round.final_disp))
        same_beam = all(
            abs(r_orig.final_beam.get(k, {}).get(c, 0.0)
                - r_round.final_beam.get(k, {}).get(c, 0.0)) < 1e-3
            for k in set(r_orig.final_beam) & set(r_round.final_beam)
            for c in ("N", "Vy", "Vz", "T", "My", "Mz"))
        check("原模型与 MCT 导出→回读模型成桥位移/六分量一致",
              same_disp and same_beam and abs(u1 - u0) < 1e-8,
              f"u0={u0:.8g} u1={u1:.8g}")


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
