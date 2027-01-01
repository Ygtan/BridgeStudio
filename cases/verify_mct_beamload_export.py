#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 106 批：MCT `*BEAMLOAD` 导出与阶段分布荷载/卸荷汇总守卫。

覆盖：
1. 顶层 `ModelSpec3D.elem_loads`（含元素区间、梯形 q1/q2、全局/局部方向）
   汇总为 canonical `loads.element_loads` → MCT `*BEAMLOAD UNILOAD`；
2. 逐阶段 `Stage3D.elem_loads` 按增量累加，`StageUnload3D.elems` 先清除累计
   分布荷载；`StageUnload3D` 节点/自由度同步清除累计节点力后再加本阶段荷载；
3. 导出静态 MCT 重读后静力解与原模型一致（无释放梁）；
4. 非 BEAM 分布荷载、阶段重力/自重以及 ANSYS/Abaqus 未导出的边界显式告警；
5. 默认无单元分布荷载时零污染。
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
    Boundary3D, ElemLoad3D, Element3D, ElemTypeDef3D, Material3D,
    ModelSpec3D, NodalLoad3D, Node3D, RealConst3D, Stage3D,
    StageElemLoad3D, StageGravity3D, StageSelfWeight3D, StageUnload3D,
    Release3D,
)

CHECKS: list[tuple[str, bool, str]] = []
E, A, IY, IZ, J, L = 2.0e11, 0.01, 1.0e-4, 1.0e-4, 2.0e-4, 4.0


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  [{detail}]" if detail else ""))


def near(a: float, b: float, rel: float = 1e-8, abs_: float = 1e-10) -> bool:
    return abs(a - b) <= max(abs_, rel * max(abs(a), abs(b)))


def _beam_model(*, direction: str = "GZ", with_load: bool = True) -> ModelSpec3D:
    loads = ([ElemLoad3D(e_from=1, e_to=2, dir=direction,
                         q1=-1000.0, q2=-2000.0)]
             if with_load else [])
    return ModelSpec3D(
        title="mct_beamload",
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=2, y=0, z=0),
               Node3D(id=3, x=4, y=0, z=0)],
        materials=[Material3D(id=1, E=E, dens=0.0)],
        reals=[RealConst3D(id=1, A=A, IY=IY, IZ=IZ, J=J, G=E / 2.6)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=1, n1=2, n2=3)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
        elem_loads=loads,
    )


def _staged_unload_model() -> ModelSpec3D:
    m = _beam_model(with_load=False)
    m.stages = [
        Stage3D(
            id=1, activate=[1, 2],
            loads=[NodalLoad3D(node=3, dof=3, value=-1000.0)],
            elem_loads=[StageElemLoad3D(elems=[1, 2], dir="GZ",
                                        q1=-1000.0, q2=-2000.0)],
        ),
        Stage3D(
            id=2,
            unloads=[StageUnload3D(node=3, dofs=(3, 3)),
                     StageUnload3D(elems=[2])],
            loads=[NodalLoad3D(node=3, dof=3, value=-300.0)],
            elem_loads=[StageElemLoad3D(elems=[1], dir="GZ",
                                        q1=-500.0, q2=-500.0)],
        ),
    ]
    return m


def _stage_gravity_model() -> ModelSpec3D:
    m = _beam_model(with_load=False)
    m.stages = [Stage3D(
        id=1, activate=[1, 2],
        gravity=StageGravity3D(gz=-9.806),
        self_weights=[StageSelfWeight3D(elems=None, rule="RHO", value=2500.0)],
    )]
    return m


def _truss_load_model() -> ModelSpec3D:
    return ModelSpec3D(
        title="truss_dist_load",
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=4, y=0, z=0)],
        materials=[Material3D(id=1, E=E, dens=0.0)],
        reals=[RealConst3D(id=1, A=A, IY=IY, IZ=IZ, J=J, G=E / 2.6)],
        etypes=[ElemTypeDef3D(id=1, kind="TRUSS", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 3))],
        stages=[Stage3D(
            id=1, activate=[1],
            elem_loads=[StageElemLoad3D(elems=[1], dir="GX",
                                        q1=-100.0, q2=-100.0)])],
    )


def _max_beam_diff(a, b) -> float:
    keys = set(a.final_beam) & set(b.final_beam)
    return max((abs(a.final_beam[k].get(c, 0.0) - b.final_beam[k].get(c, 0.0))
                for k in keys for c in ("N", "Vy", "Vz", "T", "My", "Mz")),
               default=float("inf"))


def _max_disp_diff(a, b) -> float:
    keys = set(a.final_disp) & set(b.final_disp)
    return max((abs(a.final_disp[k] - b.final_disp[k]) for k in keys),
               default=float("inf"))


def _trapezoid_two_element_tip(q1: float, q2: float) -> float:
    """2000×2 两单元各自 q1→q2 时悬臂端挠度（虚功积分，与内核分段语义一致）。"""
    EI = E * IY

    def i0(x: float) -> float:
        return L * x ** 3 - x ** 4 / 4.0

    def i1(a: float, x: float) -> float:
        return (3.0 * L * x ** 4 / 4.0 - x ** 5 / 5.0
                - L * a * x ** 3 + a * x ** 4 / 4.0)

    ans = 0.0
    for a, b in ((0.0, 2.0), (2.0, 4.0)):
        ans += (q1 * (i0(b) - i0(a))
                + ((q2 - q1) / (b - a)) * (i1(a, b) - i1(a, a))) / (6.0 * EI)
    return ans


def group_offline() -> None:
    print("[1] 顶层 ElemLoad3D → canonical → MCT *BEAMLOAD（离线）")
    with tempfile.TemporaryDirectory(prefix="bs_mct_bld_") as td:
        tmp = Path(td)
        m = _beam_model(direction="GZ")
        cv, warns = EF.to_canonical(m)
        want_els = [
            {"elem": 1, "dir": "GZ", "q1": -1000.0, "q2": -2000.0},
            {"elem": 2, "dir": "GZ", "q1": -1000.0, "q2": -2000.0},
        ]
        check("元素区间 1-2 + 梯形 q1/q2 展开为 2 条 canonical 单元荷载",
              cv["loads"]["element_loads"] == want_els
              and not any("没有节点力可选" in w and "纯结构" in w for w in warns),
              str(cv["loads"]["element_loads"]))

        p = tmp / "beamload.mct"
        w = mct_io.write_mct(m, p)
        txt = p.read_text(encoding="utf-8")
        bl = [ln for ln in txt.splitlines() if ", BEAM, UNILOAD, GZ," in ln]
        check("write_mct 写 LOAD-GROUP/STLDCASE/USE-STLD 与两条 *BEAMLOAD（含 q1/q2）",
              "*LOAD-GROUP\nDL\n" in txt and "*STLDCASE" in txt and "*USE-STLD, DL" in txt
              and txt.count("*BEAMLOAD") == 1 and len(bl) == 2
              and all("0, -1000, 1, -2000," in ln and ln.rstrip().endswith("NO,")
                      for ln in bl)
              and any("*BEAMLOAD" in x for x in w),
              f"lines={len(bl)} warns={w[:2]}")

        p2 = tmp / "canonical.mct"
        EF.write_midas_file(cv, str(p2))
        t2 = p2.read_text(encoding="utf-8")
        check("write_midas_file(canonical) 同样写 *BEAMLOAD",
              sum(1 for ln in t2.splitlines() if ", BEAM, UNILOAD, GZ," in ln) == 2)

        back = mct_io.read_mct_text(txt)
        check("写出 MCT 可回读且不再把 BEAMLOAD 列 losses/未识别",
              back.ok and not back.model.elem_loads and back.model.stages
              and not any("BEAMLOAD" in x for x in back.losses),
              f"errs={back.errors[:1]} losses={back.losses[:1]}")

        ly_cv, _ = EF.to_canonical(_beam_model(direction="LY"))
        check("局部方向 LY 原样进入 canonical element_loads",
              all(x["dir"] == "LY" for x in ly_cv["loads"]["element_loads"]),
              str(ly_cv["loads"]["element_loads"]))
        ply = tmp / "ly.mct"
        mct_io.write_mct(_beam_model(direction="LY"), ply)
        check("局部方向 LY 原样写 *BEAMLOAD",
              sum(1 for ln in ply.read_text(encoding="utf-8").splitlines()
                  if ", BEAM, UNILOAD, LY," in ln) == 2)

        print("\n[2] 阶段分布荷载/卸荷 + 节点卸荷汇总到静态导出")
        sm = _staged_unload_model()
        scv, sw = EF.to_canonical(sm)
        check("阶段2先卸节点/单元再加载：最终 CLOAD=-300，el1=-1500/-2500，el2清除",
              len(scv["loads"]["cloads"]) == 1
              and scv["loads"]["cloads"][0]["value"] == -300.0
              and scv["loads"]["element_loads"] == [
                  {"elem": 1, "dir": "GZ", "q1": -1500.0, "q2": -2500.0}]
              and any("施工阶段" in x and "合并" in x for x in sw),
              f"cl={scv['loads']['cloads']} el={scv['loads']['element_loads']}")
        ps = tmp / "staged_net.mct"
        mct_io.write_mct(sm, ps)
        st = ps.read_text(encoding="utf-8")
        con = [ln for ln in st.splitlines()
               if ln.startswith("3, 0, 0, -300,")]
        bls = [ln for ln in st.splitlines() if ", BEAM, UNILOAD, GZ," in ln]
        check("静态 MCT 写净 CLOAD=-300 与唯一 el1 BEAMLOAD(-1500/-2500)",
              len(con) == 1 and len(bls) == 1
              and "0, -1500, 1, -2500," in bls[0]
              and not any(ln.startswith("2, BEAM, UNILOAD") for ln in st.splitlines()),
              f"con={con} bl={bls}")

        print("\n[3] 不支持边界与零污染")
        gcv, gw = EF.to_canonical(_stage_gravity_model())
        check("阶段重力/自重不静默丢失：显式 warning 且 element_loads 为空",
              gcv["loads"]["element_loads"] == []
              and any("STAGE_GRAVITY" in x and "STAGE_SELF_WEIGHT" in x for x in gw),
              str(gw))
        pg = tmp / "gravity_stage.mct"
        mct_io.write_mct(_stage_gravity_model(), pg)
        check("write_mct 返回阶段重力/自重未折算 warning，且不写伪 BEAMLOAD",
              "*BEAMLOAD" not in pg.read_text(encoding="utf-8")
              and any("STAGE_GRAVITY" in x and "STAGE_SELF_WEIGHT" in x
                      for x in mct_io.write_mct(_stage_gravity_model(), tmp / "g2.mct")))

        tcv, tw = EF.to_canonical(_truss_load_model())
        pt = tmp / "truss_load.mct"
        wt = mct_io.write_mct(_truss_load_model(), pt)
        check("TRUSS 上的阶段分布荷载显式拒绝导出为 *BEAMLOAD",
              tcv["loads"]["element_loads"] == []
              and "*BEAMLOAD" not in pt.read_text(encoding="utf-8")
              and any("非 BEAM" in x and "TRUSS" in x for x in tw),
              f"warns={tw}")

        plain_cv, _ = EF.to_canonical(_beam_model(with_load=False))
        pp = tmp / "plain.mct"
        mct_io.write_mct(_beam_model(with_load=False), pp)
        check("无单元分布荷载：canonical 空表且 MCT 不写 *BEAMLOAD（零污染）",
              plain_cv["loads"]["element_loads"] == []
              and "*BEAMLOAD" not in pp.read_text(encoding="utf-8"))

        out = EF.export_all(m, str(tmp / "all"), stem="bl")
        ans = Path(out["paths"]["ansys"]).read_text(encoding="utf-8")
        abq = Path(out["paths"]["abaqus"]).read_text(encoding="utf-8")
        check("ANSYS/Abaqus 不生成分布单元荷载，文件与 export_all warnings 明示",
              "distributed element load" in ans and "*BEAMLOAD" in ans
              and "distributed element load" in abq and "*BEAMLOAD" in abq
              and any("*BEAMLOAD" in x and "ANSYS/Abaqus" in x
                      for x in out["warnings"]),
              str([x for x in out["warnings"] if "BEAMLOAD" in x][:2]))


def group_real_kernel() -> None:
    print("\n[4] 真实 FEM-Eigen 3D：BEAMLOAD/阶段卸荷导出往返（无内核时 SKIP）")
    try:
        from fem_eigen_3d import fem_eigen_3d_available
        from solver_3d import solve
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实 BEAMLOAD 往返（{exc}）")
        return
    if not fem_eigen_3d_available():
        print("  SKIP 真实 BEAMLOAD 往返（缺 example_3d_grillage.exe）")
        return

    want_gz = _trapezoid_two_element_tip(-1000.0, -2000.0)
    with tempfile.TemporaryDirectory(prefix="bs_mct_bld_real_") as td:
        tmp = Path(td)
        for direction, dof, want in (("GZ", 3, want_gz), ("LY", 2, want_gz)):
            m = _beam_model(direction=direction)
            p = tmp / f"{direction}.mct"
            mct_io.write_mct(m, p)
            mr_imp = mct_io.read_mct_text(p.read_text(encoding="utf-8"))
            mr = mr_imp.model
            r0 = solve(m, out_dir=tmp / f"o_{direction}")
            r1 = solve(mr_imp.solve_model(), out_dir=tmp / f"r_{direction}")
            u0 = r0.final_disp.get((3, dof), math.nan)
            u1 = r1.final_disp.get((3, dof), math.nan)
            check(f"{direction} 梯形分布荷载：原模型/往返静力位移一致且命中闭式解",
                  near(u0, want, 2e-5, 1e-8) and near(u1, want, 2e-5, 1e-8)
                  and _max_disp_diff(r0, r1) < 1e-8
                  and _max_beam_diff(r0, r1) < 1e-3,
                  f"u0={u0:.9g} u1={u1:.9g} want={want:.9g}")

        mrel = _beam_model(direction="GZ")
        mrel.releases = [Release3D(elem=2, end="J", types=["MY"])]
        prel = tmp / "released.mct"
        mct_io.write_mct(mrel, prel)
        mrel_r_imp = mct_io.read_mct_text(prel.read_text(encoding="utf-8"))
        mrel_r = mrel_r_imp.model
        rr0 = solve(mrel, out_dir=tmp / "rel_o")
        rr1 = solve(mrel_r_imp.solve_model(), out_dir=tmp / "rel_r")
        check("带 MY 释放梁的 BEAMLOAD：原生 StageElemLoad3D 回读位移与六分量一致",
              mrel_r.releases == mrel.releases
              and _max_disp_diff(rr0, rr1) < 1e-8
              and _max_beam_diff(rr0, rr1) < 1e-3,
              f"disp_diff={_max_disp_diff(rr0, rr1):.3g} "
              f"beam_diff={_max_beam_diff(rr0, rr1):.3g}")

        sm = _staged_unload_model()
        ps = tmp / "staged.mct"
        mct_io.write_mct(sm, ps)
        sr_imp = mct_io.read_mct_text(ps.read_text(encoding="utf-8"))
        sr = sr_imp.model
        s0 = solve(sm, out_dir=tmp / "so")
        s1 = solve(sr_imp.solve_model(), out_dir=tmp / "sr")
        check("阶段分布荷载累加/卸荷后：原阶段模型与静态 MCT 往返位移一致",
              _max_disp_diff(s0, s1) < 1e-8,
              f"disp_diff={_max_disp_diff(s0, s1):.3g}")
        check("阶段分布荷载累加/卸荷后：原阶段模型与静态 MCT 往返六分量一致",
              _max_beam_diff(s0, s1) < 1e-3,
              f"beam_diff={_max_beam_diff(s0, s1):.3g}")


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
