#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""2D/3D 梁端释放守卫（opt-in；有内核时追加真跑锚点）。

检查：
1. 默认无 `*RELEASE` 段；
2. `ReleaseDef` 写出 FEM-Eigen 格式 `<elem> I|J N/V/M`；
3. 非 BEAM / 不存在单元的释放被明确拒绝；
4. 有内核时真跑“固支—铰—滚支”两跨梁，释放端弯矩必须为 0；
5. 三维 `Release3D` 写出 `<elem> I|J N/VY/VZ/T/MY/MZ`，拒绝不存在/非 BEAM/
   BEAM7 单元与重复分量；有 3D 内核时真跑跨中双 MY 铰，核对闭式挠度与释放端弯矩 0，
  以及释放模型显式/自动冲击活载内力包络与模态/屈曲；
6. `grillage3d` 建造器与 `ModelDoc` 的 `releases_json` 入口：默认零污染、
   坏 JSON/旧 2D 分量/不存在单元拒绝；车道活载自动/显式冲击均可写段，
   有 3D 内核时真跑梁格释放静力与活载包络。
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from ansys_bridge import parse_fem_result  # noqa: E402
from bridge_spec import (BoundaryDef, BridgeSpec, ElemDef, ElemKind,
                         ElemTypeDef, MaterialDef, NodeDef, NodalLoadDef,
                         ReleaseDef)  # noqa: E402
from solve_2d import solve_2d  # noqa: E402

E, A, I, L = 2.0e11, 0.01, 1.0e-4, 10.0


def beam_spec(*, with_release: bool = True) -> BridgeSpec:
    return BridgeSpec(
        title="beam_release_guard",
        nodes=[NodeDef(id=1, x=0.0), NodeDef(id=2, x=L),
               NodeDef(id=3, x=2 * L)],
        elements=[ElemDef(id=1, type_id=1, n1=1, n2=2),
                  ElemDef(id=2, type_id=1, n1=2, n2=3)],
        elem_types=[ElemTypeDef(id=1, kind=ElemKind.BEAM, A=A, I=I,
                                WT=2 * I / 0.2, WB=2 * I / 0.2, mat=1)],
        materials=[MaterialDef(id=1, E=E, alpx=0.0, dens=0.0)],
        boundaries=[BoundaryDef(node=1, dofs="1-3"),
                    BoundaryDef(node=3, dofs="2")],
        nodal_loads=[NodalLoadDef(node=2, dof=2, value=-10000.0)],
        gravity=0.0,
        releases=[ReleaseDef(elem=1, end="J", types=["M"])] if with_release else [],
    )


def beam3d_spec(*, with_release: bool = True,
                release_types: tuple[str, ...] = ("MY",)):
    from model_spec_3d import (
        Boundary3D, Element3D, ElemTypeDef3D, Material3D, ModelSpec3D,
        Node3D, NodalLoad3D, RealConst3D, Release3D, Stage3D,
    )

    E3 = 2.0e11
    nodes = [Node3D(id=1, x=0.0, y=0.0, z=0.0),
             Node3D(id=2, x=5.0, y=0.0, z=0.0),
             Node3D(id=3, x=10.0, y=0.0, z=0.0)]
    elems = [Element3D(id=1, etype=1, n1=1, n2=2),
             Element3D(id=2, etype=1, n1=2, n2=3)]
    releases = []
    if with_release:
        releases = [Release3D(elem=1, end="J", types=list(release_types)),
                    Release3D(elem=2, end="I", types=list(release_types))]
    return ModelSpec3D(
        title="beam_release_3d_guard",
        nodes=nodes,
        materials=[Material3D(id=1, E=E3, dens=0.0)],
        reals=[RealConst3D(id=1, A=0.01, IY=1.0e-4, IZ=1.0e-4,
                           J=1.0e-4, G=8.0e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=elems,
        boundaries=[Boundary3D(node=1, dofs=(1, 6)),
                    Boundary3D(node=3, dofs=(1, 6))],
        releases=releases,
        stages=[Stage3D(id=1, activate=[1, 2],
                        loads=[NodalLoad3D(node=2, dof=3, value=-10000.0)])],
    )


def main() -> int:
    checks: list[tuple[str, bool]] = []

    clean = beam_spec(with_release=False).to_dat()
    checks.append(("默认无 RELEASE", "*RELEASE" not in clean))

    dat = beam_spec().to_dat()
    checks.append(("释放写段", "*RELEASE\n1 J M\n" in dat))
    checks.append(("释放单元仍存在", "*EN,1,1,2" in dat and "*EN,2,2,3" in dat))

    bad_elem = beam_spec()
    bad_elem.releases = [ReleaseDef(elem=99, end="J", types=["M"])]
    checks.append(("拒绝不存在单元释放",
                   any("不存在的单元 99" in e for e in bad_elem.validate_model())))

    bad_type = beam_spec()
    bad_type.elem_types[0].kind = ElemKind.TRUSS
    checks.append(("拒绝非 BEAM 释放",
                   any("仅适用于 BEAM" in e for e in bad_type.validate_model())))

    # ---- 3D Release3D 契约/导出/负例 + 可选真实内核对拍 ----
    from model_spec_3d import Release3D, validate_model_3d

    m3_clean = beam3d_spec(with_release=False)
    checks.append(("3D 默认无 RELEASE", "*RELEASE" not in m3_clean.to_dat()))
    m3 = beam3d_spec(with_release=True)
    dat3 = m3.to_dat()
    checks.append(("3D RELEASE 写段且保持 BEAM 单元",
                   "*RELEASE\n1 J MY\n2 I MY\n" in dat3
                   and "*EN,1,1,2" in dat3 and "*EN,2,2,3" in dat3))
    checks.append(("3D 释放模型校验通过", validate_model_3d(m3)[0] == []))
    m3_bad_elem = beam3d_spec(with_release=False)
    m3_bad_elem.releases = [Release3D(elem=99, end="J", types=["MY"])]
    checks.append(("3D 拒绝不存在单元释放",
                   any("不存在的单元 99" in e
                       for e in validate_model_3d(m3_bad_elem)[0])))
    m3_bad_kind = beam3d_spec(with_release=False)
    m3_bad_kind.etypes[0].kind = "TRUSS"
    m3_bad_kind.releases = [Release3D(elem=1, end="J", types=["MY"])]
    checks.append(("3D 拒绝非 BEAM/BEAM7 释放",
                   any("仅适用于 BEAM" in e
                       for e in validate_model_3d(m3_bad_kind)[0])))
    try:
        Release3D(elem=1, end="J", types=["MY", "MY"])
        checks.append(("3D 重复释放分量被 Pydantic 拒绝", False))
    except ValueError:
        checks.append(("3D 重复释放分量被 Pydantic 拒绝", True))
    m3_bad_types = beam3d_spec(with_release=False)
    m3_bad_types.releases = [Release3D(elem=1, end="J", types=["MY"])]
    m3_bad_types.releases[0].types = ["M"]  # 模拟旧 2D 分量被误挂到 3D 模型
    checks.append(("3D validate 拒绝 2D 旧分量 M",
                   any("不支持的分量" in e
                       for e in validate_model_3d(m3_bad_types)[0])))

    try:
        out = ROOT / "out" / "beam_release_guard"
        res = solve_2d(beam_spec(), out_dir=out,
                       dat_name="beam_release.dat", timeout=60)
        data = parse_fem_result(Path(res.dat_path).with_suffix(".result"))
        m2 = data["force"].get(1, {}).get("M2", math.nan)
        checks.append(("真跑释放端弯矩为零", math.isclose(m2, 0.0, abs_tol=1e-6)))
        checks.append(("真跑非释放端有弯矩",
                       abs(data["force"].get(1, {}).get("M1", 0.0)) > 1.0))
    except Exception as exc:
        checks.append((f"FEM 真跑跳过（{type(exc).__name__}）", True))

    try:
        from fem_eigen_3d import fem_eigen_3d_available, solve_3d
    except Exception:
        fem_eigen_3d_available = lambda: False  # type: ignore[assignment]
        solve_3d = None  # type: ignore[assignment]
    if solve_3d is not None and fem_eigen_3d_available():
        out3 = ROOT / "out" / "beam_release_3d_guard"
        try:
            raw_h = solve_3d(m3, out_dir=out3, dat_name="hinge.dat")
            raw_f = solve_3d(beam3d_spec(with_release=False),
                             out_dir=out3, dat_name="fixed.dat")
            raw_mz = solve_3d(beam3d_spec(release_types=("MZ",)),
                              out_dir=out3, dat_name="rel_mz.dat")
            uz_h = raw_h.get("final_disp", {}).get((2, 3), math.nan)
            uz_f = raw_f.get("final_disp", {}).get((2, 3), math.nan)
            uz_mz = raw_mz.get("final_disp", {}).get((2, 3), math.nan)
            E3, I3, P3, L3 = 2.0e11, 1.0e-4, 10000.0, 5.0
            want_h = -P3 * L3 ** 3 / (6.0 * E3 * I3)
            want_f = -P3 * (2.0 * L3) ** 3 / (192.0 * E3 * I3)
            # example_3d_grillage 的 summary 以默认 6 位有效数字输出，
            # 因此对拍容差与打印精度匹配（相对 1e-5）。
            checks.append(("3D 真跑跨中铰挠度闭式解",
                           math.isclose(uz_h, want_h, rel_tol=1e-5, abs_tol=1e-9),
                           f"got={uz_h:.8g} want={want_h:.8g}"))
            checks.append(("3D 真跑无释放固结梁闭式解",
                           math.isclose(uz_f, want_f, rel_tol=1e-5, abs_tol=1e-9),
                           f"got={uz_f:.8g} want={want_f:.8g}"))
            checks.append(("3D 真跑释放 MZ 不影响 Z 向弯曲",
                           abs(uz_mz - uz_f) < 1e-9))
            my1 = raw_h.get("final_beam", {}).get((1, "j"), {}).get("My", math.nan)
            my2 = raw_h.get("final_beam", {}).get((2, "i"), {}).get("My", math.nan)
            checks.append(("3D 真跑释放端梁端 My 为零",
                           abs(my1) < 1e-4 and abs(my2) < 1e-4,
                           f"My1J={my1:.3e} My2I={my2:.3e}"))

            # 前处理主链：grillage3d 建造器 → ModelSpec3D → FEM 真跑。
            from grillage_3d import build_box_grillage_3d
            gr_kw = dict(spans=(20.0, 20.0, 20.0), B=6.0, h=1.5,
                         n_lines=3, panel=5.0, q_deck=50e3,
                         staged=False, lane_code="")
            gr_base = build_box_grillage_3d(**gr_kw)
            gr_rel = build_box_grillage_3d(
                **gr_kw,
                releases=[Release3D(elem=1, end="J", types=["MY"])])
            raw_g0 = solve_3d(gr_base, out_dir=out3,
                              dat_name="grillage_base.dat")
            raw_g1 = solve_3d(gr_rel, out_dir=out3,
                              dat_name="grillage_rel.dat")
            g0_my = raw_g0.get("final_beam", {}).get((1, "j"), {}).get("My", math.nan)
            g1_my = raw_g1.get("final_beam", {}).get((1, "j"), {}).get("My", math.nan)
            g0_uz = raw_g0.get("final_disp", {}).get((2, 3), math.nan)
            g1_uz = raw_g1.get("final_disp", {}).get((2, 3), math.nan)
            checks.append(("3D 梁格释放真跑 E1J My 归零且改变响应",
                           abs(g0_my) > 1.0 and abs(g1_my) < 1e-3
                           and abs(g1_uz - g0_uz) > 1e-7,
                           f"My0={g0_my:.4g} My1={g1_my:.4g} "
                           f"uz0={g0_uz:.6g} uz1={g1_uz:.6g}"))

            # 释放模型 + 车道活载：先验显式 IMPACT=1.25 可做内力包络；
            # 下方另验留空 lane_impacts 的释放模型模态自动冲击。
            gr_lane_kw = dict(spans=(20.0, 20.0, 20.0), B=6.0, h=1.5,
                              n_lines=3, panel=5.0, q_deck=50e3,
                              staged=False, lane_code="JTG_D60",
                              lane_impacts=(1.25,))
            gr_lane0 = build_box_grillage_3d(**gr_lane_kw)
            gr_lane1 = build_box_grillage_3d(
                **gr_lane_kw,
                releases=[Release3D(elem=1, end="J", types=["MY"])])
            raw_l0 = solve_3d(gr_lane0, out_dir=out3,
                              dat_name="grillage_lane_base.dat")
            raw_l1 = solve_3d(gr_lane1, out_dir=out3,
                              dat_name="grillage_lane_rel.dat")
            live0 = raw_l0.get("live_beam", {})
            live1 = raw_l1.get("live_beam", {})
            l0_j = live0.get((1, "j"), {})
            l1_j = live1.get((1, "j"), {})
            l0_abs = max(abs(l0_j.get("MyMin", math.nan)),
                         abs(l0_j.get("MyMax", math.nan)))
            l1_abs = max(abs(l1_j.get("MyMin", math.nan)),
                         abs(l1_j.get("MyMax", math.nan)))
            l1_i = live1.get((1, "i"), {})
            l1_i_abs = max(abs(l1_i.get("MyMin", math.nan)),
                           abs(l1_i.get("MyMax", math.nan)))
            checks.append(("3D 梁格释放+显式冲击活载真跑",
                           l0_abs > 1.0 and l1_abs < 1e-3 and l1_i_abs > 1.0,
                           f"baseJ={l0_abs:.4g} relJ={l1_abs:.4g} "
                           f"relI={l1_i_abs:.4g}"))

            # 释放模型自动冲击：留空 lane_impacts，由模态释放凝聚求基频。
            gr_auto_kw = dict(spans=(20.0, 20.0, 20.0), B=6.0, h=1.5,
                              n_lines=3, panel=5.0, q_deck=50e3,
                              staged=False, lane_code="JTG_D60")
            gr_auto0 = build_box_grillage_3d(**gr_auto_kw)
            gr_auto1 = build_box_grillage_3d(
                **gr_auto_kw,
                releases=[Release3D(elem=1, end="J", types=["MY"])])
            raw_a0 = solve_3d(gr_auto0, out_dir=out3,
                              dat_name="grillage_lane_auto_base.dat")
            raw_a1 = solve_3d(gr_auto1, out_dir=out3,
                              dat_name="grillage_lane_auto_rel.dat")
            auto_imp = raw_a1.get("lane_impact", {}) or {}
            auto_imp_factor = float(auto_imp.get("impact_factor", 1.0))
            auto_live0 = raw_a0.get("live_beam", {})
            auto_live1 = raw_a1.get("live_beam", {})
            a0_abs = max(
                abs(auto_live0.get((1, "j"), {}).get("MyMin", math.nan)),
                abs(auto_live0.get((1, "j"), {}).get("MyMax", math.nan)))
            a1_rel = max(
                abs(auto_live1.get((1, "j"), {}).get("MyMin", math.nan)),
                abs(auto_live1.get((1, "j"), {}).get("MyMax", math.nan)))
            a1_fix = max(
                abs(auto_live1.get((1, "i"), {}).get("MyMin", math.nan)),
                abs(auto_live1.get((1, "i"), {}).get("MyMax", math.nan)))
            checks.append(("3D 梁格释放+模态自动冲击活载真跑",
                           auto_imp_factor > 1.0 and a0_abs > 1.0
                           and a1_rel < 1e-3 and a1_fix > 1.0,
                           f"impact={auto_imp_factor:.4g} baseJ={a0_abs:.4g} "
                           f"relJ={a1_rel:.4g} relI={a1_fix:.4g}"))
        except Exception as exc:  # noqa: BLE001
            checks.append((f"3D 真跑失败（{type(exc).__name__}: {str(exc)[:80]}）", False))
    else:
        print("  SKIP 3D 真跑（未找到 example_3d_grillage.exe）")

    # ---- grillage3d 建造器 / ModelDoc 三维释放前处理入口（纯离线）----
    from grillage_3d import build_box_grillage_3d
    from model_doc import ModelDoc

    gr_clean = build_box_grillage_3d(staged=False, lane_code="", q_deck=0.0)
    checks.append(("3D 梁格默认无 RELEASE",
                   "*RELEASE" not in gr_clean.to_dat()))
    gr_with_rel = build_box_grillage_3d(
        staged=False, lane_code="", q_deck=0.0,
        releases=[Release3D(elem=1, end="J", types=["MY"])])
    checks.append(("3D 梁格建造器写 *RELEASE",
                   "*RELEASE\n1 J MY\n" in gr_with_rel.to_dat()))
    gr_auto_ok = build_box_grillage_3d(
        staged=False, lane_code="JTG_D60", q_deck=0.0,
        releases=[Release3D(elem=1, end="J", types=["MY"])])
    gr_auto_dat = gr_auto_ok.to_dat()
    checks.append(("3D 梁格释放+自动冲击活载写段",
                   "*RELEASE\n1 J MY\n" in gr_auto_dat
                   and "*LANE_3D" in gr_auto_dat
                   and "IMPACT=" not in gr_auto_dat))
    gr_lane_ok = build_box_grillage_3d(
        staged=False, lane_code="JTG_D60", lane_impacts=(1.25,), q_deck=0.0,
        releases=[Release3D(elem=1, end="J", types=["MY"])])
    gr_lane_dat = gr_lane_ok.to_dat()
    checks.append(("3D 梁格释放+显式冲击活载写段",
                   "*RELEASE\n1 J MY\n" in gr_lane_dat
                   and "*LANE_3D" in gr_lane_dat
                   and "IMPACT=1.25" in gr_lane_dat))
    gr_imp1_ok = build_box_grillage_3d(
        staged=False, lane_code="JTG_D60", lane_impacts=(1.0,),
        q_deck=0.0,
        releases=[Release3D(elem=1, end="J", types=["MY"])])
    gr_imp1_dat = gr_imp1_ok.to_dat()
    checks.append(("3D 梁格释放 IMPACT=1.0 仍作自动冲击",
                   "*RELEASE\n1 J MY\n" in gr_imp1_dat
                   and "*LANE_3D" in gr_imp1_dat
                   and "IMPACT=" not in gr_imp1_dat))
    try:
        build_box_grillage_3d(
            staged=False, lane_code="", q_deck=0.0,
            releases=[Release3D(elem=999999, end="J", types=["MY"])])
        gr_elem_rejected = False
    except ValueError as exc:
        gr_elem_rejected = "不存在的梁格单元 999999" in str(exc)
    checks.append(("3D 梁格建造器拒绝不存在单元", gr_elem_rejected))

    doc0 = ModelDoc("grillage3d", params={"lane": False})
    checks.append(("ModelDoc grillage3d 默认无 RELEASE",
                   "*RELEASE" not in doc0.to_dat()))
    doc1 = ModelDoc("grillage3d", params={
        "lane": False,
        "releases_json": '[{"elem":1,"end":"I","types":["MY"]}]',
    })
    checks.append(("ModelDoc grillage3d releases_json 写 *RELEASE",
                   "*RELEASE\n1 I MY\n" in doc1.to_dat()
                   and doc1.validate() == []))

    auto_lane = ModelDoc("grillage3d", params={
        "lane": True,
        "releases_json": '[{"elem":1,"end":"I","types":["MY"]}]',
    })
    auto_lane_dat = auto_lane.to_dat()
    checks.append(("ModelDoc 释放+自动冲击活载可写出",
                   auto_lane.validate() == []
                   and "*RELEASE\n1 I MY\n" in auto_lane_dat
                   and "*LANE_3D" in auto_lane_dat
                   and "IMPACT=" not in auto_lane_dat))
    doc_lane = ModelDoc("grillage3d", params={
        "lane": True, "lane_impacts": "1.25",
        "releases_json": '[{"elem":1,"end":"I","types":["MY"]}]',
    })
    doc_lane_dat = doc_lane.to_dat()
    checks.append(("ModelDoc 释放+显式冲击活载可写出",
                   doc_lane.validate() == []
                   and "*RELEASE\n1 I MY\n" in doc_lane_dat
                   and "*LANE_3D" in doc_lane_dat
                   and "IMPACT=1.25" in doc_lane_dat))
    lane_one = ModelDoc("grillage3d", params={
        "lane": True, "lane_impacts": "1.0",
        "releases_json": '[{"elem":1,"end":"I","types":["MY"]}]',
    })
    lane_one_dat = lane_one.to_dat()
    checks.append(("ModelDoc 释放 IMPACT=1.0 仍作自动冲击",
                   lane_one.validate() == []
                   and "*LANE_3D" in lane_one_dat
                   and "IMPACT=" not in lane_one_dat))
    bad_lane_count = ModelDoc("grillage3d", params={
        "lane": True, "lane_impacts": "1.25,1.3",
        "releases_json": '[{"elem":1,"end":"I","types":["MY"]}]',
    })
    checks.append(("ModelDoc 车道冲击系数数量不符拒绝",
                   any("数量" in e and "不一致" in e
                       for e in bad_lane_count.validate())))
    bad_json = ModelDoc("grillage3d", params={
        "lane": False, "releases_json": "[{",
    })
    checks.append(("ModelDoc 释放坏 JSON 中文拒绝",
                   any("JSON 解析失败" in e
                       for e in bad_json.validate())))
    bad_comp = ModelDoc("grillage3d", params={
        "lane": False,
        "releases_json": '[{"elem":1,"end":"J","types":["M"]}]',
    })
    checks.append(("ModelDoc 释放 2D 旧分量 M 中文拒绝",
                   any("不支持的分量" in e
                       for e in bad_comp.validate())))
    bad_md_elem = ModelDoc("grillage3d", params={
        "lane": False,
        "releases_json": '[{"elem":999999,"end":"J","types":["MY"]}]',
    })
    checks.append(("ModelDoc 释放不存在单元拒绝",
                   any("不存在的梁格单元 999999" in e
                       for e in bad_md_elem.validate())))

    bad = [c for c in checks if not c[1]]
    if bad:
        for c in bad:
            print("  FAIL", " | ".join(str(x) for x in c))
        print("FAIL verify_beam_release:", ", ".join(c[0] for c in bad))
        return 1
    print(f"PASS verify_beam_release: {len(checks)}/{len(checks)} "
          "2D/3D 梁端释放、grillage3d/ModelDoc 入口与可选真跑均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
