#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 109 批：MCT 直线钢束 *TDN-PROPERTY / *TDN-PROFILE / *TDN-PRESTRESS 导出往返守卫。

覆盖：
1. canonical 新增 tendons / loads.prestress / prestress_context；
2. 直线 TendonDef + 单阶段 Prestress3D 写 *TDN-* 与 PS/PSG 工况，回读后
   属性、线形、逐节点 PROFILE 与 FEM 求解结果一致；
3. canonical 缺匹配腱材时补写仅被 *TDN-PROPERTY 引用的 MCT 材料；
4. 静态节点力/温度与钢束共用工况表，PS/PSG 名称冲突自动改名；
5. 多束属性去重、export_all 对 ANSYS/Abaqus 的显式 warning、旧 canonical 兼容；
6. 曲线、非共线、PROFILE/P 不一致、loss/LOSSREF、生命周期、多阶段、缺
   TendonDef 或阶段束、缺单元均拒绝导出并 warning，无钢束时零污染；
7. 真实 FEM-Eigen 3D 对比原模型与 MCT 往返模型位移/梁端六分量。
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
    NodalLoad3D, Node3D, Prestress3D, PrestressLoss3D, RealConst3D, Stage3D,
    validate_model_3d,
)
from tendon_geometry import TendonDef, TendonPoint3D  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []
E_CONC, E_TDN = 2.0e11, 1.95e11


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  [{detail}]" if detail else ""))


def near(a: float, b: float, rel: float = 1e-8, abs_: float = 1e-10) -> bool:
    return abs(a - b) <= max(abs_, rel * max(abs(a), abs(b)))


def _base_model(*, with_tdn_mat: bool = True, alpha: float = 1e-5) -> ModelSpec3D:
    mats = [Material3D(id=1, E=E_CONC, dens=0.0)]
    if with_tdn_mat:
        mats.append(Material3D(id=2, E=E_TDN, dens=0.0))
    return ModelSpec3D(
        title="tdn_export",
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=5, y=0, z=0),
               Node3D(id=3, x=10, y=0, z=0)],
        materials=mats,
        reals=[RealConst3D(id=1, A=0.1, IY=0.01, IZ=0.01, J=0.02,
                           G=E_CONC / 2.6, ALPHA=alpha)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=1, n1=2, n2=3)],
        boundaries=[Boundary3D(node=1, dofs=(1, 4)),
                    Boundary3D(node=3, dofs=(2, 3))],
    )


def _td(
    name: str = "T1", *, ordinal: int = 1, P: float = 1.0e6,
    Ap: float = 0.001, fpk: float = 1.86e9, Ep: float = E_TDN,
    profile: str = "POLYLINE", elems: list[int] | None = None,
    points: list[TendonPoint3D] | None = None,
    z0: float = -0.2, z1: float = -0.2, sag: float = 0.0,
    stage: int = 1,
) -> TendonDef:
    es = elems if elems is not None else [1, 2]
    if profile == "PARABOLIC" and points is None:
        pts = []
    elif points is not None:
        pts = points
    else:
        pts = [TendonPoint3D(x=0, y=0, z=z0),
               TendonPoint3D(x=10, y=0, z=z1)]
    return TendonDef(
        id=name, label=name, profile=profile, x0=0, x1=10, y=0,
        z0=z0, z1=z1, sag=sag, points=pts, elems=es,
        stage=stage, ordinal=ordinal, P=P, Ap=Ap, fpk=fpk, Ep=Ep,
    )


def _ps_from(base: ModelSpec3D, td: TendonDef) -> Prestress3D:
    return Prestress3D(**td.prestress_profile_kwargs(base))


def _with_tendon(
    base: ModelSpec3D, td: TendonDef, ps: Prestress3D, *,
    loads: list[NodalLoad3D] | None = None,
    temperature: float | None = None,
) -> ModelSpec3D:
    return base.model_copy(update={
        "tendons": [td],
        "stages": [Stage3D(
            id=1, activate=[1, 2], loads=list(loads or []),
            uniform_temperature=temperature, prestress=[ps])],
    })


def _write_read(model: ModelSpec3D, tmp: Path, stem: str,
                **kwargs) -> tuple[list[str], str, mct_io.MctImport, Path]:
    p = tmp / f"{stem}.mct"
    warns = mct_io.write_mct(model, p, **kwargs)
    text = p.read_text(encoding="utf-8")
    return warns, text, mct_io.read_mct_text(text, title=stem), p


def _has_tdn(text: str) -> bool:
    return any(k in text for k in ("*TDN-PROPERTY", "*TDN-PROFILE",
                                    "*TDN-PRESTRESS"))


def _offline_checks() -> None:
    print("[1] 直线钢束导出、回读与 canonical 字段（离线）")
    base = _base_model()
    t1 = _td()
    ps1 = _ps_from(base, t1)
    m = _with_tendon(base, t1, ps1)
    cv, cvw = EF.to_canonical(m)
    check("to_canonical 携带 tendons/loads.prestress/prestress_context",
          len(cv.get("tendons") or []) == 1
          and len((cv.get("loads") or {}).get("prestress") or []) == 1
          and cv.get("prestress_context") == {
              "stage_count": 1, "lifecycle_stage_ids": []}
          and not any("当前 MCT/ANSYS/Abaqus 导出不写" in w for w in cvw),
          str(cv.get("prestress_context")))
    with tempfile.TemporaryDirectory(prefix="bs_tdn_exp_") as td0:
        tmp = Path(td0)
        warns, txt, imp, _ = _write_read(m, tmp, "basic")
        check("导出写 TDN-PROPERTY/PROFILE/PRESTRESS 与 PS/PSG 工况",
              all(k in txt for k in ("*TDN-PROPERTY", "*TDN-PROFILE",
                                     "*TDN-PRESTRESS", "*LOAD-GROUP",
                                     "PSG", "*STLDCASE", "PS, USER",
                                     "*USE-STLD, PS"))
              and "NAME=T1, TDNPROP1, 1to2, 0, 0, SPLINE, 3D" in txt
              and "T1, FORCE, BOTH, 1000000, 1000000, 1, PSG" in txt
              and "nan" not in txt.lower() and "inf" not in txt.lower(),
              "\n".join(l for l in txt.splitlines()
                        if l.startswith(("*TDN", "PS", "T1,", "NAME="))))
        check("导出 warning：写入 PS/PSG、无未导出/补材料误报",
              any("钢束预应力已写入荷载工况 PS / 荷载组 PSG" in w for w in warns)
              and not any("未导出" in w or "已添加只被" in w for w in warns),
              str(warns))
        check("MCT 回读：1 条 TendonDef + 1 条 Prestress3D，属性与 PROFILE 一致",
              imp.ok and len(imp.model.tendons) == 1
              and len(imp.model.stages) == 1
              and len(imp.model.stages[0].prestress) == 1
              and imp.model.tendons[0].id == "T1"
              and near(imp.model.tendons[0].P, 1.0e6)
              and near(imp.model.tendons[0].Ap, 0.001)
              and near(imp.model.tendons[0].fpk, 1.86e9)
              and near(imp.model.tendons[0].Ep, 1.95e11)
              and imp.model.stages[0].prestress[0].profile
              == [-0.2, -0.2, -0.2]
              and validate_model_3d(imp.model) == ([], []),
              f"errs={imp.errors} losses={imp.losses}")
        check("回读不再报 TDN 未识别；导出 FF/WF/ASB/ASE/RC=0 不伪装摩阻参数",
              not any("TDN" in x and "未识别" in x for x in imp.losses)
              and any("孔道摩阻" in x for x in imp.losses)
              and not any("文件属性含" in x for x in imp.losses),
              str(imp.losses))
        check("回读钢束属性未凭空多出额外材料（已有 MAT2 可匹配）",
              len(imp.model.materials) == 2
              and sorted(m.id for m in imp.model.materials) == [1, 2],
              str([(m.id, m.E) for m in imp.model.materials]))

        print("\n[2] 补腱材、荷载共存、工况冲突与多束去重（离线）")
        m_no_mat = _with_tendon(_base_model(with_tdn_mat=False), t1, ps1)
        wnm, txtnm, impnm, _ = _write_read(m_no_mat, tmp, "synth-mat")
        check("canonical 无匹配腱材：补写仅被 TDN-PROPERTY 引用的 MCT 材料",
              any("已添加只被 *TDN-PROPERTY 引用的 MCT 材料" in w for w in wnm)
              and ("195000000000" in txtnm or "1.95e+11" in txtnm)
              and impnm.ok and len(impnm.model.materials) == 2
              and near(impnm.model.tendons[0].Ep, E_TDN),
              str([w for w in wnm if "腱材" in w]))

        m_st = _with_tendon(
            base, t1, ps1, loads=[NodalLoad3D(node=2, dof=3, value=-1000.0)],
            temperature=20.0)
        wst, txtst, impst, _ = _write_read(m_st, tmp, "loads-temp")
        check("静态 CONLOAD + SYSTEMPER + 钢束共用工况表，回读仍单阶段",
              impst.ok and len(impst.model.stages) == 1
              and len(impst.model.stages[0].loads) == 1
              and near(impst.model.stages[0].uniform_temperature or 0.0, 20.0)
              and len(impst.model.stages[0].prestress) == 1
              and len(impst.model.tendons) == 1
              and "DL, D," in txtst and "TEMP, T," in txtst
              and "PS, USER," in txtst and "PSG" in txtst
              and validate_model_3d(impst.model) == ([], []),
              f"errs={impst.errors} losses={impst.losses}")

        wcol, txtcol, impcol, _ = _write_read(
            _with_tendon(base, t1, ps1,
                         loads=[NodalLoad3D(node=2, dof=3, value=-1000.0)]),
            tmp, "collision", load_case="PS")
        check("load_case=PS 冲突时自动改用 PS2，不覆盖静力工况",
              "PS, D," in txtcol and "PS2, USER," in txtcol
              and "*USE-STLD, PS2" in txtcol
              and impcol.ok and len(impcol.model.stages[0].loads) == 1
              and len(impcol.model.stages[0].prestress) == 1,
              "\n".join(l for l in txtcol.splitlines()
                        if l.startswith(("PS,", "PS2,", "*USE-STLD"))))

        t1m = _td("T1", ordinal=1, P=1.0e6, Ap=0.001)
        t2m = _td("T2", ordinal=2, P=1.2e6, Ap=0.00126)
        t3m = _td("T3", ordinal=3, P=0.8e6, Ap=0.001)
        psm = [_ps_from(base, t) for t in (t1m, t2m, t3m)]
        mm = base.model_copy(update={
            "tendons": [t1m, t2m, t3m],
            "stages": [Stage3D(id=1, activate=[1, 2], prestress=psm)],
        })
        _, txtm, impm, _ = _write_read(mm, tmp, "multi")
        check("3 束按 (MAT,Ap,fpk) 去重为 2 个 TDNPROP，3 条 PROFILE 全保留",
              txtm.count("TDNPROP1") >= 3 and "TDNPROP2" in txtm
              and "TDNPROP3" not in txtm
              and sum(1 for l in txtm.splitlines() if l.startswith("NAME=")) == 3
              and impm.ok and len(impm.model.tendons) == 3
              and all(near(t.P, want, 1e-9) for t, want in zip(
                  impm.model.tendons, (1.0e6, 1.2e6, 0.8e6))),
              f"errs={impm.errors} tend={len(impm.model.tendons)}")

        res = EF.export_all(m_no_mat, str(tmp / "all"), stem="tdn")
        check("export_all：MCT 写 *TDN-*，warnings 明示 ANSYS/Abaqus 不生成预应力",
              "*TDN-PRESTRESS" in Path(res["paths"]["midas"]).read_text(
                  encoding="utf-8")
              and any("ANSYS/Abaqus 当前不生成预应力钢束" in w
                      for w in res["warnings"]),
              str([w for w in res["warnings"] if "预应力" in w]))

        old_cv = dict(cv)
        old_cv.pop("tendons", None)
        old_cv.pop("prestress_context", None)
        old_cv["loads"] = dict(cv["loads"])
        old_cv["loads"].pop("prestress", None)
        p_old = tmp / "oldcanon.mct"
        w_old = mct_io.write_mct_from_canonical(old_cv, p_old)
        check("旧 canonical（无 tendons/prestress 键）仍可写，不误生成 *TDN-*",
              isinstance(w_old, list) and not _has_tdn(p_old.read_text(
                  encoding="utf-8")),
              str(w_old))

        plain = _base_model(with_tdn_mat=False)
        _, txt0, imp0, _ = _write_read(plain, tmp, "plain")
        check("无钢束模型零污染：不写 TDN/PSG，回读无 tendons/stages",
              not _has_tdn(txt0) and "PSG" not in txt0
              and imp0.ok and not imp0.model.tendons
              and not imp0.model.stages,
              txt0[-120:])

        print("\n[3] 不可表达钢束语义显式 warning，不静默降阶（离线）")
        bad_models: list[tuple[str, ModelSpec3D, str]] = []
        tp = _td("TP", profile="PARABOLIC", z0=-0.1, z1=-0.1, sag=-0.1)
        bad_models.append(("PARABOLIC",
                           _with_tendon(base, tp, _ps_from(base, tp)),
                           "PARABOLIC"))
        pts_nc = [TendonPoint3D(x=0, y=0, z=-0.2),
                  TendonPoint3D(x=5, y=0, z=-0.4),
                  TendonPoint3D(x=10, y=0, z=-0.2)]
        tnc = _td("TNC", points=pts_nc)
        bad_models.append(("非共线 POLYLINE",
                           _with_tendon(base, tnc, _ps_from(base, tnc)),
                           "非共线"))
        ps_bad = Prestress3D(elems=[1, 2], P=1.0e6, profile=[-0.2, 0.0, -0.2],
                             Ap=0.001, fpk=1.86e9)
        bad_models.append(("PROFILE 不一致",
                           _with_tendon(base, t1, ps_bad), "PROFILE[1]"))
        ps_loss = ps1.model_copy(update={"loss": 0.85})
        bad_models.append(("总损失系数",
                           _with_tendon(base, t1, ps_loss), "总损失系数"))
        ps_ref = ps1.model_copy(update={"loss_ref": 1})
        m_ref = _with_tendon(base, t1, ps_ref).model_copy(update={
            "prestress_losses": {1: PrestressLoss3D(sigma_con=1.4e9)}})
        bad_models.append(("LOSSREF", m_ref, "LOSSREF"))
        m_nodef = base.model_copy(update={
            "stages": [Stage3D(id=1, activate=[1, 2], prestress=[ps1])]})
        bad_models.append(("无 TendonDef", m_nodef, "没有 TendonDef"))
        m_nopre = base.model_copy(update={"tendons": [t1]})
        bad_models.append(("无阶段预应力", m_nopre, "没有阶段预应力束"))
        m_multi = base.model_copy(update={
            "tendons": [t1],
            "stages": [Stage3D(id=1, activate=[1, 2], prestress=[ps1]),
                       Stage3D(id=2)],
        })
        bad_models.append(("多阶段", m_multi, "2 个施工阶段"))
        m_life = base.model_copy(update={
            "tendons": [t1],
            "stages": [Stage3D(id=1, activate=[1, 2], prestress=[ps1]),
                       Stage3D(id=2, prestress_release=[(1, 1)])],
        })
        bad_models.append(("生命周期", m_life, "生命周期"))
        t_pm = _td("TPM", P=2.0e6)
        bad_models.append(("P 不一致",
                           _with_tendon(base, t_pm, ps1), "Prestress3D.P"))
        t_miss = _td("T99", elems=[99])
        ps_miss = Prestress3D(elems=[99], P=1.0e6,
                              profile=[-0.2, -0.2], Ap=0.001, fpk=1.86e9)
        bad_models.append(("缺单元",
                           _with_tendon(base, t_miss, ps_miss), "单元 99"))
        for idx, (label, bm, needle) in enumerate(bad_models, start=1):
            wb, txtb, _, _ = _write_read(bm, tmp, f"bad{idx}")
            check(f"拒绝导出：{label} → warning 且无 *TDN-*",
                  not _has_tdn(txtb)
                  and any(needle in w for w in wb),
                  str([w for w in wb if "钢束" in w or needle in w])[:220])


def _real_kernel_checks() -> None:
    print("\n[4] 真实 FEM-Eigen 3D：原模型 vs MCT 往返模型（无内核时 SKIP）")
    try:
        from fem_eigen_3d import fem_eigen_3d_available
        from solver_3d import solve
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实 MCT 钢束导出 ({exc})")
        return
    if not fem_eigen_3d_available():
        print("  SKIP 真实 MCT 钢束导出（缺 example_3d_grillage.exe）")
        return
    ei = E_CONC * 0.01
    want_dz = 1.0e6 * 0.2 * 100.0 / (8.0 * ei)
    with tempfile.TemporaryDirectory(prefix="bs_tdn_exp_real_") as td0:
        tmp = Path(td0)
        for label, with_load, with_tdn_mat in (
                ("only-tendon", False, True),
                ("load+tendon", True, True),
                ("synth-mat", False, False)):
            base = _base_model(with_tdn_mat=with_tdn_mat)
            td = _td("T1")
            ps = _ps_from(base, td)
            m = _with_tendon(
                base, td, ps,
                loads=([NodalLoad3D(node=2, dof=3, value=-1000.0)]
                       if with_load else None))
            _, _, imp, _ = _write_read(m, tmp, label)
            r0 = solve(m, out_dir=tmp / f"{label}_o")
            r1 = solve(imp.solve_model(), out_dir=tmp / f"{label}_r")
            dz0 = r0.final_disp.get((2, 3), math.nan)
            dz1 = r1.final_disp.get((2, 3), math.nan)
            n0 = (r0.final_beam.get((1, "i")) or {}).get("N", math.nan)
            n1 = (r1.final_beam.get((1, "i")) or {}).get("N", math.nan)
            my0 = (r0.final_beam.get((1, "i")) or {}).get("My", math.nan)
            my1 = (r1.final_beam.get((1, "i")) or {}).get("My", math.nan)
            want = want_dz - (1000.0 * 1000.0 / (48.0 * ei)
                              if with_load else 0.0)
            max_du = max(abs(r0.final_disp[k] - r1.final_disp.get(k, 0.0))
                         for k in r0.final_disp)
            max_db = max(
                abs((r0.final_beam.get(k) or {}).get(c, 0.0)
                    - (r1.final_beam.get(k) or {}).get(c, 0.0))
                for k in set(r0.final_beam) & set(r1.final_beam)
                for c in ("N", "Vy", "Vz", "T", "My", "Mz"))
            check(
                f"真实内核 {label}：往返位移 dz={want:.9g}、N=-1e6、My=2e5 对拍",
                imp.ok and near(dz0, want, 3e-6) and near(dz1, want, 3e-6)
                and near(n0, -1.0e6, 1e-7) and near(n1, -1.0e6, 1e-7)
                and near(my0, 2.0e5, 2e-6) and near(my1, 2.0e5, 2e-6)
                and max_du < 1e-7 and max_db < 1e-2,
                f"dz0={dz0:.9g} dz1={dz1:.9g} dU={max_du:.3g} dB={max_db:.3g}")


def main() -> int:
    _offline_checks()
    _real_kernel_checks()
    passed = sum(1 for _, ok, _ in CHECKS if ok)
    print("\n" + "=" * 74)
    print(f"  {passed}/{len(CHECKS)} 通过")
    print("=" * 74)
    if passed != len(CHECKS):
        for name, ok, detail in CHECKS:
            if not ok:
                print(f"  FAIL  {name}  {detail}")
    return 0 if passed == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
