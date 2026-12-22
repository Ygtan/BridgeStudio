#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 96 批：3D 非阶段静力模型（无 *STAGE）经 3D 主链输出闭环守卫。

背景：此前 `example_3d_grillage` 只循环 `*STAGE`，没有阶段时 summary 为空，
顶层 `*ELEMENT_LOAD`/`*GRAVITY`/`*SELF_WEIGHT`/温度荷载虽然能被静态装配
消费，却在摘要中静默输出 0。本批 FEM-Eigen 在 `solveModel3DStages()` 对
无阶段模型回退为静态 `solveModel3D()` 的单阶段结果；这里验证 BridgeStudio
`solver_3d.solve()` 能拿到非阶段静力结果，并与同荷载的阶段原生输入结果一致。
"""
from __future__ import annotations

import copy
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from console_utf8 import setup_console  # noqa: E402

setup_console()

from model_spec_3d import (  # noqa: E402
    Boundary3D, Element3D, ElemLoad3D, ElemTypeDef3D, ElementTemp3D,
    Material3D, ModelSpec3D, NodalLoad3D, Node3D, RealConst3D, SelfWeight3D,
    Stage3D, StageElemLoad3D, StageElemTemp3D, StageGravity3D,
    StageSelfWeight3D, TempProfile3D, validate_model_3d,
)

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  [{detail}]" if detail else ""))


def _models():
    m_non = ModelSpec3D(
        title="3D非阶段静力",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=10.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=3.0e10, dens=2500.0)],
        reals=[RealConst3D(id=1, A=0.25, IY=1.0, IZ=1.0, J=0.1,
                           G=1.25e10, WT=1.0, WB=1.0, AW=0.2,
                           ALPHA=1.0e-5, H=2.0)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
        loads=[NodalLoad3D(node=2, dof=3, value=-5000.0)],
        elem_loads=[ElemLoad3D(e_from=1, e_to=1, dir="GZ",
                               q1=-1000.0, q2=-1000.0)],
        self_weights=[SelfWeight3D(who="ALL", rule="MASS", value=100.0)],
        gravity=(0.0, 0.0, -9.81),
        uniform_temperature=10.0,
        element_temperatures=[ElementTemp3D(
            elements="1", kind="GRADIENT", dT=5.0)],
        temp_profiles=[TempProfile3D(
            elements="1", T1=14.0, T2=5.5, A=0.10, B=0.30, H=2.0)],
    )
    m_stage = copy.deepcopy(m_non)
    m_stage.loads = []
    m_stage.elem_loads = []
    m_stage.self_weights = []
    m_stage.gravity = (0.0, 0.0, 0.0)
    m_stage.uniform_temperature = None
    m_stage.element_temperatures = []
    m_stage.temp_profiles = []
    m_stage.stages = [Stage3D(
        id=1, activate=[1],
        loads=[NodalLoad3D(node=2, dof=3, value=-5000.0)],
        elem_loads=[StageElemLoad3D(elems=[1], dir="GZ",
                                    q1=-1000.0, q2=-1000.0)],
        gravity=StageGravity3D(gx=0.0, gy=0.0, gz=-9.81),
        self_weights=[StageSelfWeight3D(
            elems=None, rule="MASS", value=100.0)],
        uniform_temperature=10.0,
        element_temperatures=[StageElemTemp3D(
            elems=[1], kind="GRADIENT", dt=5.0)],
        temp_profiles=[TempProfile3D(
            elements="1", T1=14.0, T2=5.5, A=0.10, B=0.30, H=2.0)],
    )]
    m_zero = copy.deepcopy(m_non)
    m_zero.loads = []
    m_zero.elem_loads = []
    m_zero.self_weights = []
    m_zero.gravity = (0.0, 0.0, 0.0)
    m_zero.uniform_temperature = None
    m_zero.element_temperatures = []
    m_zero.temp_profiles = []
    return m_non, m_stage, m_zero


def _close(a: float, b: float, rel: float = 1e-8, abs_tol: float = 1e-8) -> bool:
    return abs(a - b) <= max(abs_tol, rel * max(abs(a), abs(b)))


def group_offline() -> None:
    print("[1] 非阶段静力模型与等价阶段模型导出/校验（离线）")
    m_non, m_stage, _ = _models()
    d_non = m_non.to_dat()
    d_stage = m_stage.to_dat()
    errs_non, _ = validate_model_3d(m_non)
    errs_stage, _ = validate_model_3d(m_stage)
    check("无 *STAGE 模型导出顶层 *CLOAD/*ELEMENT_LOAD/*GRAVITY/*SELF_WEIGHT/温度/*TEMP_PROFILE 且无阶段段",
          not errs_non and "*STAGE\n" not in d_non
          and "*CLOAD" in d_non and "*ELEMENT_LOAD" in d_non
          and "*GRAVITY" in d_non and "*SELF_WEIGHT" in d_non
          and "*TEMPERATURE" in d_non and "*ELEMENT_TEMPERATURE" in d_non
          and "*TEMP_PROFILE" in d_non,
          "；".join(errs_non[:2]))
    check("等价阶段模型只写 *STAGE_* 荷载段（含 *STAGE_TEMP_PROFILE）且双通道校验通过",
          not errs_stage
          and "*STAGE_ELEMENT_LOAD" in d_stage
          and "*STAGE_GRAVITY" in d_stage
          and "*STAGE_SELF_WEIGHT" in d_stage
          and "*STAGE_TEMPERATURE" in d_stage
          and "*STAGE_ELEMENT_TEMPERATURE" in d_stage
          and "*STAGE_TEMP_PROFILE" in d_stage
          and "*GRAVITY\n" not in d_stage
          and "*ELEMENT_LOAD\n" not in d_stage
          and "*TEMP_PROFILE\n" not in d_stage,
          "；".join(errs_stage[:2]))


def group_real_kernel() -> None:
    print("\n[2] 真实 FEM-Eigen 3D 主链非阶段静力输出与阶段等价对拍")
    try:
        import fem_eigen_3d
        from solver_3d import solve
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实非阶段静力（{exc}）")
        return
    if not fem_eigen_3d.fem_eigen_3d_available():
        print("  SKIP 真实非阶段静力（缺 example_3d_grillage.exe）")
        return
    m_non, m_stage, m_zero = _models()
    with tempfile.TemporaryDirectory(prefix="bs_nonstage3d_") as td:
        tmp = Path(td)
        res_non = solve(m_non, out_dir=tmp / "non")
        res_stage = solve(m_stage, out_dir=tmp / "stage")
        res_zero = solve(m_zero, out_dir=tmp / "zero")
        m_no_profile = copy.deepcopy(m_non)
        m_no_profile.temp_profiles = []
        res_no_profile = solve(m_no_profile, out_dir=tmp / "no_profile")

        non_has = bool(res_non.final_beam) and bool(res_non.final_disp) \
            and bool(res_non.beam) and bool(res_non.disp)
        check("3D 主链 solve() 对无 *STAGE 模型产出 final_beam/final_disp/包络（不再静默 0）",
              res_non.kind == "grillage3d" and non_has,
              f"kind={res_non.kind} final_beam={len(res_non.final_beam)} "
              f"final_disp={len(res_non.final_disp)} beam={len(res_non.beam)} "
              f"disp={len(res_non.disp)}")

        keys = sorted(set(res_non.final_beam) & set(res_stage.final_beam))
        beam_diff = max((abs(res_non.final_beam[k][c] - res_stage.final_beam[k][c])
                         for k in keys for c in ("N", "Vy", "Vz", "T", "My", "Mz")),
                        default=0.0)
        beam_scale = max((abs(res_non.final_beam[k][c])
                          for k in keys for c in ("N", "Vy", "Vz", "T", "My", "Mz")),
                         default=0.0)
        dkeys = sorted(set(res_non.final_disp) & set(res_stage.final_disp))
        disp_diff = max((abs(res_non.final_disp[k] - res_stage.final_disp[k])
                         for k in dkeys), default=0.0)
        disp_scale = max((abs(res_non.final_disp[k]) for k in dkeys), default=0.0)
        check("无 *STAGE 顶层荷载与等价 *STAGE_* 输入成桥位移/六分量内力一致",
              bool(keys) and bool(dkeys) and beam_scale > 1.0 and disp_scale > 1e-8
              and beam_diff <= 1e-8 * max(1.0, beam_scale)
              and disp_diff <= 1e-10 * max(1.0, disp_scale),
              f"beam_diff={beam_diff:.3g} disp_diff={disp_diff:.3g} "
              f"scale={beam_scale:.3g}/{disp_scale:.3g}")

        bdiff = 0.0
        for eid in sorted(set(res_non.beam) & set(res_stage.beam)):
            for key in ("Nmin", "Nmax", "VyMin", "VyMax", "VzMin", "VzMax",
                        "Tmin", "Tmax", "MyMin", "MyMax", "MzMin", "MzMax"):
                bdiff = max(bdiff, abs(res_non.beam[eid].get(key, 0.0)
                                       - res_stage.beam[eid].get(key, 0.0)))
        check("无 *STAGE 顶层荷载阶段/梁包络与等价阶段模型一致",
              bool(res_non.beam) and bdiff <= 1e-8 * max(1.0, beam_scale),
              f"bdiff={bdiff:.3g}")

        zkeys = sorted(set(res_non.final_beam) & set(res_zero.final_beam))
        zbeam = max((abs(res_non.final_beam[k][c] - res_zero.final_beam[k][c])
                     for k in zkeys for c in ("N", "Vy", "Vz", "T", "My", "Mz")),
                    default=0.0)
        zdkeys = sorted(set(res_non.final_disp) & set(res_zero.final_disp))
        zdisp = max((abs(res_non.final_disp[k] - res_zero.final_disp[k])
                     for k in zdkeys), default=0.0)
        pkeys = sorted(set(res_non.final_beam) & set(res_no_profile.final_beam))
        pbeam = max((abs(res_non.final_beam[k][c] - res_no_profile.final_beam[k][c])
                     for k in pkeys for c in ("N", "Vy", "Vz", "T", "My", "Mz")),
                    default=0.0)
        pdkeys = sorted(set(res_non.final_disp) & set(res_no_profile.final_disp))
        pdisp = max((abs(res_non.final_disp[k] - res_no_profile.final_disp[k])
                     for k in pdkeys), default=0.0)
        check("无 *STAGE 模型消费顶层集中/分布/自重/温度，且 *TEMP_PROFILE 产生可观测增量",
              zbeam > 1.0 and zdisp > 1e-8 and pdisp > 1e-6,
              f"zbeam={zbeam:.3g} zdisp={zdisp:.3g} "
              f"profile_beam={pbeam:.3g} profile_disp={pdisp:.3g}")

        bad_cases = [
            ("*GRAVITY", "gravity", (0.0, 0.0, -9.81)),
            ("*ELEMENT_LOAD", "elem_loads", [
                ElemLoad3D(e_from=1, e_to=1, dir="GZ",
                           q1=-1000.0, q2=-1000.0)]),
            ("*SELF_WEIGHT", "self_weights", [
                SelfWeight3D(who="ALL", rule="MASS", value=100.0)]),
        ]
        rejected_all = True
        detail = []
        for label, field, value in bad_cases:
            bad = copy.deepcopy(m_stage)
            setattr(bad, field, value)
            errs, _ = validate_model_3d(bad)
            try:
                solve(bad, out_dir=tmp / f"bad_{field}")
            except Exception as exc:  # noqa: BLE001
                rejected = "顶层" in str(exc) and label[1:] in str(exc)
            else:
                rejected = False
            if not (rejected and any(label[1:] in e for e in errs)):
                rejected_all = False
                detail.append(f"{label}:errs={len(errs)}")
        check("含 *STAGE 模型混用顶层 *GRAVITY/*ELEMENT_LOAD/*SELF_WEIGHT 在预检/导出即显式拒绝",
              rejected_all, "；".join(detail))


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
