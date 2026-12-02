#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""P1 动力后处理守卫：反应谱 + 模态叠加线性时程。

判的是解析锚点、opt-in 零污染、负例与报告表闭环，**不是**抗震设计合格：
设计谱由用户提供，本程序不查规范表；Midas 动力对拍尚未接通。
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from pydantic import ValidationError

import dynamic_3d
from dynamic_3d import (SpectrumCase, SpectrumPoint, TimeHistoryCase,
                        apply_dynamic_cases, cqc_rho, dynamic_tables,
                        spectrum_response, timehistory_response,
                        validate_dynamic)
from model_spec_3d import (Boundary3D, Element3D, ElemTypeDef3D, Material3D,
                           ModelSpec3D, NodalLoad3D, Node3D, RealConst3D,
                           Stage3D)
from result_3d import SolveResult

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def raises(fn, exc=Exception) -> bool:
    try:
        fn()
    except exc:
        return True
    return False


def sdof(period: float = 1.0, mass: float = 1.0e5, node: int = 7) -> dict:
    """质量归一的单自由度模态字典，形状与 modal_3d.parse_modal_section 一致。"""
    w = 2.0 * math.pi / period
    phi = 1.0 / math.sqrt(mass)
    return {
        "nmodes": 1, "ndof": 1, "basis": "xyz",
        "mass": {"X": mass, "Y": 0.0, "Z": 0.0},
        "modes": [{
            "order": 1, "f": 1.0 / period, "T": period,
            "mx": mass, "my": 0.0, "mz": 0.0, "mnorm": 1.0,
            "shape": {node: (phi, 0.0, 0.0)},
        }],
        "error": "",
    }


def two_mode() -> dict:
    """两阶模态：同一节点两个方向的振型分量，便于手算 SRSS/CQC。"""
    return {
        "nmodes": 2, "ndof": 2, "basis": "xyz",
        "mass": {"X": 2000.0, "Y": 0.0, "Z": 0.0},
        "modes": [
            {"order": 1, "f": 1.0, "T": 1.0, "mx": 1000.0, "my": 0.0,
             "mz": 0.0, "mnorm": 1.0, "shape": {1: (1 / math.sqrt(1000), 0, 0),
                                                2: (0.5 / math.sqrt(1000), 0, 0)}},
            {"order": 2, "f": 2.0, "T": 0.5, "mx": 500.0, "my": 0.0,
             "mz": 0.0, "mnorm": 1.0, "shape": {1: (0.3 / math.sqrt(500), 0, 0),
                                                2: (0.0, 0, 0)}},
        ],
        "error": "",
    }


def minimal_model(*, with_cases: bool) -> ModelSpec3D:
    m = ModelSpec3D(
        title="dyn guard",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=1.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=2.0e11, dens=2500.0)],
        reals=[RealConst3D(id=1, A=0.01, IY=1e-4, IZ=1e-4, J=1e-5, G=8e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
        stages=[Stage3D(id=1, activate=[1],
                        loads=[NodalLoad3D(node=2, dof=3, value=-1000.0)])],
    )
    if with_cases:
        # 合成模态只有 X 向参与质量；方向写错会直接拒绝，不静默算零。
        m.spectrum_cases.append(
            SpectrumCase(name="S", direction="X",
                         points=[SpectrumPoint(T=0.1, sa=1.0)]))
        m.time_history_cases.append(
            TimeHistoryCase(name="T", direction="X", dt=0.01,
                            accelerations=[0.0, 1.0, 0.0]))
    return m


def main() -> int:
    # ---- 数据模型与负例 ------------------------------------------------
    sc = SpectrumCase(name="s", direction=" z ", combination="cqc",
                      points=[SpectrumPoint(T=1.0, sa=1.0),
                              SpectrumPoint(T=2.0, sa=3.0)])
    check("工况方向/组合归一", sc.direction == "Z" and sc.combination == "CQC",
          f"{sc.direction}/{sc.combination}")
    check("谱插值端点平台", sc.sa_at(0.5) == 1.0 and sc.sa_at(3.0) == 3.0)
    check("谱插值线性段", abs(sc.sa_at(1.5) - 2.0) < 1e-12)
    check("非法方向拒绝", raises(
        lambda: SpectrumCase(name="x", direction="A",
                             points=[SpectrumPoint(T=1.0, sa=1.0)]),
        ValidationError))
    check("非法组合拒绝", raises(
        lambda: SpectrumCase(name="x", direction="Z", combination="SRSS2",
                             points=[SpectrumPoint(T=1.0, sa=1.0)]),
        ValidationError))
    check("非法时程步长拒绝", raises(
        lambda: TimeHistoryCase(name="x", direction="Z", dt=0.0,
                                accelerations=[0.0, 1.0]), ValidationError))
    check("非有限加速度拒绝", raises(
        lambda: TimeHistoryCase(name="x", direction="Z", dt=0.01,
                                accelerations=[0.0, float("nan")]),
        ValidationError))

    # ---- 反应谱解析锚点 ------------------------------------------------
    mass, period, sa = 1.0e5, 1.0, 10.0
    md = sdof(period=period, mass=mass)
    r = spectrum_response(md, SpectrumCase(
        name="S", direction="X", points=[SpectrumPoint(T=period, sa=sa)]))
    omega = 2.0 * math.pi / period
    check("单阶基底剪力 = m·Sa",
          abs(r["peak_base_shear_N"] - mass * sa) < 1e-6,
          f"{r['peak_base_shear_N']:.6g}")
    check("单阶位移 = Sa/ω²",
          abs(r["peak_disp_m"][7] - sa / omega ** 2) < 1e-12,
          f"{r['peak_disp_m'][7]:.6g}")

    two = two_mode()
    rs = spectrum_response(two, SpectrumCase(
        name="SRSS", direction="X", combination="SRSS",
        points=[SpectrumPoint(T=0.1, sa=10.0),
                SpectrumPoint(T=0.5, sa=5.0),
                SpectrumPoint(T=1.0, sa=2.0)]))
    # Γ·φ = √m_eff · (1/√m_eff) = 1，故节点位移就是该阶 Sd 乘振型分量比。
    u1 = 2.0 / (2.0 * math.pi) ** 2
    u2 = 5.0 / (4.0 * math.pi) ** 2 * 0.3
    check("SRSS 逐点组合手算",
          abs(rs["peak_disp_m"][1] - math.hypot(u1, u2)) < 1e-9,
          f"{rs['peak_disp_m'][1]:.6g} vs {math.hypot(u1, u2):.6g}")

    check("CQC 同频相关 = 1", abs(cqc_rho(1.0, 1.0, 0.05, 0.05) - 1.0) < 1e-12)
    check("CQC 远频相关趋零", cqc_rho(1.0, 20.0, 0.05, 0.05) < 0.02)
    check("CQC 相关对称",
          abs(cqc_rho(1.0, 1.2, 0.05, 0.05)
              - cqc_rho(1.2, 1.0, 0.05, 0.05)) < 1e-12)

    # ---- 线性时程闭式锚点 ----------------------------------------------
    dt = 0.0005
    ag = [5.0] * 2001
    th = timehistory_response(md, TimeHistoryCase(
        name="step", direction="X", dt=dt, accelerations=ag, damping=0.0))
    analytic = 2.0 * 5.0 / omega ** 2
    rel = abs(th["peak_disp_m"][7] - analytic) / analytic
    check("无阻尼阶跃时程 vs 闭式解", rel < 1e-4,
          f"rel={rel:.3e}")
    th_damp = timehistory_response(md, TimeHistoryCase(
        name="damped", direction="X", dt=dt, accelerations=ag, damping=0.1))
    check("阻尼抑制峰值", th_damp["peak_disp_m"][7] < th["peak_disp_m"][7],
          f"{th_damp['peak_disp_m'][7]:.6g} < {th['peak_disp_m'][7]:.6g}")
    check("时程工披露时间步比", "T_min/dt" in th["note"], th["note"])
    check("时程低采样给出警告",
          "高频精度不足" in timehistory_response(md, TimeHistoryCase(
              name="coarse", direction="X", dt=1.0,
              accelerations=[0.0, 1.0]))["note"])

    # ---- opt-in 零污染与链路闭环 ---------------------------------------
    plain, with_cases = minimal_model(with_cases=False), minimal_model(with_cases=True)
    check("动力工况不进 .dat", plain.to_dat() == with_cases.to_dat())

    res = SolveResult(kind="grillage3d")
    apply_dynamic_cases(plain, res)
    check("无工况不产生动力结果", res.dynamic == {})
    check("无工况不增加校核", not [c for c in res.checks() if "动力" in c.name])

    res2 = SolveResult(kind="grillage3d")
    res2.modal = {"error": "no_mass", "modes": [], "mass": {}, "nmodes": 0}
    apply_dynamic_cases(with_cases, res2)
    check("模态不可用显式 skipped",
          res2.dynamic.get("status") == "skipped"
          and any("动力工况已声明" in d for d in res2.diagnostics))

    res3 = SolveResult(kind="grillage3d")
    res3.modal = md
    apply_dynamic_cases(with_cases, res3)
    check("有工况生成两类结果",
          res3.dynamic.get("status") == "ok"
          and [c["kind"] for c in res3.dynamic["cases"]]
          == ["spectrum", "timehistory"])
    tabs = dynamic_tables(res3.dynamic)
    check("动力表键完整",
          {"dynamic_summary_table"} <= set(tabs),
          str(sorted(tabs)))
    check("动力汇总表两行", len(tabs["dynamic_summary_table"]["rows"]) == 2)
    check("结果层复用动力表",
          "dynamic_summary_table" in res3.tables())
    check("动力自检进入工程校核",
          any(c.name == "动力工况数据自检" for c in res3.checks()))

    bad = {"status": "ok", "cases": [{
        "name": "bad", "kind": "spectrum", "peak_base_shear_N": float("nan"),
        "peak_disp_m": {}, "participation_ratio": 0.5}]}
    issues = validate_dynamic(bad)
    check("非有限峰值被抓", any("非有限值" in x for x in issues))
    check("低参与质量被抓", any("90%" in x for x in issues))
    check("skipped 不静默", bool(validate_dynamic(res2.dynamic)))

    check("口径说明含边界",
          "Midas 动力对拍尚未接通" in dynamic_3d.DYNAMIC_SCOPE_NOTE)

    # ---- 可选真跑：只在内核可执行时做 ----------------------------------
    exe = ROOT.parent / "FEM-Eigen" / "build" / "example_3d_grillage.exe"
    if exe.is_file():
        from solver_3d import solve
        n = 4
        m = ModelSpec3D(
            title="dynamic guard real run",
            nodes=[Node3D(id=i + 1, x=1.25 * i, y=0.0, z=0.0)
                   for i in range(n + 1)],
            materials=[Material3D(id=1, E=2.06e11, dens=2500.0)],
            reals=[RealConst3D(id=1, A=0.18, IY=0.4, IZ=0.6, J=0.3, G=7.9e10)],
            etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
            elements=[Element3D(id=i + 1, etype=1, n1=i + 1, n2=i + 2)
                      for i in range(n)],
            boundaries=[Boundary3D(node=1, dofs=(1, 6))],
            stages=[Stage3D(id=1, activate=list(range(1, n + 1)),
                            loads=[NodalLoad3D(node=n + 1, dof=3,
                                               value=-1.0e4)])],
            spectrum_cases=[SpectrumCase(
                name="S", direction="Z",
                points=[SpectrumPoint(T=0.2, sa=2.0)])],
            time_history_cases=[TimeHistoryCase(
                name="T", direction="Z", dt=0.01,
                accelerations=[0.0, 1.0, 0.0, 0.0])],
        )
        real = solve(m, kind="grillage3d",
                     out_dir=str(ROOT / "out" / "dynamic_3d_guard"),
                     dat_name="dynamic_guard.dat")
        cs = real.dynamic.get("cases") or []
        check("真跑：模态 + 动力同链",
              real.dynamic.get("status") == "ok" and len(cs) == 2
              and all(c["peak_base_shear_N"] > 0 for c in cs),
              f"status={real.dynamic.get('status')}, cases={len(cs)}")
        check("真跑：报告表有两工况",
              len(dynamic_tables(real.dynamic)["dynamic_summary_table"]["rows"]) == 2)
    else:
        check("可选真跑（内核缺席，跳过）", True, str(exe))

    ok = sum(1 for _, passed, _ in CHECKS if passed)
    for name, passed, detail in CHECKS:
        print(f"{'PASS' if passed else 'FAIL'} {name}" + (f"  {detail}" if detail else ""))
    print(f"PASS verify_dynamic_3d: {ok}/{len(CHECKS)}")
    return 0 if ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
