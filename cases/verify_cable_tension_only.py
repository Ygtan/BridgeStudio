#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""G22 线性三维 CABLE 只受拉（受压退出）守卫。

无内核 CI 下验证 .dat 契约、路由拒绝与诊断口径；有内核时真跑三索汇交算例，
逐值核对受压索退出后的位移、激活索最小轴力与收敛轮数。
"""
from __future__ import annotations

import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from model_spec_3d import (  # noqa: E402
    ModelSpec3D, Node3D, Material3D, RealConst3D, ElemTypeDef3D,
    Element3D, Boundary3D, NodalLoad3D, CableBridge3D, Stage3D)

N = 0


def check(cond: bool, name: str) -> None:
    global N
    N += 1
    print(f"{'PASS' if cond else 'FAIL'}  {name}")
    if not cond:
        raise AssertionError(name)


def three_cables(*, tension_only: bool = False, W: float = 0.0,
                 L0: float = 0.0) -> ModelSpec3D:
    return ModelSpec3D(
        title="three_cable_tension_only",
        nodes=[Node3D(id=1, x=-1, y=0, z=0), Node3D(id=2, x=1, y=0, z=0),
               Node3D(id=3, x=0, y=1, z=0), Node3D(id=4, x=0, y=0, z=0)],
        materials=[Material3D(id=1, E=200e9, dens=0.0)],
        reals=[RealConst3D(id=1, A=0.01, W=W, L0=L0)],
        etypes=[ElemTypeDef3D(id=1, kind="CABLE", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=4),
                  Element3D(id=2, etype=1, n1=4, n2=2),
                  Element3D(id=3, etype=1, n1=3, n2=4)],
        boundaries=[Boundary3D(node=1, dofs=(1, 3)),
                    Boundary3D(node=2, dofs=(1, 3)),
                    Boundary3D(node=3, dofs=(1, 3)),
                    Boundary3D(node=4, dofs=(3, 3))],
        loads=[NodalLoad3D(node=4, dof=1, value=500.0),
               NodalLoad3D(node=4, dof=2, value=-1000.0)],
        cable_tension_only=tension_only,
    )


def shrinkage_cable() -> ModelSpec3D:
    """单索收缩 + 外拉：收缩项必须参与轴力恢复，保持激活且 N=+1e5 N。"""
    return ModelSpec3D(
        title="cable_tension_only_shrinkage",
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=1, y=0, z=0)],
        materials=[Material3D(id=1, E=200e9, dens=0.0)],
        reals=[RealConst3D(id=1, A=0.01)],
        etypes=[ElemTypeDef3D(id=1, kind="CABLE", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 3)),
                    Boundary3D(node=2, dofs=(2, 3))],
        loads=[NodalLoad3D(node=2, dof=1, value=100000.0)],
        shrinkage_ecs=1e-4,
        cable_tension_only=True,
    )


def redundant_four_cables() -> ModelSpec3D:
    """四索冗余体系：索 4 退出后须重新激活，最终活动集为 {2,3,4}。"""
    anchors = [(1, 0.22062072, 1.24756569, 0),
               (2, -0.94193864, 0.80465423, 0),
               (3, -0.46722349, -0.80827693, 0),
               (4, 0.13528555, -1.22043602, 0),
               (5, 0.0, 0.0, 0.0)]
    return ModelSpec3D(
        title="cable_tension_only_reactivation",
        nodes=[Node3D(id=i, x=x, y=y, z=z) for i, x, y, z in anchors],
        materials=[Material3D(id=1, E=200e9, dens=0.0)],
        reals=[RealConst3D(id=1, A=0.01)],
        etypes=[ElemTypeDef3D(id=1, kind="CABLE", mat=1, real=1)],
        elements=[Element3D(id=i, etype=1, n1=i, n2=5) for i in range(1, 5)],
        boundaries=[Boundary3D(node=i, dofs=(1, 3)) for i in range(1, 5)]
                  + [Boundary3D(node=5, dofs=(3, 3))],
        loads=[NodalLoad3D(node=5, dof=1, value=1.48388874e6),
               NodalLoad3D(node=5, dof=2, value=6.3262964e5)],
        cable_tension_only=True,
    )


def main() -> int:
    import solver_3d

    m0 = three_cables()
    d0 = m0.to_dat()
    check("*CABLE_TENSION_ONLY" not in d0, "默认 .dat 不写只受拉关键字（逐位不变）")
    m1 = three_cables(tension_only=True)
    d1 = m1.to_dat()
    check("*CABLE_TENSION_ONLY" in d1, "opt-in 时写 *CABLE_TENSION_ONLY")
    check(d0.replace("*END", "*CABLE_TENSION_ONLY\n*END") == d1,
          "启用只受拉仅新增关键字一行，其余 .dat 逐位相同")
    check(solver_3d.detect_kind(m1) == "grillage3d", "只受拉路由到线性梁格内核")

    # 路由拒绝：垂度 / 无应力索长 / 阶段 / 非线性成桥 / 无 CABLE
    for label, model in (
        ("垂度 W=", three_cables(tension_only=True, W=100.0)),
        ("无应力索长 L0=", three_cables(tension_only=True, L0=1.5)),
    ):
        try:
            model.to_dat()
            check(False, f"含{label}时拒绝")
        except ValueError as exc:
            check("cable_stayed" in str(exc), f"含{label}时拒绝并路由到 cable_stayed")
    staged = three_cables(tension_only=True)
    staged.stages = [Stage3D(id=1)]
    try:
        staged.to_dat()
        check(False, "阶段模型 + 只受拉拒绝")
    except ValueError as exc:
        check("cable_stayed" in str(exc), "阶段模型 + 只受拉拒绝并路由到 cable_stayed")
    try:
        solver_3d.detect_kind(staged)
        check(False, "detect_kind 阶段冲突拒绝")
    except ValueError as exc:
        check("cable_stayed" in str(exc), "detect_kind 阶段冲突拒绝并路由")
    cb = three_cables(tension_only=True)
    cb.cable_bridge = CableBridge3D(system="EARTH")
    try:
        solver_3d.detect_kind(cb)
        check(False, "detect_kind 与 cable_bridge 互斥拒绝")
    except ValueError as exc:
        check("cable_stayed" in str(exc), "detect_kind 与 cable_bridge 互斥拒绝")
    no_cable = three_cables(tension_only=True)
    no_cable.elements = []
    try:
        no_cable.to_dat()
        check(False, "无 CABLE 单元时拒绝")
    except ValueError as exc:
        check("至少含一根 CABLE" in str(exc), "无 CABLE 单元时拒绝")

    # 有内核时真跑端到端
    try:
        spec = solver_3d.require("grillage3d")
    except Exception:  # noqa: BLE001
        print("SKIP  无 3D 线性内核，跳过端到端数值对拍")
        return 0
    import tempfile
    ea = 200e9 * 0.01
    with tempfile.TemporaryDirectory() as td:
        r0 = solver_3d.solve(m0, out_dir=pathlib.Path(td) / "off")
        r1 = solver_3d.solve(m1, out_dir=pathlib.Path(td) / "on")
        rs = solver_3d.solve(shrinkage_cable(), out_dir=pathlib.Path(td) / "shrink")
        rr = solver_3d.solve(redundant_four_cables(),
                             out_dir=pathlib.Path(td) / "reactivate")
    check(abs(r0.final_disp[(4, 1)] - 500.0 / (2.0 * ea)) < 1e-10,
          "关闭时两根水平索共同分担 +X 荷载")
    check(abs(r1.final_disp[(4, 1)] - 500.0 / ea) < 1e-10,
          "只受拉退出受压索后水平位移翻倍")
    check(abs(r1.final_disp[(4, 2)] + 1000.0 / ea) < 1e-10,
          "竖向受拉索承担 -Y 荷载不变")
    check(r1.meta.get("solver_tension_only") == "converged"
          and int(r1.meta.get("solver_tension_only_rounds") or 0) == 2,
          "内核诊断：两轮收敛")
    check(str(r1.meta.get("solver_tension_only_deactivated")) == "2",
          "内核诊断：受压索 2 退出")
    check(abs(float(r1.meta.get("solver_tension_only_min_active_n") or 0) - 500.0) < 1e-6,
          "内核诊断：末轮激活索最小轴力为 500 N 拉力（无受压索）")
    check(r1.converged and r1.iterations == 2, "SolveResult 收敛状态与迭代轮数一致")
    check(any("只受拉活动集迭代" in d for d in r1.diagnostics),
          "诊断文本披露活动集语义")
    check(not any("按可压桁架计算" in d for d in r1.diagnostics),
          "启用只受拉时不再沿用「可压桁架」措辞")
    check(rs.meta.get("solver_tension_only") == "converged"
          and not rs.meta.get("solver_tension_only_deactivated")
          and int(rs.meta.get("solver_tension_only_rounds") or 0) == 1,
          "收缩/初应变项进入轴力判据，单索保持激活")
    check(abs(rs.final_disp[(2, 1)] + 5e-5) < 1e-12
          and abs(float(rs.meta.get("solver_tension_only_min_active_n")) - 1e5) < 1e-3,
          "收缩单索位移 -5e-5 m、恢复拉力 +1e5 N")
    check(rr.meta.get("solver_tension_only") == "converged"
          and str(rr.meta.get("solver_tension_only_deactivated")) == "1"
          and int(rr.meta.get("solver_tension_only_rounds") or 0) == 3,
          "冗余四索经退出/重新激活三轮收敛，仅索 1 退出")
    check(abs(rr.final_disp[(5, 1)] - 1.0017109008e-3) < 2e-8
          and abs(rr.final_disp[(5, 2)] - 1.7459410163e-4) < 2e-8,
          "重新激活后位移命中最终活动集闭式解")
    print(f"\n{N}/{N} 只受拉守卫通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
