#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""守卫：施工/调索统一审计表（§55）。

验证：逐索逐阶段把内核 T/L0、解析 L0、自重口径汇总到一张表；
两端固定时 L0 偏差可忽略，活动端按边界单列；默认零污染、不改模型。
内核缺席时真跑步骤显式 SKIP。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for p in (ROOT, HERE):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import cable_stage_audit as audit  # noqa: E402
import cable_l0_anchor as anchor  # noqa: E402
import cable_self_weight as csw  # noqa: E402
import midas_cable_tuning_closure as cc  # noqa: E402
from model_spec_3d import (  # noqa: E402
    Boundary3D, Element3D, ElemTypeDef3D, Material3D, ModelSpec3D,
    Node3D, RealConst3D, Stage3D,
)
from solver_3d import solve as solve_registered  # noqa: E402
from solver_3d import solvers  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []
OUT = ROOT / "out" / "cable_stage_audit"
EVIDENCE: dict[str, Any] = {"section": "§55", "scope": "施工/调索统一审计表"}


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def rel(a: float, b: float) -> float:
    return abs(float(a) - float(b)) / max(abs(float(a)), abs(float(b)), 1e-30)


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    caps = solvers()
    has_nl = bool(caps.get("stage_nl").available()) if "stage_nl" in caps else False
    EVIDENCE["kernels"] = {"stage_nl": has_nl}

    # ---- 离线：统一审计表结构 / 零污染 ----
    m = cc.build_multi_cable_stage_model(
        {1: 200000.0, 2: 300000.0}, L_m=10.0, A_m2=0.01, E_Pa=2.0e11,
        drop_m=5.0, real_W=7700.0, spring_k=1.0e7)
    # 目标索力写在阶段里，审计才能从模型读到 target
    m.stages[0].tensions = {1: 200000.0, 2: 300000.0}
    dat_before = m.to_dat()
    # 没有 SolveResult 时不构造审计（接口要求 result）
    class FakeResult:
        kind = "stage_nl"
        stage_cables = {
            (1, 1): {"T": 200000.0, "L0": 11.2226},
            (1, 2): {"T": 300000.0, "L0": 11.1999},
        }

    a = audit.build_stage_audit(m, FakeResult())
    check("两索一行", len(a.rows) == 2, f"rows={len(a.rows)}")
    check("审计不改模型 .dat", m.to_dat() == dat_before)
    check("表结构完整", "cable_stage_audit_table" in a.tables()
          and len(a.tables()["cable_stage_audit_table"]["headers"]) == 12)
    check("目标索力读回", all(r.target_T_N > 0 for r in a.rows),
          str([r.target_T_N for r in a.rows]))
    check("活动端边界登记", all(r.boundary == "活动/弹簧端" for r in a.rows))
    check("自重口径登记为 horizontal",
          all(r.weight_projection == "horizontal" for r in a.rows))
    check("等效自重非零", all(r.equiv_load_N > 0 for r in a.rows),
          str([round(r.equiv_load_N) for r in a.rows]))
    check("目标命中残差为 0", all(r.T_residual_rel <= 1e-12 for r in a.rows))

    # 另一种投影口径可切换且只改登记
    a2 = audit.build_stage_audit(m, FakeResult(), weight_projection="chord")
    check("投影口径可切换不改模型",
          all(r.weight_projection == "chord" for r in a2.rows)
          and m.to_dat() == dat_before)
    check("弦长投影等效自重更大",
          a2.rows[0].equiv_load_N > a.rows[0].equiv_load_N,
          f"horizontal={a.rows[0].equiv_load_N:.0f}, chord={a2.rows[0].equiv_load_N:.0f}")

    # ---- 边界三态（§59）：竖向自由端不得误判为两端固定 ----
    def mk_boundary_probe(bs: list[Boundary3D]) -> ModelSpec3D:
        return ModelSpec3D(
            title="boundary state probe",
            nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=10, y=0, z=0)],
            materials=[Material3D(id=1, E=2.0e11)],
            reals=[RealConst3D(id=1, A=0.01, IY=1e-6, IZ=1e-6, J=1e-6, W=7700.0)],
            etypes=[ElemTypeDef3D(id=1, kind="CABLE", mat=1, real=1)],
            elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
            boundaries=bs,
        )

    hard_probe = mk_boundary_probe(
        [Boundary3D(node=1, dofs=(1, 3)), Boundary3D(node=2, dofs=(1, 3))])
    split_probe = mk_boundary_probe(
        [Boundary3D(node=1, dofs=(1, 3)),
         Boundary3D(node=2, dofs=(2, 2)), Boundary3D(node=2, dofs=(3, 3))])
    spring_probe = mk_boundary_probe(
        [Boundary3D(node=1, dofs=(1, 3)),
         Boundary3D(node=2, dofs=(2, 3), k=1.0e7)])
    free_z_probe = mk_boundary_probe(
        [Boundary3D(node=1, dofs=(1, 3)), Boundary3D(node=2, dofs=(1, 1))])
    no_bc_probe = mk_boundary_probe([Boundary3D(node=1, dofs=(1, 3))])
    state_cases = [
        ("hard", hard_probe, "两端固定"),
        ("split_yz", split_probe, "两端固定"),
        ("spring", spring_probe, "活动/弹簧端"),
        ("free_z", free_z_probe, "竖向自由端"),
        ("no_bc", no_bc_probe, "竖向自由端"),
    ]
    for label, probe, expect in state_cases:
        got, is_fixed = audit._boundary_state(probe, 1)
        check(f"边界三态 {label}", got == expect and is_fixed == (expect == "两端固定"),
              f"got={got}, is_fixed={is_fixed}, expect={expect}")
    check("单节点竖向状态 free", audit._vertical_support(free_z_probe, 2) == "free")
    check("单节点竖向状态 spring",
          audit._vertical_support(spring_probe, 2) == "spring")
    check("单节点竖向状态 fixed",
          audit._vertical_support(hard_probe, 2) == "fixed")

    # 自由端模型端到端：解析 L0 偏差不可当内核误差，须登记 issue；不改模型
    free_probe = mk_boundary_probe(
        [Boundary3D(node=1, dofs=(1, 3)), Boundary3D(node=2, dofs=(1, 1))])
    free_probe.stages = [Stage3D(id=1, activate=[1], tensions={1: 200000.0})]
    free_dat_before = free_probe.to_dat()

    class FreeResult:
        kind = "stage_nl"
        stage_cables = {(1, 1): {"T": 200000.0, "L0": 11.2226}}

    a_free = audit.build_stage_audit(free_probe, FreeResult())
    check("自由端标签登记", a_free.rows[0].boundary == "竖向自由端",
          a_free.rows[0].boundary)
    check("自由端登记 issue 非内核误差",
          any("自由端" in s and "不适用" in s and "内核误差" in s
              for s in a_free.issues),
          str(a_free.issues))
    check("自由端审计不改模型 .dat", free_probe.to_dat() == free_dat_before)

    # ---- 真跑：内核回读 → 审计表 ----
    if has_nl:
        # 两端一次性约束 1-3 自由度（build_multi 的拆条约束 dof1 自由，不收敛）
        m_real = ModelSpec3D(
            title="stage audit fixed probe",
            nodes=[Node3D(id=1, x=0, y=0, z=0),
                   Node3D(id=2, x=10, y=0, z=-5)],
            materials=[Material3D(id=1, E=2.0e11)],
            reals=[RealConst3D(id=1, A=0.01, IY=1e-6, IZ=1e-6, J=1e-6,
                               G=2.0e11 / 2.6, W=7700.0)],
            etypes=[ElemTypeDef3D(id=1, kind="CABLE", mat=1, real=1)],
            elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
            boundaries=[Boundary3D(node=1, dofs=(1, 3)),
                        Boundary3D(node=2, dofs=(1, 3))],
            stages=[Stage3D(id=1, activate=[1], tensions={1: 200000.0})],
        )
        r_real = solve_registered(
            m_real, kind="stage_nl", out_dir=OUT, dat_name="audit_fixed.dat")
        a_real = audit.build_stage_audit(m_real, r_real)
        check("真跑审计表有行", len(a_real.rows) == 1)
        row = a_real.rows[0]
        check("两端固定解析 L0≈内核 L0",
              row.boundary == "两端固定" and row.L0_rel_diff <= 1e-5,
              f"analytic={row.analytic_L0_m:.6f}, kernel={row.kernel_L0_m:.6f}, "
              f"rel={row.L0_rel_diff:.2e}")
        check("真跑目标索力命中", row.T_residual_rel <= 1e-3,
              f"T={row.achieved_T_N:.0f} N")
        EVIDENCE["real"] = row.model_dump()
    else:
        check("内核真跑（stage_nl 缺席，SKIP）", True, "SKIP")

    # 三模块表并存不冲突
    merged: dict[str, Any] = {}
    merged.update(a.tables())
    merged.update(csw.CableWeightLoadResult(
        stage_id=1, projection="horizontal").tables())
    merged.update(anchor.L0AnchorResult().tables())
    check("三模块表键不冲突", len(merged) == 3, str(sorted(merged)))

    ok = sum(1 for _, good, _ in CHECKS if good)
    for name, good, detail in CHECKS:
        print(f"{'PASS' if good else 'FAIL'} {name}" + (f"  {detail}" if detail else ""))
    print(f"verify_cable_stage_audit: {ok}/{len(CHECKS)}")
    EVIDENCE["checks"] = [{"name": n, "ok": g, "detail": d} for n, g, d in CHECKS]
    EVIDENCE["summary"] = {"passed": ok, "total": len(CHECKS)}
    (OUT / "stage_audit.json").write_text(
        json.dumps(EVIDENCE, ensure_ascii=False, indent=2), encoding="utf-8")
    return 0 if ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
