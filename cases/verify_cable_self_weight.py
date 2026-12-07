#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""守卫：索自重等效节点荷载通道（§53）。

不宣称与 Midas 分布自重逐值相等；只验证三件事：
1. 折算口径可解析复核：水平投影/弦长、两端各半、平衡自检；
2. opt-in 零污染 + 幂等：默认模型不写 `*STAGE_LOAD`，重复调用不叠加；
3. 真跑时内核确实把等效荷载计入：有荷载 vs 无荷载的位移可分。
内核缺席时真跑步骤显式 SKIP，离线口径与负例始终检查。
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for p in (ROOT, HERE):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import cable_self_weight as csw  # noqa: E402
import midas_cable_tuning_closure as cc  # noqa: E402
from model_spec_3d import (  # noqa: E402
    Boundary3D, Element3D, ElemTypeDef3D, Material3D, ModelSpec3D,
    Node3D, RealConst3D, Stage3D,
)
from solver_3d import solve as solve_registered  # noqa: E402
from solver_3d import solvers  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []
OUT = ROOT / "out" / "cable_self_weight"
EVIDENCE: dict[str, Any] = {
    "section": "§53",
    "scope": "索自重等效节点荷载通道；不与 Midas 分布自重逐值等价",
    "kernels": {},
    "analytic": {},
}


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def rel(a: float, b: float) -> float:
    return abs(float(a) - float(b)) / max(abs(float(a)), abs(float(b)), 1e-30)


def build_probe(*, W: float, drop: float = 0.0, spring_k: float = 1.0e7) -> Any:
    """一根 CABLE + 活动端弹簧，W 只在 real 上（内核不会当荷载）。"""
    return cc.build_multi_cable_stage_model(
        {1: 0.0} if False else {1: 200000.0},
        L_m=10.0, A_m2=0.01, E_Pa=2.0e11,
        drop_m=drop, real_W=W, spring_k=spring_k)


def stage_lcz(res: Any) -> dict[int, dict[int, float]]:
    """把 solve 的 disp 整理成 {stage_id: {dof: value}}（1 号节点）。"""
    out: dict[int, dict[int, float]] = {}
    for (node, dof), pair in (getattr(res, "disp", {}) or {}).items():
        o = out.setdefault(int(node), {})
        o[int(dof)] = float(pair[0])
    return out


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    caps = solvers()
    EVIDENCE["kernels"] = {
        "grillage3d": bool(caps.get("grillage3d").available())
        if "grillage3d" in caps else False,
    }

    # ---- 1. 解析锚点：水平索 W=7700 N/m，Lh=10 m，总重 77000 N，两端各 -38500 N ----
    m_h = build_probe(W=7700.0, drop=0.0)
    loads_h, warn_h = csw.cable_weight_nodal_loads(m_h)
    check("水平索只折算一根", len(loads_h) == 1)
    if loads_h:
        c = loads_h[0]
        check("参考长度=水平投影 10 m",
              rel(c.reference_length_m, 10.0) <= 1e-12,
              f"ref={c.reference_length_m:g}")
        check("两端荷载各 -W·Lh/2",
              rel(c.load_i_N, -38500.0) <= 1e-12
              and rel(c.load_j_N, -38500.0) <= 1e-12,
              f"i={c.load_i_N:g}, j={c.load_j_N:g}")
        eq = csw.cable_weight_equilibrium(loads_h)
        check("静力平衡自检", eq["equilibrium_ok"]
              and rel(eq["applied_load_sum_N"], -77000.0) <= 1e-12,
              f"sum={eq['applied_load_sum_N']:g} N")
        EVIDENCE["analytic"]["horizontal"] = eq

    # 斜索：水平投影 10、弦长 sqrt(10²+5²)=11.18034
    m_s = build_probe(W=7700.0, drop=5.0)
    loads_s, warn_s = csw.cable_weight_nodal_loads(m_s, projection="horizontal")
    loads_c, warn_c = csw.cable_weight_nodal_loads(m_s, projection="chord")
    check("斜索两种口径登记不同",
          any("水平投影" in w and "口径不同" in w for w in warn_s),
          "; ".join(warn_s)[:160])
    if loads_s and loads_c:
        check("水平投影总重 77000 N",
              rel(loads_s[0].total_weight_N, -77000.0) <= 1e-12)
        check("弦长总重 W·√(10²+5²)",
              rel(loads_c[0].total_weight_N,
                  -7700.0 * (125.0 ** 0.5)) <= 1e-12,
              f"chord={loads_c[0].total_weight_N:g} N")
        EVIDENCE["analytic"]["slope"] = {
            "horizontal_total_N": loads_s[0].total_weight_N,
            "chord_total_N": loads_c[0].total_weight_N,
        }

    # ---- 1b. 回归：两根索共享节点，等值荷载必须各挂一次（重数非集合）----
    shared = ModelSpec3D(
        title="shared node",
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=10, y=0, z=0),
               Node3D(id=3, x=20, y=0, z=0)],
        materials=[Material3D(id=1, E=2e11)],
        reals=[RealConst3D(id=1, A=0.01, IY=1e-6, IZ=1e-6, J=1e-6,
                           G=2e11 / 2.6, W=7700.0)],
        etypes=[ElemTypeDef3D(id=1, kind="CABLE", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=1, n1=2, n2=3)],
        boundaries=[Boundary3D(node=1, dofs=(1, 3)),
                    Boundary3D(node=2, dofs=(2, 2)),
                    Boundary3D(node=3, dofs=(2, 2)),
                    Boundary3D(node=3, dofs=(3, 3))],
        stages=[Stage3D(id=1, activate=[1, 2])],
    )
    rs = csw.apply_cable_self_weight(shared)
    by_node: dict[int, float] = {}
    for ld in shared.stages[0].loads:
        by_node[ld.node] = by_node.get(ld.node, 0.0) + ld.value
    check("共享节点：等值荷载各挂一次",
          rs.applied_count == 4 and rs.skipped_count == 0
          and rel(by_node.get(2, 0.0), -77000.0) <= 1e-12
          and rel(sum(by_node.values()), -154000.0) <= 1e-12,
          f"node2={by_node.get(2):g}, sum={sum(by_node.values()):g}")
    dat_shared = shared.to_dat()
    rs2 = csw.apply_cable_self_weight(shared)
    check("共享节点：重复调用仍幂等",
          rs2.applied_count == 0 and rs2.skipped_count == 4
          and shared.to_dat() == dat_shared,
          f"applied={rs2.applied_count}, skipped={rs2.skipped_count}")
    EVIDENCE["analytic"]["shared_node"] = {
        "node_loads_N": by_node, "total_N": sum(by_node.values()),
    }

    # ---- 1c. 回归：3D 横向偏移斜索，水平投影必须含 y 分量 ----
    lateral = ModelSpec3D(
        title="lateral",
        nodes=[Node3D(id=1, x=0, y=0, z=0),
               Node3D(id=2, x=10, y=10, z=-5)],
        materials=[Material3D(id=1, E=2e11)],
        reals=[RealConst3D(id=1, A=0.01, IY=1e-6, IZ=1e-6, J=1e-6,
                           G=2e11 / 2.6, W=7700.0)],
        etypes=[ElemTypeDef3D(id=1, kind="CABLE", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        stages=[Stage3D(id=1, activate=[1])],
    )
    lat_loads, _ = csw.cable_weight_nodal_loads(lateral)
    if lat_loads:
        expect_h = math.sqrt(10.0 ** 2 + 10.0 ** 2)
        check("3D 横向斜索水平投影含 y 分量",
              rel(lat_loads[0].reference_length_m, expect_h) <= 1e-12
              and rel(lat_loads[0].total_weight_N,
                      -7700.0 * expect_h) <= 1e-12,
              f"ref={lat_loads[0].reference_length_m:.4f} m, "
              f"total={lat_loads[0].total_weight_N:.2f} N")
        EVIDENCE["analytic"]["lateral"] = {
            "reference_length_m": lat_loads[0].reference_length_m,
            "total_weight_N": lat_loads[0].total_weight_N,
        }

    # ---- 2. opt-in 零污染 + 幂等 ----
    check("默认模型不含 *STAGE_LOAD",
          "*STAGE_LOAD" not in build_probe(W=7700.0).to_dat())
    m_idem = build_probe(W=7700.0)
    r1 = csw.apply_cable_self_weight(m_idem)
    dat1 = m_idem.to_dat()
    r2 = csw.apply_cable_self_weight(m_idem)
    check("首次施加 2 条", r1.applied_count == 2 and r1.skipped_count == 0,
          f"applied={r1.applied_count}")
    check("重复调用幂等不叠加",
          r2.applied_count == 0 and r2.skipped_count == 2
          and m_idem.to_dat() == dat1,
          f"applied={r2.applied_count}, skipped={r2.skipped_count}")
    check("施加后写出 *STAGE_LOAD", "*STAGE_LOAD" in dat1)
    bad = False
    try:
        csw.apply_cable_self_weight(m_idem, projection="diagonal")
    except ValueError:
        bad = True
    check("非法投影口径拒绝", bad)

    # W=0 不折算
    m_zero = build_probe(W=0.0)
    zl, zw = csw.cable_weight_nodal_loads(m_zero)
    check("W=0 不产生荷载", not zl and any("W=0" in w for w in zw))

    # ---- 3. 真跑：内核确实把等效荷载计入 ----
    if EVIDENCE["kernels"]["grillage3d"]:
        m_noload = build_probe(W=7700.0)
        m_load = build_probe(W=7700.0)
        csw.apply_cable_self_weight(m_load)
        r_noload = solve_registered(
            m_noload, kind="grillage3d", out_dir=OUT, dat_name="noload.dat")
        r_load = solve_registered(
            m_load, kind="grillage3d", out_dir=OUT, dat_name="load.dat")
        dz0 = stage_lcz(r_noload).get(2, {}).get(3, 0.0)
        dz1 = stage_lcz(r_load).get(2, {}).get(3, 0.0)
        check("无荷载模型竖向位移为 0", abs(dz0) <= 1e-12, f"dz0={dz0:g}")
        check("等效荷载被内核计入位移", abs(dz1) > 1e-6, f"dz1={dz1:.6g} m")
        # 线性：荷载翻倍 → 位移翻倍
        m_double = build_probe(W=15400.0)
        csw.apply_cable_self_weight(m_double)
        r_double = solve_registered(
            m_double, kind="grillage3d", out_dir=OUT, dat_name="double.dat")
        dz2 = stage_lcz(r_double).get(2, {}).get(3, 0.0)
        check("线性倍数：W 翻倍位移翻倍",
              rel(dz2, 2.0 * dz1) <= 1e-6, f"dz2/dz1={dz2 / dz1:.6g}")
        EVIDENCE["analytic"]["solve"] = {
            "dz_noload_m": dz0, "dz_load_m": dz1, "dz_double_m": dz2,
        }
    else:
        check("内核真跑（grillage3d 缺席，SKIP）", True, "SKIP")

    ok = sum(1 for _, good, _ in CHECKS if good)
    for name, good, detail in CHECKS:
        print(f"{'PASS' if good else 'FAIL'} {name}" + (f"  {detail}" if detail else ""))
    print(f"verify_cable_self_weight: {ok}/{len(CHECKS)}")
    EVIDENCE["checks"] = [
        {"name": n, "ok": g, "detail": d} for n, g, d in CHECKS
    ]
    EVIDENCE["summary"] = {"passed": ok, "total": len(CHECKS)}
    (OUT / "self_weight.json").write_text(
        json.dumps(EVIDENCE, ensure_ascii=False, indent=2), encoding="utf-8")
    return 0 if ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
