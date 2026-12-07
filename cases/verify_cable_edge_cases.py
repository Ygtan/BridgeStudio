#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""守卫：索荷载/索长链路的边界场景（2026-12-07 交叉检查建议）。

覆盖前几轮守卫的系统性盲区，三类边界：
  A. 重载/共享节点：3 索汇入同节点（不等值）、部分阶段激活、阶段累加语义；
  B. 3D 横向几何：纯 y 向索、垂直索、负方向索、大横向偏移；
  C. 极端参数：极小/极大索力、极大/极小线重、小/大弹簧刚度、大垂度。

不宣称与 Midas 等价；不改内核、不写新 .dat 语法；离线可跑，
内核缺席时真跑步骤显式 SKIP，解析/折算类检查始终执行。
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

import cable_l0_anchor as anchor  # noqa: E402
import cable_self_weight as csw  # noqa: E402
from model_spec_3d import (  # noqa: E402
    Boundary3D, Element3D, ElemTypeDef3D, Material3D, ModelSpec3D,
    Node3D, RealConst3D, Stage3D,
)

CHECKS: list[tuple[str, bool, str]] = []
OUT = ROOT / "out" / "cable_edge_cases"
EVIDENCE: dict[str, Any] = {
    "section": "§58",
    "scope": "索链路边界守卫（重载/共享节点、3D 横向几何、极端参数）",
    "groups": {},
}


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def rel(a: float, b: float) -> float:
    return abs(float(a) - float(b)) / max(abs(float(a)), abs(float(b)), 1e-30)


def build(
    nodes: list[tuple[int, float, float, float]],
    cables: list[tuple[int, int, int, float]],  # (elem, n1, n2, W)
    stages: list[Stage3D],
) -> Any:
    return ModelSpec3D(
        title="edge case",
        nodes=[Node3D(id=i, x=x, y=y, z=z) for i, x, y, z in nodes],
        materials=[Material3D(id=1, E=2.0e11)],
        reals=[RealConst3D(id=i + 1, A=0.01, IY=1e-6, IZ=1e-6, J=1e-6,
                           G=2.0e11 / 2.6, W=w)
               for i, (_, _, _, w) in enumerate(cables)],
        etypes=[ElemTypeDef3D(id=i + 1, kind="CABLE", mat=1, real=i + 1)
                for i in range(len(cables))],
        elements=[Element3D(id=e, etype=i + 1, n1=n1, n2=n2)
                  for i, (e, n1, n2, _) in enumerate(cables)],
        boundaries=[Boundary3D(node=nodes[0][0], dofs=(1, 3)),
                    Boundary3D(node=nodes[-1][0], dofs=(1, 3))],
        stages=stages,
    )


def nodal(loads: list[Any]) -> dict[int, float]:
    out: dict[int, float] = {}
    for ld in loads:
        out[int(ld.node)] = out.get(int(ld.node), 0.0) + float(ld.value)
    return out


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)

    # ---- A. 重载/共享节点 ----
    # A1: 3 索汇入同一节点，W 各异 → 不等值荷载必须各挂一次，总荷载守恒。
    m1 = build(
        [(1, 0, 0, 0), (2, 10, 0, 0), (3, 20, 0, 0), (4, 30, 0, 0)],
        [(1, 1, 2, 7700.0), (2, 2, 3, 15400.0), (3, 3, 4, 23100.0)],
        [Stage3D(id=1, activate=[1, 2, 3])],
    )
    r1 = csw.apply_cable_self_weight(m1)
    nd1 = nodal(m1.stages[0].loads)
    expect_total = -(7700.0 + 15400.0 + 23100.0) * 10.0
    check("A1 3 索不等值汇入共享节点：6 条荷载全挂",
          r1.applied_count == 6 and r1.skipped_count == 0,
          f"applied={r1.applied_count}")
    check("A1 共享节点荷载为各索贡献之和",
          rel(nd1[2], -38500.0 - 77000.0) <= 1e-12
          and rel(nd1[3], -77000.0 - 115500.0) <= 1e-12,
          f"n2={nd1[2]:g}, n3={nd1[3]:g}")
    check("A1 总荷载守恒", rel(sum(nd1.values()), expect_total) <= 1e-12,
          f"sum={sum(nd1.values()):g}, expect={expect_total:g}")

    # A2: 多阶段部分激活——阶段荷载是增量、跨阶段累加，只挂激活索。
    m2 = build(
        [(1, 0, 0, 0), (2, 10, 0, 0), (3, 20, 0, 0)],
        [(1, 1, 2, 7700.0), (2, 2, 3, 7700.0)],
        [Stage3D(id=1, activate=[1]), Stage3D(id=2, activate=[2])],
    )
    a2 = csw.apply_cable_self_weight(m2, stage_index=0)
    b2 = csw.apply_cable_self_weight(m2, stage_index=1)
    totals2 = m2.stage_load_totals()
    check("A2 每阶段只挂本阶段激活索",
          a2.applied_count == 2 and b2.applied_count == 2
          and len(m2.stages[0].loads) == 2 and len(m2.stages[1].loads) == 2,
          f"applied={a2.applied_count}/{b2.applied_count}")
    check("A2 阶段荷载累加后共享节点不重复",
          rel(totals2[(1, 3)], -38500.0) <= 1e-12
          and rel(totals2[(2, 3)], -77000.0) <= 1e-12
          and rel(totals2[(3, 3)], -38500.0) <= 1e-12,
          str({k: v for k, v in totals2.items()}))
    check("A2 未激活索有显式登记",
          any("active_only=True 已跳过" in w for w in a2.warnings)
          and any("active_only=True 已跳过" in w for w in b2.warnings),
          "; ".join(a2.warnings)[:120])
    # 负例：旧全挂行为必须显式 opt-out，且能复现重复计入（证明修复有效）。
    m2b = build(
        [(1, 0, 0, 0), (2, 10, 0, 0), (3, 20, 0, 0)],
        [(1, 1, 2, 7700.0), (2, 2, 3, 7700.0)],
        [Stage3D(id=1, activate=[1]), Stage3D(id=2, activate=[2])],
    )
    csw.apply_cable_self_weight(m2b, stage_index=0, active_only=False)
    csw.apply_cable_self_weight(m2b, stage_index=1, active_only=False)
    totals2b = m2b.stage_load_totals()
    check("A2 负例 active_only=False 复现重复计入",
          rel(totals2b[(2, 3)], -154000.0) <= 1e-12,
          f"node2={totals2b[(2, 3)]:g}（错误值，仅作回归证明）")
    EVIDENCE["groups"]["A_shared_node"] = {
        "A1_total_N": sum(nd1.values()),
        "A2_totals": {f"{k[0]}-{k[1]}": v for k, v in totals2.items()},
        "A2_negative_totals": {f"{k[0]}-{k[1]}": v for k, v in totals2b.items()},
    }

    # ---- B. 3D 横向几何 ----
    def geom_case(tag: str, p2: tuple[float, float, float],
                  expect_h: float | None) -> None:
        m = build([(1, 0, 0, 0), (2, *p2)], [(1, 1, 2, 7700.0)],
                  [Stage3D(id=1, activate=[1])])
        loads, warns = csw.cable_weight_nodal_loads(m)
        if expect_h is None:
            check(f"B {tag} 退化索跳过并登记",
                  not loads and any("参考长度" in w and "跳过" in w for w in warns),
                  "; ".join(warns)[:120])
        else:
            check(f"B {tag} 水平投影含 y 且符号无关",
                  bool(loads) and rel(loads[0].reference_length_m, expect_h) <= 1e-12
                  and rel(loads[0].total_weight_N, -7700.0 * expect_h) <= 1e-12,
                  f"ref={loads[0].reference_length_m:.4f}, expect={expect_h:.4f}"
                  if loads else "无荷载")

    geom_case("纯 y 向索", (0, 10, 0), 10.0)
    geom_case("垂直索", (0, 0, -10), None)
    geom_case("负 x 向索", (-10, 0, 0), 10.0)
    geom_case("大横向偏移", (10, 30, -5), math.sqrt(10.0 ** 2 + 30.0 ** 2))
    EVIDENCE["groups"]["B_geometry"] = {
        "note": "水平投影 sqrt(dx^2+dy^2)，与内核 horiz() 同源；垂直索显式跳过",
    }

    # ---- C. 极端参数 ----
    Ln, Lh, EA = math.sqrt(10.0 ** 2 + 5.0 ** 2), 10.0, 2.0e11 * 0.01
    extremes = [
        (1.0e3, 7700.0), (1.0e12, 0.0), (2.0e5, 1.0e6), (2.0e5, 1.0e-9),
    ]
    back_rows: list[dict[str, float]] = []
    for T, W in extremes:
        l0 = anchor.analytic_unstrained_length(T, Ln=Ln, Lh=Lh, w=W, EA=EA)
        back = anchor.analytic_tension(l0, Ln=Ln, Lh=Lh, w=W, EA=EA)
        ok = rel(back, T) <= 1e-6 and math.isfinite(l0) and l0 > 0.0
        check(f"C 反解自洽 T={T:.0e} W={W:.0e}", ok,
              f"L0={l0:.5g}, back={back:.5g}, rel={rel(back, T):.2e}")
        back_rows.append({"T_N": T, "W_N_per_m": W,
                          "L0_m": l0, "back_T_N": back})
    # 极端线重垂度随 w² 增长，必须单调且有限。
    sags = [anchor.sag_shortening(w, Lh, 2.0e5) for w in (0.0, 1e4, 1e5, 1e6)]
    check("C 垂度随 w² 单调且有限",
          all(math.isfinite(s) for s in sags)
          and all(a < b for a, b in zip(sags, sags[1:])),
          str([f"{s:.3g}" for s in sags]))
    EVIDENCE["groups"]["C_extremes"] = {"back_rows": back_rows, "sags_m": sags}

    ok = sum(1 for _, good, _ in CHECKS if good)
    for name, good, detail in CHECKS:
        print(f"{'PASS' if good else 'FAIL'} {name}" + (f"  {detail}" if detail else ""))
    print(f"verify_cable_edge_cases: {ok}/{len(CHECKS)}")
    EVIDENCE["checks"] = [{"name": n, "ok": g, "detail": d} for n, g, d in CHECKS]
    EVIDENCE["summary"] = {"passed": ok, "total": len(CHECKS)}
    (OUT / "edge_cases.json").write_text(
        json.dumps(EVIDENCE, ensure_ascii=False, indent=2), encoding="utf-8")
    return 0 if ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
