#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""守卫：目标索力→无应力索长 L0 独立解析锚点（§54）。

验证三件事：
1. 闭式解与内核初值公式同源：两端固定单索，解析 L0 与内核回读 L0 吻合；
2. 反解自洽：analytic_tension(analytic_unstrained_length(T)) ≈ T；
3. 边界口径：活动端弹簧时因节点位移分离，按边界标签登记，不谎称一致。
内核缺席时真跑步骤显式 SKIP，离线闭式始终检查。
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
from model_spec_3d import (  # noqa: E402
    Boundary3D, Element3D, ElemTypeDef3D, Material3D, ModelSpec3D,
    Node3D, RealConst3D, Stage3D,
)
from solver_3d import solve as solve_registered  # noqa: E402
from solver_3d import solvers  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []
OUT = ROOT / "out" / "cable_l0_anchor"
EVIDENCE: dict[str, Any] = {"section": "§54", "scope": "L0 独立解析锚点", "analytic": {}}


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def rel(a: float, b: float) -> float:
    return abs(float(a) - float(b)) / max(abs(float(a)), abs(float(b)), 1e-30)


def build(T: float, drop: float, W: float, spring: bool) -> Any:
    L = 10.0
    end = ([Boundary3D(node=2, dofs=(1, 3), k=1.0e7)] if spring
           else [Boundary3D(node=2, dofs=(1, 3))])
    return ModelSpec3D(
        title="L0 anchor probe",
        nodes=[Node3D(id=1, x=0, y=0, z=0),
               Node3D(id=2, x=L, y=0, z=-drop)],
        materials=[Material3D(id=1, E=2.0e11)],
        reals=[RealConst3D(id=1, A=0.01, IY=1e-6, IZ=1e-6, J=1e-6,
                           G=2.0e11 / 2.6, W=float(W))],
        etypes=[ElemTypeDef3D(id=1, kind="CABLE", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 3))] + end,
        stages=[Stage3D(id=1, activate=[1], tensions={1: float(T)})],
    )


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    caps = solvers()
    has_kernel = bool(caps.get("stage_nl").available()) if "stage_nl" in caps else False
    EVIDENCE["kernels"] = {"stage_nl": has_kernel}

    T = 200000.0
    Ln, Lh = math.sqrt(10.0 ** 2 + 5.0 ** 2), 10.0
    EA = 2.0e11 * 0.01

    # ---- 1. 离线闭式：sag / L0 / 反解自洽 ----
    s = anchor.sag_shortening(7700.0, Lh, T)
    check("垂度缩短闭式 s=w²Lh³/(24T²)",
          rel(s, 7700.0 ** 2 * Lh ** 3 / (24.0 * T * T)) <= 1e-12,
          f"s={s:.8g} m")
    l0 = anchor.analytic_unstrained_length(T, Ln=Ln, Lh=Lh, w=7700.0, EA=EA)
    check("L0 含垂度缩短",
          rel(l0, (Ln + s) / (1.0 + T / EA)) <= 1e-12, f"L0={l0:.6f} m")
    check("w=0 退化为 Ln/(1+T/EA)",
          rel(anchor.analytic_unstrained_length(T, Ln=Ln, Lh=Lh, w=0.0, EA=EA),
              Ln / (1.0 + T / EA)) <= 1e-12)
    back = anchor.analytic_tension(l0, Ln=Ln, Lh=Lh, w=7700.0, EA=EA)
    check("反解自洽 T(解析 L0)≈T", rel(back, T) <= 1e-6,
          f"back={back:.4f} N, rel={rel(back, T):.2e}")
    bad = False
    try:
        anchor.sag_shortening(100.0, 10.0, -1.0)
    except ValueError:
        bad = True
    check("T≤0 显式拒绝", bad)
    bad2 = False
    try:
        anchor.analytic_tension(l0, Ln=Ln, Lh=Lh, w=0.0, EA=EA,
                                T_lo=1.0, T_hi=10.0)  # 区间不同号
    except ValueError:
        bad2 = True
    check("反解区间不同号拒绝", bad2)
    # 回归：默认二分区间上界 1e9 不足以覆盖 T>1e9 的 L0，须自适应扩展。
    # 显式给窄区间时仍拒绝（上面的 bad2），两种语义并存。
    back_large = []
    for t_big in (2.0e9, 5.0e9):
        l0_big = anchor.analytic_unstrained_length(
            t_big, Ln=Ln, Lh=Lh, w=0.0, EA=EA)
        back_large.append(anchor.analytic_tension(
            l0_big, Ln=Ln, Lh=Lh, w=0.0, EA=EA))
    check("大索力反解自适应扩展区间",
          all(rel(b, t) <= 1e-6
              for b, t in zip(back_large, (2.0e9, 5.0e9))),
          str([f"{b:.3g}" for b in back_large]))
    EVIDENCE["analytic"]["closed_form"] = {
        "sag_m": s, "L0_m": l0, "back_T_N": back,
    }

    # ---- 2. 真跑：两端固定解析 vs 内核；活动端单列 ----
    rows: list[anchor.L0AnchorRow] = []
    for W in (0.0, 7700.0, 20000.0):
        l0a = anchor.analytic_unstrained_length(T, Ln=Ln, Lh=Lh, w=W, EA=EA)
        sag_w = anchor.sag_shortening(W, Lh, T)
        if has_kernel:
            for spring in (False, True):
                r = solve_registered(
                    build(T, 5.0, W, spring), kind="stage_nl", out_dir=OUT,
                    dat_name=f"l0_{int(W)}_{int(spring)}.dat")
                got = (getattr(r, "stage_cables", {}) or {})[(1, 1)]
                rows.append(anchor.L0AnchorRow(
                    elem=1, target_T_N=T, chord_Ln_m=Ln, horizontal_Lh_m=Lh,
                    w_N_per_m=W, EA_N=EA, sag_m=sag_w, analytic_L0_m=l0a,
                    kernel_L0_m=float(got["L0"]),
                    boundary="两端固定" if not spring else "活动端弹簧 k=1e7",
                    note="内核 L0 文本保留 6 位小数" if not spring
                    else "节点位移导致与闭式解分离，属边界差异非内核错误",
                ))
        else:
            rows.append(anchor.L0AnchorRow(
                elem=1, target_T_N=T, chord_Ln_m=Ln, horizontal_Lh_m=Lh,
                w_N_per_m=W, EA_N=EA, sag_m=sag_w, analytic_L0_m=l0a,
                boundary="两端固定", note="内核缺席，解析锚点仍有效"))

    result = anchor.l0_anchor_table(rows)  # 先算 rel_diff，再断言

    if has_kernel:
        fixed = [r for r in rows if r.boundary == "两端固定"]
        spring = [r for r in rows if r.boundary.startswith("活动端")]
        check("两端固定：解析 L0≈内核 L0",
              all(r.rel_diff <= 1e-5 for r in fixed),
              "worst=" + f"{max(r.rel_diff for r in fixed):.2e}")
        check("活动端：偏差分离且如实登记",
              all(r.rel_diff > 1e-4 and "节点位移" in r.note for r in spring),
              "min=" + f"{min(r.rel_diff for r in spring):.2e}")
        EVIDENCE["analytic"]["kernel_compare"] = {
            "fixed_worst_rel": max(r.rel_diff for r in fixed),
            "spring_min_rel": min(r.rel_diff for r in spring),
        }
    else:
        check("内核真跑（stage_nl 缺席，SKIP）", True, "SKIP")

    check("锚点表含全部工况", len(result.rows) == len(rows) and bool(result.tables()))
    EVIDENCE["rows"] = [r.model_dump() for r in result.rows]

    ok = sum(1 for _, good, _ in CHECKS if good)
    for name, good, detail in CHECKS:
        print(f"{'PASS' if good else 'FAIL'} {name}" + (f"  {detail}" if detail else ""))
    print(f"verify_cable_l0_anchor: {ok}/{len(CHECKS)}")
    EVIDENCE["checks"] = [{"name": n, "ok": g, "detail": d} for n, g, d in CHECKS]
    EVIDENCE["summary"] = {"passed": ok, "total": len(CHECKS)}
    (OUT / "l0_anchor.json").write_text(
        json.dumps(EVIDENCE, ensure_ascii=False, indent=2), encoding="utf-8")
    return 0 if ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
