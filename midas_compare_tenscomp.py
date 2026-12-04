#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Midas ELNK TENS/COMP（只受拉/只受压）→ FEM 3D 专项对拍。

FEM-Eigen 只有线性双向 SPRING，本脚本用 ``midas_tenscomp.solve_tenscomp``
的活动集迭代在 Python 侧复现单向连接的开/关，不碰内核、不改默认导出。

三个算例（节点沿 Z 排列，只有节点 2 的 DZ 自由）：

A. TENS k1=1e5 + 背景 GEN k0=1e4：
   拉 P=+3000 → u=P/(k0+k1)=+0.027272727 m（激活）；
   压 P=−3000 → 脱开 → u=P/k0=−0.3 m。
B. COMP k1=1e5 + 背景 GEN k0=1e4：
   压 P=−3000 → u=P/(k0+k1)=−0.027272727 m（激活）；
   拉 P=+3000 → 脱开 → u=P/k0=+0.3 m。
C. 两支 TENS（方向相反）+ 背景 k0：初始全激活需两轮活动集迭代，
   最终 u=P/(k0+k1)=+0.027272727 m，验证迭代收敛而非一次猜中。

Midas 本体真跑为可选证据；本机 API 通道不可用时不虚报 FEM≡Midas。
离线守卫见 ``cases/verify_midas_tenscomp.py``。
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CASES = ROOT / "cases"
for _p in (CASES, ROOT):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from beam7_results import solve_beam7  # noqa: E402
from bridge_spec import ElasticLinkDef  # noqa: E402
from midas_tenscomp import (TensCompSpec, elongation,  # noqa: E402
                            expected_active, solve_tenscomp,
                            tenscomp_link_to_fem)
from model_spec_3d import (Boundary3D, ElemTypeDef3D, Element3D,  # noqa: E402
                           Material3D, ModelSpec3D, Node3D,
                           NodalLoad3D, RealConst3D)

ATOL = 1e-9
RTOL = 1e-7
CASE = "MIDAS_TENSCOMP_TO_FEM3D"
P = 3000.0
K0, K1, K2 = 1.0e4, 1.0e5, 2.0e5
E_B, I_B, A_B = 2.0e11, 1.0e-4, 0.01


def close(a: float, b: float) -> bool:
    return abs(a - b) <= ATOL + RTOL * max(abs(a), abs(b))


def base_model(load: float, *, two: bool = False) -> ModelSpec3D:
    nodes = [Node3D(id=1, x=0.0, y=0.0, z=0.0),
             Node3D(id=2, x=0.0, y=0.0, z=1.0),
             Node3D(id=3, x=0.0, y=0.0, z=2.0)]
    elements = [Element3D(id=1, etype=91, n1=2, n2=1, edof=3, spring_k=K0)]
    return ModelSpec3D(
        title="tenscomp",
        nodes=nodes,
        materials=[Material3D(id=1, E=E_B, dens=0.0)],
        reals=[RealConst3D(id=1, A=A_B, IY=I_B, IZ=I_B,
                           J=2e-4, G=E_B / 2.6)],
        etypes=[ElemTypeDef3D(id=91, kind="SPRING", mat=1, real=1)],
        elements=elements,
        boundaries=[Boundary3D(node=1, dofs=(1, 6)),
                    Boundary3D(node=2, dofs=(1, 2)),
                    Boundary3D(node=2, dofs=(4, 6)),
                    Boundary3D(node=3, dofs=(1, 6))],
        loads=[NodalLoad3D(node=2, dof=3, value=load)],
    )


def link(kind: str, *, k: float = K1, node_j: int = 1) -> ElasticLinkDef:
    st = [0.0] * 6
    st[2] = k
    return ElasticLinkDef(node_i=2, node_j=node_j, stiffness=st,
                          link=kind, rigid=[False] * 6)


def run(out: Path, name: str, model: ModelSpec3D,
        specs: tuple[TensCompSpec, ...]) -> dict:
    def solver(m: ModelSpec3D, tag: str) -> dict:
        return solve_beam7(m, out, dat_name=f"{name}_{tag}.dat")

    sol = solve_tenscomp(model, specs, solver, max_iter=8)
    disp = sol["result"]["node_dof"]
    return {
        "u": float(disp[2][2]),
        "active": sorted(sol["active"]),
        "iterations": sol["iterations"],
        "converged": sol["converged"],
        "g": {str(s.id): float(v) for s, v in
              zip(specs, [elongation(model, disp, s) for s in specs])},
        "history": sol["history"],
        "dat": str(sol["result"]["dat"]),
    }


def negative_checks() -> dict[str, bool]:
    out: dict[str, bool] = {}
    good = link("TENS")

    def rejects(label: str, fn) -> None:
        try:
            fn()
            out[label] = False
        except ValueError:
            out[label] = True

    rejects("拒绝 GEN 走本通道", lambda: tenscomp_link_to_fem(
        [good.model_copy(update={"link": "GEN"})]))
    st = [0.0] * 6
    st[2], st[4] = K1, K1
    rejects("拒绝多自由度", lambda: tenscomp_link_to_fem(
        [good.model_copy(update={"stiffness": st})]))
    rejects("拒绝零刚度", lambda: tenscomp_link_to_fem(
        [good.model_copy(update={"stiffness": [0.0] * 6})]))
    rejects("拒绝非零角度", lambda: tenscomp_link_to_fem(
        [good.model_copy(update={"angle": 30.0})]))
    rejects("拒绝刚性与刚度同开", lambda: tenscomp_link_to_fem(
        [good.model_copy(update={"rigid": [False, False, True,
                                           False, False, False]})]))
    rejects("拒绝非法类型", lambda: expected_active("BOTH", 1.0))
    rejects("拒绝负 tol", lambda: expected_active("TENS", 1.0, -1.0))

    def oscillate(m, tag):
        # 交替给出相反位移，强制活动集来回翻转，验证拒绝而不是死循环。
        step = int("".join(ch for ch in tag if ch.isdigit()) or 1)
        u = 1.0 if step % 2 else -1.0
        return {"node_dof": {1: [0.0] * 6, 2: [0.0, 0.0, u, 0.0, 0.0, 0.0],
                             3: [0.0] * 6}}

    specs = (TensCompSpec(id=2, node_i=2, node_j=1, dof=3,
                          kind="TENS", k=K1),
             TensCompSpec(id=3, node_i=2, node_j=3, dof=3,
                          kind="TENS", k=K2))
    rejects("拒绝活动集振荡", lambda: solve_tenscomp(
        base_model(0.0), specs, oscillate, max_iter=5))
    return out


def zero_pollution() -> dict[str, bool]:
    bare = ModelSpec3D(
        title="bare",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=1.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=E_B, dens=0.0)],
        reals=[RealConst3D(id=1, A=A_B, IY=I_B, IZ=I_B,
                           J=2e-4, G=E_B / 2.6)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
    )
    dat = bare.to_dat()
    return {
        "默认无 SK=": "SK=" not in dat,
        "默认无 *CE": "*CE" not in dat,
        "默认无 TENS/COMP 段": "TENS" not in dat and "COMP" not in dat,
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "out" / "midas_tenscomp_result.json"))
    args = ap.parse_args()

    out = ROOT / "out" / "tenscomp_guard"
    out.mkdir(parents=True, exist_ok=True)

    s_tens = tenscomp_link_to_fem([link("TENS")], next_elem_id=2)
    s_comp = tenscomp_link_to_fem([link("COMP")], next_elem_id=2)
    s_two = tenscomp_link_to_fem(
        [link("TENS", k=K1), link("TENS", k=K2, node_j=3)], next_elem_id=2)

    a_t = run(out, "a_tens", base_model(P), s_tens)
    a_c = run(out, "a_comp", base_model(-P), s_tens)
    b_c = run(out, "b_comp", base_model(-P), s_comp)
    b_t = run(out, "b_tens", base_model(P), s_comp)
    c = run(out, "c_two", base_model(P, two=True), s_two)

    u_on = P / (K0 + K1)
    u_off = P / K0
    checks = [
        ("A TENS 拉伸激活", a_t["active"] == [2] and a_t["iterations"] == 1),
        ("A TENS 拉伸位移=解析", close(a_t["u"], u_on)),
        ("A TENS 压缩脱开", a_c["active"] == [] and a_c["iterations"] == 2),
        ("A TENS 压缩位移=P/k0", close(a_c["u"], -u_off)),
        ("A 拉压切换差可观测", abs(a_t["u"] - a_c["u"]) > 0.1),
        ("B COMP 压缩激活", b_c["active"] == [2] and b_c["iterations"] == 1),
        ("B COMP 压缩位移=解析", close(b_c["u"], -u_on)),
        ("B COMP 拉伸脱开", b_t["active"] == [] and b_t["iterations"] == 2),
        ("B COMP 拉伸位移=P/k0", close(b_t["u"], u_off)),
        ("C 需两轮活动集迭代", c["iterations"] == 2 and c["active"] == [2]),
        ("C 最终位移=P/(k0+k1)", close(c["u"], u_on)),
        ("C 反向弹簧确实被钝化", c["history"][0]["next"] == [2]
         and c["history"][-1]["active"] == [2]),
    ]
    neg = negative_checks()
    zero = zero_pollution()
    checks.extend((f"负例 {name}", ok) for name, ok in neg.items())
    checks.extend((f"零污染 {name}", ok) for name, ok in zero.items())

    pairs = [(a_t["u"], u_on), (a_c["u"], -u_off),
             (b_c["u"], -u_on), (b_t["u"], u_off), (c["u"], u_on)]
    worst = max((abs(x - y) / max(abs(x), abs(y), 1.0) for x, y in pairs),
                default=0.0)
    result = {
        "case": CASE,
        "ok": all(ok for _, ok in checks),
        "checks": len(checks),
        "bad": sum(1 for _, ok in checks if not ok),
        "theory": {"u_on": u_on, "u_off": u_off,
                   "P": P, "k0": K0, "k1": K1, "k2": K2},
        "fem": {"a_tens_tension": a_t, "a_tens_compression": a_c,
                "b_comp_compression": b_c, "b_comp_tension": b_t,
                "c_two_tens": c},
        "negative": neg,
        "zero_pollution": zero,
        "midas": {"status": "SKIP",
                  "reason": "Midas 本体 TENS/COMP 真跑未取得，不宣称 FEM≡Midas"},
        "mapping": {
            "TENS": "g>tol 激活 SPRING，否则脱开（k=0）",
            "COMP": "g<-tol 激活 SPRING，否则脱开（k=0）",
            "g": "平动按该轴节点坐标定正方向，转动/坐标重合按节点号定正方向",
            "solver": "Python active-set 迭代，FEM 内核零改动",
        },
        "worst_rel": worst,
        "detail": {name: ok for name, ok in checks},
    }
    dest = Path(args.out)
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n",
                    encoding="utf-8")
    print(json.dumps({"ok": result["ok"], "checks": result["checks"],
                      "bad": result["bad"], "worst_rel": worst,
                      "fails": [n for n, ok in checks if not ok]},
                     ensure_ascii=False))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
