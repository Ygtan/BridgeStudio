#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Midas ELNK/RIGD/OFFS → FEM 3D 连接通道专项对拍（G02/P0-2 补齐）。

Midas 独有连接用 FEM-Eigen 3D 已有能力对标：

* ``ELNK`` GEN 刚度 → ``SPRING`` 离散单元（``SK=`` / ``SD=``），Link=RIGID →
  六自由度等值 ``*CE``；
* ``RIGD`` 主从 → ``*CE`` 约束方程（罚函数）；同时约束平动/转动时按节点
  坐标加入主节点转角力臂 ``θ×r``，仅约束单一平动分量时退化为等自由度；
* ``OFFS`` 刚域 → 含转动耦合的刚体 ``*CE``。

两条解析 / 交叉锚点：

A. 两接地弹簧 + RIGD 强制同位移：``δ = P/(k1+k2)``；去掉 CE 时
   ``u2=P/k1``、``u3=P/k2``，证明 CE 真的耦合而不是碰巧相等。
B. 悬臂梁端刚臂偏心 H，荷载作用于刚臂端：等价于梁端 P + 弯矩
   ``M=-H·P``。按 FEM 3D 符号约定（与数学梁公式的弯矩项反号）::

       u_z = P·L³/(3EI) − M·L²/(2EI)
       θ_y = −P·L²/(2EI) + M·L/(EI)

   刚臂解与等效弯矩解逐值比对，并校验刚体关系 ``u3 = u2 − H·θ2``。

本脚本是**离线可跑**的：解析锚点 + FEM 真跑 + 负例 + 零污染。Midas
本体真跑需要本机 Civil NX 的 API 通道，当前不可用时不虚报，只记录探测
状态；CI 不调用本脚本，离线守卫见 ``cases/verify_midas_links_3d.py``。
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CASES = ROOT / "cases"
for _p in (CASES, ROOT):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from beam7_results import solve_beam7  # noqa: E402
from bridge_spec import (BeamOffsetDef, ElasticLinkDef,  # noqa: E402
                         RigidLinkDef)
from midas_link_transfer import (beam_offset_to_fem,  # noqa: E402
                                 combine, elastic_link_to_fem,
                                 rigid_link_to_fem)
from model_spec_3d import (Boundary3D, ElemTypeDef3D, Element3D,  # noqa: E402
                           Material3D, ModelSpec3D, Node3D,
                           NodalLoad3D, RealConst3D)

ATOL = 1e-9
RTOL = 1e-7
CASE = "MIDAS_LINKS_TO_FEM3D"

# 算例 A 参数
P_A = 3000.0
K1, K2 = 1.0e5, 2.0e5
# 算例 B 参数
E_B, I_B, L_B, H_B, P_B = 2.0e11, 1.0e-4, 10.0, 0.5, -1000.0
M_B = -H_B * P_B


def close(a: float, b: float) -> bool:
    return abs(a - b) <= ATOL + RTOL * max(abs(a), abs(b))


def _spring_base() -> ModelSpec3D:
    return ModelSpec3D(
        title="link_case_a",
        nodes=[Node3D(id=0, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=1.0, y=0.0, z=0.0),
               Node3D(id=3, x=2.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=E_B, dens=0.0)],
        reals=[RealConst3D(id=1, A=0.01, IY=I_B, IZ=I_B,
                           J=2e-4, G=E_B / 2.6)],
        etypes=[ElemTypeDef3D(id=91, kind="SPRING", mat=1, real=1)],
        boundaries=[Boundary3D(node=0, dofs=(1, 6)),
                    Boundary3D(node=2, dofs=(1, 2)),
                    Boundary3D(node=2, dofs=(4, 6)),
                    Boundary3D(node=3, dofs=(1, 2)),
                    Boundary3D(node=3, dofs=(4, 6))],
        loads=[NodalLoad3D(node=2, dof=3, value=P_A)],
    )


def _beam_base(nodes: list[Node3D], loads: list[NodalLoad3D]) -> ModelSpec3D:
    return ModelSpec3D(
        title="link_case_b",
        nodes=nodes,
        materials=[Material3D(id=1, E=E_B, dens=0.0)],
        reals=[RealConst3D(id=1, A=0.01, IY=I_B, IZ=I_B,
                           J=2e-4, G=E_B / 2.6)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
        loads=loads,
    )


def _solve(model: ModelSpec3D, out: Path, name: str) -> dict:
    out.mkdir(parents=True, exist_ok=True)
    return solve_beam7(model, out, dat_name=name + ".dat")


def case_a(out: Path) -> dict:
    links = [
        ElasticLinkDef(node_i=2, node_j=0,
                       stiffness=[0.0, 0.0, K1, 0.0, 0.0, 0.0],
                       rigid=[False] * 6),
        ElasticLinkDef(node_i=3, node_j=0,
                       stiffness=[0.0, 0.0, K2, 0.0, 0.0, 0.0],
                       rigid=[False] * 6),
    ]
    tr = combine(
        elastic_link_to_fem(links, next_elem_id=1),
        rigid_link_to_fem([RigidLinkDef(master=2, slaves=[3], dof=1000)],
                          next_ce_id=1),
    )
    coupled = tr.apply(_spring_base())
    bare = elastic_link_to_fem(links, next_elem_id=1)
    uncoupled = bare.apply(_spring_base())
    only3 = _spring_base().model_copy(
        update={"loads": [NodalLoad3D(node=3, dof=3, value=P_A)]})
    uncoupled3 = bare.apply(only3)
    c = _solve(coupled, out, "case_a_coupled")
    u = _solve(uncoupled, out, "case_a_uncoupled")
    u3 = _solve(uncoupled3, out, "case_a_uncoupled_node3")
    delta = P_A / (K1 + K2)
    return {
        "springs": [s.__dict__ for s in tr.springs],
        "ces": [{"id": ce.id, "terms": ce.terms} for ce in tr.constraints],
        "skipped": list(tr.skipped),
        "u2": c["node_dof"][2][2],
        "u3": c["node_dof"][3][2],
        "uncoupled_u2": u["node_dof"][2][2],
        "uncoupled_u3": u["node_dof"][3][2],
        "uncoupled_u3_only": u3["node_dof"][3][2],
        "delta_exact": delta,
        "dat": str(c["dat"]),
    }


def case_b(out: Path) -> dict:
    offs = [BeamOffsetDef(elem=1, type="GLOBAL", i=[0.0, 0.0, 0.0],
                          j=[H_B, 0.0, 0.0])]
    tr = beam_offset_to_fem(offs,
                            node_map={1: ((1, None), (2, 3))},
                            next_ce_id=1)
    arm = tr.apply(_beam_base(
        [Node3D(id=1, x=0.0, y=0.0, z=0.0),
         Node3D(id=2, x=L_B, y=0.0, z=0.0),
         Node3D(id=3, x=L_B + H_B, y=0.0, z=0.0)],
        [NodalLoad3D(node=3, dof=3, value=P_B)]))
    equiv = _beam_base(
        [Node3D(id=1, x=0.0, y=0.0, z=0.0),
         Node3D(id=2, x=L_B, y=0.0, z=0.0)],
        [NodalLoad3D(node=2, dof=3, value=P_B),
         NodalLoad3D(node=2, dof=5, value=M_B)])
    a = _solve(arm, out, "case_b_arm")
    e = _solve(equiv, out, "case_b_equiv")
    ua, ue = a["node_dof"][2], e["node_dof"][2]
    u3 = a["node_dof"][3][2]
    return {
        "ces": [{"id": ce.id, "terms": ce.terms} for ce in tr.constraints],
        "skipped": list(tr.skipped),
        "placeholder_elements": [x.id for x in arm.elements
                                 if x.id > 1],
        "u2": ua[2], "rot2": ua[4], "u3": u3,
        "equiv_u2": ue[2], "equiv_rot2": ue[4],
        "exact_u2": P_B * L_B ** 3 / (3.0 * E_B * I_B) - M_B * L_B ** 2 / (2.0 * E_B * I_B),
        "exact_rot2": -P_B * L_B ** 2 / (2.0 * E_B * I_B) + M_B * L_B / (E_B * I_B),
        "rigid_u3": ua[2] - H_B * ua[4],
        "dat": str(a["dat"]),
    }


def negative_checks() -> dict[str, bool]:
    out: dict[str, bool] = {}
    good = ElasticLinkDef(node_i=2, node_j=0,
                          stiffness=[0.0, 0.0, K1, 0.0, 0.0, 0.0],
                          rigid=[False] * 6)

    def rejects(fn, label: str) -> None:
        try:
            fn()
            out[label] = False
        except ValueError:
            out[label] = True

    for kind in ("TENS", "COMP"):
        bad = good.model_copy(update={"link": kind})
        rejects(lambda b=bad: elastic_link_to_fem([b]), f"拒绝 {kind} 连接")
    rejects(lambda: elastic_link_to_fem(
        [good.model_copy(update={"angle": 30.0})]), "拒绝非零连接角")
    rejects(lambda: elastic_link_to_fem(
        [good.model_copy(update={"stiffness": [K1, K1, K1]})]),
        "拒绝刚度长度错")
    both = good.model_copy(update={"rigid": [False, False, True,
                                             False, False, False]})
    rejects(lambda: elastic_link_to_fem([both]), "拒绝刚性与刚度冲突")
    rejects(lambda: rigid_link_to_fem(
        [RigidLinkDef(master=2, slaves=[3], dof=123456)]), "拒绝非法 RIGD 编码")
    off = BeamOffsetDef(elem=1, i=[0, 0, 0], j=[H_B, 0, 0])
    rejects(lambda: beam_offset_to_fem([off], node_map={}), "拒绝缺 node_map")
    rejects(lambda: beam_offset_to_fem(
        [off], node_map={1: ((1, None), (2, 2))}), "拒绝主从相同")
    rejects(lambda: beam_offset_to_fem(
        [off], node_map={1: ((1, None), (2, None))}), "拒绝刚臂节点缺失")
    rejects(lambda: combine(
        elastic_link_to_fem([good], next_elem_id=1),
        elastic_link_to_fem([good], next_elem_id=1)), "拒绝重复单元号")
    rejects(lambda: elastic_link_to_fem([good]).apply(
        _beam_base([Node3D(id=1, x=0.0, y=0.0, z=0.0),
          Node3D(id=2, x=1.0, y=0.0, z=0.0)], [])), "拒绝未定义弹簧类型")
    return out


def zero_pollution() -> dict[str, bool]:
    dat = _spring_base().to_dat()
    beam = _beam_base([Node3D(id=1, x=0.0, y=0.0, z=0.0),
          Node3D(id=2, x=1.0, y=0.0, z=0.0)], []).to_dat()
    return {
        "默认无 SK=": "SK=" not in dat,
        "默认无 *CE": "*CE" not in dat,
        "默认无 *CE_PARAMETER": "*CE_PARAMETER" not in dat,
        "默认梁模型无 *CE": "*CE" not in beam,
    }


def midas_status() -> dict:
    """探测 Midas 通道；不在线时如实标记 SKIP，不构造伪对拍数据。"""
    try:
        from midas_api_client import MidasAPI
        api = MidasAPI()
        r = api.get("NODE")
        online = r.get("status") == 200
        text = str(r.get("data"))[:120]
    except Exception as exc:                     # pragma: no cover - 环境相关
        online, text = False, str(exc)[:120]
    return {"online": online, "detail": text,
            "verified": False, "note": "未取得 Midas 本体真跑 JSON，不宣称 FEM≡Midas"}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "out" / "midas_links_3d_result.json"))
    args = ap.parse_args()

    out = ROOT / "out" / "link_guard"
    a = case_a(out)
    b = case_b(out)
    neg = negative_checks()
    zero = zero_pollution()
    md = midas_status()

    checks: list[tuple[str, bool]] = [
        ("A 两条 ELNK → 2 个 SPRING", len(a["springs"]) == 2),
        ("A RIGD → 1 条 CE", len(a["ces"]) == 1),
        ("A 未转换自由度显式记录", len(a["skipped"]) == 10
         and all("自由" in s for s in a["skipped"])),
        ("A 耦合位移=解析 P/(k1+k2)", close(a["u2"], a["delta_exact"])),
        ("A 主从节点位移相同", close(a["u3"], a["u2"])),
        ("A 去 CE 时 u2=P/k1", close(a["uncoupled_u2"], P_A / K1)),
        ("A 去 CE 时 u3=0（该节点无荷载）",
         abs(a["uncoupled_u3"]) <= ATOL),
        ("A 第二弹簧刚度=P/k2", close(a["uncoupled_u3_only"], P_A / K2)),
        ("A CE 确实改变解", abs(a["u2"] - a["uncoupled_u2"]) > 1e-6),
        ("B OFFS → 6 条刚体 CE", len(b["ces"]) == 6),
        ("B 零偏移端显式跳过", any("零偏移" in s for s in b["skipped"])),
        ("B 刚臂节点补 MASS 占位", len(b["placeholder_elements"]) == 1),
        ("B 梁端位移=解析", close(b["u2"], b["exact_u2"])),
        ("B 梁端转角=解析(FEM 口径)", close(b["rot2"], b["exact_rot2"])),
        ("B 刚体关系 u3=u2−H·θ2", close(b["u3"], b["rigid_u3"])),
        ("B 等效弯矩法位移=刚臂法", close(b["equiv_u2"], b["u2"])),
        ("B 等效弯矩法转角=刚臂法", close(b["equiv_rot2"], b["rot2"])),
    ]
    checks.extend((f"负例 {name}", ok) for name, ok in neg.items())
    checks.extend((f"零污染 {name}", ok) for name, ok in zero.items())

    pairs = [
        (a["u2"], a["delta_exact"]), (a["u3"], a["u2"]),
        (b["u2"], b["exact_u2"]), (b["rot2"], b["exact_rot2"]),
        (b["u3"], b["rigid_u3"]), (b["equiv_u2"], b["u2"]),
        (b["equiv_rot2"], b["rot2"]),
    ]
    worst = max((abs(x - y) / max(abs(x), abs(y), 1.0)
                 for x, y in pairs), default=0.0)
    result = {
        "case": CASE,
        "ok": all(ok for _, ok in checks),
        "checks": len(checks),
        "bad": sum(1 for _, ok in checks if not ok),
        "case_a": a,
        "case_b": b,
        "negative": neg,
        "zero_pollution": zero,
        "midas": md,
        "mapping": {
            "ELNK": "stiffness[dof]>0 → Element3D(kind=SPRING, SK=, SD=dof+1)",
            "ELNK_rigid": "rigid[dof] → *CE u_i-u_j=0",
            "ELNK_RIGID": "Link=RIGID → 6 条 u_i-u_j=0 CE",
            "RIGD": "六位编码 → *CE；平动按 u_s=u_m+θ×r 耦合，转动 θ_s=θ_m",
            "OFFS": "刚体 CE（含 ω×r 平动耦合）",
            "unit": "FEM 权威：平动 N/m、转动 N·m/rad；需显式 unit_scale",
        },
        "worst_rel": worst,
        "detail": {name: ok for name, ok in checks},
    }
    path = Path(args.out)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n",
                    encoding="utf-8")
    print(json.dumps({"ok": result["ok"], "checks": result["checks"],
                      "bad": result["bad"], "worst_rel": worst,
                      "fails": [n for n, ok in checks if not ok]},
                     ensure_ascii=False))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
