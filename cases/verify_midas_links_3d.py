#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Midas ELNK/RIGD/OFFS → FEM 3D 连接通道守卫（离线）。

不调用 Midas API、不依赖 FEM 可执行文件：只检查转换层的纯函数性质、
单位口径、负例拒绝与默认零污染。``out/midas_links_3d_result.json``
存在时额外锁定 32 项真跑检查与解析锚点。
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for p in (ROOT, HERE):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from bridge_spec import BeamOffsetDef, ElasticLinkDef, RigidLinkDef  # noqa: E402
from midas_compare_links_3d import (CASE, E_B, H_B, I_B, K1, K2,  # noqa: E402
                                    L_B, P_A, P_B)
from midas_link_transfer import (beam_offset_to_fem,  # noqa: E402
                                 elastic_link_to_fem, rigid_dof_flags,
                                 rigid_link_to_fem)
from model_spec_3d import (Boundary3D, ElemTypeDef3D, Element3D,  # noqa: E402
                           Material3D, ModelSpec3D, Node3D, RealConst3D)

EVIDENCE = ROOT / "out" / "midas_links_3d_result.json"
LIVE = ROOT / "midas_compare_links_3d.py"


def close(a: float, b: float, rtol: float = 1e-6) -> bool:
    """CE 是罚函数实现，绝对残差约 1e-9；留出该量级再比对。"""
    return math.isclose(float(a), float(b), rel_tol=rtol, abs_tol=1e-8)


def _bare() -> ModelSpec3D:
    return ModelSpec3D(
        title="guard",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=1.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=E_B, dens=0.0)],
        reals=[RealConst3D(id=1, A=0.01, IY=I_B, IZ=I_B,
                           J=2e-4, G=E_B / 2.6)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
    )


def main() -> int:
    checks: list[tuple[str, bool]] = []

    # ---- 自由度编码 ----
    checks.append(("RIGD 全约束编码", rigid_dof_flags(111111)
                   == (True,) * 6))
    checks.append(("RIGD 仅 DZ 编码", rigid_dof_flags(1000)
                   == (False, False, True, False, False, False)))
    bad_code = False
    try:
        rigid_dof_flags(123456)
    except ValueError:
        bad_code = True
    checks.append(("RIGD 非法编码拒绝", bad_code))

    # ---- ELNK 转换 ----
    link = ElasticLinkDef(node_i=2, node_j=1,
                          stiffness=[0.0, 0.0, K1, 0.0, 0.0, 0.0],
                          rigid=[False] * 6)
    tr = elastic_link_to_fem([link])
    checks.append(("ELNK 刚度 → 1 个 SPRING", len(tr.springs) == 1
                   and tr.springs[0].edof == 3
                   and close(tr.springs[0].k, K1)))
    checks.append(("ELNK 未用自由度显式记录", len(tr.skipped) == 5
                   and all("自由" in s for s in tr.skipped)))
    rig = ElasticLinkDef(node_i=2, node_j=1, stiffness=[0.0] * 6,
                         rigid=[False, False, True, False, False, False])
    tr_r = elastic_link_to_fem([rig])
    checks.append(("ELNK rigid → 主从 CE", not tr_r.springs
                   and len(tr_r.constraints) == 1
                   and tr_r.constraints[0].terms
                   == ((2, 3, 1.0), (1, 3, -1.0))))
    scaled = elastic_link_to_fem([link], unit_scale=1000.0)
    checks.append(("unit_scale 显式换算", close(scaled.springs[0].k, K1 * 1000)))

    # ---- RIGD / OFFS 转换 ----
    rt = rigid_link_to_fem([RigidLinkDef(master=1, slaves=[2, 3], dof=1000)])
    checks.append(("RIGD 两从节点 → 2 条 CE", len(rt.constraints) == 2))
    off = BeamOffsetDef(elem=1, i=[0.0, 0.0, 0.0], j=[H_B, 0.0, 0.0])
    ot = beam_offset_to_fem([off], node_map={1: ((1, None), (2, 3))})
    checks.append(("OFFS 刚臂 → 6 条 CE", len(ot.constraints) == 6))
    checks.append(("OFFS 零偏移端跳过",
                   len(ot.skipped) == 1 and "零偏移" in ot.skipped[0]))
    coupled = next(c for c in ot.constraints if c.id == 3)
    checks.append(("OFFS 平动含转动耦合项",
                   any(d == 5 and abs(c) > 0 for _, d, c in coupled.terms)))

    # ---- 负例 ----
    def rejects(fn) -> bool:
        try:
            fn()
            return False
        except ValueError:
            return True

    checks.append(("拒绝 TENS", rejects(lambda: elastic_link_to_fem(
        [link.model_copy(update={"link": "TENS"})]))))
    checks.append(("拒绝 COMP", rejects(lambda: elastic_link_to_fem(
        [link.model_copy(update={"link": "COMP"})]))))
    checks.append(("拒绝非零角度", rejects(lambda: elastic_link_to_fem(
        [link.model_copy(update={"angle": 15.0})]))))
    both = link.model_copy(update={"rigid": [False, False, True,
                                             False, False, False]})
    checks.append(("拒绝刚性+刚度", rejects(lambda: elastic_link_to_fem([both]))))
    checks.append(("拒绝刚度长度错", rejects(lambda: elastic_link_to_fem(
        [link.model_copy(update={"stiffness": [K1]})]))))
    checks.append(("拒绝缺 node_map",
                   rejects(lambda: beam_offset_to_fem([off], node_map={}))))
    checks.append(("拒绝主从相同", rejects(lambda: beam_offset_to_fem(
        [off], node_map={1: ((1, None), (2, 2))}))))
    checks.append(("拒绝未定义弹簧类型",
                   rejects(lambda: tr.apply(_bare()))))
    checks.append(("拒绝单元号冲突", rejects(lambda: tr.apply(
        _bare().model_copy(update={
            "elements": [Element3D(id=1, etype=1, n1=1, n2=2),
                         Element3D(id=99, etype=1, n1=1, n2=2)],
            "etypes": [ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1),
                       ElemTypeDef3D(id=91, kind="SPRING", mat=1, real=1)]})))))

    # ---- 默认零污染 ----
    dat = _bare().to_dat()
    checks.append(("默认无 SK=", "SK=" not in dat))
    checks.append(("默认无 *CE", "*CE" not in dat))
    checks.append(("默认无 *CE_PARAMETER", "*CE_PARAMETER" not in dat))
    checks.append(("对拍脚本存在", LIVE.is_file()))

    # ---- 真跑证据 ----
    if EVIDENCE.exists():
        ev = json.loads(EVIDENCE.read_text(encoding="utf-8"))
        checks.append(("证据算例名", ev.get("case") == CASE))
        checks.append(("证据 32 项全绿",
                       ev.get("checks") == 32 and ev.get("bad") == 0
                       and bool(ev.get("ok"))
                       and all(ev.get("detail", {}).values())))
        checks.append(("证据误差 ≤1e-6",
                       float(ev.get("worst_rel", 1.0)) <= 1e-6))
        a, b = ev.get("case_a", {}), ev.get("case_b", {})
        checks.append(("A 解析锚点 P/(k1+k2)",
                       close(a.get("delta_exact"), P_A / (K1 + K2))))
        checks.append(("A 耦合位移=解析", close(a.get("u2"), a.get("delta_exact"))))
        checks.append(("A 去 CE 退化为单弹簧",
                       close(a.get("uncoupled_u2"), P_A / K1)
                       and close(a.get("uncoupled_u3_only"), P_A / K2)))
        exact_u = P_B * L_B ** 3 / (3 * E_B * I_B) - (-H_B * P_B) * L_B ** 2 / (2 * E_B * I_B)
        checks.append(("B 梁端位移解析", close(b.get("exact_u2"), exact_u)))
        checks.append(("B 刚臂=等效弯矩法",
                       close(b.get("u2"), b.get("equiv_u2"))
                       and close(b.get("rot2"), b.get("equiv_rot2"))))
        checks.append(("B 刚体关系", close(b.get("u3"), b.get("rigid_u3"))))
        checks.append(("Midas 未验证不虚报",
                       ev.get("midas", {}).get("verified") is False))
        checks.append(("证据负例与零污染全绿",
                       all(ev.get("negative", {}).values())
                       and all(ev.get("zero_pollution", {}).values())))
    else:
        checks.append(("连接通道真跑证据 SKIP（本地文件缺失）", True))

    bad = [name for name, ok in checks if not ok]
    if bad:
        print("FAIL verify_midas_links_3d:", ", ".join(bad))
        return 1
    print(f"PASS verify_midas_links_3d: {len(checks)}/{len(checks)} "
          "ELNK/RIGD/OFFS 转换、负例、零污染与可选 32 项真跑证据均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
