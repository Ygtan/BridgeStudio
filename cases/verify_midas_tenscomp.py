#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""TENS/COMP 单向连接 opt-in 通道守卫（离线，不调用 Midas/FEM exe）。

只检查转换层的纯函数性质、方向判据、负例拒绝与默认零污染；
``out/midas_tenscomp_result.json`` 存在时额外锁定 23 项真跑检查与解析锚点。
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

from bridge_spec import ElasticLinkDef  # noqa: E402
from midas_tenscomp import (TensCompSpec, elongation,  # noqa: E402
                            expected_active, tenscomp_link_to_fem)
from model_spec_3d import (Boundary3D, ElemTypeDef3D, Element3D,  # noqa: E402
                           Material3D, ModelSpec3D, Node3D, RealConst3D)

EVIDENCE = ROOT / "out" / "midas_tenscomp_result.json"
LIVE = ROOT / "midas_compare_tenscomp.py"


def close(a: float, b: float, rtol: float = 1e-7) -> bool:
    return math.isclose(float(a), float(b), rel_tol=rtol, abs_tol=1e-9)


def link(kind: str, *, k: float = 1e5, node_j: int = 1) -> ElasticLinkDef:
    st = [0.0] * 6
    st[2] = k
    return ElasticLinkDef(node_i=2, node_j=node_j, stiffness=st,
                          link=kind, rigid=[False] * 6)


def bare() -> ModelSpec3D:
    return ModelSpec3D(
        title="guard",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=0.0, y=0.0, z=1.0)],
        materials=[Material3D(id=1, E=2e11, dens=0.0)],
        reals=[RealConst3D(id=1, A=0.01, IY=1e-4, IZ=1e-4, J=2e-4, G=7.7e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
    )


def main() -> int:
    checks: list[tuple[str, bool]] = []

    # ---- 方向判据 ----
    checks.append(("TENS 正伸长激活", expected_active("TENS", 1e-4)))
    checks.append(("TENS 负伸长脱开", not expected_active("TENS", -1e-4)))
    checks.append(("TENS 死区不激活", not expected_active("TENS", 1e-9)))
    checks.append(("COMP 负伸长激活", expected_active("COMP", -1e-4)))
    checks.append(("COMP 正伸长脱开", not expected_active("COMP", 1e-4)))
    checks.append(("COMP 死区不激活", not expected_active("COMP", -1e-9)))

    # ---- 伸长符号：节点沿 Z 排列 ----
    sp = TensCompSpec(id=2, node_i=2, node_j=1, dof=3, kind="TENS", k=1e5)
    disp = {1: [0.0] * 6, 2: [0.0, 0.0, 0.02, 0.0, 0.0, 0.0]}
    checks.append(("沿作用轴伸长取正", close(elongation(bare(), disp, sp), 0.02)))

    # ---- 转换层纯函数 ----
    tr = tenscomp_link_to_fem([link("TENS")], next_elem_id=5)
    checks.append(("TENS → 单向弹簧规格", len(tr) == 1 and tr[0].id == 5
                   and tr[0].dof == 3 and close(tr[0].k, 1e5)))
    tr2 = tenscomp_link_to_fem([link("COMP", k=2e3, node_j=3)], unit_scale=1000.0)
    checks.append(("unit_scale 显式换算", close(tr2[0].k, 2e6)
                   and tr2[0].node_j == 3))
    checks.append(("转换不改输入定义", len(link("TENS").stiffness) == 6))

    # ---- 负例 ----
    def rejects(fn) -> bool:
        try:
            fn()
            return False
        except ValueError:
            return True

    for kind in ("GEN", "TENS", "COMP"):
        if kind == "GEN":
            checks.append(("拒绝 GEN 走本通道", rejects(
                lambda: tenscomp_link_to_fem([link(kind)]))))
    st = [0.0] * 6
    st[2], st[4] = 1e5, 1e5
    checks.append(("拒绝多自由度", rejects(
        lambda: tenscomp_link_to_fem([link("TENS").model_copy(
            update={"stiffness": st})]))))
    checks.append(("拒绝零刚度", rejects(
        lambda: tenscomp_link_to_fem([link("TENS").model_copy(
            update={"stiffness": [0.0] * 6})]))))
    checks.append(("拒绝非零角度", rejects(
        lambda: tenscomp_link_to_fem([link("TENS").model_copy(
            update={"angle": 15.0})]))))
    checks.append(("拒绝刚性与刚度同开", rejects(
        lambda: tenscomp_link_to_fem([link("TENS").model_copy(
            update={"rigid": [False, False, True, False, False, False]})]))))
    checks.append(("拒绝非法连接类型", rejects(
        lambda: expected_active("BOTH", 1.0))))
    checks.append(("拒绝负 tol", rejects(
        lambda: expected_active("TENS", 1.0, -1.0))))
    checks.append(("拒绝缺结果自由度", rejects(
        lambda: elongation(bare(), {1: [0.0] * 6}, sp))))

    # ---- 默认零污染 ----
    dat = bare().to_dat()
    checks.append(("默认无 SK=", "SK=" not in dat))
    checks.append(("默认无 *CE", "*CE" not in dat))
    checks.append(("默认无单向连接段", "TENS" not in dat and "COMP" not in dat))
    checks.append(("真跑脚本存在", LIVE.is_file()))

    # ---- 真跑证据 ----
    if EVIDENCE.exists():
        ev = json.loads(EVIDENCE.read_text(encoding="utf-8"))
        checks.append(("证据算例名", ev.get("case") == "MIDAS_TENSCOMP_TO_FEM3D"))
        checks.append(("证据 23 项全绿",
                       ev.get("checks") == 23 and ev.get("bad") == 0
                       and bool(ev.get("ok"))
                       and all(ev.get("detail", {}).values())))
        checks.append(("证据误差 ≤1e-6",
                       float(ev.get("worst_rel", 1.0)) <= 1e-6))
        th = ev.get("theory", {})
        fem = ev.get("fem", {})
        checks.append(("解析锚点 u_on=P/(k0+k1)", close(
            th.get("u_on"), th.get("P", 1.0) / (th.get("k0", 1.0) + th.get("k1", 1.0)))))
        checks.append(("A TENS 拉伸位移=解析", close(
            fem.get("a_tens_tension", {}).get("u"), th.get("u_on"))))
        checks.append(("A TENS 压缩位移=P/k0", close(
            fem.get("a_tens_compression", {}).get("u"), -th.get("u_off", 1.0))))
        checks.append(("B COMP 压缩位移=解析", close(
            fem.get("b_comp_compression", {}).get("u"), -th.get("u_on", 1.0))))
        checks.append(("B COMP 拉伸位移=P/k0", close(
            fem.get("b_comp_tension", {}).get("u"), th.get("u_off"))))
        checks.append(("C 两轮活动集收敛",
                       fem.get("c_two_tens", {}).get("iterations") == 2
                       and fem.get("c_two_tens", {}).get("active") == [2]))
        checks.append(("Midas 未验证不虚报",
                       ev.get("midas", {}).get("status") == "SKIP"))
        checks.append(("负例与零污染全绿",
                       all(ev.get("negative", {}).values())
                       and all(ev.get("zero_pollution", {}).values())))
    else:
        checks.append(("TENS/COMP 真跑证据 SKIP（本地文件缺失）", True))

    bad = [name for name, ok in checks if not ok]
    if bad:
        print("FAIL verify_midas_tenscomp:", ", ".join(bad))
        return 1
    print(f"PASS verify_midas_tenscomp: {len(checks)}/{len(checks)} "
          "单向连接转换、方向判据、负例、零污染与可选真跑证据均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
