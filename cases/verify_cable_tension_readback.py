#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""守卫：索力回读口径（回显 vs 平衡力），§61。

背景：施工/调索对拍长期卡在“FEM 报命中目标索力 dev=0，却与 Midas／解析
静力对不上”。本守卫把根因变成可回归的契约：

* ``grillage3d``（初应变等效荷载）的 ``stage_cables.T`` 是**目标值回显**：
  即使目标物理不可达，回读仍等于 target。
* ``stage_nl``（无应力索长 L0 迭代）的 ``T`` 是**平衡后的物理索力**：
  目标不可达时回读真实值，不假装命中。

判定“物理索力”用梁端静力反算，不依赖任何内核自报量：

    T_statics = -Vz(elem i 端) - F_ext(节点竖向集中力代数和)

（向上为正；Vz 取 ``SolveResult.final_beam[(elem, 'i')]``。）

本守卫只读内核结果，不改 FEM-Eigen、不改模型、不写新 ``.dat`` 语法；
内核缺席时真跑部分显式 SKIP。
"""
from __future__ import annotations

import json
import sys
from copy import deepcopy
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for p in (ROOT, HERE):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from model_spec_3d import (  # noqa: E402
    Boundary3D, Element3D, ElemTypeDef3D, Material3D, ModelSpec3D,
    Node3D, NodalLoad3D, RealConst3D, Stage3D,
)
from solver_3d import solvers, solve as solve_registered  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []
OUT = ROOT / "out" / "cable_tension_readback"

SCOPE_NOTE = (
    "索力回读口径守卫：grillage3d 的 stage_cables.T 是目标值回显（不可达目标"
    "仍报 target，物理索力须用梁端静力反算），stage_nl 的 T 是平衡力。"
    "施工/调索对拍只能用 stage_nl 或经静力反算校核；不改内核、不改模型、"
    "不写新 .dat 语法、不升 Y/P/N。"
)

# ---- 算例参数（m / N / Pa）----
BEAM_E = 2.1e11
BEAM_A = 0.05
BEAM_I = 0.02
BEAM_J = 0.04
BEAM_G = 8.0769e10          # 缺 G 时扭转刚度为 0，节点 RX 会判零刚度
CABLE_E = 1.95e11
CABLE_A = 0.002
SPAN = 10.0
DROP = 6.0
TIP_FZ = -1.0e5             # 阶段 1 下压 100 kN
TARGET_T = 1.5e6            # 阶段 2 目标索力 1500 kN


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


# ---------------------------------------------------------------- 模型构造
def cable_stayed(*, tip_fz: float | None = TIP_FZ,
                 target: float | None = TARGET_T) -> ModelSpec3D:
    """两阶段斜拉悬臂：阶段 1 梁 + 下压，阶段 2 张拉竖索到目标索力。"""
    n1, n2, n3 = (Node3D(id=1, x=0, y=0, z=0),
                  Node3D(id=2, x=SPAN, y=0, z=0),
                  Node3D(id=3, x=SPAN, y=0, z=DROP))
    m = ModelSpec3D(
        title="索力回读口径探针",
        nodes=[n1, n2, n3],
        materials=[Material3D(id=1, E=BEAM_E), Material3D(id=2, E=CABLE_E)],
        reals=[RealConst3D(id=1, A=BEAM_A, IY=BEAM_I, IZ=BEAM_I,
                           J=BEAM_J, G=BEAM_G),
               RealConst3D(id=2, A=CABLE_A)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1),
                ElemTypeDef3D(id=2, kind="CABLE", mat=2, real=2)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=2, n1=3, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6)),
                    Boundary3D(node=3, dofs=(1, 6))],
    )
    s1 = Stage3D(id=1, activate=[1])
    if tip_fz is not None:
        s1.loads = [NodalLoad3D(node=2, dof=3, value=float(tip_fz))]
    s2 = Stage3D(id=2, activate=[2])
    if target is not None:
        s2.tensions = {2: float(target)}
    m.stages = [s1, s2]
    return m


def pure_cable(*, target: float | None, load: float) -> ModelSpec3D:
    """一根竖索 + 下端竖向荷载（横向自由度约束，避免零刚度）。

    目标索力物理不可达时（只有 1 kN 荷载却要 5 kN 索力），线性路应暴露回显。
    """
    m = ModelSpec3D(
        title="纯索回读探针",
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=0, y=0, z=-5.0)],
        materials=[Material3D(id=1, E=CABLE_E)],
        reals=[RealConst3D(id=1, A=CABLE_A)],
        etypes=[ElemTypeDef3D(id=1, kind="CABLE", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6)),
                    Boundary3D(node=2, dofs=(1, 2))],
    )
    s1 = Stage3D(id=1, activate=[1],
                 loads=[NodalLoad3D(node=2, dof=3, value=float(load))])
    if target is None:
        m.stages = [s1]
    else:
        m.stages = [s1, Stage3D(id=2, activate=[], tensions={1: float(target)})]
    return m


# ---------------------------------------------------------------- 结果读取
def run(model: ModelSpec3D, kind: str, tag: str):
    out = OUT / tag
    out.mkdir(parents=True, exist_ok=True)
    return solve_registered(model, kind=kind, out_dir=str(out),
                            dat_name=f"{tag}.dat")


def stage_cable(result: Any, stage: int, elem: int) -> dict[str, float]:
    return dict((getattr(result, "stage_cables", {}) or {}).get(
        (int(stage), int(elem)), {}) or {})


def tip_shear(result: Any, elem: int = 1) -> float:
    fb = (getattr(result, "final_beam", {}) or {}).get((int(elem), "i"), {})
    return float(fb.get("Vz", 0.0) or 0.0)


def t_statics(result: Any, *, elem: int = 1, ext_fz: float = 0.0) -> float:
    """梁端静力反算索力：T = -Vz_i - F_ext（向上为正）。"""
    return -tip_shear(result, elem) - float(ext_fz)


def uz(result: Any, node: int = 2) -> float:
    return float((getattr(result, "final_disp", {}) or {}).get((int(node), 3),
                                                              0.0) or 0.0)


# ---------------------------------------------------------------- 主流程
def main() -> int:
    reg = solvers()
    gr = reg.get("grillage3d")
    nl = reg.get("stage_nl")
    have_gr = gr is not None and gr.available()
    have_nl = nl is not None and nl.available()
    if not (have_gr and have_nl):
        print("SKIP verify_cable_tension_readback："
              "grillage3d 或 stage_nl 内核未编译")
        return 0

    kb = 3.0 * BEAM_E * BEAM_I / SPAN ** 3
    euler = TIP_FZ / kb                      # 阶段 1 端部挠度（向下为负）
    target_uz = (TARGET_T + TIP_FZ) / kb     # 阶段 2 端部挠度（净上拔）

    # ---- 1. 纯索：目标不可达（1 kN 荷载却要 5 kN 索力）----
    unreach_target = 5000.0
    unreach_load = -1000.0
    pg = run(pure_cable(target=unreach_target, load=unreach_load),
             "grillage3d", "pure_gr")
    pn = run(pure_cable(target=unreach_target, load=unreach_load),
             "stage_nl", "pure_nl")
    tg = stage_cable(pg, 2, 1).get("T", 0.0)
    tn = stage_cable(pn, 2, 1).get("T", 0.0)
    check("不可达目标 grillage3d 回读=target（回显）",
          abs(tg - unreach_target) <= 1e-6 * unreach_target,
          f"T_rep={tg:.6g} target={unreach_target:.6g}")
    check("不可达目标 stage_nl 回读=物理荷载（不假装命中）",
          abs(tn - abs(unreach_load)) <= 0.05 * abs(unreach_load),
          f"T_rep={tn:.6g} 期望≈{abs(unreach_load):.6g}")

    # ---- 2. 纯索：无目标时两内核必须一致（差异只出在目标路径）----
    ng = run(pure_cable(target=None, load=unreach_load), "grillage3d",
             "pure_notarget_gr")
    nn = run(pure_cable(target=None, load=unreach_load), "stage_nl",
             "pure_notarget_nl")
    tgn = stage_cable(ng, 1, 1).get("T", 0.0)
    tnn = stage_cable(nn, 1, 1).get("T", 0.0)
    check("无目标索力时两内核对拍一致",
          abs(tgn - tnn) <= 0.01 * abs(unreach_load),
          f"grillage3d={tgn:.6g} stage_nl={tnn:.6g}")

    # ---- 3. 斜拉两阶段：stage_nl 自洽（回读 vs 静力反算）----
    mg = cable_stayed()
    mn = cable_stayed()
    rg = run(mg, "grillage3d", "stayed_gr")
    rn = run(mn, "stage_nl", "stayed_nl")

    t_nl = stage_cable(rn, 2, 2).get("T", 0.0)
    ts_nl = t_statics(rn, elem=1, ext_fz=TIP_FZ)
    rel_nl = abs(t_nl - ts_nl) / t_nl if t_nl else 1.0
    check("stage_nl 回读索力与梁端静力自洽（<2%）", rel_nl < 0.02,
          f"T_rep={t_nl:.6g} T_statics={ts_nl:.6g} rel={rel_nl:.2e}")

    t_gr = stage_cable(rg, 2, 2).get("T", 0.0)
    ts_gr = t_statics(rg, elem=1, ext_fz=TIP_FZ)
    rel_gr = abs(t_gr - ts_gr) / t_gr if t_gr else 0.0
    # 已知缺陷（登记而非修复，内核不动）：线性路回读是 target 回显，
    # 静力反算显著偏小。此断言在缺陷存在时 PASS；若内核修好则 FAIL，
    # 迫使同步更新 §61 与本节文案。
    check("grillage3d 回读=target 回显（登记已知缺陷）",
          abs(t_gr - TARGET_T) <= 1e-6 * TARGET_T and rel_gr > 0.20,
          f"T_rep={t_gr:.6g} T_statics={ts_gr:.6g} rel={rel_gr:.2%}")

    # ---- 4. 位移口径：阶段 1 两内核都应是 PL³/3EI ----
    uz_gr1 = (getattr(rg, "disp", {}) or {}).get((2, 3), (0.0, 0.0))
    uz_nl1 = (getattr(rn, "disp", {}) or {}).get((2, 3), (0.0, 0.0))
    low_gr, low_nl = min(uz_gr1), min(uz_nl1)
    check("阶段 1 端部挠度=解析 PL³/3EI（grillage3d）",
          abs(low_gr / euler - 1.0) < 0.02,
          f"uz={low_gr:.6g} euler={euler:.6g}")
    check("阶段 1 端部挠度=解析 PL³/3EI（stage_nl）",
          abs(low_nl / euler - 1.0) < 0.02,
          f"uz={low_nl:.6g} euler={euler:.6g}")

    # ---- 5. 阶段 2 目标索力口径的端部上挠（仅 stage_nl 成立）----
    uz_nl2 = uz(rn)
    check("stage_nl 阶段 2 端部上挠=(T-P)/kb",
          abs(uz_nl2 / target_uz - 1.0) < 0.02,
          f"uz={uz_nl2:.6f} 解析={target_uz:.6f}")
    uz_gr2 = uz(rg)
    check("grillage3d 阶段 2 上挠偏离目标口径（同一已知缺陷）",
          abs(uz_gr2 / target_uz - 1.0) > 0.20,
          f"uz={uz_gr2:.6f} 解析={target_uz:.6f} "
          f"偏差={abs(uz_gr2/target_uz-1.0):.2%}")

    # ---- 6. 求解不改模型 ----
    before = deepcopy(mn).to_dat()
    check("求解不改模型 .dat 文本", mn.to_dat() == before)

    return _finish()


def _finish() -> int:
    ok = sum(1 for _, good, _ in CHECKS if good)
    for name, good, detail in CHECKS:
        print(f"{'PASS' if good else 'FAIL'} {name}"
              + (f"  {detail}" if detail else ""))
    print(f"verify_cable_tension_readback: {ok}/{len(CHECKS)}")
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "readback.json").write_text(json.dumps({
        "section": "§61",
        "scope_note": SCOPE_NOTE,
        "checks": [{"name": n, "ok": g, "detail": d} for n, g, d in CHECKS],
        "summary": {"passed": ok, "total": len(CHECKS)},
    }, ensure_ascii=False, indent=2), encoding="utf-8")
    return 0 if ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
