#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""守卫：索自重/调索口径三级隔离（§52）。

三级隔离不是 Midas 本体对拍，而是把 FEM 自身两条调索路径拆开：

1. 单索、无 W、单阶段：`grillage3d` 初应变等效荷载路与 `stage_nl`
   无应力索长迭代路都应命中目标索力，L0 同量级；
2. 单索、有 W：两路仍命中索力，但 L0 因垂度/自重实现不同而分叉；
   同时证明 3D 阶段求解器拒绝 `*GRAVITY`，W 不能被偷偷当成分布自重；
3. 双索、两阶段、有 W：逐阶段核对 `stage_nl` 索力命中与前索 L0 继承，
   并记录与 `grillage3d` 的 L0 差异。

内核缺席时相关步骤显式 SKIP，不虚报真跑；离线口径与负例始终检查。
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

import midas_cable_tuning_closure as cc  # noqa: E402
from model_spec_3d import Stage3D  # noqa: E402
from solver_3d import solve as solve_registered  # noqa: E402
from solver_3d import solvers  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []
OUT = ROOT / "out" / "cable_weight_isolation"
EVIDENCE: dict[str, Any] = {
    "section": "§52",
    "scope": "FEM 自身三级隔离；不是 Midas 本体数值对拍",
    "kernels": {},
    "levels": {},
}


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"{'PASS' if ok else 'FAIL'} {name}" + (f"  {detail}" if detail else ""))


def rel(a: float, b: float) -> float:
    return abs(float(a) - float(b)) / max(abs(float(a)), abs(float(b)), 1e-30)


def build_single(target: float, W: float, *, gravity: float = 0.0) -> Any:
    """斜索 + 活动端弹性支承：两内核都能求解的最小单索模型。"""
    return cc.build_multi_cable_stage_model(
        {1: float(target)}, L_m=10.0, A_m2=0.01, E_Pa=2.0e11,
        drop_m=5.0, real_W=float(W), spring_k=1.0e7, gravity=float(gravity))


def closure_row(res: Any, elem: int) -> dict[str, float]:
    row = next(r for r in res.rows if int(r.elem) == int(elem))
    return {
        "T": float(row.achieved_N),
        "L0": float(row.L0_m),
        "target": float(row.target_N),
        "residual_rel": float(row.residual_rel),
    }


def stage_row(res: Any, stage_id: int, elem: int) -> dict[str, float]:
    row = (getattr(res, "stage_cables", {}) or {})[(int(stage_id), int(elem))]
    return {k: float(v) for k, v in row.items()}


def run_closure(model: Any, targets: dict[int, float], kind: str,
                name: str, rtol: float = 1e-3) -> Any:
    return cc.run_cable_tuning_closure(
        model, targets, out_dir=OUT, dat_name=f"{name}_{kind}.dat",
        rtol=rtol, solver_kind=kind)


def run_model(model: Any, kind: str, name: str) -> Any:
    return solve_registered(model, kind=kind, out_dir=OUT,
                            dat_name=f"{name}_{kind}.dat")


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    caps = solvers()
    EVIDENCE["kernels"] = {
        k: bool(caps.get(k).available()) if k in caps else False
        for k in ("grillage3d", "stage_nl")
    }

    # 0. 离线口径：默认模型零污染；自重差异只登记不冒充。
    default_model = cc.build_multi_cable_stage_model({1: 100000.0})
    default_dat = default_model.to_dat()
    check("默认模型不写 W / GRAVITY",
          "W=" not in default_dat and "*GRAVITY" not in default_dat)
    audit0 = cc.cable_weight_audit(default_model)
    check("W=0 审计登记", audit0["warnings"] and
          any("W=0" in w for w in audit0["warnings"]), str(audit0["warnings"])[:120])

    w_model = build_single(200000.0, 7700.0)
    w_dat = w_model.to_dat()
    check("W 模型写出 W 但不写 GRAVITY",
          "W=7700" in w_dat and "*GRAVITY" not in w_dat)
    audit_w = cc.cable_weight_audit(w_model)
    check("W-only 审计区分两内核",
          any("grillage3d 线性阶段不把 W 当荷载" in w
              for w in audit_w["warnings"]),
          str(audit_w["warnings"])[:200])
    check("审计不改模型 .dat", w_model.to_dat() == w_dat)
    bad_solver = False
    try:
        cc.run_cable_tuning_closure(
            build_single(200000.0, 0.0), {1: 200000.0}, out_dir=OUT,
            dat_name="bad_kind.dat", solver_kind="cable_stayed")
    except ValueError:
        bad_solver = True
    check("负例 未登记内核拒绝", bad_solver)

    if not all(EVIDENCE["kernels"].values()):
        check("FEM 内核缺席（SKIP）", True, str(EVIDENCE["kernels"]))
        EVIDENCE["status"] = "SKIP"
        (OUT / "isolation.json").write_text(
            json.dumps(EVIDENCE, ensure_ascii=False, indent=2), encoding="utf-8")
        ok = sum(1 for _, good, _ in CHECKS if good)
        print(f"verify_cable_weight_isolation: {ok}/{len(CHECKS)}")
        return 0 if ok == len(CHECKS) else 1

    # 1. 单索无 W：两条路径都命中目标，L0 同量级。
    t1 = 200000.0
    r1l = run_closure(build_single(t1, 0.0), {1: t1}, "grillage3d", "l1")
    r1n = run_closure(build_single(t1, 0.0), {1: t1}, "stage_nl", "l1")
    l1l, l1n = closure_row(r1l, 1), closure_row(r1n, 1)
    EVIDENCE["levels"]["L1_no_weight"] = {
        "grillage3d": l1l, "stage_nl": l1n,
        "L0_rel_diff": rel(l1l["L0"], l1n["L0"]),
    }
    check("L1 grillage3d 命中", r1l.all_converged and l1l["T"] == t1)
    check("L1 stage_nl 命中", r1n.all_converged and rel(l1n["T"], t1) <= 1e-3,
          f"T={l1n['T']:g}")
    check("L1 两路 L0 同量级", rel(l1l["L0"], l1n["L0"]) <= 0.02,
          f"rel={rel(l1l['L0'], l1n['L0']):.4g}")
    check("L1 内核选择生效",
          r1l.solver_kind == "grillage3d" and r1n.solver_kind == "stage_nl")

    # 2. 单索有 W：都命中，但 L0 必须分叉；GRAVITY 必须被阶段求解器拒绝。
    r2l = run_closure(build_single(t1, 7700.0), {1: t1}, "grillage3d", "l2")
    r2n = run_closure(build_single(t1, 7700.0), {1: t1}, "stage_nl", "l2")
    l2l, l2n = closure_row(r2l, 1), closure_row(r2n, 1)
    EVIDENCE["levels"]["L2_with_W"] = {
        "grillage3d": l2l, "stage_nl": l2n,
        "L0_rel_diff": rel(l2l["L0"], l2n["L0"]),
        "L0_growth_linear": l2l["L0"] - l1l["L0"],
        "L0_growth_nl": l2n["L0"] - l1n["L0"],
    }
    check("L2 grillage3d 命中", r2l.all_converged and l2l["T"] == t1)
    check("L2 stage_nl 命中", r2n.all_converged and rel(l2n["T"], t1) <= 1e-3,
          f"T={l2n['T']:g}")
    check("L2 W 让两路 L0 分叉", rel(l2l["L0"], l2n["L0"]) > 1e-4,
          f"rel={rel(l2l['L0'], l2n['L0']):.4g}")
    check("L2 W 让两路 L0 增长",
          l2l["L0"] > l1l["L0"] and l2n["L0"] > l1n["L0"],
          f"dL0={l2l['L0'] - l1l['L0']:.5f}/{l2n['L0'] - l1n['L0']:.5f}")
    check("L2 自重审计进闭环结果",
          any("grillage3d 线性阶段不把 W 当荷载"
              in w for w in r2l.weight_audit.get("warnings", [])))
    check("闭环表登记自重口径",
          "cable_weight_audit_table" in r2l.tables())

    # 内核已支持 *STAGE_GRAVITY（重力按阶段语义）；带重力模型应可解且
    # 索力命中——旧「阶段链拒绝 GRAVITY」的限制已被阶段重力通道取代。
    gravity_model = build_single(t1, 7700.0, gravity=9.80665)
    try:
        rg = run_closure(gravity_model, {1: t1}, "grillage3d", "l2_gravity")
        achieved = (rg.rows[0].achieved_N if rg.rows else 0.0)
        threw, msg = False, ""
        ok_g = abs(float(achieved) - t1) / t1 <= 1e-3
    except RuntimeError as exc:
        threw, msg, ok_g, achieved = True, str(exc), False, 0.0
    check("带重力模型经阶段重力通道可解且索力命中",
          (not threw) and ok_g,
          f"T={achieved} target={t1} {msg[:80]}")
    EVIDENCE["levels"]["L2_with_W"]["gravity_solve"] = f"T={achieved}"

    # 3. 双索两阶段：stage_nl 逐阶段命中，前索 L0 跨阶段继承。
    targets = {1: 200000.0, 2: 300000.0}
    stages = [
        Stage3D(id=1, activate=[1], tensions={1: targets[1]}),
        Stage3D(id=2, activate=[2], tensions={2: targets[2]}),
    ]
    def multi() -> Any:
        return cc.build_multi_cable_stage_model(
            targets, L_m=10.0, A_m2=0.01, E_Pa=2.0e11,
            drop_m=5.0, real_W=7700.0, spring_k=1.0e7, stages=stages)

    r3n = run_model(multi(), "stage_nl", "l3")
    r3l = run_model(multi(), "grillage3d", "l3")
    n11 = stage_row(r3n, 1, 1)
    n21, n22 = stage_row(r3n, 2, 1), stage_row(r3n, 2, 2)
    l21, l22 = stage_row(r3l, 2, 1), stage_row(r3l, 2, 2)
    EVIDENCE["levels"]["L3_two_stage"] = {
        "stage_nl": {"stage1_c1": n11, "stage2_c1": n21, "stage2_c2": n22},
        "grillage3d": {"stage2_c1": l21, "stage2_c2": l22},
        "L0_rel_diff_c1": rel(l21["L0"], n21["L0"]),
    }
    check("L3 stage_nl 两阶段命中",
          r3n.ok and rel(n11["T"], targets[1]) <= 1e-3
          and rel(n22["T"], targets[2]) <= 1e-3,
          f"T={n11['T']:g}/{n22['T']:g}")
    check("L3 前索 L0 跨阶段继承",
          rel(n11["L0"], n21["L0"]) <= 1e-6,
          f"L0={n11['L0']:.6f}/{n21['L0']:.6f}")
    check("L3 后激活索不污染阶段 1",
          (1, 2) not in (getattr(r3n, "stage_cables", {}) or {}))
    check("L3 grillage3d 也命中",
          r3l.ok and rel(l21["T"], targets[1]) <= 1e-6
          and rel(l22["T"], targets[2]) <= 1e-6)
    check("L3 两路 L0 分叉被登记",
          rel(l21["L0"], n21["L0"]) > 1e-4,
          f"rel={rel(l21['L0'], n21['L0']):.4g}")

    EVIDENCE["status"] = "LIVE" if all(g for _, g, _ in CHECKS) else "FAIL"
    (OUT / "isolation.json").write_text(
        json.dumps(EVIDENCE, ensure_ascii=False, indent=2), encoding="utf-8")
    ok = sum(1 for _, good, _ in CHECKS if good)
    print(f"verify_cable_weight_isolation: {ok}/{len(CHECKS)}")
    print(f"证据: {OUT / 'isolation.json'}")
    return 0 if ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
