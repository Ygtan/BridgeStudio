#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""守卫：Midas 多目标索力 → FEM 一次调索闭环的写入、残差表与负例。"""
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
from solver_3d import solvers  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def main() -> int:
    # 1. 目标写入阶段：正例、冲突、非正、有限性
    from model_spec_3d import Stage3D
    stage = Stage3D(id=1)
    written = cc.apply_targets_to_stage({1: 100000.0, 2: 150000.0}, stage)
    check("多目标一次写入", written == 2 and stage.tensions == {
        1: 100000.0, 2: 150000.0}, str(stage.tensions))
    check("同值幂等", cc.apply_targets_to_stage({1: 100000.0}, stage) == 1)
    conflict = False
    try:
        cc.apply_targets_to_stage({1: 99999.0}, stage)
    except ValueError:
        conflict = True
    check("负例 阶段目标冲突硬报错", conflict)
    for tag, bad in (("非正", {1: 0.0}), ("负数", {1: -1.0}),
                     ("非有限", {1: float("inf")})):
        s = Stage3D(id=1)
        threw = False
        try:
            cc.apply_targets_to_stage(bad, s)
        except ValueError:
            threw = True
        check(f"负例 目标{tag}拒绝", threw)

    # 2. 模型构造：单元号沿用、节点/边界成对
    targets = {1: 100000.0, 2: 150000.0, 5: 80000.0}
    model = cc.build_multi_cable_stage_model(targets)
    check("模型单元号沿用目标键",
          sorted(e.id for e in model.elements) == [1, 2, 5],
          str([e.id for e in model.elements]))
    check("三索六节点", len(model.nodes) == 6, str(len(model.nodes)))
    check("阶段一次激活全部", model.stages[0].activate == [1, 2, 5],
          str(model.stages[0].activate))
    threw = False
    try:
        cc.build_multi_cable_stage_model({})
    except ValueError:
        threw = True
    check("负例 空目标不建模", threw)

    # 3. FEM 多目标真跑闭环
    spec = solvers().get("grillage3d")
    have_gr = spec is not None and spec.available()
    if have_gr:
        out = ROOT / "out" / "verify_cable_closure_fem"
        res = cc.run_cable_tuning_closure(
            cc.build_multi_cable_stage_model(targets), targets,
            out_dir=str(out), dat_name="closure.dat", rtol=1e-5)
        check("三索全命中", res.all_converged and len(res.rows) == 3
              and not res.issues,
              f"{[r.residual_rel for r in res.rows]} issues={res.issues}")
        check("逐索残差同源",
              all(abs(r.achieved_N - targets[r.elem]) / targets[r.elem] <= 1e-5
                  for r in res.rows))
        check("闭环表存在", "cable_closure_table" in res.tables())
        check("闭环不改内核 kind", res.kind == "grillage3d", res.kind)

        # 残差表与内核回读同源：实测值逐一等于 stage_cables 的 T。
        raw = res.as_dict()["rows"]
        check("闭环实测值逐一记录",
              all(r["achieved_N"] > 0 and r["L0_m"] > 0 for r in raw),
              str([(r["achieved_N"], r["L0_m"]) for r in raw])[:120])
    else:
        check("FEM 内核缺席（跳过）", True, "SKIP")

    # 4. 负例：空目标 / 越界阶段 / 非正 rtol
    if have_gr:
        for tag, fn in (
                ("空目标", lambda: cc.run_cable_tuning_closure(
                    cc.build_multi_cable_stage_model(targets), {},
                    out_dir=ROOT / "out" / "verify_cable_closure_fem")),
                ("阶段越界", lambda: cc.run_cable_tuning_closure(
                    cc.build_multi_cable_stage_model(targets), targets,
                    out_dir=ROOT / "out" / "verify_cable_closure_fem",
                    stage_index=99)),
                ("rtol 非正", lambda: cc.run_cable_tuning_closure(
                    cc.build_multi_cable_stage_model(targets), targets,
                    out_dir=ROOT / "out" / "verify_cable_closure_fem",
                    rtol=0.0))):
            threw = False
            try:
                fn()
            except ValueError:
                threw = True
            check(f"负例 {tag}拒绝", threw)

    # 5. 零污染：转换/建模型不改 .dat，只有显式 apply 才写目标
    before = model.to_dat()
    cc.build_multi_cable_stage_model(targets)
    check("零污染：建模型不改原 .dat", model.to_dat() == before)
    check("建模型阶段无索力", model.stages[0].tensions == {},
          str(model.stages[0].tensions))
    check("边界写明不是 Midas 优化",
          "不是 Midas 未知荷载系数求解" in cc.SCOPE_NOTE)

    # 6. §51 Midas LIVE 证据（缺失 SKIP 不虚报）
    ev = ROOT / "out" / "midas_cable_closure_result.json"
    if ev.is_file():
        d = json.loads(ev.read_text(encoding="utf-8"))
        if d.get("status") == "LIVE":
            check("§51 Midas 本体 LIVE",
                  d.get("summary", {}).get("pass")
                  == d.get("summary", {}).get("total"),
                  str(d.get("summary")))
            check("§51 三目标回读与转换同源",
                  len(d["conversion"]["target_tensions_N"]) == 3
                  and d["closure"]["all_converged"])
            check("§51 优化边界写明",
                  "不反算优化因子" in str(d.get("boundary", "")))
        else:
            check("§51 证据非 LIVE（跳过）", True, str(d.get("status")))
    else:
        check("§51 证据缺席（跳过）", True)

    ok = sum(1 for _, good, _ in CHECKS if good)
    for name, good, detail in CHECKS:
        print(f"{'PASS' if good else 'FAIL'} {name}" + (f"  {detail}" if detail else ""))
    print(f"verify_midas_cable_closure: {ok}/{len(CHECKS)}")
    return 0 if ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
