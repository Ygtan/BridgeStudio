#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""地震等效静力物理通道与 JTG 2231 地震组合守卫（opt-in，零污染）。

判的是：内核 Mφ 与 K/M 同源、等效静力恢复力闭式锚点、JTG 组合规则口径、
三向 SRSS 与 G±E 完整状态、缺 Q 行显式拒绝、作用清单 E 转 included。
**不是**抗震设计合格；不查设计谱表、不做 γ_RE / E1·E2 / 支座延性验算。
"""
from __future__ import annotations

import json
import math
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import default_action_scope
import seismic_combination as sc
from dynamic_3d import SpectrumCase, SpectrumPoint, TimeHistoryCase
from model_spec_3d import (Boundary3D, Element3D, ElemTypeDef3D, Material3D,
                           ModelSpec3D, NodalLoad3D, Node3D, RealConst3D,
                           Stage3D)
from seismic_combination import (SeismicCombinationError,
                                 equivalent_static_loads,
                                 seismic_combination_rules,
                                 seismic_summary_table,
                                 seismic_tables, solve_seismic_combination_3d)

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def raises(fn, exc=Exception) -> bool:
    try:
        fn()
    except exc:
        return True
    return False


def sdof_modal(mass: float = 1.0e5, period: float = 1.0, node: int = 7) -> dict:
    """质量归一的单自由度模态；Mφ = √m（对应 X 向平动）。"""
    w = 2.0 * math.pi / period
    phi = 1.0 / math.sqrt(mass)
    return {
        "nmodes": 1, "ndof": 1, "basis": "xyz",
        "mass": {"X": mass, "Y": 0.0, "Z": 0.0},
        "modes": [{
            "order": 1, "f": 1.0 / period, "T": period,
            "mx": mass, "my": 0.0, "mz": 0.0, "mnorm": 1.0,
            "shape": {node: (phi, 0.0, 0.0)},
            "mphi": {node: (math.sqrt(mass), 0.0, 0.0, 0.0, 0.0, 0.0)},
        }],
        "error": "",
    }


def main() -> int:
    # ---- 1. JTG/T 2231-01 地震组合规则口径 ------------------------------
    rules = seismic_combination_rules()
    check("地震规则仅一条", len(rules) == 1)
    r = rules[0]
    check("永久作用取标准值 1.0/1.0",
          r.permanent_unfavorable == 1.0 and r.permanent_favorable == 1.0)
    check("地震作用系数 1.0 且不含汽车活载",
          r.variable_coefficients == {"E": 1.0}, str(r.variable_coefficients))
    check("规范依据为 JTG/T 2231-01—2020",
          "JTG/T 2231-01—2020" in r.basis and "不计汽车活载" in r.basis)
    rt = seismic_combination_rules(temperature_key="T")
    check("支座连接验算可计 50% 均匀温度",
          rt[0].variable_coefficients == {"E": 1.0, "T": 0.5})
    check("负永久系数拒绝", raises(
        lambda: seismic_combination_rules(permanent_unfavorable=-1.0),
        SeismicCombinationError))

    # ---- 2. 反应谱等效静力闭式锚点 -------------------------------------
    mass, period, sa = 1.0e5, 1.0, 10.0
    md = sdof_modal(mass=mass, period=period)
    c = SpectrumCase(name="E1X", direction="X",
                     points=[SpectrumPoint(T=period, sa=sa)])
    loads = sc.spectrum_equivalent_load(md, c)
    expected_force = mass * sa
    check("SDOF 反应谱等效静力 = m·Sa",
          abs(loads[(7, 1)] - expected_force) < 1e-5,
          f"{loads[(7, 1)]:.6g} vs {expected_force:.6g}")
    omega = 2.0 * math.pi / period
    check("等效静力回代 K u = p 复现 Sa/ω²",
          abs(loads[(7, 1)] / (mass * omega ** 2) - sa / omega ** 2) < 1e-12)
    check("等效静力只落在 Mφ 非零自由度",
          set(loads) == {(7, 1)}, str(sorted(loads)))

    # ---- 3. 时程等效静力闭式锚点 ---------------------------------------
    dt = 0.0005
    ag = [5.0] * 2001
    tc = TimeHistoryCase(name="E1X_TH", direction="X", dt=dt,
                         accelerations=ag, damping=0.0)
    th_loads = sc.timehistory_equivalent_load(md, tc)
    analytic = 2.0 * 5.0 * mass
    rel = abs(th_loads[(7, 1)] - analytic) / analytic
    check("无阻尼阶跃时程峰值恢复力 ≈ 2·m·ag", rel < 1e-3, f"rel={rel:.3e}")

    # ---- 4. 缺 Q 行 / 同源工况拒绝 -------------------------------------
    no_q = {"nmodes": 1, "mass": {"X": mass, "Y": 0, "Z": 0},
            "modes": [{**md["modes"][0], "mphi": {}}], "error": ""}
    check("缺 Mφ 显式拒绝", raises(
        lambda: sc.spectrum_equivalent_load(no_q, c), SeismicCombinationError))
    dyn = {"status": "ok", "cases": [{
        "name": "E1X", "kind": "spectrum", "direction": "X", "scale": 1.0,
        "damping": 0.05, "combination": "SRSS", "participation_ratio": 1.0,
        "peak_base_shear_N": expected_force, "note": "",
    }]}
    check("动力结果与原工况不同源时拒绝", raises(
        lambda: equivalent_static_loads(md, dyn), SeismicCombinationError))
    dyn_ok = equivalent_static_loads(md, dyn, spectrum_cases=[c])
    check("同源工况生成等效静力描述",
          len(dyn_ok) == 1 and abs(dyn_ok[0]["loads"][(7, 1)] - expected_force) < 1e-5)
    check("摘要表有行列", len(seismic_summary_table({"cases": dyn_ok})["rows"]) == 1)

    # ---- 5. .dat 零污染与互斥 ------------------------------------------
    def small_model(**kw) -> ModelSpec3D:
        return ModelSpec3D(
            title="seismic guard",
            nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
                   Node3D(id=2, x=1.0, y=0.0, z=0.0)],
            materials=[Material3D(id=1, E=2.0e11, dens=2500.0)],
            reals=[RealConst3D(id=1, A=0.01, IY=1e-4, IZ=1e-4, J=1e-5, G=8e10)],
            etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
            elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
            boundaries=[Boundary3D(node=1, dofs=(1, 6))],
            stages=[Stage3D(id=1, activate=[1],
                            loads=[NodalLoad3D(node=2, dof=3, value=-1000.0)])],
            **kw)

    plain = small_model()
    with_cases = small_model(
        spectrum_cases=[c], time_history_cases=[tc])
    check("动力工况不进 .dat", plain.to_dat() == with_cases.to_dat())
    on = small_model(seismic_equiv=True, spectrum_cases=[c])
    check("seismic_equiv 追加 *SEISMIC_EQUIV", "*SEISMIC_EQUIV" in on.to_dat())
    check("开启 seismic_equiv 但无动力工况拒绝", raises(
        lambda: small_model(seismic_equiv=True).to_dat(), ValueError))

    # ---- 6. 真跑端到端：内核 Mφ → 等效静力 → 3D 三向地震组合 -----------
    exe = ROOT.parent / "FEM-Eigen" / "build" / "example_3d_grillage.exe"
    if exe.is_file():
        from solver_3d import solve
        n = 4
        specs = [
            SpectrumCase(name=f"E1{d}", direction=d,
                         points=[SpectrumPoint(T=0.05, sa=2.0 + i),
                                 SpectrumPoint(T=2.0, sa=2.0 + i)])
            for i, d in enumerate(("X", "Y", "Z"))
        ]
        m = ModelSpec3D(
            title="seismic combo guard real run",
            nodes=[Node3D(id=i + 1, x=1.25 * i, y=0.0, z=0.0)
                   for i in range(n + 1)],
            materials=[Material3D(id=1, E=2.06e11, dens=2500.0)],
            reals=[RealConst3D(id=1, A=0.18, IY=0.4, IZ=0.6, J=0.3, G=7.9e10)],
            etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
            elements=[Element3D(id=i + 1, etype=1, n1=i + 1, n2=i + 2)
                      for i in range(n)],
            boundaries=[Boundary3D(node=1, dofs=(1, 6))],
            stages=[Stage3D(id=1, activate=list(range(1, n + 1)),
                            loads=[NodalLoad3D(node=n + 1, dof=3,
                                               value=-1.0e4)])],
            spectrum_cases=specs,
            seismic_equiv=True,
        )
        with tempfile.TemporaryDirectory() as td:
            res = solve(m, out_dir=Path(td) / "solve")
            check("真跑：模态段含 Mφ（Q 行）",
                  any((md.get("mphi") or {}) for md in (res.modal or {}).get("modes", [])))
            check("真跑：动力三工况生成",
                  (res.dynamic or {}).get("status") == "ok"
                  and len((res.dynamic or {}).get("cases") or []) == 3)
            out = solve_seismic_combination_3d(
                m, res, Path(td) / "combo", min_participation=0.0)
            check("真跑：地震组合求解成功", out.get("status") == "ok",
                  str(out.get("error", ""))[:200])
            check("真跑：三向效应均计入", set(out.get("directions") or []) == {"X", "Y", "Z"})
            check("真跑：结果 schema v2 且仅保留唯一最终结果",
                  out.get("schema") == sc.SEISMIC_RESULT_SCHEMA
                  and out.get("schema_version") == sc.SEISMIC_RESULT_VERSION
                  and "sections" not in out)
            combo = out.get("combination_result") or {}
            secs = combo.get("sections") or {}
            rule_key = (combo.get("rules") or [""])[0]
            envs = [v.get(rule_key) if isinstance(v, dict) else None
                    for v in secs.values()]
            check("真跑：combination_result 为兼容通用 schema 的最终包络",
                  combo.get("schema") == "bridgestudio.action_combination_3d"
                  and combo.get("schema_version") == 1
                  and bool(combo.get("synthesis"))
                  and all(str(k).startswith("E") and "_" in str(k) for k in secs))
            check("真跑：逐梁端最终包络六分量结果非空",
                  bool(secs) and len(envs) == len(secs) and all(
                      isinstance(e, dict)
                      and len(e.get("min_values") or {}) == 6
                      and len(e.get("max_values") or {}) == 6
                      and len((e.get("seismic") or {}).get("E_srss") or {}) == 6
                      for e in envs))
            check("真跑：最终包络 = G ± (E_srss + T_50)", all(
                abs(e["min_values"][c] - (e["seismic"]["G"][c] - (
                    e["seismic"]["E_srss"][c]
                    + e["seismic"]["T_50"].get(c, 0.0)))) < 1e-6
                and abs(e["max_values"][c] - (e["seismic"]["G"][c] + (
                    e["seismic"]["E_srss"][c]
                    + e["seismic"]["T_50"].get(c, 0.0)))) < 1e-6
                for e in envs if isinstance(e, dict) for c in sc.COMPONENTS_3D))
            audit = out.get("directional_audit") or {}
            audit_secs = audit.get("direction_components") or {}
            dirs = out.get("directions") or []
            check("真跑：directional_audit 仅存逐方向审计与旧线性组合",
                  audit.get("role") == "audit_only"
                  and bool((audit.get("linear_combination") or {}).get("sections"))
                  and set(audit_secs) == set(secs))
            trace = (combo.get("synthesis") or {}).get("state_id_traceability") or {}
            real_ids = set(trace.get("real_seismic_state_ids") or [])
            check("真跑：合成 E_SRSS 状态 ID 标注追溯口径且不与真实状态混同",
                  trace.get("synthetic_prefix") == "E_SRSS:"
                  and "不对应 actions 中任何单个地震状态 ID"
                  in str(trace.get("note") or "")
                  and real_ids == {f"E:{c['direction']}:{c['name']}"
                                   for c in out["cases"]}
                  and bool(envs)
                  and all(
                      (e.get("min_states") or {}).get(c, {}).get("E", "").startswith("E_SRSS:")
                      and (e.get("min_states") or {}).get(c, {}).get("E", "").endswith(":minus")
                      and (e.get("min_states") or {}).get(c, {}).get("E", "").split(":")[1]
                      in (*dirs, "—")
                      and (e.get("max_states") or {}).get(c, {}).get("E", "").startswith("E_SRSS:")
                      and (e.get("max_states") or {}).get(c, {}).get("E", "").endswith(":plus")
                      and (e.get("max_states") or {}).get(c, {}).get("E", "").split(":")[1]
                      in (*dirs, "—")
                      and (e.get("min_states") or {}).get(c, {}).get("E", "") not in real_ids
                      and (e.get("max_states") or {}).get(c, {}).get("E", "") not in real_ids
                      for e in envs if isinstance(e, dict) for c in sc.COMPONENTS_3D))
            check("真跑：结果边界声明合成状态 ID 不得用于通用状态重算",
                  any("E_SRSS" in str(b) and "recompute_state_response" in str(b)
                      for b in combo.get("boundaries") or []))
            from action_combination_report import action_combination_tables

            rep_note = action_combination_tables(
                combo)["combination_control_table"]["note"]
            check("真跑：通用组合报告标注 E_SRSS 合成状态 ID 口径",
                  "E_SRSS" in rep_note and "不对应 actions" in rep_note)
            check("真跑：E_srss 由 directional_audit 三向分量平方和开方得到",
                  bool(secs) and all(
                      abs(e["seismic"]["E_srss"][c] - math.sqrt(sum(
                          float(audit_secs[k]["by_direction"][d][c]) ** 2
                          for d in dirs))) < 1e-6
                      for k, e in zip(secs, envs)
                      if isinstance(e, dict) for c in sc.COMPONENTS_3D))
            check("真跑：最终/审计结果可严格 JSON 序列化",
                  bool(json.dumps({
                      "combination_result": out["combination_result"],
                      "directional_audit": out["directional_audit"],
                  }, ensure_ascii=False, allow_nan=False)))
            tabs = seismic_tables(out)
            check("真跑：报告表两张",
                  {"seismic_summary_table", "seismic_section_table"} <= set(tabs)
                  and len(tabs["seismic_summary_table"]["rows"]) == 3
                  and len(tabs["seismic_section_table"]["rows"]) == len(secs) * 6)
            scope = default_action_scope.build_action_scope(m, seismic_result=out)
            check("作用清单：E 在真算后为 included",
                  scope["actions"]["E"]["status"] == "included"
                  and "E" in scope["included"])
            scope0 = default_action_scope.build_action_scope(m)
            check("作用清单：未算时 E 仍为 not_supported",
                  scope0["actions"]["E"]["status"] == "not_supported"
                  and any(u["key"] == "E" for u in scope0["unverified"]))
            check("真跑：参与质量声明可审计",
                  "participation_warning" in out
                  and bool(secs) and bool(out.get("directional_audit")))
            from model_doc import ModelDoc
            import workbench_config as wc

            doc = ModelDoc(kind="grillage3d")
            doc._model = m
            res_doc = doc.solve(out_dir=Path(td) / "doc_solve")
            check("ModelDoc.solve 自动挂地震组合与结果表",
                  (res_doc.seismic or {}).get("status") == "ok"
                  and {"seismic_summary_table", "seismic_section_table"}
                  <= set(res_doc.tables()))
            cfg = wc.normalize_config({})
            cfg["dynamic"]["spectrum_cases"] = [c.model_dump()]
            cfg["dynamic"]["seismic_equiv"] = True
            doc2 = ModelDoc(kind="grillage3d")
            doc2._model = m.model_copy(deep=True)
            rep = wc.apply_config(doc2, cfg)
            check("工作台配置写入 seismic_equiv 且不报错",
                  doc2._model.seismic_equiv is True and not rep.get("errors"),
                  str(rep.get("errors") or ""))
    else:
        check("可选真跑（内核缺席，跳过）", True, str(exe))

    ok = sum(1 for _, passed, _ in CHECKS if passed)
    for name, passed, detail in CHECKS:
        print(f"{'PASS' if passed else 'FAIL'} {name}" + (f"  {detail}" if detail else ""))
    print(f"PASS verify_seismic_combination: {ok}/{len(CHECKS)}")
    return 0 if ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
