#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""B-8 控制结果血缘与 B-6/B-7 追溯适配守卫。

钉死「只有完整输入且所有要求项已判断，才生成校核完成结论」：
  * 缺阶段/工况/单元/端部/纤维、规范条款、参数来源或分项损失/车辆位置时，
    结论必须是「未校核完成」并列出具体缺口；
  * info / not_applicable / not_checked 永不冒充「校核完成」；
  * B-6 直接消费 ``prestress_stage_state.parse_rows`` 的真实内核行格式；
  * B-7 只接受 ``basis=concurrent_state`` 完整并发状态，拒绝分量包络拼接。
"""

from __future__ import annotations

import json
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import prestress_stage_state as PSS  # noqa: E402
from bridgestudio.result.result_trace import (CONCLUSION_COMPLETE,
                                              CONCLUSION_INCOMPLETE,
                                              CONCLUSION_INFO,
                                              CONCLUSION_NOT_APPLICABLE,
                                              TRACE_SCHEMA, TRACE_VERSION,
                                              ControlTrace, bundle,
                                              concurrent_vehicle_traces,
                                              psc_stage_traces,
                                              write_trace_bundle)  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def full_trace(**kw) -> ControlTrace:
    base = {
        "check_name": "正截面抗弯", "status": "pass",
        "location": {"stage": 3, "load_case": "基本组合", "element": 12,
                     "end": "j", "fiber": "bottom"},
        "code_version": "JTG 3362-2018", "code_clause": "§5.2.1",
        "parameter_sources": [{"name": "fck", "value": 26.8, "source": "材料表"}],
        "value": 1200.0, "limit": 1500.0, "unit": "kN*m",
    }
    base.update(kw)
    return ControlTrace(**base)


def contract_guards() -> None:
    print("\n[1] 控制结果血缘完整性判定")
    t = full_trace()
    d = t.to_dict()
    check("完整输入 → 校核完成且无缺口",
          d["conclusion"] == CONCLUSION_COMPLETE
          and d["completeness"] == "complete" and not d["gaps"]
          and d["schema"] == TRACE_SCHEMA and d["schema_version"] == TRACE_VERSION
          and len(d["control_id"]) > 10)
    check("同一输入控制 ID 稳定", t.control_id == full_trace().control_id)
    missing = full_trace(location={"stage": 3, "load_case": "基本组合",
                                   "element": 12, "end": "j"})
    check("缺应力纤维 → 未校核完成且列出 fiber",
          missing.conclusion == CONCLUSION_INCOMPLETE and "fiber" in missing.to_dict()["gaps"])
    nocode = full_trace(code_clause="")
    check("缺规范条款 → 未校核完成",
          nocode.conclusion == CONCLUSION_INCOMPLETE
          and "缺少规范条款" in nocode.to_dict()["gaps"])
    noparam = full_trace(parameter_sources=[])
    check("缺参数来源 → 未校核完成",
          noparam.conclusion == CONCLUSION_INCOMPLETE
          and "缺少参数来源" in noparam.to_dict()["gaps"])
    check("warning/fail 属于已完成判断（可判不合格）",
          full_trace(status="fail").conclusion == CONCLUSION_COMPLETE)
    check("info / not_checked / not_applicable 永不冒充校核完成",
          full_trace(status="info").conclusion == CONCLUSION_INFO
          and full_trace(status="not_checked").conclusion == CONCLUSION_INCOMPLETE
          and full_trace(status="not_applicable").conclusion == CONCLUSION_NOT_APPLICABLE)
    try:
        ControlTrace(check_name="坏值", value=float("nan"))
        bad = False
    except ValueError:
        bad = True
    check("非有限数值拒绝", bad)
    b = bundle([t])
    check("审计包 ready_for_conclusion=True（全完整）", b["ready_for_conclusion"] is True
          and b["counts"]["conclusion"][CONCLUSION_COMPLETE] == 1)
    b2 = bundle([t, missing])
    check("审计包含未校核项 → ready_for_conclusion=False",
          b2["ready_for_conclusion"] is False
          and b2["counts"]["conclusion"][CONCLUSION_INCOMPLETE] == 1)
    check("Markdown 行含结论与缺口", "| 未校核完成 |" in missing.to_markdown_row()
          and "fiber" in missing.to_markdown_row())


def b6_guards() -> None:
    print("\n[2] B-6 PSC 阶段预应力状态血缘")
    lines = [
        "STAGE1 T1 P1 SIGMA_CON=1400000000 T0=3 T=3 P=1000000 "
        "LOSS=0.95 PE=950000 SPE=1330000000 SL6=0",
        "STAGE2 T1 P1 SIGMA_CON=1400000000 T0=3 T=28 P=1000000 "
        "LOSS=0.88 PE=880000 SPE=1232000000 SL6=20000",
    ]
    state = PSS.parse_rows(lines, source="probe_summary.txt", basis="3d_stage")
    check("真实内核行格式解析为 state_ok", state["status"] == "state_ok"
          and len(state["rows"]) == 2)
    traces = psc_stage_traces(state)
    check("逐阶段束产出血缘且缺项如实登记",
          len(traces) == 2
          and all(t.conclusion == CONCLUSION_INCOMPLETE for t in traces)
          and all("逐阶段 σl1..σl6 分项损失未完整追溯" in t.to_dict()["gaps"]
                  for t in traces))
    complete = psc_stage_traces(
        state,
        loss_components={(1, 1): {"l1": 1e5}, (2, 1): {"l1": 2e5}},
        concrete_stress={(1, 1): -5e6, (2, 1): -6e6},
        secondary_moment={(1, 1): 1e4, (2, 1): 2e4},
    )
    check("补齐分项损失/阶段应力/次内力 → 校核完成",
          all(t.conclusion == CONCLUSION_COMPLETE for t in complete))
    check("非 state_ok 返回空血缘",
          psc_stage_traces({"status": "state_no_section"}) == [])


def b7_guards() -> None:
    print("\n[3] B-7 并发车辆控制结果血缘")
    concurrent = {
        "status": "ok", "basis": "concurrent_state",
        "source": "concurrent_3d.solve_concurrent_3d",
        "sections": {
            (2, "i"): {"ULS": [{"state_id": "ULS#0", "N": 1e5, "My": 2e5, "Vz": 3e4},
                               {"state_id": "ULS#1", "N": 1e5, "My": 8e5, "Vz": 3e4}]}
        },
    }
    traces = concurrent_vehicle_traces(concurrent)
    check("仅完整并发状态产出血缘并指向最不利 state_id",
          len(traces) == 1 and "ULS#1" in traces[0].to_dict()["detail"]
          and traces[0].value == 8e5)
    gaps = traces[0].to_dict()["gaps"]
    check("缺车辆位置/纤维 → 未校核完成",
          traces[0].conclusion == CONCLUSION_INCOMPLETE
          and any("控制车辆位置未追溯" in g for g in gaps)
          and any("应力纤维与截面验算输入未追溯" in g for g in gaps))
    full = concurrent_vehicle_traces(
        concurrent,
        vehicle_positions={"ULS#1": {"lane": "L1", "x": 14.5, "vehicles": [{"axle": 2}]}},
        fiber_detail={(2, "i", "ULS"): {"fiber": "bottom", "sigma": 12e6}},
    )
    d = full[0].to_dict()
    check("补齐车辆位置与纤维 → 校核完成且位置可追溯",
          d["conclusion"] == CONCLUSION_COMPLETE
          and d["location"]["vehicle_position"]["x"] == 14.5
          and d["location"]["combination"] == "ULS")
    check("非并发状态（分量包络）拒绝生成并发血缘",
          concurrent_vehicle_traces({**concurrent, "basis": "envelope"}) == []
          and concurrent_vehicle_traces({"status": "not_defined"}) == [])
    with tempfile.TemporaryDirectory(prefix="bs_trace_") as td:
        p = write_trace_bundle(bundle(full), Path(td) / "control_traces.json")
        data = json.loads(p.read_text(encoding="utf-8"))
        check("血缘审计包可落盘并 JSON 化",
              data["ready_for_conclusion"] is True and len(data["traces"]) == 1)


def main() -> int:
    contract_guards()
    b6_guards()
    b7_guards()
    n_pass = sum(ok for _, ok, _ in CHECKS)
    print(f"\n汇总: {n_pass}/{len(CHECKS)} PASS")
    return 0 if n_pass == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
