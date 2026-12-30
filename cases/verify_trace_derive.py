#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""B-8 自动派生守卫：从真实 SolveResult 消费 PSC 阶段 / 并发车辆血缘。

钉死：
  1. ``derive_traces_from_result`` 只读内核已产出的 ``stage_prestress_state``
     与 ``concurrent_3d``，不重算力学、不伪造轮位/纤维/分项损失；
  2. 缺项一律进入 ``unverified``，结论为「未校核完成」，``ready_for_conclusion``
     为 False；补齐后逐条闭环为「校核完成」；
  3. 非并发包络（``basis=envelope``）与非 ``state_ok`` 状态不产出血缘；
  4. 自动派生包随 ``res.meta['control_trace_bundle_path']`` 落盘后被计算书
     自动消费，HTML 出口含结论与缺口；
  5. ``batch_solve.py`` 仅在未提供显式 ``--trace`` 时自动派生（显式优先）。
"""

from __future__ import annotations

import json
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "cases"))

import prestress_stage_state as PSS  # noqa: E402
import report_3d  # noqa: E402
from bridgestudio.result.result_trace import (CONCLUSION_COMPLETE,  # noqa: E402
                                              CONCLUSION_INCOMPLETE,
                                              TRACE_SCHEMA, TRACE_VERSION,
                                              bundle, derive_traces_from_result,
                                              write_trace_bundle)
from result_3d import SolveResult  # noqa: E402
from verify_control_trace_report import minimal_model, make_res  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def psc_state() -> dict:
    lines = [
        "STAGE1 T1 P1 SIGMA_CON=1400000000 T0=3 T=3 P=1000000 "
        "LOSS=0.95 PE=950000 SPE=1330000000 SL6=0",
        "STAGE2 T1 P1 SIGMA_CON=1400000000 T0=3 T=28 P=1000000 "
        "LOSS=0.88 PE=880000 SPE=1232000000 SL6=20000",
    ]
    return PSS.parse_rows(lines, source="probe_summary.txt", basis="3d_stage")


def concurrent_state(basis: str = "concurrent_state") -> dict:
    return {
        "status": "ok", "basis": basis,
        "source": "concurrent_3d.solve_concurrent_3d",
        "sections": {
            (2, "i"): {"ULS": [{"state_id": "ULS#0", "N": 1e5, "My": 2e5, "Vz": 3e4},
                               {"state_id": "ULS#1", "N": 1e5, "My": 8e5, "Vz": 3e4}]}
        },
    }


def result_with(**attrs) -> SolveResult:
    res = make_res()
    for k, v in attrs.items():
        setattr(res, k, v)
    return res


def main() -> int:
    print("\n[1] 真实 SolveResult 自动派生 B-8 血缘")
    res = result_with(stage_prestress_state=psc_state(),
                      concurrent_3d=concurrent_state())
    traces = derive_traces_from_result(res)
    check("PSC 阶段束 + 并发车辆各产出血缘",
          len(traces) == 3
          and sum(1 for t in traces if "PSC阶段预应力状态" in t.check_name) == 2
          and sum(1 for t in traces if "并发汽车设计内力" in t.check_name) == 1)
    data = bundle(traces)
    check("包 schema/版本固定且禁止汇总结论",
          data["schema"] == TRACE_SCHEMA
          and data["schema_version"] == TRACE_VERSION
          and data["ready_for_conclusion"] is False)
    check("三条缺项血缘均为「未校核完成」且列出具体缺口",
          all(t["conclusion"] == CONCLUSION_INCOMPLETE for t in data["traces"])
          and any("逐阶段 σl1..σl6 分项损失未完整追溯" in g
                  for t in data["traces"] for g in t["gaps"])
          and any("控制车辆位置未追溯" in g
                  for t in data["traces"] for g in t["gaps"]))

    print("\n[2] 补齐外部追溯字段后逐条闭环")
    full = result_with(
        stage_prestress_state=psc_state(),
        concurrent_3d=concurrent_state(),
        psc_loss_components={(1, 1): {"l1": 1e5}, (2, 1): {"l1": 2e5}},
        psc_concrete_stress={(1, 1): -5e6, (2, 1): -6e6},
        psc_secondary_moment={(1, 1): 1e4, (2, 1): 2e4},
        vehicle_positions={"ULS#1": {"lane": "L1", "x": 14.5,
                                     "vehicles": [{"axle": 2}]}},
        concurrent_fiber_detail={(2, "i", "ULS"): {"fiber": "bottom", "sigma": 12e6}},
    )
    full_data = bundle(derive_traces_from_result(full))
    check("补齐分项损失/阶段应力/次内力/轮位/纤维 → 校核完成",
          full_data["ready_for_conclusion"] is True
          and all(t["conclusion"] == CONCLUSION_COMPLETE
                  for t in full_data["traces"]))
    check("控制车辆位置与纤维可追溯",
          any(t["location"].get("vehicle_position", {}).get("x") == 14.5
              and t["location"].get("fiber") == "bottom"
              for t in full_data["traces"]))

    print("\n[3] 负向突变与边界")
    check("非并发分量包络不产生并发血缘",
          derive_traces_from_result(result_with(
              concurrent_3d=concurrent_state("envelope"))) == [])
    check("非 state_ok 不产生 PSC 血缘",
          derive_traces_from_result(result_with(
              stage_prestress_state={"status": "state_no_section"})) == [])
    check("空结果不产生血缘", derive_traces_from_result(None) == []
          and derive_traces_from_result(make_res()) == [])

    print("\n[4] 自动派生包落盘并被计算书消费")
    with tempfile.TemporaryDirectory(prefix="bs_trace_derive_") as td:
        td = Path(td)
        p = write_trace_bundle(data, td / "control_traces.json")
        saved = json.loads(p.read_text(encoding="utf-8"))
        check("落盘包与内存一致且 ready_for_conclusion=False",
              saved == data and saved["ready_for_conclusion"] is False)
        model = minimal_model()
        rep = report_3d.build_document(make_res(control_trace_bundle_path=str(p)),
                                       model, project="derive_probe")
        tb = rep.tables.get("control_trace_table")
        check("计算书自动带出 3 条血缘与缺口",
              tb is not None and len(tb["rows"]) == 3
              and "不可汇总结论" in tb["note"])
        hp = report_3d.write_html(rep, td / "report.html")
        ht = hp.read_text(encoding="utf-8")
        check("HTML 出口含「未校核完成」与缺失项",
              "控制结果血缘审计" in ht and CONCLUSION_INCOMPLETE in ht
              and "控制车辆位置未追溯" in ht)
        plain = report_3d.build_document(make_res(), model, project="derive_plain")
        check("无派生、无显式包时计算书零污染",
              "control_trace_table" not in plain.tables)

    print("\n[5] 批处理自动派生接线")
    batch = (ROOT / "batch_solve.py").read_text(encoding="utf-8")
    check("显式 --trace 优先，未提供时从真实结果自动派生",
          "if trace_bundle is None:" in batch
          and "derive_traces_from_result(res)" in batch
          and 'res.meta["control_trace_bundle_path"] = str(trace_path)' in batch)

    n_pass = sum(ok for _, ok, _ in CHECKS)
    print(f"\n汇总: {n_pass}/{len(CHECKS)} PASS")
    return 0 if n_pass == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
