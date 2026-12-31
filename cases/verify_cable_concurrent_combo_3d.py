"""B-7b 内核主线守卫：索承体系成桥态切线刚度全并发活载状态与统一组合。

验证要点
--------
1. 只读解析 ``[GIRDER_LIVE_STATE]`` 段，逐车道/逐梁端同源互核：
   schema/basis、factor 与显式乘子、权重/节点/影响线长度一致、负向突变拒绝。
2. 独立闭式参考：逐位置并发状态 R(k)=factor·(q·qArea+p·η_k) 的 max/min
   逐梁端逐分量精确命中内核 ``[GIRDER_LIVE]``；多车道同 x 网格求和与
   逐车道独立包络上下界核对；异网格显式拒绝。
3. JTG D60-2015 统一完整状态组合：逐向量 state_id 绑定车头 x 与车道节点，
   控制值与全量向量一致，缺 [GIRDEREND] 恒载拒绝补零。
4. B-8 血缘：真实 SolveResult 自动派生 ControlTrace，控制车辆位置/组合/纤维
   齐备，缺纤维写「未校核完成」，非并发 basis 拒绝。
5. ModelSpec3D opt-in 导出与零污染；真内核端到端（真实双塔三跨斜拉桥
   CB3D05 模型 → cable_solver.exe → 组合 → 血缘）。无内核 CI 跳过真内核项。
"""
from __future__ import annotations

import copy
import json
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "cases"))

import cable_concurrent_combo_3d as CC  # noqa: E402
from bridgestudio.result.result_trace import (  # noqa: E402
    CONCLUSION_COMPLETE, CONCLUSION_INCOMPLETE, bundle as trace_bundle,
    concurrent_cable_traces, derive_traces_from_result)
from model_spec_3d import ModelSpec3D  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []
KERNEL_EXE = ROOT.parent / "FEM-Eigen" / "build" / "cable_solver.exe"
SMOKE_DIR = (ROOT.parent / "FEM-Eigen" / "tests" / "benchmark"
             / "cable_arch_3d" / "nonlinear_smoke")
SMOKE_DAT = SMOKE_DIR / "cb3d05_completion.dat"
SMOKE_JSON = SMOKE_DIR / "cb3d05_completion.model.json"


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def _sample_lines() -> list[str]:
    """两车道、每车道 4 个位置的纯代数样本（独立闭式可手算）。"""
    w = "1,2,2,1"
    nodes = "1001,1002,1003,1004"
    return [
        "schema=bridgestudio.cable_live_state_influence",
        "schema_version=1",
        "basis=completion_state_tangent_stiffness_linearized_live_load",
        "lane_count=2",
        f"L0 npos=4 q=-10 p=-100 impact=1.1 reduction=0.8 "
        f"lane_count=2 eccentricity=1.0 factor={1.1 * 0.8 * 2:.10g} "
        f"weights={w} nodes={nodes}",
        f"L1 npos=4 q=-10 p=-100 impact=1.1 reduction=0.4 "
        f"lane_count=2 eccentricity=1.0 factor={1.1 * 0.4 * 2:.10g} "
        f"weights={w} nodes=1005,1006,1007,1008",
        "T 0 E1011 N=0,1,2,1 My=0,2,4,2 Vz=0,1,2,1",
        "T 0 E1012 N=0,-1,-2,-1 My=0,-2,-4,-2 Vz=0,-1,-2,-1",
        "T 1 E1011 N=0,1,2,1 My=0,2,4,2 Vz=0,1,2,1",
        "T 1 E1012 N=0,-1,-2,-1 My=0,-2,-4,-2 Vz=0,-1,-2,-1",
    ]


def _sample_model():
    return ModelSpec3D(
        title="b7b_sample",
        nodes=[{"id": 1000 + i, "x": 2.0 * ((i - 1) % 4),
                "y": 0.0 if i <= 4 else 3.0, "z": 0.0}
               for i in range(1, 9)],
        materials=[{"id": 1, "E": 3.0e10, "dens": 0.0}],
        reals=[{"id": 1, "A": 0.18, "IY": 0.004, "IZ": 0.6, "J": 0.3,
                "G": 1.25e10}],
        etypes=[{"id": 1, "kind": "BEAM", "mat": 1, "real": 1}],
        elements=[{"id": 101, "etype": 1, "n1": 1001, "n2": 1002}],
        boundaries=[{"node": 1001, "dofs": (1, 6)}],
    )


def unit_guards() -> None:
    lines = _sample_lines()
    got = CC.parse_live_state_section(lines)
    check("解析通过：schema/basis/车道/梁端齐备",
          got["status"] == "ok" and got["lane_count"] == 2
          and got["npos"] == 4 and len(got["arrays"]) == 4)
    check("缺段返回 no_live_state_section 而非伪造并发值",
          CC.parse_live_state_section([])["status"] == "no_live_state_section")
    muts = {
        "schema 篡改": lambda s: [x.replace("schema=bridgestudio.cable_live_state_influence",
                                          "schema=other") for x in s],
        "basis 篡改为线弹性": lambda s: [x.replace("basis=completion_state_tangent_stiffness_linearized_live_load",
                                          "basis=linear_elastic_final_stage_lane_model") for x in s],
        "factor 与乘子不符": lambda s: [x.replace("factor=1.76", "factor=1.99") for x in s],
        "权重非正": lambda s: [x.replace("weights=1,2,2,1", "weights=1,0,2,1") for x in s],
        "影响线长度不符": lambda s: [x.replace("N=0,1,2,1", "N=0,1,2") for x in s],
        "非有限分项": lambda s: [x.replace("Vz=0,1,2,1", "Vz=0,nan,2,1") for x in s],
        "缺失车道 L1 行": lambda s: [x for x in s if not x.startswith("T 1 ")],
        "车道元数据缺失": lambda s: [x for x in s if not x.startswith("L1 ")],
    }
    for name, fn in muts.items():
        check(f"负向突变拒绝：{name}", CC.parse_live_state_section(fn(lines))["status"] == "failed")

    # 闭式核对：L0 的 E1011 My 影响线 [0,2,4,2]，w=[1,2,2,1]，q=-10, p=-100
    # max 型 qArea=neg=0 → R=[0,-220,-440,-220]；min 型 qArea=pos=16 →
    # 因素 1.76 → [-281.6,-501.6,-721.6,-501.6]
    lane0 = got["lanes"][0]
    hi = CC.lane_position_response(lane0, got["arrays"][(0, 101, 1)], "max")
    lo = CC.lane_position_response(lane0, got["arrays"][(0, 101, 1)], "min")
    check("单车道逐位置响应闭式锚点（max 型）",
          all(abs(a - b) < 1e-9 for a, b in zip(hi["My"], [0, -352, -704, -352])))
    check("单车道逐位置响应闭式锚点（min 型）",
          all(abs(a - b) < 1e-9 for a, b in
              zip(lo["My"], [-246.4, -598.4, -950.4, -598.4])))

    m = _sample_model()
    bundle = CC.concurrent_state_bundle(got, m)
    check("双车道同 x 网格并发状态生成",
          bundle["status"] == "ok" and len(bundle["x_positions"]) == 4
          and len(bundle["vehicle_positions"]) == 8)
    # E1011 My 并发 = L0 + L1 = 1.6 × L0 响应
    sec = bundle["states"][(101, 1)]["max"]
    check("多车道同位置并发 = 逐车道同位置响应之和",
          all(abs(v["My"] - 1.5 * a) < 1e-8
              for v, a in zip(sec, hi["My"])))
    check("并发极值落在逐车道独立包络上下界内",
          all(r["ok"] for r in bundle["envelope_check"]))
    pos = bundle["vehicle_positions"][sec[0]["state_id"]]
    check("state_id 绑定车头 x 与各车道节点/横向位置",
          pos["x"] == 0.0 and len(pos["lanes"]) == 2
          and pos["lanes"][0]["y"] == 0.0 and pos["lanes"][1]["y"] == 3.0)

    # 异网格拒绝：把车道 L1 的 x 整体平移 1 m
    bad_m = _sample_model()
    bad_m.nodes[4].x = 100.0  # 1005 是 L1 第 1 个节点
    check("车道纵向网格不一致时显式拒绝",
          CC.concurrent_state_bundle(got, bad_m)["status"] == "not_concurrent")

    ge = {(101, 1): {"N": 1000.0, "My": 5000.0, "Vz": -2000.0},
          (101, 2): {"N": -1000.0, "My": -5000.0, "Vz": 2000.0}}
    from concurrent_3d import _rules_for_q
    basic, sls = _rules_for_q()
    ev = CC.evaluate(got, m, girder_ends=ge, rules=[*basic, *sls])
    check("统一规则组合产出全部梁端与三条规则",
          ev["status"] == "ok" and len(ev["sections"]) == 2
          and len(ev["governing"]) == 3)
    check("每个组合向量 state_id 均可追溯车头位置",
          all(v["state_id"] in ev["vehicle_positions"]
              for by_rule in ev["sections"].values()
              for vecs in by_rule.values() for v in vecs))
    check("缺 [GIRDEREND] 恒载时拒绝补零",
          CC.evaluate(got, m, girder_ends={}, rules=[*basic, *sls])["status"] == "failed")
    check("非并发 basis 不得进入组合",
          CC.evaluate({"status": "failed", "reason": "bad"}, m)["status"] == "not_concurrent")

    fiber_map = {(k, c): {"fiber": "top"}
                 for k in ev["governing"] for c in ("N", "My", "Vz")}
    traces = concurrent_cable_traces(ev)
    check("B-8 血缘覆盖全部规则与分量且缺纤维时标未校核完成",
          len(traces) == 3 * 3
          and all(t.conclusion == CONCLUSION_INCOMPLETE for t in traces)
          and any("应力纤维" in u for t in traces for u in t.unverified))
    pos_traces = concurrent_cable_traces(ev, fiber_detail=fiber_map)
    check("补齐纤维后无未验项",
          len(pos_traces) == 3 * 3
          and all(t.conclusion == CONCLUSION_COMPLETE for t in pos_traces))
    check("非并发 basis 不产生血缘",
          concurrent_cable_traces({**ev, "basis": "component_envelope"}) == [])

    from bridgestudio.result.result_3d import SolveResult
    res = SolveResult(kind="cable_stayed")
    res.cable_concurrent_combo = ev
    res.concurrent_cable_fiber_detail = fiber_map
    derived = derive_traces_from_result(res)
    check("真实 SolveResult 自动派生索承并发血缘",
          len(derived) == len(pos_traces)
          and all(t.source == CC.SOURCE for t in derived))
    check("血缘 bundle 结论为完整",
          trace_bundle(derived)["ready_for_conclusion"]
          and trace_bundle(derived)["counts"]["conclusion"].get(CONCLUSION_COMPLETE) == len(derived))
    res.cable_concurrent_combo = {**ev, "vehicle_positions": {}}
    bad_traces = derive_traces_from_result(res)
    check("车辆位置缺失时血缘降级为未校核完成",
          not trace_bundle(bad_traces)["ready_for_conclusion"]
          and trace_bundle(bad_traces)["counts"]["conclusion"].get(CONCLUSION_INCOMPLETE) == len(bad_traces))


def spec_guards() -> None:
    d = json.loads(SMOKE_JSON.read_text(encoding="utf-8"))
    d0 = copy.deepcopy(d)
    m0 = ModelSpec3D(**d0)
    check("默认 live_state=False 不写 LIVE_STATE（零污染）",
          "LIVE_STATE=" not in m0.to_dat())
    d1 = copy.deepcopy(d)
    d1["cable_bridge"] = dict(d1["cable_bridge"], live_state=True)
    m1 = ModelSpec3D(**d1)
    check("live_state=True 导出 LIVE_STATE=1",
          "LIVE_STATE=1" in m1.to_dat())
    d2 = copy.deepcopy(d)
    d2["cable_bridge"] = dict(d2["cable_bridge"], live_state=True)
    d2["lanes"] = []
    try:
        ModelSpec3D(**d2)
        check("live_state=True 但无车道时显式拒绝", False)
    except ValueError:
        check("live_state=True 但无车道时显式拒绝", True)

    from concurrent_3d import solve_concurrent_3d
    no_ls = solve_concurrent_3d(m1, ROOT)
    check("未给 cable_live_state 时索承路径仍显式 not_supported",
          no_ls["status"] == "not_supported")
    dispatched = solve_concurrent_3d(
        m1, ROOT, cable_live_state=CC.parse_live_state_section(_sample_lines()))
    # 样本模型车道节点 1001..1004 与真实 ModelSpec3D 节点 x 不匹配 → 拒绝，
    # 证明直通路径进入 B-7b 而非落到 not_supported。
    check("concurrent_3d 分派进入 B-7b（不落回 not_supported）",
          dispatched["source"] == CC.SOURCE
          and dispatched["status"] in ("not_concurrent", "failed", "ok"))


def kernel_guards() -> None:
    if not KERNEL_EXE.is_file() or not SMOKE_DAT.is_file() or not SMOKE_JSON.is_file():
        print("SKIP  未找到 cable_solver.exe 或 CB3D05 模型，跳过真内核端到端")
        return
    d = json.loads(SMOKE_JSON.read_text(encoding="utf-8"))
    d["cable_bridge"] = dict(d["cable_bridge"], live_state=True)
    m = ModelSpec3D(**d)
    with tempfile.TemporaryDirectory(prefix="b7b_guard_") as td:
        dat = Path(td) / "b7b.dat"
        dat.write_text(m.to_dat(), encoding="utf-8")
        r = subprocess.run([str(KERNEL_EXE), str(dat)], capture_output=True,
                           text=True, encoding="utf-8", errors="replace")
        check("真内核 cable_solver 收敛", r.returncode == 0,
              r.stdout.strip().splitlines()[-1] if r.stdout.strip() else "")
        if r.returncode != 0:
            return
        from fem_eigen_cable import parse_cable_result
        raw = parse_cable_result(dat.with_name("b7b_cable.txt"))
        ls = raw["cable_live_state"]
        check("parse_cable_result 读出 [GIRDER_LIVE_STATE]",
              ls["status"] == "ok" and ls["lane_count"] == 1
              and len(ls["arrays"]) == 128)
        bundle = CC.concurrent_state_bundle(
            ls, m, girder_live={(g["elem"], g["end"]): g
                               for g in raw["girder_live"]})
        check("真实斜拉桥逐梁端逐分量并发包络命中 [GIRDER_LIVE]",
              bundle["status"] == "ok"
              and all(r["ok"] for r in bundle["envelope_check"]))
        ge = {(g["elem"], g["end"]): {c: g[c] for c in ("N", "My", "Vz")}
              for g in raw["girder_ends"]}
        gl = {(g["elem"], g["end"]): g for g in raw["girder_live"]}
        from concurrent_3d import _rules_for_q
        basic, sls = _rules_for_q()
        ev = CC.evaluate(ls, m, girder_ends=ge, girder_live=gl,
                         rules=[*basic, *sls])
        check("真实斜拉桥完整状态组合覆盖全部主梁端与三条规则",
              ev["status"] == "ok" and ev["counts"]["sections"] == 128
              and len(ev["governing"]) == 3)
        check("真实斜拉桥控制车头位置可追溯",
              all(isinstance(rec.get("vehicle_position"), dict)
                  and rec["vehicle_position"].get("x") is not None
                  for comps in ev["governing"].values()
                  for rec in comps.values()))
        fiber_map = {(k, c): {"fiber": "top"}
                     for k in ev["governing"] for c in ("N", "My", "Vz")}
        check("真实 SolveResult 自动派生索承并发血缘完整",
              trace_bundle(derive_traces_from_result(
                  type("R", (), {"cable_concurrent_combo": ev,
                                 "concurrent_cable_fiber_detail": fiber_map})()))[
                      "ready_for_conclusion"])


def main() -> int:
    unit_guards()
    spec_guards()
    kernel_guards()
    bad = [n for n, ok, _ in CHECKS if not ok]
    print(f"\nB-7b 索承全并发守卫: {len(CHECKS) - len(bad)}/{len(CHECKS)} PASS")
    for n in bad:
        print("  FAIL", n)
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
