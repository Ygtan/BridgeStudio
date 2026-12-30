#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""B-7a 守卫：多车道面道同位置并发状态扫描与统一完整状态组合。

钉死：
  1. 同步多车道并发状态在闭式线性影响面上逐点等于 Σ车道 P·η(x,y_lane)；
     且严格落在独立纵向车道 Σmax/Σmin 包络上下界内；
  2. 并发状态与既有固定横向并发状态一并进入 ``CombinationRule`` 统一完整
     状态组合，逐向量 ``state_id`` 绑定车头 x 与各车道 y/轴列；
  3. B-8 ``concurrent_surface_traces`` 只接受完整并发状态，缺车头位置/纤维
     一律「未校核完成」，补齐后闭环；
  4. 负向突变：车道网格不一致、横向扫描、车道顺序不一致、突破包络上界、
     非并发包络全部显式拒绝，绝不把 Σmax/Σmin 冒充并发；
  5. 有真内核时追加真实 3D 影响面 + SurfaceLaneGroup 端到端对拍，无内核
     时离线全过并明确 SKIP；默认 .dat 零污染。
"""
from __future__ import annotations

import json
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "cases"))

import surface_concurrent_combo_3d as SCC  # noqa: E402
import surface_load_3d as SL  # noqa: E402
from bridgestudio.result.result_trace import (CONCLUSION_COMPLETE,  # noqa: E402
                                              CONCLUSION_INCOMPLETE,
                                              concurrent_surface_traces,
                                              derive_traces_from_result)
from load_combination import CombinationRule, EffectState  # noqa: E402
from result_3d import SolveResult  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def close(a: float, b: float, rel: float = 1e-9, abs_tol: float = 1e-6) -> bool:
    return abs(float(a) - float(b)) <= max(abs_tol, rel * max(abs(float(a)), abs(float(b))))


X_NODES = [1, 2, 3, 4, 5]
Y_NODES = [11, 12, 13]
NODE_XY = {1: (0.0, 0.0), 2: (2.5, 0.0), 3: (5.0, 0.0),
           4: (7.5, 0.0), 5: (10.0, 0.0),
           11: (0.0, 0.0), 12: (0.0, 3.0), 13: (0.0, 6.0)}
L = 10.0
B = 6.0
P = 100e3
LANE_YS = (1.5, 4.5)


def _eta(x: float, y: float, target: int) -> float:
    """闭式线性影响面：目标 1 为 (x/L)(1−y/B)，目标 2 为 (x/L)(y/B)。"""
    fx = x / L
    return fx * (1.0 - y / B) if target == 1 else fx * (y / B)


def _values(target: int) -> dict[tuple[int, int], float]:
    return {(xn, yn): _eta(NODE_XY[xn][0], NODE_XY[yn][1], target)
            for xn in X_NODES for yn in Y_NODES}


def _group():
    return SL.SurfaceLaneGroup(name="ML_ANALYTIC", lanes=[
        SL.SurfaceVehicleCase(name="L1", axles=[SL.SurfaceAxle(load_N=P, dx_m=0.0, dy_m=0.0)],
                              step_x_m=2.5, step_y_m=1.0, scan_y=False,
                              y_fixed_m=LANE_YS[0], direction="FORWARD", speed_mps=10.0),
        SL.SurfaceVehicleCase(name="L2", axles=[SL.SurfaceAxle(load_N=P, dx_m=0.0, dy_m=0.0)],
                              step_x_m=2.5, step_y_m=1.0, scan_y=False,
                              y_fixed_m=LANE_YS[1], direction="FORWARD", speed_mps=10.0),
    ])


def fixture():
    group = _group()
    effs = [SL.independent_lane_effects(_values(t), X_NODES, Y_NODES,
                                        NODE_XY, group, label=f"T{t}")
            for t in (1, 2)]
    return {
        "status": "ok", "source": "fixture",
        "cases": [{"index": 0, "name": group.name, "status": "ok",
                   "kind": "independent_lanes", "lane_count": 2}],
        "targets": [
            {"node": 1, "dof": 3 if t == 1 else 4, "label": f"T{t}",
             "results": [{"case": group.name, "case_index": 0,
                          "kind": "independent_lanes", "status": "ok",
                          "effects": effs[t - 1]}]}
            for t in (1, 2)
        ],
        "n_cases": 1, "n_targets": 2, "n_ok": 2, "n_error": 0,
    }


def main() -> int:
    print("\n[1] 闭式线性影响面：同步多车道并发状态逐点精确")
    sv = fixture()
    built = SCC.build_state_scans(sv)
    check("多车道独立纵向包络被重构为唯一同步并发状态",
          len(built["scans"]) == 1 and not built["rejected"]
          and built["scans"][0]["simultaneous_positions"] is True
          and built["scans"][0]["mode"] == "synchronous_independent_lanes_state")
    scan = built["scans"][0]
    comps = scan["components"]
    tr = scan["tracer"]
    exact_ok = len(tr) == 5
    for row in tr:
        x = row[0]
        for t in (1, 2):
            want = sum(P * _eta(x, y, t) for y in LANE_YS)
            exact_ok = exact_ok and close(row[t], want, 1e-9, 1e-5)
    check("逐点 Σ车道 P·η(x,y_lane) 与闭式解一致",
          exact_ok, f"xs={[r[0] for r in tr]}")
    bound_ok = True
    for t in (1, 2):
        eff = sv["targets"][t - 1]["results"][0]["effects"]
        hi = sum(l["max_N"] for l in eff["lanes"])
        lo = sum(l["min_N"] for l in eff["lanes"])
        vals = [r[t] for r in tr]
        bound_ok = bound_ok and max(vals) <= hi + 1e-6 and min(vals) >= lo - 1e-6
    check("同步并发极值严格落在独立纵向车道 Σmax/Σmin 包络内",
          bound_ok and scan["bound_check"] == "ok")
    check("车道横向位置/轴列/总数逐车道保留，无横向分布系数",
          [l["y_fixed_m"] for l in scan["lanes"]] == list(LANE_YS)
          and all(l["axles"] == 1 and l["total_load_N"] == P
                  for l in scan["lanes"]))
    check("并发状态表可 JSON 序列化",
          bool(json.dumps(scan, ensure_ascii=False, allow_nan=False)))

    print("\n[2] 统一完整状态组合与车辆位置绑定")
    rule = CombinationRule(
        key="ULS", name="基本组合", permanent_unfavorable=1.2,
        permanent_favorable=1.0, variable_coefficients={"Q": 1.4},
        basis="JTG D60-2015 §4.1.6")
    perm = {"G": [EffectState("G@0", {c: -10.0 for c in comps})]}
    combo = SCC.evaluate(sv, permanent=perm, rules=[rule])
    n = len(combo["state_scans"][0]["tracer"])
    check("逐规则产出 n×2 条完整并发状态向量（永久单态×不利/有利）",
          combo["status"] == "ok" and combo["basis"] == "concurrent_state"
          and len(combo["rules"]["ULS"]) == n * 2)
    pos = combo["vehicle_positions"]
    check("每条向量 state_id 绑定车头 x 与双车道固定横向 y",
          len(pos) == n
          and all(set(v["lanes"][j]) >= {"name", "y_fixed_m", "head_x"}
                  and abs(v["lanes"][j]["head_x"] - v["x"]) < 1e-12
                  for v in pos.values() for j in (0, 1))
          and all(v["simultaneous_positions"] for v in pos.values()))
    vecs = combo["rules"]["ULS"]
    first = vecs[0]
    sid = first["state_id"]
    qv = combo["vehicle_positions"][sid]
    expected = 1.2 * (-10.0) + 1.4 * sum(
        P * _eta(qv["x"], y, 1) for y in LANE_YS)
    check("组合向量数值=γ_G·G+γ_Q·同一车头位置的并发 Q",
          close(first[comps[0]], expected, 1e-9, 1e-4),
          f"got={first[comps[0]]:.6g} want={expected:.6g}")
    check("控制向量由同一向量给出而非分量极值拼接",
          all(rec["state_id"] in pos for rec in combo["governing"]["ULS"].values()))

    print("\n[3] B-8 面道并发控制结果血缘")
    traces = concurrent_surface_traces(combo)
    check("缺纤维时不冒充校核完成，车头位置可追溯",
          len(traces) == len(comps)
          and all(t.conclusion == CONCLUSION_INCOMPLETE for t in traces)
          and all(t.location["vehicle_position"]["x"] is not None
                  for t in traces)
          and any("应力纤维与截面验算输入未追溯" in t.unverified for t in traces))
    fiber = {(rule.key, c): {"fiber": "bottom", "sigma": 12e6}
             for c in comps}
    full = concurrent_surface_traces(combo, fiber_detail=fiber)
    check("补齐纤维后逐条闭环为校核完成",
          len(full) == len(comps)
          and all(t.conclusion == CONCLUSION_COMPLETE for t in full)
          and all(t.location["fiber"] == "bottom" for t in full))
    res = SolveResult(kind="grillage3d", surface_concurrent_combo=combo)
    check("derive_traces_from_result 自动消费面道并发组合包",
          any("并发面道汽车设计效应" in t.check_name
              for t in derive_traces_from_result(res)))

    print("\n[4] 既有固定横向单车辆并发状态一并接入")
    sc = SL.surface_state_effects(
        [{"label": "T1", "values": _values(1), "node": 1, "dof": 3},
         {"label": "T2", "values": _values(2), "node": 1, "dof": 4}],
        X_NODES, Y_NODES, NODE_XY,
        SL.SurfaceVehicleCase(name="SINGLE",
                              axles=[SL.SurfaceAxle(load_N=P, dx_m=0.0, dy_m=0.0)],
                              step_x_m=2.5, step_y_m=1.0, scan_y=False,
                              y_fixed_m=1.5, direction="FORWARD", speed_mps=10.0))
    sc["case"] = "SINGLE"
    single_sv = {"status": "ok", "cases": [], "targets": [], "state_scans": [sc]}
    c_single = SCC.evaluate(single_sv, permanent=perm, rules=[rule])
    check("既有固定横向并发状态进入同一组合引擎",
          c_single["status"] == "ok" and c_single["counts"]["scans"] == 1
          and len(c_single["rules"]["ULS"]) == len(sc["tracer"]) * 2)
    check("未提供组合规则时仅产状态与车辆位置映射",
          SCC.evaluate(sv)["status"] == "ok"
          and SCC.evaluate(sv)["rules"] == {})

    print("\n[5] 负向突变：拒绝不同位置拼接与包络冒充")
    bad_grid = fixture()
    bad_grid["targets"][0]["results"][0]["effects"]["lanes"][1]["tracer"] = [
        [r[0] + 0.1, r[1], r[2], r[3]]
        for r in bad_grid["targets"][0]["results"][0]["effects"]["lanes"][1]["tracer"]]
    out_g = SCC.evaluate(bad_grid)
    check("拒绝车道纵向扫描网格不一致",
          out_g["status"] == "not_concurrent"
          and any("纵向扫描网格" in r["reason"] for r in out_g["rejected"]))
    bad_y = fixture()
    bad_y["targets"][0]["results"][0]["effects"]["lanes"][0]["tracer"][0][1] = 0.0
    out_y = SCC.evaluate(bad_y)
    check("拒绝横向扫描未固定的车道",
          out_y["status"] == "not_concurrent"
          and any("横向" in r["reason"] for r in out_y["rejected"]))
    bad_name = fixture()
    bad_name["targets"][1]["results"][0]["effects"]["lanes"][0]["name"] = "OTHER"
    out_n = SCC.evaluate(bad_name)
    check("拒绝跨目标车道顺序/名称不一致",
          out_n["status"] == "not_concurrent"
          and any("名称/顺序" in r["reason"] for r in out_n["rejected"]))
    bad_bound = fixture()
    bad_bound["targets"][0]["results"][0]["effects"]["lanes"][0]["tracer"][-1][2] = 1e9
    out_b = SCC.evaluate(bad_bound)
    check("拒绝同步并发极值突破独立包络上界",
          out_b["status"] == "not_concurrent"
          and any("突破独立纵向车道包络" in r["reason"]
                  for r in out_b["rejected"]))
    check("非 ok / 非并发状态不产生面道血缘",
          concurrent_surface_traces({"status": "ok", "basis": "envelope"}) == []
          and concurrent_surface_traces({"status": "not_concurrent"}) == [])
    check("surface_vehicle 不可用时显式 not_concurrent",
          SCC.evaluate({"status": "unavailable"})["status"] == "not_concurrent")
    check("永久作用分量模式不匹配时拒绝组合",
          SCC.evaluate(sv, permanent={"G": [EffectState("G", {"OTHER": 1.0})]},
                       rules=[rule])["status"] == "failed")

    print("\n[6] 真内核 3D 影响面 + SurfaceLaneGroup 端到端（opt-in）")
    exe = ROOT.parent / "FEM-Eigen" / "build" / "example_3d_influence_surface.exe"
    if not exe.is_file():
        print("  SKIP 真内核面道多车道并发（缺 example_3d_influence_surface.exe）")
    else:
        import solver_3d  # noqa: E402
        from model_spec_3d import Influence3D, LaneSurface3D  # noqa: E402
        from verify_surface_vehicle_pipeline_3d import (  # noqa: E402
            _case_fixed, _grid_model)
        m, _xl, _yl, x_ids, y_ids, _nxy = _grid_model()
        mid = next(n for n in m.nodes
                   if abs(n.x - 15.0) < 1e-9 and abs(n.y) < 1e-9)
        qnode = next(n for n in m.nodes
                     if abs(n.x - 10.0) < 1e-9 and abs(n.y) < 1e-12)
        m.lane_surface = LaneSurface3D(x_nodes=x_ids, y_nodes=y_ids,
                                       q=0.0, p=0.0, dof=3, impact=1.0)
        m.influences = [Influence3D(node=mid.id, dof=3),
                        Influence3D(node=qnode.id, dof=3)]
        m.surface_vehicle_cases = [SL.SurfaceLaneGroup(name="ML_REAL", lanes=[
            _case_fixed("LANE_L", 1.5), _case_fixed("LANE_R", -1.5)])]
        dat0 = m.to_dat()
        with tempfile.TemporaryDirectory(prefix="bs_scc_real_") as td:
            r = solver_3d.solve(m, out_dir=Path(td), dat_name="scc.dat")
            sv_real = r.surface_vehicle or {}
            check("真实求解 .dat 零污染且产出多车道独立纵向包络",
                  dat0 == m.to_dat()
                  and sv_real.get("status") == "ok"
                  and sv_real["cases"][0]["kind"] == "independent_lanes")
            perm_real = {"G": [EffectState("G@0", {"T" + str(mid.id) + "_3": 0.0,
                                                   "T" + str(qnode.id) + "_3": 0.0})]}
            combo_real = SCC.evaluate(sv_real, permanent=perm_real, rules=[rule])
            check("真实影响面多车道同步并发状态经统一组合闭环",
                  combo_real["status"] == "ok"
                  and combo_real["counts"]["scans"] == 1
                  and combo_real["counts"]["states"] > 0
                  and combo_real["counts"]["rules"] == 1
                  and not combo_real["rejected"],
                  str(combo_real["rejected"])[:120])
            traces_real = concurrent_surface_traces(combo_real)
            check("真实结果自动派生面道并发血缘且车头位置完整",
                  len(traces_real) == 2 * combo_real["counts"]["rules"]
                  and all(t.location["vehicle_position"]["x"] is not None
                          for t in traces_real))

    n_pass = sum(ok for _, ok, _ in CHECKS)
    print(f"\n汇总: {n_pass}/{len(CHECKS)} PASS")
    return 0 if n_pass == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
