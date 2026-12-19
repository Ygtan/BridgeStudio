#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""3D 车行道面影响面：真实轴列/轮位扫描、并排列车与横向定位修正守卫。"""
from __future__ import annotations

import math
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from console_utf8 import setup_console  # noqa: E402
setup_console()

import fem_eigen_3d  # noqa: E402
import midas_moving_load_transfer as mm  # noqa: E402
import surface_load_3d as SL  # noqa: E402
from grillage_3d import build_box_grillage_3d  # noqa: E402
from influence_surface_2d import SurfaceAxle, SurfaceVehicleCase  # noqa: E402
from model_spec_3d import Influence3D, LaneSurface3D  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def close(a: float, b: float, rel: float = 1e-8, abs_tol: float = 1e-6) -> bool:
    return abs(float(a) - float(b)) <= max(abs_tol, rel * max(abs(float(a)), abs(float(b))))


def raises(fn, needle: str = "") -> bool:
    try:
        fn()
    except (ValueError, TypeError) as exc:
        return needle in str(exc)
    return False


def grid_data():
    x_nodes = [102, 101, 103]
    y_nodes = [201, 203, 202]
    node_xy = {
        101: (0.0, 0.0), 102: (2.0, 0.0), 103: (4.0, 0.0),
        201: (0.0, -2.0), 202: (0.0, 0.0), 203: (0.0, 2.0),
    }
    ex = {101: 0.0, 102: 1.0, 103: 0.0}
    ey = {201: 0.0, 202: 1.0, 203: 0.0}
    values = {(xn, yn): ex[xn] * ey[yn] for xn in x_nodes for yn in y_nodes}
    return values, x_nodes, y_nodes, node_xy


def shifted_grid():
    """三条横向车道各自在不同纵向位置达到峰值，用于区分独立/同步叠加。"""
    x_nodes = [101, 102, 103, 104, 105]
    y_nodes = [201, 202, 203]
    node_xy = {
        101: (0.0, 0.0), 102: (1.0, 0.0), 103: (2.0, 0.0),
        104: (3.0, 0.0), 105: (4.0, 0.0),
        201: (0.0, -2.0), 202: (0.0, 0.0), 203: (0.0, 2.0),
    }
    prof = {201: [0.0, 1.0, 0.0, 0.0, 0.0],
            202: [0.0, 0.0, 1.0, 0.0, 0.0],
            203: [0.0, 0.0, 0.0, 1.0, 0.0]}
    values = {(xn, yn): prof[yn][i]
              for i, xn in enumerate(x_nodes) for yn in y_nodes}
    return values, x_nodes, y_nodes, node_xy


def offline_checks() -> None:
    print("[1] 3D 节点编号影响面 → 真实坐标网格")
    values, x_nodes, y_nodes, node_xy = grid_data()
    surf = SL.surface_from_nodes(values, x_nodes, y_nodes, node_xy, label="TEST")
    check("乱序节点链按真实坐标还原为规则影响面",
          surf.x == [0.0, 2.0, 4.0] and surf.y == [-2.0, 0.0, 2.0]
          and surf.eta_at(2.0, 1.0) == 0.5 and surf.label == "TEST")
    missing = dict(values); missing.pop((101, 201))
    extra = dict(values); extra[(999, 201)] = 1.0
    dup_xy = dict(node_xy); dup_xy[103] = (2.0, 0.0)
    miss_xy = dict(node_xy); miss_xy.pop(103)
    bad_nan = dict(values); bad_nan[(102, 202)] = float("nan")
    check("缺交点/额外点/重复坐标/缺节点/非有限 eta 均拒绝",
          raises(lambda: SL.surface_from_nodes(missing, x_nodes, y_nodes, node_xy), "缺少")
          and raises(lambda: SL.surface_from_nodes(extra, x_nodes, y_nodes, node_xy), "额外")
          and raises(lambda: SL.surface_from_nodes(values, x_nodes, y_nodes, dup_xy), "互异")
          and raises(lambda: SL.surface_from_nodes(values, x_nodes, y_nodes, miss_xy), "缺少坐标")
          and raises(lambda: SL.surface_from_nodes(bad_nan, x_nodes, y_nodes, node_xy)))

    print("[2] 实际轴列/轮位双线性扫描与 Tracer")
    single = SurfaceVehicleCase(
        name="W1", axles=[SurfaceAxle(load_N=100e3)],
        step_x_m=0.5, step_y_m=0.5, scan_y=False, y_fixed_m=1.0,
        direction="FORWARD")
    eff = SL.vehicle_effects(values, x_nodes, y_nodes, node_xy, single)
    check("单轴在网格间 y=1.0 处插值：峰值 0.5×P 且非最近节点 0/1",
          close(eff["max_N"], 50e3) and close(eff["x_max"], 2.0)
          and close(eff["y_max"], 1.0) and len(eff["tracer"]) == 9
          and eff["scope"] == "actual_axle_wheel_point_loads_no_lateral_distribution_factor")

    truck = SurfaceVehicleCase(
        name="TRUCK",
        axles=[
            SurfaceAxle(load_N=60e3, dx_m=0.0, dy_m=-0.5),
            SurfaceAxle(load_N=60e3, dx_m=0.0, dy_m=0.5),
            SurfaceAxle(load_N=40e3, dx_m=1.0, dy_m=-0.5),
            SurfaceAxle(load_N=40e3, dx_m=1.0, dy_m=0.5),
        ],
        step_x_m=0.5, step_y_m=0.5, scan_y=False, y_fixed_m=0.0,
        direction="FORWARD")
    eff_t = SL.vehicle_effects(values, x_nodes, y_nodes, node_xy, truck)
    manual_t = sum(
        axle.load_N * surf.eta_at(eff_t["x_max"] - axle.dx_m,
                                  eff_t["y_max"] + axle.dy_m)
        for axle in truck.axles)
    tr = eff_t["tracer"]
    check("双轴四轮联合扫描与手算逐值一致，Tracer 纵向递增",
          close(eff_t["max_N"], manual_t, 1e-10, 1e-6)
          and len(tr) == 9
          and all(tr[i + 1][0] > tr[i][0] for i in range(len(tr) - 1)))
    vtab = SL.vehicle_table(eff_t)
    check("vehicle_table 给极值/车头位置并声明实际轮位边界",
          len(vtab.get("rows") or []) == 2
          and "不乘隐藏横向分布系数" in vtab.get("note", "")
          and "不含轮迹面接触积分" in vtab.get("note", ""))

    print("[3] 显式多车道并排列车（无隐藏横向分布系数）")
    def lane_case(name: str, y: float, load: float = 100e3) -> SurfaceVehicleCase:
        return SurfaceVehicleCase(
            name=name, axles=[SurfaceAxle(load_N=load)],
            step_x_m=0.5, step_y_m=0.5, scan_y=False, y_fixed_m=y,
            direction="FORWARD")

    l1, l2 = lane_case("L1", -1.0), lane_case("L2", 1.0)
    merged = SL.merge_lane_cases([l1, l2], lateral_offsets_m=(0.0, 0.0), name="ML")
    eff_m = SL.vehicle_effects(values, x_nodes, y_nodes, node_xy, merged)
    merged_shift = SL.merge_lane_cases(
        [l1, l2], lateral_offsets_m=(0.5, -0.5), name="ML_SHIFT")
    eff_shift = SL.vehicle_effects(values, x_nodes, y_nodes, node_xy, merged_shift)
    check("两车道并排为同一车队：2 个轮载、dy=-1/+1、总响应 100 kN×eta 不乘 2",
          len(merged.axles) == 2 and not merged.scan_y
          and [a.dy_m for a in merged.axles] == [-1.0, 1.0]
          and close(eff_m["max_N"], 100e3) and close(eff_m["y_max"], 0.0))
    check("显式 lateral_offsets 改变实际轮位并按插值重算（100→150 kN）",
          [a.dy_m for a in merged_shift.axles] == [-0.5, 0.5]
          and close(eff_shift["max_N"], 150e3))
    check("并排列车拒绝未固定横向位置/方向或步长不一致/偏移长度非法",
          raises(lambda: SL.merge_lane_cases([
              lane_case("S", 0.0).model_copy(update={"scan_y": True}), l2]), "scan_y")
          and raises(lambda: SL.merge_lane_cases([
              l1, lane_case("B", 1.0).model_copy(update={"direction": "BACKWARD"})]), "direction")
          and raises(lambda: SL.merge_lane_cases([
              l1, l2.model_copy(update={"step_x_m": 1.0})]), "step_x_m")
          and raises(lambda: SL.merge_lane_cases([l1, l2], lateral_offsets_m=(0.0,)), "数量")
          and raises(lambda: SL.merge_lane_cases([l1, l2], lateral_offsets_m=(0.0, math.inf)), "有限"))

    print("[3b] 多车道独立纵向最不利叠加包络（与同一车头同步车队区分）")
    v2, x2, y2, xy2 = shifted_grid()
    l1s, l2s = lane_case("L1", -2.0), lane_case("L2", 2.0)
    grp = SL.SurfaceLaneGroup(name="ML_INDEP", lanes=[l1s, l2s])
    ind = SL.independent_lane_effects(v2, x2, y2, xy2, grp)
    check("两车道独立扫描：各自峰值在 x=1/3 m，线性叠加 max=200 kN",
          ind.get("mode") == "independent_longitudinal_lanes"
          and ind.get("simultaneous_positions") is False
          and ind.get("n_lanes") == 2
          and close(ind["max_N"], 200e3)
          and [l["x_max"] for l in ind["lanes"]] == [1.0, 3.0]
          and [c["x"] for c in ind["max_controls"]] == [1.0, 3.0]
          and close(ind["min_N"], 0.0))
    sync = SL.merge_lane_cases([l1s, l2s], name="ML_SYNC")
    eff_sync = SL.vehicle_effects(v2, x2, y2, xy2, sync)
    check("同一纵向车头同步并排 max=100 kN，严格小于独立叠加 200 kN",
          close(eff_sync["max_N"], 100e3)
          and eff_sync["max_N"] < ind["max_N"] - 1.0)
    itab = SL.independent_lane_table(ind)
    check("independent_lane_table 给逐车道行+合计行并声明非同步/非并发边界",
          len(itab.get("rows") or []) == 3
          and itab["rows"][-1][0] == "合计（独立叠加）"
          and "不是同一纵向车头位置的同步车队" in itab.get("note", "")
          and "不乘隐藏横向分布系数" in itab.get("note", "")
          and SL.vehicle_table(ind) == {}
          and SL.independent_lane_table(eff_t) == {})
    check("独立车道分组拒绝横向扫描/重名/空名/未知字段与非分组输入",
          raises(lambda: SL.SurfaceLaneGroup(name="G", lanes=[
              lane_case("S", 0.0).model_copy(update={"scan_y": True}), l2s]), "scan_y")
          and raises(lambda: SL.SurfaceLaneGroup(name="G", lanes=[
              lane_case("L1", -2.0), lane_case("L1", 2.0)]), "重复")
          and raises(lambda: SL.SurfaceLaneGroup(name="  ", lanes=[l1s]), "不能为空")
          and raises(lambda: SL.SurfaceLaneGroup(
              name="G", lanes=[l1s], extra_key=1), "extra")
          and raises(lambda: SL.independent_lane_effects(
              v2, x2, y2, xy2, {"name": "G"}), "需要")
          and close(SL.independent_lane_effects(
              v2, x2, y2, xy2, {"name": "DICT", "lanes": [l1s, l2s]})["max_N"],
              200e3))

    print("[3c] 固定横向多目标同位置并发状态与线性泛函")
    values_x2 = {k: 2.0 * v for k, v in values.items()}
    targets = [
        {"label": "101:3", "node": 101, "dof": 3, "values": values},
        {"label": "101:1", "node": 101, "dof": 1, "values": values_x2},
    ]
    st = SL.surface_state_effects(
        targets, x_nodes, y_nodes, node_xy, single,
        component_names={"101:3": "uz", "101:1": "ux"})
    st_row2 = next(r for r in st["tracer"] if close(r[0], 2.0))
    check("两目标固定横向并发：同 x=2 同时给 uz=50 kN 与 ux=100 kN",
          st["status"] == "ok" and st["simultaneous_positions"] is True
          and st["components"] == ["uz", "ux"]
          and st["component_map"]["uz"]["label"] == "101:3"
          and close(st_row2[1], 50e3) and close(st_row2[2], 100e3)
          and len(st["tracer"]) == 9 and close(st["y_fixed_m"], 1.0)
          and close(st["extremes"]["uz"]["max_x"], 2.0)
          and close(st["extremes"]["ux"]["max"], 100e3))
    from load_combination import (CombinationRule, EffectState,
                                  combine_state_envelope)
    st_default = SL.surface_state_effects(
        targets, x_nodes, y_nodes, node_xy, single)
    full_states = SL.surface_state_effect_states({**st_default, "case": "SYNC"})
    check("并发状态可转完整 EffectState（默认 T节点_DOF 分量）",
          len(full_states) == 9
          and full_states[4].state_id == "SYNC@x2"
          and close(full_states[4].components["T101_3"], 50e3)
          and close(full_states[4].components["T101_1"], 100e3))
    func_states = SL.surface_state_effect_states(
        {**st, "case": "SYNC"}, functional={"uz": 1.0, "ux": 0.25}, name="F")
    frow2 = func_states[4].components["F"]
    rule = CombinationRule("ULS", "1.4Q", 1.0, 1.0, {"Q": 1.4}, "test")
    g0 = EffectState("G", {"F": 0.0})
    envf = combine_state_envelope({"G": [g0]}, {"Q": func_states}, rule)
    check("显式线性泛函保持同位置并发并接入组合引擎",
          close(frow2, 75e3) and close(envf.max_values["F"], 105e3)
          and envf.max_states["F"]["Q"] == "SYNC@x2")
    eff_a = SL.vehicle_effects(values, x_nodes, y_nodes, node_xy, single)
    eff_b = SL.vehicle_effects(values_x2, x_nodes, y_nodes, node_xy, single)
    st_direct = SL.surface_state_effects_from_effects(
        [eff_a, eff_b], single,
        target_meta=[{"label": "A", "node": 101, "dof": 3,
                      "component": "uz"},
                     {"label": "B", "node": 101, "dof": 1,
                      "component": "ux"}])
    check("已算效果直接组装不重扫，与公开入口逐值同源",
          st_direct["tracer"] == st["tracer"]
          and st_direct["extremes"] == st["extremes"])
    pcase = single.model_copy(update={
        "contact_length_m": 1.0, "contact_width_m": 1.0, "contact_order": 3})
    pst = SL.surface_state_effects(
        targets, x_nodes, y_nodes, node_xy, pcase,
        component_names={"101:3": "uz", "101:1": "ux"})
    p_expected = SL.vehicle_effects(values, x_nodes, y_nodes, node_xy, pcase)
    check("接触面并发扫描保留轮迹面积分口径与元数据",
          pst.get("contact_patch", {}).get("active") is True
          and close(pst["tracer"][4][1], p_expected["tracer"][4][2])
          and close(pst["tracer"][4][2], 2.0 * p_expected["tracer"][4][2]))
    scan_case = SurfaceVehicleCase(
        name="SCANY", axles=[SurfaceAxle(load_N=1.0)], step_x_m=1.0,
        step_y_m=1.0, scan_y=True, y_lo_m=-2.0, y_hi_m=2.0)
    diff_step = SL.vehicle_effects(
        values_x2, x_nodes, y_nodes, node_xy,
        single.model_copy(update={"step_x_m": 1.0}))
    tab_st = SL.surface_state_table({**st, "case": "SYNC"})
    check("并发状态拒绝横向扫描/单目标/位置不一致/未知泛函分量",
          raises(lambda: SL.surface_state_effects(
              targets, x_nodes, y_nodes, node_xy, scan_case), "scan_y")
          and raises(lambda: SL.surface_state_effects(
              targets[:1], x_nodes, y_nodes, node_xy, single), "至少需要两个")
          and raises(lambda: SL.surface_state_effects_from_effects(
              [eff_a, diff_step], single), "不一致")
          and raises(lambda: SL.surface_state_effect_states(
              {**st, "case": "SYNC"}, functional={"BAD": 1.0}), "不存在"))
    check("并发状态摘要表逐目标给同 x 极值并声明边界",
          len(tab_st.get("rows") or []) == 2
          and "同一车头 x" in tab_st.get("note", "")
          and "不含规范合格判定" in tab_st.get("note", "")
          and tab_st["rows"][0][0] == "SYNC"
          and len(tab_st["headers"]) == 9)
    neg_values = {k: -v for k, v in values.items()}
    neg_fixed = SL.vehicle_effects(neg_values, x_nodes, y_nodes, node_xy, single)
    neg_sc = SurfaceVehicleCase(
        name="NEG_SCAN", axles=[SurfaceAxle(load_N=100e3)],
        step_x_m=0.5, step_y_m=0.5, scan_y=True,
        y_lo_m=-2.0, y_hi_m=2.0)
    neg_scan_values = {k: v - 1.0 for k, v in neg_values.items()}
    neg_scan = SL.vehicle_effects(
        neg_scan_values, x_nodes, y_nodes, node_xy, neg_sc)
    neg_patch = SL.vehicle_effects(
        neg_values, x_nodes, y_nodes, node_xy, pcase)
    check("负值影响面 Tracer 不夹到 0（固定 y/横向扫描/接触面）",
          neg_fixed["min_N"] < 0.0
          and close(min(r[2] for r in neg_fixed["tracer"]), neg_fixed["min_N"])
          and neg_scan["min_N"] < 0.0
          and max(r[2] for r in neg_scan["tracer"]) < 0.0
          and neg_patch["min_N"] < 0.0
          and close(min(r[2] for r in neg_patch["tracer"]), neg_patch["min_N"]))

    print("[3d] 控制轮位等效静力节点荷载")
    # 真实规则网格每个交点都要有节点，节点号可与 x/y 参考线编号不同。
    x_ref = [101, 102, 103]          # (0,0) (2,0) (4,0)
    y_ref = [201, 101, 203]          # (0,-2) (0,0) (0,2)
    node_xy_full = {
        201: (0.0, -2.0), 203: (0.0, 2.0),
        101: (0.0, 0.0), 102: (2.0, 0.0), 103: (4.0, 0.0),
        211: (2.0, -2.0), 212: (2.0, 2.0),
        213: (4.0, -2.0), 214: (4.0, 2.0),
    }
    xc = {101: 0.0, 102: 2.0, 103: 4.0}
    yc = {201: -2.0, 101: 0.0, 203: 2.0}
    vals_full = {
        (xn, yn): (xc[xn] / 4.0 + 0.1) * (1.0 - 0.04 * yc[yn] ** 2)
        for xn in x_ref for yn in y_ref
    }
    surf_full = SL.surface_from_nodes(
        vals_full, x_ref, y_ref, node_xy_full, label="STATIC")
    ncase = SurfaceVehicleCase(
        name="STATIC", axles=[SurfaceAxle(load_N=100e3)],
        step_x_m=1.0, step_y_m=1.0, scan_y=False, y_fixed_m=1.0,
        direction="FORWARD")
    nl = SL.vehicle_nodal_loads(
        x_ref, y_ref, node_xy_full, ncase, head_x=1.5, head_y=1.0)
    nloads = {(n, d): f for n, d, f in nl["loads"]}
    static_eta = sum(f * surf_full.eta_at(*node_xy_full[n])
                     for (n, _), f in nloads.items())
    direct_eta = 100e3 * surf_full.eta_at(1.5, 1.0)
    check("单轮位双线性分配：四节点权重/总和/DOF/与影响面响应同值",
          nl["status"] == "ok" and nl["nodes_loaded"] == 4
          and nl["dof"] == 3 and close(nl["assigned_load_N"], 100e3)
          and close(nl["outside_load_N"], 0.0)
          and sorted(f for _, f in nloads.items())
          == [12_500.0, 12_500.0, 37_500.0, 37_500.0]
          and close(static_eta, direct_eta, 1e-10, 1e-6)
          and all(d == 3 for _, d in nloads))
    truck2 = SurfaceVehicleCase(
        name="T2", axles=[SurfaceAxle(load_N=60e3, dx_m=0.0, dy_m=-0.5),
                           SurfaceAxle(load_N=40e3, dx_m=1.0, dy_m=0.5)],
        step_x_m=1.0, step_y_m=1.0, scan_y=False, y_fixed_m=0.0,
        direction="BACKWARD")
    tload = SL.vehicle_nodal_loads(
        x_ref, y_ref, node_xy_full, truck2, head_x=2.4, head_y=0.0)
    t_eta = sum(f * surf_full.eta_at(*node_xy_full[n])
                for n, _, f in tload["loads"])
    t_manual = (60e3 * surf_full.eta_at(2.4, -0.5)
                + 40e3 * surf_full.eta_at(3.4, 0.5))
    check("双轴反向多轮位分配：总荷载与影响面加权响应手算同值",
          tload["nodes_loaded"] >= 4
          and close(tload["total_wheel_load_N"] + tload["outside_load_N"], 100e3)
          and close(t_eta, t_manual, 1e-10, 1e-6))
    pc_static = SurfaceVehicleCase(
        name="PC", axles=[SurfaceAxle(load_N=100e3)],
        step_x_m=2.0, step_y_m=1.0, scan_y=False, y_fixed_m=0.0,
        contact_length_m=1.0, contact_width_m=1.0, contact_order=3)
    p_l = SL.vehicle_nodal_loads(
        x_ref, y_ref, node_xy_full, pc_static, head_x=2.0, head_y=0.0)
    p_eta = sum(f * surf_full.eta_at(*node_xy_full[n])
                for n, _, f in p_l["loads"])
    p_ref = SL.vehicle_effects(
        vals_full, x_ref, y_ref, node_xy_full, pc_static)["tracer"][1][2]
    check("接触面高斯积分点逐点分配：对双线性影响面与扫描响应同值",
          p_l.get("contact_patch", {}).get("quadrature_points_per_axle") == 9
          and close(p_eta, p_ref, 1e-10, 1e-6))
    out_l = SL.vehicle_nodal_loads(
        x_ref, y_ref, node_xy_full, ncase, head_x=-9.0, head_y=1.0)
    missing_xy = dict(node_xy_full); missing_xy.pop(212)
    check("面外轮载显式记未分配；网格缺交点/非法 DOF 显式拒绝",
          out_l["nodes_loaded"] == 0
          and close(out_l["assigned_load_N"], 0.0)
          and close(out_l["outside_load_N"], 100e3)
          and raises(lambda: SL.vehicle_nodal_loads(
              x_ref, y_ref, missing_xy, ncase, head_x=1.5, head_y=1.0), "缺少唯一节点")
          and raises(lambda: SL.vehicle_nodal_loads(
              x_ref, y_ref, node_xy_full, ncase, head_x=1.5, head_y=1.0, dof=7), "dof"))

    print("[4] Midas 车面中心/轮距定位修正")
    veh = mm.MidasVehicle(
        name="V", code=3, load_num=1, vehicle_type="T",
        user_load_type="Truck/Lane", truck_type=6,
        axles=[mm.MidasAxle(load_N=100e3, offset_m=0.0)])
    lane_w = mm.MidasSurfaceLane(
        name="L", width_m=3.0, wheel_space_m=1.8, mv_dir="FORWARD",
        lane_y_m=1.0, node_ids=[1, 2])
    mcase = mm.MidasMovingLoadCase(
        name="C", vehicle_name="V", lane_name="L", scale=1.0,
        factors=[1.0, 1.0])
    fixed = mm.build_surface_case(
        veh, lane_w, mcase, split_wheels=True, scan_y=False)
    scanned = mm.build_surface_case(
        veh, lane_w, mcase, split_wheels=True, scan_y=True)
    actual_fixed = [fixed.y_fixed_m + a.dy_m for a in fixed.axles]
    strip_lo = lane_w.lane_y_m - lane_w.width_m / 2.0
    strip_hi = lane_w.lane_y_m + lane_w.width_m / 2.0
    check("轮位 dy 相对车辆中心；固定/扫描后实际车轮均在车道条带内",
          [a.dy_m for a in fixed.axles] == [-0.9, 0.9]
          and not fixed.scan_y and close(fixed.y_fixed_m, 1.0)
          and all(strip_lo - 1e-12 <= y <= strip_hi + 1e-12 for y in actual_fixed)
          and scanned.scan_y
          and all(strip_lo - 1e-12 <= scanned.y_lo_m + a.dy_m
                  and scanned.y_hi_m + a.dy_m <= strip_hi + 1e-12
                  for a in scanned.axles))
    lane_center = mm.MidasSurfaceLane(
        name="L", width_m=2.0, wheel_space_m=0.0, mv_dir="FORWARD",
        lane_y_m=1.0, node_ids=[1, 2])
    one = mm.build_surface_case(
        veh, lane_center, mcase, split_wheels=False, scan_y=False)
    check("不拆轮时轮位=车道中心 1.0 而非重复相加的 2.0",
          len(one.axles) == 1 and one.axles[0].dy_m == 0.0
          and one.y_fixed_m == 1.0 and not one.scan_y
          and close(one.y_fixed_m + one.axles[0].dy_m, 1.0))
    narrow = lane_w.model_copy(update={"width_m": 1.5})
    check("轮距大于车面宽度显式拒绝",
          raises(lambda: mm.build_surface_case(
              veh, narrow, mcase, split_wheels=True), "大于车面宽度"))


def patch_checks() -> None:
    print("[4] 有限轮迹面接触面积分（opt-in）")
    values, x_nodes, y_nodes, node_xy = grid_data()
    point = SurfaceVehicleCase(
        name="P", axles=[SurfaceAxle(load_N=100e3)],
        step_x_m=2.0, step_y_m=2.0, scan_y=False, y_fixed_m=1.0)
    point_eff = SL.vehicle_effects(values, x_nodes, y_nodes, node_xy, point)
    check("默认 contact 全 0 仍是点轮位双线性口径",
          close(point_eff["max_N"], 50e3)
          and "contact_patch" not in point_eff
          and point_eff["scope"] == "actual_axle_wheel_point_loads_no_lateral_distribution_factor")
    check("只给接触面长/宽之一或阶数越界显式拒绝",
          raises(lambda: SurfaceVehicleCase(
              name="BAD", axles=[SurfaceAxle(load_N=1.0)],
              step_x_m=1.0, step_y_m=1.0, scan_y=False,
              contact_length_m=0.6), "同时 >0")
          and raises(lambda: SurfaceVehicleCase(
              name="BAD", axles=[SurfaceAxle(load_N=1.0)],
              step_x_m=1.0, step_y_m=1.0, scan_y=False,
              contact_length_m=0.6, contact_width_m=0.3,
              contact_order=6)))
    patched_case = SurfaceVehicleCase(
        name="PATCH", axles=[SurfaceAxle(load_N=1.0)],
        step_x_m=1.0, step_y_m=1.0, scan_y=False,
        contact_length_m=0.6, contact_width_m=0.3, contact_order=3)
    check("通用 scan_surface 遇接触面拒绝，不静默当点轮位",
          raises(lambda: __import__("influence_surface_2d").scan_surface(
              SL.surface_from_nodes(values, x_nodes, y_nodes, node_xy,
                                    label="POINT"), patched_case),
                 "surface_load_3d.vehicle_effects"))

    # 三角形峰值面 η=1-|x-1|：点轮位在 1 处峰值 1，矩形面平均应低于 1。
    from influence_surface_2d import InfluenceSurface2D

    tent = InfluenceSurface2D(
        label="TENT", x=[0.0, 1.0, 2.0], y=[-1.0, 1.0],
        eta=[[0.0, 0.0], [1.0, 1.0], [0.0, 0.0]])
    ref = 0.0
    nsub = 2000
    for k in range(nsub):
        x = 0.5 + (k + 0.5) / nsub
        ref += tent.eta_at(x, 0.0) / nsub
    a3 = SL.contact_patch_average(tent, 1.0, 0.0, 1.0, 1.0, 3)
    a5 = SL.contact_patch_average(tent, 1.0, 0.0, 1.0, 1.0, 5)
    check("有限轮迹面平均独立对拍：低于点峰值且高阶更接近连续平均",
          close(ref, 0.75, 1e-3, 1e-4)
          and a3 < 1.0 and a5 < a3
          and abs(a5 - ref) < abs(a3 - ref) < abs(1.0 - ref),
          f"ref={ref:.5f} o3={a3:.5f} o5={a5:.5f}")
    check("单个双线性单元内对称接触面平均等于中心值（Gauss 精确）",
          close(SL.contact_patch_average(
              SL.surface_from_nodes(values, x_nodes, y_nodes, node_xy),
              1.0, 1.0, 0.8, 0.8, 2),
              SL.surface_from_nodes(values, x_nodes, y_nodes, node_xy).eta_at(1.0, 1.0),
              1e-12, 1e-12))

    tent_values = {(101, 201): 0.0, (102, 201): 1.0, (103, 201): 0.0}
    tx = [101, 102, 103]
    ty = [201]
    txy = {101: (0.0, 0.0), 102: (1.0, 0.0), 103: (2.0, 0.0), 201: (0.0, 0.0)}
    patch_case = SurfaceVehicleCase(
        name="PATCH_TENT", axles=[SurfaceAxle(load_N=1000.0)],
        step_x_m=0.5, step_y_m=1.0, scan_y=False,
        contact_length_m=1.0, contact_width_m=1.0, contact_order=5)
    pe = SL.vehicle_effects(tent_values, tx, ty, txy, patch_case)
    surf_t = SL.surface_from_nodes(tent_values, tx, ty, txy)
    want_peak = 1000.0 * SL.contact_patch_average(surf_t, 1.0, 0.0, 1.0, 1.0, 5)
    check("vehicle_effects 接触面扫描峰值与独立平均一致且带 metadata",
          close(pe["max_N"], want_peak, 1e-10, 1e-6)
          and close(pe["x_max"], 1.0)
          and pe.get("contact_patch", {}).get("active") is True
          and pe["contact_patch"]["order"] == 5
          and pe["contact_patch"]["samples_per_wheel"] == 25
          and pe["interpolation"].startswith("gauss_legendre"),
          f"{pe['max_N']:.6f} vs {want_peak:.6f}")
    ptab = SL.vehicle_table(pe)
    check("接触面扫描表注如实写明轮迹面高斯积分",
          "Gauss-Legendre" in ptab["note"] and "轮迹面" in ptab["note"])

    l1 = SurfaceVehicleCase(
        name="L1", axles=[SurfaceAxle(load_N=1000.0)],
        step_x_m=0.5, step_y_m=1.0, scan_y=False, y_fixed_m=0.0,
        contact_length_m=1.0, contact_width_m=1.0, contact_order=3)
    l2 = l1.model_copy(update={"name": "L2"})
    merged = SL.merge_lane_cases([l1, l2])
    check("并排列车继承相同接触面口径，混用点轮位/接触面拒绝",
          merged.contact_length_m == 1.0 and merged.contact_width_m == 1.0
          and merged.contact_order == 3
          and raises(lambda: SL.merge_lane_cases([l1, point]), "接触面"))
    grp = SL.SurfaceLaneGroup(name="PATCH_ML", lanes=[l1, l2])
    ie = SL.independent_lane_effects(tent_values, tx, ty, txy, grp)
    each = [SL.vehicle_effects(tent_values, tx, ty, txy, c) for c in grp.lanes]
    check("多车道独立叠加保留逐车道接触面口径且逐值同源",
          ie.get("contact_patch", {}).get("active") is True
          and close(ie["max_N"], sum(e["max_N"] for e in each))
          and all("contact_patch" in l for l in ie["lanes"])
          and "Gauss-Legendre" in SL.independent_lane_table(ie)["note"])


def kernel_checks() -> None:
    print("[5] FEM-Eigen 真跑：3D 车行道面影响面 → 非网格轮位扫描")
    if not fem_eigen_3d.fem_eigen_3d_available():
        print("  SKIP 未找到 example_3d_influence_surface.exe（CI 源码检出环境不计为通过）")
        return
    model = build_box_grillage_3d(
        spans=(10.0, 10.0, 10.0), B=12.0, n_lines=5, panel=5.0,
        q_deck=0.0, staged=False)
    xline = sorted((n for n in model.nodes if abs(n.y) < 1e-9), key=lambda n: n.x)
    yline = sorted((n for n in model.nodes if abs(n.x) < 1e-9), key=lambda n: n.y)
    target = next(n for n in model.nodes
                  if abs(n.x - 15.0) < 1e-9 and abs(n.y) < 1e-9)
    model.lane_surface = LaneSurface3D(
        x_nodes=[n.id for n in xline], y_nodes=[n.id for n in yline],
        q=0.0, p=0.0, dof=3, impact=1.0)
    model.influences = [Influence3D(node=target.id, dof=3)]
    with tempfile.TemporaryDirectory(prefix="bs_surfveh3d_") as td:
        sf = fem_eigen_3d.solve_influence_surface(model, Path(td) / "surf")
        vals = sf["values"]
        x_ids = [n.id for n in sorted(xline, key=lambda n: n.x)]
        y_ids = [n.id for n in sorted(yline, key=lambda n: n.y)]
        node_xy = {n.id: (float(n.x), float(n.y)) for n in model.nodes}
        surf = SL.surface_from_nodes(vals, x_ids, y_ids, node_xy, label="MID")
        check("真实内核 7×5 网格影响面按坐标还原且无缺交点",
              len(vals) == len(x_ids) * len(y_ids) == 35
              and len(surf.x) == 7 and len(surf.y) == 5
              and surf.x[0] == 0.0 and surf.x[-1] == 30.0
              and surf.y == [-6.0, -3.0, 0.0, 3.0, 6.0])
        case = SurfaceVehicleCase(
            name="MID_AXLE", axles=[SurfaceAxle(load_N=100e3, dx_m=0.0, dy_m=0.0)],
            step_x_m=1.0, step_y_m=1.0, scan_y=False, y_fixed_m=1.5,
            direction="FORWARD")
        eff = SL.vehicle_effects(vals, x_ids, y_ids, node_xy, case)
        manual = 100e3 * surf.eta_at(eff["x_max"], 1.5)
        check("真实影响面上 y=1.5 m（非网格线）轮位扫描与手算一致且给 Tracer",
              close(eff["max_N"], manual)
              and close(eff["y_max"], 1.5)
              and len(eff["tracer"]) == 31
              and all(eff["tracer"][i + 1][0] > eff["tracer"][i][0]
                      for i in range(len(eff["tracer"]) - 1)))
        patch_case = case.model_copy(update={
            "contact_length_m": 1.0, "contact_width_m": 0.5,
            "contact_order": 3})
        eff_patch = SL.vehicle_effects(vals, x_ids, y_ids, node_xy, patch_case)
        manual_patch = 100e3 * SL.contact_patch_average(
            surf, eff_patch["x_max"], 1.5, 1.0, 0.5, 3)
        check("真实影响面上有限轮迹面积分与手算一致且默认点轮位未变",
              close(eff_patch["max_N"], manual_patch)
              and eff_patch.get("contact_patch", {}).get("active") is True
              and close(eff["max_N"], 100e3 * surf.eta_at(eff["x_max"], 1.5)))
        grp = SL.SurfaceLaneGroup(name="ML_REAL", lanes=[
            SurfaceVehicleCase(
                name="LEFT", axles=[SurfaceAxle(load_N=100e3)],
                step_x_m=1.0, step_y_m=1.0, scan_y=False,
                y_fixed_m=-1.5, direction="FORWARD"),
            SurfaceVehicleCase(
                name="RIGHT", axles=[SurfaceAxle(load_N=100e3)],
                step_x_m=1.0, step_y_m=1.0, scan_y=False,
                y_fixed_m=1.5, direction="FORWARD"),
        ])
        ind_r = SL.independent_lane_effects(vals, x_ids, y_ids, node_xy, grp)
        manual_r = sum(
            100e3 * surf.eta_at(l["x_max"], l["y_fixed_m"])
            for l in ind_r["lanes"])
        check("真实影响面上多车道独立纵向叠加 = 逐车道最不利手算之和且标明非同步",
              close(ind_r["max_N"], manual_r)
              and ind_r["simultaneous_positions"] is False
              and ind_r["n_lanes"] == 2
              and [l["y_fixed_m"] for l in ind_r["lanes"]] == [-1.5, 1.5])


def main() -> int:
    print("3D 车行道面实际轮位扫描守卫")
    offline_checks()
    patch_checks()
    kernel_checks()
    bad = [n for n, ok, _ in CHECKS if not ok]
    print(f"\n汇总: {len(CHECKS) - len(bad)}/{len(CHECKS)} 通过"
          + (f"；失败: {bad}" if bad else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
