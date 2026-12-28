#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""P1-UI 工作台守卫：结构化输入、零污染、求解开关与结果视图（离线可跑）。

锁定五件事：
1. 默认高级配置不改模型、不写 .dat；非法配置显式拒绝；
2. 温度/释放走已有 FEM 段，动力/车辆/钢束/连接只做 opt-in 数据位；
3. 钢束批量生成、CSV 导入、施工预览与性能规模扫描可复现；
4. `diagram_tables` 开关传到 ModelDoc.solve → solve_2d/solver_3d；
5. 专业结果视图只整理已有结果，UI 入口确实接进 app.py / ui_3d.py。

不调用 Midas，不依赖 GUI，不改 FEM-Eigen 内核。
"""
from __future__ import annotations

import importlib.util
import inspect
import json
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))

import workbench_config as wc  # noqa: E402
import prestress_loss_2d as loss2d  # noqa: E402
import psc_tendon_2d as psc2  # noqa: E402
import tendon_geometry as tg  # noqa: E402
from bridge_spec import (  # noqa: E402
    Prestress2D, PrestressLoss2D, build_beam_bridge,
)
from model_spec_3d import (  # noqa: E402
    Boundary3D, Element3D, ElemTypeDef3D, Material3D, ModelSpec3D,
    Node3D, PrestressLoss3D, RealConst3D,
)
from result_3d import SolveResult  # noqa: E402
from solve_2d import Solve2DResult  # noqa: E402
from tendon_profile import TendonPoint, TendonProfile  # noqa: E402


class Holder:
    def __init__(self, model):
        self.model = model


def _bridge():
    return build_beam_bridge(span=30.0, n_spans=3, n_elem=4,
                             staged=True, lane=True)


def _model3d():
    return ModelSpec3D(
        title="workbench_guard",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=20.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=3.45e10)],
        reals=[RealConst3D(id=1, A=1.0, IY=0.01, J=0.01)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6)),
                    Boundary3D(node=2, dofs=(1, 6))],
    )


def _raises(fn, needle: str) -> bool:
    try:
        fn()
    except Exception as e:                           # noqa: BLE001
        return needle in str(e)
    return False


def main() -> int:
    checks: list[tuple[str, bool]] = []

    # ---- 默认零污染 ----
    b0 = _bridge()
    dat0 = b0.to_dat()
    rep = wc.apply_config(Holder(b0), wc.default_config())
    checks.append(("默认配置无操作", not rep["applied"] and not rep["errors"]))
    checks.append(("默认配置不写 .dat", b0.to_dat() == dat0))
    checks.append(("solve_options 默认关闭",
                   wc.solve_options(wc.default_config()) == {"diagram_tables": False}))
    cfg_prof = wc.default_config()
    checks.append(("loss_profile_detail 默认关闭",
                   cfg_prof["solver"].get("loss_profile_detail") is False))
    cfg_prof["solver"]["loss_profile_detail"] = True
    checks.append(("solve_options 透传沿程开关",
                   wc.solve_options(cfg_prof) == {
                       "diagram_tables": False, "loss_profile_detail": True}))
    checks.append(("坏 JSON 显式拒绝",
                   _raises(lambda: wc.normalize_config("{"), "JSON 解析失败")))
    checks.append(("未知字段显式拒绝",
                   _raises(lambda: wc.normalize_config({"oops": 1}), "未知字段")))
    checks.append(("错误版本显式拒绝",
                   _raises(lambda: wc.normalize_config({"schema": "v0"}),
                           "版本不支持")))

    # ---- 温度 / 释放：走已有 FEM 段 ----
    b1 = _bridge()
    cfg = wc.default_config()
    cfg["temperature"].update(enabled=True, uniform_dT=12.5)
    cfg["boundary"]["releases"] = [{"elem": 1, "end": "J", "types": ["M"]}]
    rep = wc.apply_config(Holder(b1), cfg)
    dat1 = b1.to_dat()
    checks.append(("温度+释放已应用", len(rep["applied"]) == 2))
    checks.append(("温度写 *TEMPERATURE", "*TEMPERATURE" in dat1 and "12.5" in dat1))
    checks.append(("释放写 *RELEASE", "*RELEASE" in dat1))
    b1s = _bridge()
    cfg_s = wc.default_config()
    cfg_s["boundary"]["releases"] = [{"elem": 1, "end": "J",
                                      "types": "N,V,M"}]
    wc.apply_config(Holder(b1s), cfg_s)
    checks.append(("释放文本列解析", "*RELEASE" in b1s.to_dat()))
    # 3D 温度已改由「专项分析」面板（optin_spec.temperature）承担：工作台这里
    # 只许**指向**它，不许再建一份假字段，也不许悄悄改 .dat。
    m3 = _model3d()
    base3 = m3.to_dat()
    rep3 = wc.apply_config(Holder(m3), cfg)
    checks.append(("3D 温度改指专项分析面板（不建假字段）",
                   any("专项分析" in n for n in rep3["notes"])
                   and m3.uniform_temperature is None
                   and m3.to_dat() == base3))

    # ---- 车辆 / 钢束 / 动力：只做数据位 ----
    b2 = _bridge()
    dat2 = b2.to_dat()
    cfg2 = wc.default_config()
    cfg2["moving_load"]["cases"] = [{
        "name": "TRUCK", "label": "E1_M1",
        "axles": [{"load": 100000.0, "offset": 0.0},
                  {"load": 100000.0, "offset": 4.0}],
        "step_m": 0.5, "speed_mps": 0.0, "direction": "FORWARD",
        "contact_length_m": 0.8, "contact_order": 5,
    }]
    cfg2["boundary"]["midas_links"]["elastic_links"] = [{
        "node_i": 1, "node_j": 2, "stiffness": [1e6] + [0.0] * 5}]
    rep2 = wc.apply_config(Holder(b2), cfg2)
    checks.append(("车辆列阵已挂", len(b2.moving_load_cases) == 1))
    checks.append(("车辆接触长度/积分阶数透传",
                   b2.moving_load_cases[0].contact_length_m == 0.8
                   and b2.moving_load_cases[0].contact_order == 5))
    checks.append(("车辆不写 .dat", b2.to_dat() == dat2))
    checks.append(("ELNK 不写 .dat", "ELNK" not in b2.to_dat()))
    checks.append(("ELNK 明确边界", any("无同构" in n for n in rep2["notes"])))
    multi_rows = [
        {"name": "V1", "label": "E1_M1",
         "axles": [{"load": 100000.0, "offset": 0.0}],
         "direction": "FORWARD"},
        {"name": "V2", "label": "D3_2",
         "axles": [{"load": 80000.0, "offset": 0.0},
                   {"load": 80000.0, "offset": 4.0}],
         "direction": "BACKWARD", "lane": 2, "contact_length_m": 0.5,
         "contact_order": 4},
    ]
    parsed_multi = wc.parse_moving_load_cases(multi_rows)
    checks.append(("2D 车队多工况规范化且名称唯一",
                   [r["name"] for r in parsed_multi] == ["V1", "V2"]
                   and parsed_multi[0]["step_m"] == 0.5
                   and parsed_multi[0]["contact_order"] == 3
                   and parsed_multi[0]["lane"] == 1
                   and parsed_multi[1]["lane"] == 2
                   and parsed_multi[1]["contact_length_m"] == 0.5
                   and parsed_multi[1]["contact_order"] == 4))
    checks.append(("2D 车队解析拒绝重复名/非数组/非法轴列",
                   _raises(lambda: wc.parse_moving_load_cases(
                       [multi_rows[0], multi_rows[0]]), "名称重复")
                   and _raises(lambda: wc.parse_moving_load_cases({}), "必须是数组")
                   and _raises(lambda: wc.parse_moving_load_cases([
                       {"name": "BAD", "label": "E1_M1", "axles": []}]),
                       "无效")))
    b_multi = _bridge()
    dat_multi = b_multi.to_dat()
    cfg_multi = wc.default_config()
    cfg_multi["moving_load"]["cases"] = multi_rows
    rep_multi = wc.apply_config(Holder(b_multi), cfg_multi)
    checks.append(("多工况完整挂接、顺序保留且不写 .dat",
                   not rep_multi["errors"]
                   and [c.name for c in b_multi.moving_load_cases]
                   == ["V1", "V2"]
                   and b_multi.moving_load_cases[1].direction == "BACKWARD"
                   and b_multi.moving_load_cases[1].lane == 2
                   and b_multi.moving_load_cases[1].contact_length_m == 0.5
                   and b_multi.to_dat() == dat_multi))
    group_cases = [
        {"name": "G1", "label": "E1_M1", "lane": 1,
         "axles": [{"load": 100000.0, "offset": 0.0}],
         "direction": "FORWARD", "step_m": 0.5},
        {"name": "G2", "label": "E1_M1", "lane": 2,
         "axles": [{"load": 80000.0, "offset": 0.0}],
         "direction": "FORWARD", "step_m": 0.5},
    ]
    group_raw = [{"name": "G_SYNC", "label": "E1_M1",
                  "mode": "synchronous", "lanes": group_cases}]
    parsed_groups = wc.parse_moving_load_groups(group_raw)
    bad_dir = [{"name": "G_BAD", "label": "E1_M1",
                "mode": "synchronous", "lanes": [
                    group_cases[0], {**group_cases[1], "direction": "BACKWARD"}]}]
    bad_lane = [{"name": "G_BAD", "label": "E1_M1", "mode": "independent",
                 "lanes": [group_cases[0], {**group_cases[1], "lane": 1}]}]
    checks.append(("2D 多车道分组解析/规范化，拒绝方向不一致与重复车道",
                   len(parsed_groups) == 1
                   and parsed_groups[0]["mode"] == "synchronous"
                   and [l["lane"] for l in parsed_groups[0]["lanes"]] == [1, 2]
                   and _raises(lambda: wc.parse_moving_load_groups(
                       bad_dir), "direction")
                   and _raises(lambda: wc.parse_moving_load_groups(
                       bad_lane), "互不重复")
                   and _raises(lambda: wc.parse_moving_load_groups({}), "必须是数组")))
    b_grp = _bridge()
    dat_grp = b_grp.to_dat()
    cfg_grp = wc.default_config()
    cfg_grp["moving_load"]["groups"] = group_raw
    rep_grp = wc.apply_config(Holder(b_grp), cfg_grp)
    checks.append(("多车道分组完整挂接且不写 .dat",
                   not rep_grp["errors"]
                   and len(b_grp.moving_load_groups) == 1
                   and b_grp.moving_load_groups[0].mode == "synchronous"
                   and [c.lane for c in b_grp.moving_load_groups[0].lanes] == [1, 2]
                   and b_grp.to_dat() == dat_grp))

    m3 = _model3d()
    dat3 = m3.to_dat()
    cfg3 = wc.default_config()
    cfg3["dynamic"]["spectrum_cases"] = [{
        "name": "SX", "direction": "X", "damping": 0.05,
        "combination": "SRSS", "scale": 1.0,
        "points": [{"T": 0.2, "sa": 1.0}, {"T": 1.0, "sa": 0.5}],
    }]
    cfg3["dynamic"]["time_history_cases"] = [{
        "name": "THX", "direction": "X", "dt": 0.02,
        "accelerations": [0.0, 0.1, 0.0], "damping": 0.05,
        "combination": "SRSS", "scale": 1.0,
    }]
    rep3 = wc.apply_config(Holder(m3), cfg3)
    checks.append(("动力工况已挂", len(m3.spectrum_cases) == 1
                   and len(m3.time_history_cases) == 1))
    checks.append(("动力不写 .dat", m3.to_dat() == dat3))
    checks.append(("动力已登记应用", any("动力工况" in a for a in rep3["applied"])))

    # ---- 钢束批量生成 ----
    gen = wc.default_config()["tendons"]["generator"]
    gen.update(spans="0,20", y_offsets="0,0.6", elems_per_span="1",
               P_kN=1000.0, e_m=-0.2, sag_m=-0.4)
    items1 = wc.generate_tendon_items(gen)
    items2 = wc.generate_tendon_items(gen)
    checks.append(("钢束批量数量", len(items1) == 2))
    checks.append(("钢束生成可复现", items1 == items2))
    checks.append(("钢束编号确定", [t["id"] for t in items1] == ["T1", "T2"]))
    checks.append(("钢束 P 换算正确", abs(items1[0]["P"] - 1e6) < 1.0))
    checks.append(("跨段写法可用", len(wc.generate_tendon_items(
        {**gen, "spans": "0-20,20-40", "elems_per_span": "1;2"})) == 4))
    checks.append(("跨数不匹配拒绝",
                   _raises(lambda: wc.generate_tendon_items(
                       {**gen, "elems_per_span": "1;2"}), "段数")))
    m4 = _model3d()
    dat4 = m4.to_dat()
    cfg4 = wc.default_config()
    cfg4["tendons"]["items"] = items1
    rep4 = wc.apply_config(Holder(m4), cfg4)
    checks.append(("钢束对象已挂", len(m4.tendons) == 2))
    checks.append(("钢束不写 .dat", m4.to_dat() == dat4))
    checks.append(("钢束信息性边界", any("设计辅助" in n for n in rep4["notes"])))

    # ---- CSV 导入 ----
    spec_pts = wc.csv_to_spectrum_points("T,sa\n0.2,1.0\n1.0,0.5\n")
    checks.append(("反应谱 CSV", len(spec_pts) == 2 and spec_pts[0]["T"] == 0.2))
    hist = wc.csv_to_time_history("time,accel\n0,0\n0.02,0.1\n0.04,0\n", 0.0)
    checks.append(("时程 CSV 自动 dt", abs(hist["dt"] - 0.02) < 1e-12
                   and len(hist["accelerations"]) == 3))
    axles = wc.csv_to_vehicle_axles("load_N,offset_m\n100000,0\n100000,4\n")
    checks.append(("轴列 CSV", len(axles) == 2 and axles[1]["offset"] == 4.0))

    # ---- 施工 / 性能只做预览与规模扫描 ----
    from model_doc import ModelDoc

    doc = ModelDoc.from_text(
        "三跨连续箱梁，边跨30米中跨50米，梁高2.5米，箱宽12米，逐跨施工")[0]
    plan = wc.construction_preview(doc, "SPAN_2D")
    stages = plan.tables()["stage_plan_table"]["rows"]
    checks.append(("施工预览有阶段", len(stages) >= 2))
    checks.append(("施工预览不换当前模型", doc.builder_key == "grillage3d"))
    rows = wc.performance_rows()
    checks.append(("规模扫描三档", len(rows) == 3
                   and [r["tier"] for r in rows] == ["small", "medium", "large"]))
    checks.append(("规模扫描只读不调 exe",
                   all(r["dofs"] > 0 and "wall_s" not in r for r in rows)))

    # ---- 专业结果视图取数分组 ----
    class Fake3D:
        def tables(self, model):
            return {
                "dynamic_summary_table": {"title": "动力", "headers": ["a"],
                                          "rows": [["1"]]},
                "tendon_schedule_table": {"title": "钢束", "headers": ["b"],
                                          "rows": [["T1"]]},
                "tendon_geometry_table": {"title": "几何核对", "headers": ["g"],
                                           "rows": [["一致（全长）"]]},
                "prestress_loss_table": {"title": "分项损失", "headers": ["p"],
                                          "rows": [["P1"]]},
                "stage_prestress_table": {"title": "阶段预应力", "headers": ["s"],
                                            "rows": [["1 / 1"]]},
                "l2_profile_table": {"title": "沿程", "headers": ["x"],
                                     "rows": [["0"]]},
                "sfd_table": {"title": "SFD", "headers": ["c"], "rows": [["0"]]},
                "combo_summary": {"title": "组合", "headers": ["d"],
                                  "rows": [["x"]]},
            }

    tabs = wc.collect_advanced_tables(Fake3D(), m3, is_3d=True)
    checks.append(("高级表只取白名单",
                   set(tabs) == {"dynamic_summary_table",
                                 "tendon_schedule_table",
                                 "tendon_geometry_table",
                                 "prestress_loss_table",
                                 "stage_prestress_table",
                                 "l2_profile_table", "sfd_table"}))
    grouped = wc.group_tables(tabs)
    checks.append(("结果分组完整", set(grouped) == {"动力工况", "钢束 / PSC",
                                                "SFD / BMD", "7DOF / 预应力"}))
    checks.append(("3D 几何审计/分项损失进对应分组",
                   "tendon_geometry_table" in grouped["钢束 / PSC"]
                   and "prestress_loss_table" in grouped["7DOF / 预应力"]
                   and "stage_prestress_table" in grouped["7DOF / 预应力"]
                   and "l2_profile_table" in grouped["7DOF / 预应力"]))
    checks.append(("高级表白名单不含无产出的旧占位键",
                   "stage_prestress_loss_table" not in wc.ADVANCED_TABLE_KEYS
                   and "stage_prestress_force_table" not in wc.ADVANCED_TABLE_KEYS))

    class Fake2D:
        diagram = {"status": "ok"}

        def moving_load_tables(self):
            return {"vehicle_envelope_table": {"title": "包络",
                                               "headers": ["x"], "rows": [["1"]]}}

        def prestress_loss_profile_tables(self):
            return {"l2_profile_table": {"title": "沿程", "headers": ["x"],
                                        "rows": [["0"]]}}

        def prestress_stage_loss_profile_tables(self):
            return {"l2_stage_profile_table": {"title": "阶段沿程",
                                               "headers": ["x"],
                                               "rows": [["0"]]}}

        def prestress_stage_psc_tables(self):
            return {"prestress_stage_psc_table": {"title": "PSC 信息",
                                                  "headers": ["x"],
                                                  "rows": [["0"]]}}

    tabs2d = wc.collect_advanced_tables(Fake2D(), b2, is_3d=False)
    checks.append(("2D 高级表取车辆", "vehicle_envelope_table" in tabs2d))
    checks.append(("2D 高级表取 σl2(x) 沿程表",
                   "l2_profile_table" in tabs2d
                   and "l2_profile_table" in wc.group_tables(tabs2d).get(
                       "7DOF / 预应力", [])
                   and "l2_stage_profile_table" in tabs2d
                   and "l2_stage_profile_table" in wc.group_tables(tabs2d).get(
                       "7DOF / 预应力", [])
                   and "prestress_stage_psc_table" in tabs2d
                   and "prestress_stage_psc_table" in wc.group_tables(
                       tabs2d).get("7DOF / 预应力", [])))

    # ---- 真实结果对象：3D 钢束几何审计 + 分项损失 ----
    m3t = _model3d()
    m3t.tendons = [tg.TendonDef(
        id="T1", x0=0.0, x1=20.0, y=0.0, z0=-0.2, z1=-0.2, sag=-0.4,
        elems=[1], stage=1, ordinal=1, P=1.0e6, e=-0.2, loss_ref=1,
        Ap=1400e-6, fpk=1.86e9)]
    m3t.prestress_losses = {
        1: PrestressLoss3D(sigma_con=1395e6, l=20.0, theta=0.0, x=0.0)}
    r3t = SolveResult(
        kind="grillage3d",
        stage_prestress={(1, 1): {"Pe": 1.0e6}},
        stage_prestress_loss={(1, 1): {
            "SIGMA_CON": 1395e6, "SL1": 1.0e6, "SL2": 2.0e6,
            "SL3": 3.0e6, "SL4": 4.0e6, "SL5": 5.0e6,
            "SL6": 6.0e6, "SPE": 0.8e9, "RATIO": 0.8}})
    tabs3r = wc.collect_advanced_tables(r3t, m3t, is_3d=True)
    src3 = r3t.tables(m3t)
    checks.append(("3D 真实结果收齐钢束几何与分项损失",
                   {"tendon_geometry_table", "prestress_loss_table",
                    "stage_prestress_table"} <= set(tabs3r)))
    checks.append(("3D 高级表与原结果同源",
                   tabs3r.get("tendon_geometry_table")
                   == src3.get("tendon_geometry_table")
                   and tabs3r.get("prestress_loss_table")
                   == src3.get("prestress_loss_table")))
    grouped3 = wc.group_tables(tabs3r)
    checks.append(("3D 真实结果分组可用",
                   "tendon_geometry_table" in grouped3.get("钢束 / PSC", [])
                   and "prestress_loss_table" in grouped3.get("7DOF / 预应力", [])))

    # ---- 真实结果对象：2D 钢束力 / 分项损失 / 阶段损失 / 阶段预加力 ----
    r2t = Solve2DResult(
        tendon=psc2.analyze({1: {"N1": 1.0e6, "N2": 0.98e6}}),
        prestress_loss=loss2d.parse_loss_txt(
            "[PRESTRESSLOSS2D]\nNPRESTRESS=1 BASIS=2d_global\n"
            "P1 SIGMA_CON=1000000 SL1=1 SL2=2 SL3=3 SL4=4 SL5=5 SL6=6 "
            "SPE=800000 RATIO=0.8\n"),
        prestress_stage_loss=loss2d.parse_stage_loss_txt(
            "[PRESTRESSLOSS2D]\nNPRESTRESS=1 BASIS=2d_stage\n"
            "STAGE1 P1 SIGMA_CON=1000000 SL1=1 SL2=2 SL3=3 SL4=4 SL5=5 "
            "SL6=6 SPE=800000 RATIO=0.8\n"),
        prestress_stage_force=loss2d.parse_stage_force_txt(
            "[PRESTRESSFORCE2D]\nNPRESTRESS=1 BASIS=2d_stage\n"
            "STAGE1 P1 SIGMA_CON=1395000000 P=1500000 LOSS=0.8 PE=1200000\n"))
    tabs2r = wc.collect_advanced_tables(r2t, b2, is_3d=False)
    checks.append(("2D 真实结果收齐钢束力与三张预应力表",
                   set(tabs2r) == {
                       "psc_tendon_table", "prestress_loss_table",
                       "prestress_stage_loss_table",
                       "prestress_stage_force_table"}))
    checks.append(("2D 高级表与 Solve2DResult 同源",
                   tabs2r.get("psc_tendon_table")
                   == r2t.tendon_tables().get("psc_tendon_table")
                   and tabs2r.get("prestress_loss_table")
                   == r2t.prestress_loss_tables().get("prestress_loss_table")
                   and tabs2r.get("prestress_stage_loss_table")
                   == r2t.prestress_stage_loss_tables().get(
                       "prestress_stage_loss_table")
                   and tabs2r.get("prestress_stage_force_table")
                   == r2t.prestress_stage_force_tables().get(
                       "prestress_stage_force_table")))
    grouped2 = wc.group_tables(tabs2r)
    checks.append(("2D 预应力表分组正确",
                   "psc_tendon_table" in grouped2.get("钢束 / PSC", [])
                   and set(grouped2.get("7DOF / 预应力", [])) == {
                       "prestress_loss_table",
                       "prestress_stage_loss_table",
                       "prestress_stage_force_table"}))
    # 2D METHOD=TENDON 的真实 PSC 信息表：与筋力表同属「钢束 / PSC」，
    # 从 Solve2DResult 的同一取表口消费，不重算力学。
    b_psc2 = build_beam_bridge(span=20.0, n_spans=1, n_elem=2,
                               udl_kN=0.0, gravity=0.0)
    b_psc2.prestress_losses = {1: PrestressLoss2D(sigma_con=1395e6)}
    b_psc2.prestresses = [Prestress2D(
        id=1, elems=[1, 2], P=1.0e6, F=0.0, E1=0.0, E2=0.0,
        loss_ref=1, method="TENDON", Ap=1400e-6, Ep=1.95e11)]
    st_psc2 = psc2.analyze({1: {"N1": 9.5e5, "N2": 9.5e5},
                            2: {"N1": 9.6e5, "N2": 9.6e5}})
    r2p = Solve2DResult(
        tendon=st_psc2, tendon_psc=psc2.evaluate_psc(b_psc2, st_psc2))
    tabs2p = wc.collect_advanced_tables(r2p, b_psc2, is_3d=False)
    checks.append(("2D TENDON PSC 表进入工作台高级结果",
                   set(tabs2p) == {"psc_tendon_table", "tendon_psc_table"}
                   and tabs2p.get("tendon_psc_table")
                   == r2p.tendon_tables().get("tendon_psc_table")))
    checks.append(("2D TENDON PSC 表进入钢束 / PSC 分组",
                   {"psc_tendon_table", "tendon_psc_table"}
                   <= set(wc.group_tables(tabs2p).get("钢束 / PSC", []))))
    checks.append(("2D 默认结果不产生空表",
                   wc.collect_advanced_tables(
                       Solve2DResult(), b2, is_3d=False) == {}))
    r2bad = Solve2DResult(
        tendon={"status": "no_tendon_output"},
        prestress_loss={"status": "no_model"},
        prestress_stage_loss={"status": "stage_no_model"},
        prestress_stage_force={"status": "force_no_model"})
    checks.append(("2D 非成功状态不摆空表",
                   wc.collect_advanced_tables(r2bad, b2, is_3d=False) == {}))

    # 2D 控制点束线几何审计：与 report_2d 同口径，只在请求分项损失时出现。
    spec_g = _bridge()
    prof_g = TendonProfile(id=1, points=[
        TendonPoint(s=0.0, e=-0.2), TendonPoint(s=20.0, e=-0.2)])
    spec_g.prestresses = [Prestress2D(
        id=1, elems=[1], P=1.0e6, loss_ref=1,
        tendon_profile=prof_g.to_dict())]
    spec_g.prestress_losses = {
        1: PrestressLoss2D(sigma_con=1395e6, l=20.0, theta=0.0, x=20.0)}
    r2g = Solve2DResult(prestress_loss=loss2d.parse_loss_txt(
        "[PRESTRESSLOSS2D]\nNPRESTRESS=1 BASIS=2d_global\n"
        "P1 SIGMA_CON=1395000000 SL1=87790888.5885 SL2=117000000 "
        "SL3=40000000 SL4=45217391.3043 SL5=20645991.0476 "
        "SL6=108364004.044 SPE=1144991720.11 RATIO=0.820782595059\n"))
    tabs2g = wc.collect_advanced_tables(r2g, spec_g, is_3d=False)
    checks.append(("2D 控制点束线几何审计进工作台",
                   "prestress_loss_geometry_table" in tabs2g
                   and tabs2g["prestress_loss_geometry_table"]["rows"][0][-1]
                   == "一致（全长）"
                   and "prestress_loss_geometry_table"
                   in wc.group_tables(tabs2g).get("钢束 / PSC", [])))
    checks.append(("未请求 2D 分项损失时不附几何审计表",
                   "prestress_loss_geometry_table" not in
                   wc.collect_advanced_tables(
                       Solve2DResult(), spec_g, is_3d=False)))

    # ---- UI 接入文本守卫 ----
    app_txt = (ROOT / "app.py").read_text(encoding="utf-8")
    ui3_txt = (ROOT / "ui_3d.py").read_text(encoding="utf-8")
    if ui3_txt.startswith('"""兼容 shim：'):
        # B3c-3：根目录 shim → bridgestudio/{result,report,ui}/ 实现文件
        _target = ui3_txt.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            ui3_txt = _impl.read_text(encoding="utf-8")
    uw_txt = (ROOT / "ui_workbench.py").read_text(encoding="utf-8")
    if uw_txt.startswith('"""兼容 shim：'):
        # B3c-3：根目录 shim → bridgestudio/{result,report,ui}/ 实现文件
        _target = uw_txt.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            uw_txt = _impl.read_text(encoding="utf-8")
    md_txt = (ROOT / "model_doc.py").read_text(encoding="utf-8")
    checks.append(("data_editor 参数正确", "column_config=columns" in uw_txt
                   and "columns=columns" not in uw_txt))
    checks.append(("工作台车辆页含接触长度与积分阶数输入",
                   "wb_veh_contact_len" in uw_txt
                   and "wb_veh_contact_order" in uw_txt
                   and "wb_veh_lane" in uw_txt
                   and "contact_length_m" in uw_txt
                   and "contact_order" in uw_txt and "\"lane\"" in uw_txt))
    checks.append(("工作台支持多工况 JSON 编辑/追加/删除并保留其余工况",
                   "应用多工况 JSON" in uw_txt
                   and "wb_veh_append" in uw_txt
                   and "wb_veh_del" in uw_txt
                   and "wb_veh_cases_json_" in uw_txt
                   and "wc.parse_moving_load_cases" in uw_txt
                   and "updated[selected_idx] = candidate" in uw_txt
                   and "复制当前工况为新工况" in uw_txt
                   and "wb_veh_pick_" in uw_txt
                   and "SS_VEH_REV" in uw_txt
                   and "SS_VEH_PENDING" in uw_txt))
    checks.append(("工作台含多车道分组 JSON 入口与分组专业结果键",
                   "应用车道分组 JSON" in uw_txt
                   and "wb_veh_groups_json_" in uw_txt
                   and "parse_moving_load_groups" in uw_txt
                   and "vehicle_group_envelope_table" in wc.ADVANCED_TABLE_KEYS
                   and "vehicle_group_tracer_table" in wc.ADVANCED_TABLE_KEYS
                   and "vehicle_static_load_summary_table" in wc.ADVANCED_TABLE_KEYS
                   and "vehicle_static_load_table" in wc.ADVANCED_TABLE_KEYS
                   and "vehicle_group_envelope_table"
                   in dict(wc.TABLE_GROUPS)["车辆列阵"]
                   and "vehicle_group_tracer_table"
                   in dict(wc.TABLE_GROUPS)["车辆列阵"]
                   and "vehicle_static_load_summary_table"
                   in dict(wc.TABLE_GROUPS)["车辆列阵"]
                   and "vehicle_static_load_table"
                   in dict(wc.TABLE_GROUPS)["车辆列阵"]))
    checks.append(("app 渲染高级输入", "ui_workbench.render_inputs(doc)" in app_txt))
    checks.append(("app 应用高级配置", "wc.apply_config(doc, wb_cfg)" in app_txt))
    checks.append(("app 专业结果视图",
                   "ui_workbench.render_advanced_results(doc, _r2d, wb_cfg)" in app_txt))
    checks.append(("2D 预应力量表统一由结果视图展示不重复内联",
                   "for _t in _pst2.values():" not in app_txt
                   and "for _t in _pft2.values():" not in app_txt
                   and "for _t in _lt.values():" not in app_txt
                   and "明细表见下方「专业结果视图」" in app_txt))
    checks.append(("3D 接收配置", "def render(doc: ModelDoc, cfg:" in ui3_txt))
    checks.append(("3D 跳过重复表", "wc.ADVANCED_TABLE_KEYS" in ui3_txt))
    checks.append(("3D 专业结果视图",
                   "ui_workbench.render_advanced_results(doc, res, cfg)" in ui3_txt))
    checks.append(("工作台/界面接通 σl2(x) 沿程表",
                   "wb_solver_loss_profile" in uw_txt
                   and "l2_profile_table" in wc.ADVANCED_TABLE_KEYS
                   and "loss_profile_detail=" in app_txt
                   and "**_opts" in ui3_txt
                   and "_expected_opts = dict(wc.solve_options(cfg))" in ui3_txt))
    checks.append(("solve 接收图表开关", "diagram_tables: bool = False" in md_txt))
    checks.append(("solve 传给 3D", "diagram_tables=bool(diagram_tables)" in md_txt))
    checks.append(("solve 传给 2D", "diagram_tables=bool(diagram_tables)," in md_txt
                   and "loss_profile_detail=bool(loss_profile_detail)," in md_txt
                   and "crack_width=bool(crack_width_2d)," in md_txt
                   and "psc_secondary=bool(psc_secondary_2d))" in md_txt))
    from model_doc import ModelDoc
    from solve_2d import solve_2d
    from solver_3d import solve as solve_3d

    checks.append(("ModelDoc.solve 签名含开关",
                   "diagram_tables" in inspect.signature(ModelDoc.solve).parameters))
    checks.append(("solve_2d 签名含开关",
                   "diagram_tables" in inspect.signature(solve_2d).parameters))
    checks.append(("solver_3d.solve 签名含开关",
                   "diagram_tables" in inspect.signature(solve_3d).parameters))

    # ---- AppTest：多工况 JSON 导入后不截断、表单编辑保留其余工况 --------
    if importlib.util.find_spec("streamlit") is not None:
        from streamlit.testing.v1 import AppTest

        with tempfile.TemporaryDirectory(prefix="wb_veh_ui_") as td:
            smoke = Path(td) / "veh_smoke.py"
            smoke.write_text(
                "import sys\n"
                f"sys.path.insert(0, {str(ROOT)!r})\n"
                "import streamlit as st\n"
                "import ui_workbench as uw, workbench_config as wc\n"
                "if uw.SS_CONFIG not in st.session_state:\n"
                " cfg = wc.default_config()\n"
                " cfg['moving_load']['cases'] = [\n"
                "  {'name':'A','label':'E1_M1','axles':[{'load':100.0,"
                "'offset':0.0}],'direction':'FORWARD'},\n"
                "  {'name':'B','label':'D3_2','axles':[{'load':80.0,"
                "'offset':0.0}],'direction':'BACKWARD',"
                "'lane':2,'contact_length_m':0.5}]\n"
                " st.session_state[uw.SS_CONFIG] = cfg\n"
                "cfg = st.session_state[uw.SS_CONFIG]\n"
                "uw._tab_vehicle(cfg)\n"
                "uw._save(cfg)\n",
                encoding="utf-8")
            at = AppTest.from_file(str(smoke), default_timeout=60).run()
            ui_cases = at.session_state["workbench_config"]["moving_load"]["cases"]
            checks.append(("AppTest 多工况表单保留第 2 条并显示列表 JSON",
                           not at.exception
                           and [c["name"] for c in ui_cases] == ["A", "B"]
                           and ui_cases[1].get("lane") == 2
                           and len(at.text_area) == 2
                           and len(json.loads(at.text_area[0].value)) == 2
                           and any(t.key.startswith("wb_veh_groups_json_")
                                   for t in at.text_area)
                           and any(b.key.startswith("wb_veh_append_")
                                   for b in at.button)
                           and any(b.key.startswith("wb_veh_del_")
                                   for b in at.button)))
            at.text_input(key="wb_veh_name_0_0").set_value("A2").run()
            ui_cases = at.session_state["workbench_config"]["moving_load"]["cases"]
            checks.append(("AppTest 编辑第 1 条不覆盖其余工况",
                           [c["name"] for c in ui_cases] == ["A2", "B"]
                           and ui_cases[1]["contact_length_m"] == 0.5))
            at.selectbox(key="wb_veh_pick_0").select_index(1).run()
            at.text_input(key="wb_veh_name_0_1").set_value("B2").run()
            ui_cases = at.session_state["workbench_config"]["moving_load"]["cases"]
            checks.append(("AppTest 切换后编辑第 2 条、第 1 条保留",
                           [c["name"] for c in ui_cases] == ["A2", "B2"]
                           and ui_cases[1]["contact_length_m"] == 0.5
                           and ui_cases[1]["lane"] == 2))
            new_json = json.dumps([
                {"name": "C", "label": "E1_M1",
                 "axles": [{"load": 75.0, "offset": 0.0}],
                 "direction": "FORWARD"},
                {"name": "D", "label": "D3_2",
                 "axles": [{"load": 90.0, "offset": 0.0}],
                 "direction": "BACKWARD", "lane": 3,
                 "contact_length_m": 0.4},
            ], ensure_ascii=False)
            ta = next(t for t in at.text_area
                      if t.key.startswith("wb_veh_cases_json_"))
            ta.set_value(new_json).run()
            next(b for b in at.button
                 if b.key.startswith("wb_veh_json_apply_")).click().run()
            ui_cases = at.session_state["workbench_config"]["moving_load"]["cases"]
            checks.append(("AppTest 应用多工况 JSON 后完整替换为 C/D",
                           not at.exception
                           and [c["name"] for c in ui_cases] == ["C", "D"]
                           and ui_cases[1]["contact_length_m"] == 0.4
                           and ui_cases[1]["lane"] == 3
                           and any(t.key == "wb_veh_name_1_0"
                                   and t.value == "C" for t in at.text_input)))
            next(b for b in at.button
                 if b.key.startswith("wb_veh_append_1_")).click().run()
            ui_cases = at.session_state["workbench_config"]["moving_load"]["cases"]
            checks.append(("AppTest 复制当前工况自动生成唯一名称并选中新项",
                           not at.exception
                           and [c["name"] for c in ui_cases]
                           == ["C", "D", "C_copy"]
                           and any(t.key == "wb_veh_name_2_2"
                                   and t.value == "C_copy"
                                   for t in at.text_input)))

    failed = [n for n, ok in checks if not ok]
    for name in failed:
        print(f"FAIL {name}")
    print(f"PASS verify_workbench_ui: {len(checks) - len(failed)}/{len(checks)}")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
