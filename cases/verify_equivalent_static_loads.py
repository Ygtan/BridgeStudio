#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""等效静力节点荷载统一导出、静力回代与 Midas 单工况守卫。

离线部分验证数据契约/校验/负例/JSON/Midas 往返/回代模型清理与 UI 接线；
本机存在 FEM-Eigen 内核时追加真实 2D/3D 静力回代对照。无内核时明确 SKIP，
不拿合成结果冒充真跑。
"""
from __future__ import annotations

import copy
import json
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from console_utf8 import setup_console  # noqa: E402

setup_console()

import equivalent_static_loads as esl  # noqa: E402
import export_2d_formats as ef2  # noqa: E402
import mct_io  # noqa: E402
from bridge_spec import InfluenceDef, build_beam_bridge  # noqa: E402
from grillage_3d import build_box_grillage_3d  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def raises(fn, exc=Exception, contains: str = "") -> bool:
    try:
        fn()
    except exc as err:
        return (contains in str(err)) if contains else True
    return False


def close(a: float, b: float, rel: float = 1e-6, abs_tol: float = 1e-15) -> bool:
    return abs(float(a) - float(b)) <= max(abs_tol, rel * max(abs(float(a)), abs(float(b))))


def _moving_2d():
    return {
        "status": "ok",
        "cases": [
            {
                "name": "A", "label": "1", "lane": 2, "direction": "FORWARD",
                "axles": 2,
                "equivalent_static_loads": {
                    "max": {
                        "status": "ok", "case": "A", "dof": 2,
                        "head_s_m": 1.5, "axles": 2,
                        "total_wheel_load_N": 200.0, "assigned_load_N": 200.0,
                        "outside_load_N": 0.0, "nodes_loaded": 2,
                        "loads": [[2, 2, 100.0], [3, 2, 100.0]],
                        "control_response_N": 12.5,
                        "contact_patch": {"active": True, "length_m": 0.5,
                                          "order": 3, "samples_per_axle": 3},
                    },
                    "min": {
                        "status": "ok", "case": "A", "dof": 2,
                        "head_s_m": 0.0, "axles": 2,
                        "total_wheel_load_N": 200.0, "assigned_load_N": 0.0,
                        "outside_load_N": 200.0, "nodes_loaded": 0,
                        "loads": [], "control_response_N": 0.0,
                    },
                },
            },
            {
                "name": "BAD", "label": "1", "lane": 1,
                "direction": "FORWARD", "axles": 1,
                "equivalent_static_loads": {
                    "max": {"status": "error", "error": "非法车道"},
                },
            },
        ],
        "groups": [
            {
                "name": "SYNC", "label": "1", "mode": "synchronous_convoy",
                "direction": "FORWARD", "lanes": [{"lane": 1}, {"lane": 2}],
                "equivalent_static_loads": {
                    "max": {
                        "status": "ok", "case": "SYNC", "lane_group": "1+2",
                        "head_s_m": 2.0, "dof": 2, "axles": 2,
                        "total_wheel_load_N": 200.0, "assigned_load_N": 200.0,
                        "outside_load_N": 0.0, "nodes_loaded": 2,
                        "loads": [[2, 2, 60.0], [3, 2, 140.0]],
                        "control_response_N": 30.0,
                    },
                },
            },
            {
                "name": "IND", "label": "1",
                "mode": "independent_longitudinal_lanes",
                "lanes": [{"lane": 1}, {"lane": 2}],
            },
        ],
    }


def _surface_3d():
    return {
        "status": "ok",
        "targets": [
            {
                "node": 24, "dof": 3, "label": "T1:3",
                "results": [
                    {
                        "case": "CAR", "kind": "single_vehicle", "status": "ok",
                        "equivalent_static_loads": {
                            "max": {
                                "status": "ok", "case": "CAR",
                                "direction": "FORWARD", "head_x_m": 15.0,
                                "head_y_m": 1.5, "dof": 3, "axles": 2,
                                "total_wheel_load_N": 200e3,
                                "assigned_load_N": 200e3, "outside_load_N": 0.0,
                                "nodes_loaded": 4,
                                "loads": [[23, 3, 50e3], [24, 3, 50e3],
                                          [33, 3, 50e3], [34, 3, 50e3]],
                                "control_response_N": 2.9e-5,
                                "contact_patch": {"active": True,
                                                  "length_m": 0.2,
                                                  "width_m": 0.4, "order": 3},
                                "grid": {"x": [10.0, 15.0], "y": [0.0, 1.5]},
                            },
                            "min": {"status": "error", "error": "跳过"},
                        },
                    },
                    {"case": "IND", "kind": "independent_lanes", "status": "ok"},
                ],
            },
            {
                "node": 34, "dof": 3, "label": "T2:3",
                "results": [{
                    "case": "CAR", "kind": "single_vehicle", "status": "ok",
                    "equivalent_static_loads": {
                        "max": {
                            "status": "ok", "case": "CAR",
                            "direction": "FORWARD", "head_x_m": 10.0,
                            "head_y_m": 1.5, "dof": 3, "axles": 2,
                            "total_wheel_load_N": 200e3,
                            "assigned_load_N": 200e3, "outside_load_N": 0.0,
                            "nodes_loaded": 4,
                            "loads": [[22, 3, 50e3], [23, 3, 50e3],
                                      [32, 3, 50e3], [33, 3, 50e3]],
                            "control_response_N": -1.2e-5,
                        },
                    },
                }],
            },
        ],
    }


def offline_checks() -> None:
    print("[1] 2D/3D 结果收集与文档契约")
    m2 = _moving_2d()
    doc2 = esl.from_moving_2d(m2, title="合成2D", dat_path="m2.dat",
                              result_fingerprint="fp2")
    sets2 = doc2["sets"]
    check("2D 只收集 status=ok 单车/同步组，独立纵向组与失败项排除",
          doc2["dimension"] == "2d" and doc2["status"] == "ok"
          and len(sets2) == 3
          and [x["load_case"] for x in sets2]
          == ["ESL2D_001_MAX", "ESL2D_002_MIN", "ESL2D_003_MAX"]
          and sets2[0]["lane"] == 2 and sets2[1]["loads"] == []
          and sets2[1]["outside_load_N"] == 200.0
          and sets2[2]["lane_group"] == "1+2"
          and sets2[2]["mode"] == "synchronous_convoy"
          and close(sets2[2]["control_response_N"], 30.0)
          and esl.validate_document(doc2) == [],
          str(esl.validate_document(doc2)))

    sv3 = _surface_3d()
    doc3 = esl.from_surface_3d(sv3, title="合成3D", dat_path="m3.dat",
                               result_fingerprint="fp3")
    sets3 = doc3["sets"]
    check("3D 按响应目标分别成组并保留目标、轴位、接触面与网格元数据",
          doc3["dimension"] == "3d" and len(sets3) == 2
          and [x["load_case"] for x in sets3]
          == ["ESL3D_001_MAX", "ESL3D_002_MAX"]
          and sets3[0]["target"] == {"label": "T1:3", "node": 24, "dof": 3}
          and sets3[1]["target"]["node"] == 34
          and close(sets3[0]["head_x_m"], 15.0)
          and sets3[0]["contact_patch"]["order"] == 3
          and sets3[0]["surface_grid"]["x"] == [10.0, 15.0]
          and close(sets3[1]["control_response_N"], -1.2e-5)
          and esl.validate_document(doc3) == [],
          str(esl.validate_document(doc3)))

    print("[2] from_result 分派与非法输入拒绝")
    r2 = SimpleNamespace(moving_load=m2, surface_vehicle={}, dat_path="m2.dat",
                         title="R2", fingerprint="fp2")
    r3 = SimpleNamespace(moving_load={}, surface_vehicle=sv3, dat_path="m3.dat",
                         title="R3", fingerprint="fp3")
    check("from_result 自动分派 2D/3D 并写入血缘指纹",
          esl.from_result(r2)["dimension"] == "2d"
          and esl.from_result(r2)["source"]["result_fingerprint"] == "fp2"
          and esl.from_result(r3)["dimension"] == "3d"
          and esl.from_result(r3)["source"]["result_fingerprint"] == "fp3")
    check("空结果、歧义结果与只剩独立组均显式拒绝",
          raises(lambda: esl.from_result(SimpleNamespace(moving_load={})), ValueError,
                 "没有已算出")
          and raises(lambda: esl.from_result(SimpleNamespace(
              moving_load=m2, surface_vehicle=sv3)), ValueError, "同时含")
          and raises(lambda: esl.from_result(SimpleNamespace(moving_load={
              "status": "skipped", "detail": "缺影响线"})), ValueError, "缺影响线")
          and raises(lambda: esl.from_result(SimpleNamespace(surface_vehicle={
              "status": "ok", "targets": [{"label": "T", "results": [
                  {"status": "ok", "kind": "independent_lanes"}]}]})), ValueError,
              "status=ok"))

    print("[3] 校验负例、选择器与 JSON 往返")
    bad = copy.deepcopy(doc2)
    bad["sets"][0]["loads"][0]["value_N"] = float("nan")
    bad["sets"][1]["load_case"] = bad["sets"][0]["load_case"]
    bad["sets"][2]["loads"].append({"node": 2, "dof": 2, "value_N": 1.0})
    bad["sets"][2]["outside_load_N"] = -5.0
    errs = esl.validate_document(bad)
    check("NaN、重复工况、重复节点/DOF、负面外荷载均报错",
          any("有限数值" in e for e in errs)
          and any("重复的 load_case" in e for e in errs)
          and any("重复的 (node,dof)" in e for e in errs)
          and any("不能为负" in e for e in errs)
          and raises(lambda: esl.to_json_text(bad), ValueError))
    bad2 = copy.deepcopy(doc2)
    bad2["sets"][0]["assigned_load_N"] = 150.0
    bad2["sets"][0]["total_wheel_load_N"] = 200.0
    bad2["sets"][0]["dof"] = 4
    bad2["sets"][0]["loads"][0]["node"] = 99
    errs2 = esl.validate_document(bad2, model=build_beam_bridge(
        span=10.0, n_elem=4, gravity=0.0))
    check("汇总不平衡、2D DOF 越界、模型缺节点均报错",
          any("assigned_load_N" in e for e in errs2)
          and any("超出 2d" in e for e in errs2)
          and any("不存在的节点" in e for e in errs2))
    check("select_set 支持 id/load_case/index 且拒绝冲突与越界",
          esl.select_set(doc2, set_id="ESL2D-002")["control_side"] == "min"
          and esl.select_set(doc2, load_case="ESL2D_003_MAX")["case"] == "SYNC"
          and esl.select_set(doc2, index=1)["id"] == "ESL2D-002"
          and raises(lambda: esl.select_set(doc2, set_id="ESL2D-001", index=0),
                     ValueError, "只能指定一个")
          and raises(lambda: esl.select_set(doc2, set_id="NOPE"), ValueError)
          and raises(lambda: esl.select_set(doc2, index=8), ValueError, "越界"))
    with tempfile.TemporaryDirectory(prefix="bs_esl_json_") as td:
        p = Path(td) / "loads.json"
        info = esl.write_json(doc3, p)
        raw = p.read_text(encoding="utf-8")
        back = esl.read_json(p)
        check("JSON 写入/回读逐值保持且带末尾换行",
              info["n_sets"] == 2 and raw.endswith("\n")
              and back == json.loads(json.dumps(doc3, ensure_ascii=False))
              and esl.validate_document(back) == [])

    print("[4] 纯静力回代模型：零污染、清理作用与 Midas 导出")
    spec2 = build_beam_bridge(span=10.0, n_elem=4, udl_kN=5.0,
                              gravity=-9.81, lane=True)
    spec2.influences = [InfluenceDef(id=1, kind="DISP", node=3, dof=2)]
    dat0_2 = spec2.to_dat()
    rep2 = esl.replay_model_2d(spec2, sets2[0])
    check("2D 回代副本清空恒载/阶段/车道影响线并只保留目标节点力",
          spec2.to_dat() == dat0_2 and rep2 is not spec2
          and rep2.gravity == 0.0 and rep2.elem_loads == []
          and rep2.self_weights == [] and rep2.stages == []
          and rep2.lanes == [] and rep2.influences == []
          and rep2.analysis == "LINEAR"
          and [(x.node, x.dof, x.value) for x in rep2.nodal_loads]
          == [(2, 2, 100.0), (3, 2, 100.0)]
          and "*CLOAD" in rep2.to_dat()
          and "*ELEMENT_LOAD" not in rep2.to_dat()
          and "*LANE_LOAD" not in rep2.to_dat())
    check("2D 全部轮载在车道外（无节点荷载）时拒绝回代与导出",
          raises(lambda: esl.replay_model_2d(spec2, sets2[1]), ValueError,
                 "没有分配到任何节点荷载") and
          raises(lambda: esl.export_midas_2d(spec2, sets2[1],
                                             Path(tempfile.gettempdir()) / "no.mct"),
                 ValueError))

    m3 = build_box_grillage_3d(spans=(10.0, 10.0, 10.0), B=12.0, n_lines=5,
                               panel=5.0, q_deck=10e3, staged=True)
    dat0_3 = m3.to_dat()
    rep3 = esl.replay_model_3d(m3, sets3[0])
    all_ids = sorted(e.id for e in m3.elements)
    check("3D 回代副本为全激活单阶段、双写顶层荷载并清空非目标作用",
          m3.to_dat() == dat0_3 and rep3 is not m3
          and len(rep3.stages) == 1 and rep3.stages[0].id == 1
          and sorted(rep3.stages[0].activate) == all_ids
          and len(rep3.stages[0].loads) == 4
          and [(x.node, x.dof, x.value) for x in rep3.stages[0].loads]
          == [(23, 3, 50e3), (24, 3, 50e3), (33, 3, 50e3), (34, 3, 50e3)]
          and [(x.node, x.dof, x.value) for x in rep3.loads]
          == [(23, 3, 50e3), (24, 3, 50e3), (33, 3, 50e3), (34, 3, 50e3)]
          and rep3.gravity == (0.0, 0.0, 0.0) and rep3.elem_loads == []
          and rep3.self_weights == [] and rep3.lanes == []
          and rep3.influences == [] and rep3.lane_surface is None
          and rep3.surface_vehicle_cases == []
          and "*LANE_3D" not in rep3.to_dat()
          and "*SELFWEIGHT" not in rep3.to_dat())
    cable_guard = m3.model_copy(update={"cable_bridge": object()})
    check("3D 索承模型不静默降级为线性回代",
          raises(lambda: esl.replay_model_3d(cable_guard, sets3[0]), ValueError,
                 "索承/成桥态模型"))

    with tempfile.TemporaryDirectory(prefix="bs_esl_mct_") as td:
        td = Path(td)
        p2 = td / "case2.mct"
        info2 = esl.export_midas_2d(spec2, sets2[0], p2)
        txt2 = p2.read_text(encoding="utf-8")
        imp2 = ef2.read_mct_2d_text(txt2)
        got2 = sorted((x.node, x.dof, round(x.value, 9))
                      for x in (imp2.spec.nodal_loads if imp2.spec else []))
        check("2D Midas 单工况导出含 STLDCASE/USE-STLD/CONLOAD 且可回读",
              info2["load_case"] == "ESL2D_001_MAX" and imp2.spec is not None
              and not imp2.errors
              and f"ESL2D_001_MAX, D, BridgeStudio 等效静力节点荷载 {sets2[0]['id']}" in txt2
              and "*USE-STLD, ESL2D_001_MAX" in txt2
              and "*CONLOAD" in txt2
              and got2 == [(2, 2, 100.0), (3, 2, 100.0)]
              and any("等效静力节点荷载单工况" in w for w in info2["warnings"]),
              str(got2))
        p3 = td / "case3.mct"
        info3 = esl.export_midas_3d(m3, sets3[0], p3)
        txt3 = p3.read_text(encoding="utf-8")
        imp3 = mct_io.read_mct_file(p3)
        got3 = sorted((x.node, x.dof, round(x.value, 9)) for x in imp3.model.loads)
        check("3D Midas 单工况导出与回读荷载一致且不污染原模型",
              info3["load_case"] == "ESL3D_001_MAX" and imp3.ok and not imp3.errors
              and "ESL3D_001_MAX, D, BridgeStudio 导出的荷载工况" in txt3
              and "*CONLOAD" in txt3 and "*SELFWEIGHT" not in txt3
              and got3 == [(23, 3, 50000.0), (24, 3, 50000.0),
                           (33, 3, 50000.0), (34, 3, 50000.0)]
              and m3.to_dat() == dat0_3
              and any("等效静力节点荷载单工况" in w for w in info3["warnings"]),
              str(got3))
        fd = spec2.model_copy(deep=True)
        fd.lanes = []; fd.influences = []; fd.elem_loads = []; fd.stages = []
        from bridge_spec import NodalLoadDef
        fd.nodal_loads = [NodalLoadDef(node=2, dof=2, value=-100.0)]
        plane, _ = ef2.to_plane(fd)
        p_def = td / "default.mct"
        ef2.write_midas_2d(plane, p_def)
        check("默认 write_midas_2d 仍写出 DL 与既有工况说明", "DL, D, 2D 平面刚架导出的荷载工况" in p_def.read_text(encoding="utf-8"))
        out_set = copy.deepcopy(sets2[0])
        out_set["outside_load_N"] = 25.0
        out_set["total_wheel_load_N"] = 225.0
        p_out = td / "out.mct"
        inf_out = esl.export_midas_2d(spec2, out_set, p_out)
        check("面外轮载在 Midas 导出声明且非法工况名被拒绝",
              any("25" in w and "之外" in w for w in inf_out["warnings"])
              and raises(lambda: esl.export_midas_2d(
                  spec2, out_set, td / "bad.mct", load_case="1 bad"), ValueError,
                  "非法"))

    print("[5] 响应对照器与工作台接线")
    spec_chk = build_beam_bridge(span=10.0, n_elem=4, gravity=0.0)
    spec_chk.influences = [InfluenceDef(id=1, kind="DISP", node=3, dof=2),
                          InfluenceDef(id=2, kind="FORCE", elem=2, component="M", end=1)]
    fake_solve = SimpleNamespace(
        final_disp={(3, 2): 12.5},
        final_beam={(2, "i"): {"N": 0.0, "My": -30.0, "Vz": 0.0}})
    c1 = esl.backcheck_response_2d(spec_chk, sets2[0], fake_solve)
    sync_copy = copy.deepcopy(sets2[2])
    sync_copy["label"] = "1"
    sync_copy["control_response_N"] = 12.5
    c2 = esl.backcheck_response_2d(spec_chk, sync_copy, fake_solve)
    force_set = copy.deepcopy(sets2[0])
    force_set.update({"id": "ESL2D-F", "load_case": "ESL2D_F",
                      "label": "2", "control_response_N": -30.0})
    c3 = esl.backcheck_response_2d(spec_chk, force_set, fake_solve)
    wrong = copy.deepcopy(sets2[0])
    wrong["control_response_N"] = 99.0
    c4 = esl.backcheck_response_2d(spec_chk, wrong, fake_solve)
    c5 = esl.backcheck_response_3d(sets3[0], SimpleNamespace(
        final_disp={(24, 3): 2.9e-5}, disp={}))
    c6 = esl.backcheck_response_3d(sets3[0], SimpleNamespace(
        final_disp={(24, 3): 1.0}, disp={}))
    check("2D DISP/FORCE 与 3D 目标回代对照器正确判定通过/不匹配",
          c1["passed"] and c2["passed"] and c3["passed"]
          and c4["status"] == "mismatch" and not c4["passed"]
          and c5["passed"] and c6["status"] == "mismatch"
          and raises(lambda: esl.backcheck_response_3d({}, fake_solve), ValueError))
    uw_txt = (ROOT / "ui_workbench.py").read_text(encoding="utf-8")
    if uw_txt.startswith('"""兼容 shim：'):
        # B3c-3：根目录 shim → bridgestudio/{result,report,ui}/ 实现文件
        _target = uw_txt.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            uw_txt = _impl.read_text(encoding="utf-8")
    check("工作台专业结果视图提供 JSON 与单组 Midas 静力工况下载入口",
          "import equivalent_static_loads as _esl" in uw_txt
          and "_esl.from_result(res" in uw_txt
          and "下载全部节点荷载 (.json)" in uw_txt
          and "_esl.export_midas_2d" in uw_txt
          and "_esl.export_midas_3d" in uw_txt
          and "wb_esl_mct_" in uw_txt)


def real_fem_checks() -> None:
    from solve_2d import solve_2d, solve_2d_available
    if solve_2d_available():
        print("[6] 真实 FEM-Eigen 2D 静力回代")
        import vehicle_load_2d as vl

        spec = build_beam_bridge(span=10.0, n_elem=4, gravity=0.0, lane=True)
        spec.influences = [
            InfluenceDef(id=1, kind="DISP", node=3, dof=2),
            InfluenceDef(id=2, kind="FORCE", elem=2, component="M", end=1),
        ]
        spec.moving_load_cases = [
            vl.MovingLoadCase2D(name="A", label="1", step_m=0.5,
                                axles=[vl.Axle2D(load=1000.0)]),
            vl.MovingLoadCase2D(name="B", label="2", step_m=0.5,
                                axles=[vl.Axle2D(load=1000.0)]),
        ]
        with tempfile.TemporaryDirectory(prefix="bs_esl_real2d_") as td:
            td = Path(td)
            res = solve_2d(spec, out_dir=td, dat_name="esl2d.dat")
            doc = esl.from_result(res)
            check("真实 2D 结果收集 4 组且通过文档+模型校验",
                  len(doc["sets"]) == 4
                  and res.to_dict().get("n_equivalent_static_load_sets") == 4
                  and esl.validate_document(doc, model=spec) == [],
                  str(esl.validate_document(doc, model=spec)))
            disp_set = next(x for x in doc["sets"]
                            if x["label"] == "1" and x["control_side"] == "max")
            rep = esl.replay_model_2d(spec, disp_set)
            rr = solve_2d(rep, out_dir=td, dat_name="esl2d_replay_d.dat")
            chk = esl.backcheck_response_2d(spec, disp_set, rr)
            check("真实 2D 回代位移=影响线扫描峰值（DISP 目标）",
                  chk["status"] == "ok" and chk["passed"]
                  and close(chk["actual"], chk["expected"], 1e-6, 1e-15),
                  f"actual={chk.get('actual')} expected={chk.get('expected')}")
            force_set = next(x for x in doc["sets"]
                             if x["label"] == "2" and x["control_side"] == "min")
            rep_f = esl.replay_model_2d(spec, force_set)
            rr_f = solve_2d(rep_f, out_dir=td, dat_name="esl2d_replay_f.dat")
            chk_f = esl.backcheck_response_2d(spec, force_set, rr_f)
            check("真实 2D 回代梁端弯矩=影响线扫描极值（FORCE 目标）",
                  chk_f["status"] == "ok" and chk_f["passed"]
                  and close(chk_f["actual"], -1875.0, 1e-6, 1e-9),
                  f"actual={chk_f.get('actual')} expected={chk_f.get('expected')}")
    else:
        print("  SKIP 真实 2D 静力回代：example_stage/example_influence 不可用")

    from fem_eigen_3d import fem_eigen_3d_available
    if fem_eigen_3d_available():
        print("[7] 真实 FEM-Eigen 3D 静力回代")
        import solver_3d
        from influence_surface_2d import SurfaceAxle, SurfaceVehicleCase
        from model_spec_3d import Influence3D, LaneSurface3D

        model = build_box_grillage_3d(
            spans=(10.0, 10.0, 10.0), B=12.0, n_lines=5, panel=5.0,
            q_deck=0.0, staged=False)
        xline = sorted((n for n in model.nodes if abs(n.y) < 1e-9),
                       key=lambda n: n.x)
        yline = sorted((n for n in model.nodes if abs(n.x) < 1e-9),
                       key=lambda n: n.y)
        target = xline[len(xline) // 2]
        model.lane_surface = LaneSurface3D(
            x_nodes=[n.id for n in xline], y_nodes=[n.id for n in yline],
            q=0.0, p=0.0, dof=3, impact=1.0)
        model.influences = [Influence3D(node=target.id, dof=3)]
        model.surface_vehicle_cases = [SurfaceVehicleCase(
            name="CAR",
            axles=[SurfaceAxle(load_N=100e3, dx_m=0.0, dy_m=-0.9),
                   SurfaceAxle(load_N=100e3, dx_m=0.0, dy_m=0.9)],
            step_x_m=1.0, step_y_m=1.0, scan_y=False, y_fixed_m=1.5,
            direction="FORWARD")]
        with tempfile.TemporaryDirectory(prefix="bs_esl_real3d_") as td:
            td = Path(td)
            res = solver_3d.solve(model, out_dir=td, dat_name="esl3d.dat")
            doc = esl.from_result(res)
            chk0 = esl.validate_document(doc, model=model)
            check("真实 3D 结果收集静力组且通过文档+模型校验",
                  len(doc["sets"]) == 2 and doc["dimension"] == "3d"
                  and chk0 == [], str(chk0))
            max_set = next(x for x in doc["sets"] if x["control_side"] == "max")
            rep = esl.replay_model_3d(model, max_set)
            # replay 双写顶层 loads（供 Midas 单工况导出）；solve 前清顶层
            # ——数据已在 Stage3D.loads，内核显式拒绝顶层荷载与阶段混用。
            rep.loads = []
            rr = solver_3d.solve(rep, out_dir=td, dat_name="esl3d_replay.dat")
            chk = esl.backcheck_response_3d(max_set, rr)
            scan = res.surface_vehicle["targets"][0]["results"][0]["effects"]["max_N"]
            check("真实 3D 回代节点位移=影响面扫描峰值且原模型未改动",
                  chk["status"] == "ok" and chk["passed"]
                  and close(chk["actual"], scan, 1e-6, 1e-12)
                  and len(model.surface_vehicle_cases) == 1
                  and model.lane_surface is not None
                  and len(model.stages) == 1,
                  f"actual={chk.get('actual')} expected={chk.get('expected')}")
            p = td / "real3d.mct"
            info = esl.export_midas_3d(model, max_set, p)
            imp = mct_io.read_mct_file(p)
            check("真实 3D 模型单组 MCT 导出/回读无错误且荷载数一致",
                  info["load_case"] == max_set["load_case"] and imp.ok
                  and len(imp.model.loads) == len(max_set["loads"]),
                  f"{len(imp.model.loads)}/{len(max_set['loads'])}")
    else:
        print("  SKIP 真实 3D 静力回代：example_3d_grillage.exe 不可用")


def main() -> int:
    print("等效静力节点荷载：统一导出、静力回代与 Midas 单工况守卫")
    offline_checks()
    real_fem_checks()
    bad = [name for name, ok, _ in CHECKS if not ok]
    print(f"\n汇总: {len(CHECKS) - len(bad)}/{len(CHECKS)} 通过"
          + (f"；失败: {bad}" if bad else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
