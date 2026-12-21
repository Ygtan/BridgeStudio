#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""3D 梁格/ModelDoc 阶段龄期徐变与 JTG 收缩前处理入口守卫（无内核离线）。"""
from __future__ import annotations

import copy
import json
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from console_utf8 import setup_console  # noqa: E402

setup_console()

from grillage_3d import build_box_grillage_3d, parse_age_creep_params_3d  # noqa: E402
from model_doc import ModelDoc  # noqa: E402
from result_3d import stage_time_effect_note  # noqa: E402
import action_combinations_3d as A3  # noqa: E402
from load_combination import CombinationRule  # noqa: E402
from model_spec_3d import NodalLoad3D  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  [{detail}]" if detail else ""))


def raises(fn, needle: str = "") -> bool:
    try:
        fn()
    except (ValueError, TypeError) as exc:
        return needle in str(exc)
    return False


JTG = {"mode": "JTG", "creep_rh": 55.0, "creep_h": 200.0,
       "creep_fcm": 40.0, "creep_t0": 7.0, "shrinkage_ts": 7.0}
PHI0 = {"mode": "PHI0", "creep_phi0": 2.0, "creep_t0": 7.0,
        "creep_beta_h": 700.0, "creep_power": 0.3}


def group_offline() -> None:
    print("[1] 建造器默认零污染与龄期参数严格解析")
    base_kwargs = dict(spans=(10.0, 10.0, 10.0), B=12.0, n_lines=5,
                       panel=5.0, q_deck=10e3, staged=True, lane_code="")
    m0 = build_box_grillage_3d(**base_kwargs)
    dat0 = m0.to_dat()
    m0_explicit = build_box_grillage_3d(
        **base_kwargs, creep_phi=0.0, creep_chi=0.8,
        shrinkage_ecs=0.0, age_creep=None)
    check("3D 梁格默认时变全零且显式零参数不改变 .dat",
          m0_explicit.to_dat() == dat0
          and "*CREEP" not in dat0 and "*SHRINKAGE" not in dat0
          and "TIME=" not in dat0
          and m0.creep_phi == 0.0 and m0.creep_chi == 0.8
          and m0.shrinkage_ecs == 0.0 and m0.creep_phi0 == 0.0,
          f"bytes={len(dat0)}")

    empty = parse_age_creep_params_3d(None)
    phi = parse_age_creep_params_3d(json.dumps({"mode": "phi0",
                                                "creep_phi0": 2.0}))
    jtg = parse_age_creep_params_3d(JTG)
    parse_bad = [
        raises(lambda: parse_age_creep_params_3d("{bad"), "JSON"),
        raises(lambda: parse_age_creep_params_3d({"mode": "BAD"}), "mode"),
        raises(lambda: parse_age_creep_params_3d(
            {"mode": "PHI0", "creep_phi0": 0.0}), "大于 0"),
        raises(lambda: parse_age_creep_params_3d(
            {"mode": "PHI0", "creep_phi0": 2.0, "creep_rh": 55.0}), "不允许"),
        raises(lambda: parse_age_creep_params_3d(
            {"mode": "JTG", "creep_rh": 55.0, "creep_h": 200.0}), "creep_fcm"),
        raises(lambda: parse_age_creep_params_3d(
            {"mode": "JTG", **JTG, "x": 1}), "不允许"),
    ]
    check("3D 龄期 JSON 解析 PHI0/JTG 默认值与非法字段拒绝",
          empty["mode"] == "" and phi["mode"] == "PHI0"
          and phi["creep_phi0"] == 2.0 and phi["creep_beta_h"] == 700.0
          and phi["creep_power"] == 0.3
          and jtg["mode"] == "JTG" and jtg["creep_rh"] == 55.0
          and jtg["creep_h"] == 200.0 and jtg["creep_fcm"] == 40.0
          and all(parse_bad),
          str(parse_bad))

    ms = build_box_grillage_3d(**base_kwargs, creep_phi=0.3,
                               creep_chi=0.7, shrinkage_ecs=1.0e-4)
    dstat = ms.to_dat()
    check("3D 梁格静态 creep_phi/creep_chi/shrinkage_ecs 写段",
          ms.creep_phi == 0.3 and ms.creep_chi == 0.7
          and ms.shrinkage_ecs == 1.0e-4
          and "*CREEP PHI=" in dstat and "CHI=0.7" in dstat
          and "*SHRINKAGE ECS=" in dstat)

    print("\n[2] 3D 梁格建造器接纳龄期曲线并拒绝非法阶段时间")
    ma = build_box_grillage_3d(**base_kwargs, age_creep=PHI0,
                               stage_times_days=(7.0, 30.0, 100.0))
    da = ma.to_dat()
    eff_a = A3._validate_base_spec(ma).get("base_time_effects") or {}
    check("3D 梁格解析 PHI0 曲线 + 三阶段 TIME 写入并由组合层接纳",
          ma.creep_phi0 == 2.0 and ma.creep_t0 == 7.0
          and ma.creep_beta_h == 700.0 and ma.creep_power == 0.3
          and [s.time for s in ma.stages] == [7.0, 30.0, 100.0]
          and "*CREEP PHI0=2" in da and "BETAH=700" in da
          and "POWER=0.3" in da and da.count("TIME=") == 3
          and eff_a.get("age_curve") is True
          and eff_a.get("stage_times") == [7.0, 30.0, 100.0],
          str(eff_a))

    mj = build_box_grillage_3d(**base_kwargs, age_creep=JTG,
                               stage_times_days=(7.0, 30.0, 100.0))
    dj = mj.to_dat()
    eff_j = A3._validate_base_spec(mj).get("base_time_effects") or {}
    check("3D 梁格 JTG RH/FCM/TS 曲线 + 三阶段 TIME 写入并由组合层接纳",
          mj.creep_rh == 55.0 and mj.creep_h == 200.0
          and mj.creep_fcm == 40.0 and mj.shrinkage_ts == 7.0
          and all(x in dj for x in ("RH=55", "H=200", "FCM=40", "TS=7"))
          and dj.count("TIME=") == 3
          and eff_j.get("jtg_curve") is True and eff_j.get("creep") is True
          and eff_j.get("shrinkage") is True,
          str(eff_j))

    bad_builder = [
        raises(lambda: build_box_grillage_3d(
            **base_kwargs, age_creep=PHI0), "stage_times_days"),
        raises(lambda: build_box_grillage_3d(
            **{**base_kwargs, "staged": False}, age_creep=PHI0), "staged=True"),
        raises(lambda: build_box_grillage_3d(
            **base_kwargs, age_creep={**JTG, "creep_h": 0.0},
            stage_times_days=(7.0, 30.0, 100.0)), "creep_h>0"),
        raises(lambda: build_box_grillage_3d(
            **base_kwargs, age_creep=PHI0,
            stage_times_days=(7.0, 0.0, 100.0)), "TIME 必须 >0"),
        raises(lambda: build_box_grillage_3d(
            **base_kwargs, age_creep=PHI0,
            stage_times_days=(7.0, 100.0, 30.0)), "不能倒退"),
        raises(lambda: build_box_grillage_3d(
            **base_kwargs, stage_tension_kN=1000.0,
            stage_times_days=(7.0, 30.0, 100.0),
            stage_lifecycle=[{"stage": 4, "release": [[1, 1]]}],
            age_creep=PHI0), "每个施工阶段 TIME 必须 >0"),
        raises(lambda: build_box_grillage_3d(
            **base_kwargs, creep_phi=-0.1), "非负"),
    ]
    check("3D 梁格拒绝缺/零/倒退/生命周期缺 TIME、JTG 缺厚度与负系数",
          all(bad_builder), str(bad_builder))

    print("\n[3] ModelDoc 控件、工程 JSON 往返与阶段说明")
    doc0 = ModelDoc("grillage3d")
    keys = [f["key"] for row in doc0.param_rows() for f in row]
    d0 = doc0.build().model.to_dat()
    check("ModelDoc grillage3d 默认零污染且新增控件全部可达",
          not doc0.validate()
          and "*CREEP" not in d0 and "TIME=" not in d0
          and {"creep_phi", "creep_chi", "shrinkage_ecs",
               "age_creep_json", "stage_time_days"} <= set(keys),
          str(keys[-12:]))

    doc = ModelDoc("grillage3d")
    doc.params.update({
        "lane": False, "creep_phi": 0.25, "creep_chi": 0.7,
        "shrinkage_ecs": 1.0e-4, "stage_time_days": "7,30,100",
        "age_creep_json": json.dumps(JTG, ensure_ascii=False),
    })
    errs = doc.validate()
    built = doc.build().model
    check("ModelDoc 填写静态参数 + JTG 龄期 JSON + TIME 可构建",
          not errs and built.creep_phi == 0.25 and built.creep_chi == 0.7
          and built.shrinkage_ecs == 1.0e-4 and built.creep_rh == 55.0
          and built.creep_h == 200.0 and built.creep_fcm == 40.0
          and built.shrinkage_ts == 7.0
          and [s.time for s in built.stages] == [7.0, 30.0, 100.0],
          "；".join(errs))

    payload = json.loads(json.dumps(doc.to_dict(), ensure_ascii=False))
    doc2 = ModelDoc.from_dict(payload)
    check("工程 JSON 往返保留 3D 龄期参数且重建 .dat 逐位一致",
          doc2.params["age_creep_json"] == doc.params["age_creep_json"]
          and doc2.params["creep_phi"] == 0.25
          and doc2.params["creep_chi"] == 0.7
          and doc2.params["shrinkage_ecs"] == 1.0e-4
          and doc2.params["stage_time_days"] == "7,30,100"
          and doc2.build().model.to_dat() == built.to_dat())

    bad_docs = []
    for mutate, needle in (
        (lambda d: d.params.__setitem__("age_creep_json", "{bad"), "JSON"),
        (lambda d: d.params.__setitem__(
            "age_creep_json", json.dumps({**JTG, "creep_h": 0.0})), "creep_h>0"),
        (lambda d: d.params.__setitem__("stage_time_days", ""), "施工阶段 TIME"),
        (lambda d: d.params.__setitem__("stage_time_days", "7,100,30"), "不能倒退"),
        (lambda d: d.params.__setitem__("creep_phi", -1.0), "非负"),
    ):
        d = copy.deepcopy(doc)
        mutate(d)
        bad_docs.append(any(needle in e for e in d.validate()))
    check("ModelDoc 对坏 JSON/缺厚度/缺 TIME/倒退/负系数给出中文错误",
          all(bad_docs), str(bad_docs))

    note = stage_time_effect_note(built, "example_3d_grillage.exe")
    no_time = copy.deepcopy(built)
    for st in no_time.stages:
        st.time = 0.0
    note0 = stage_time_effect_note(no_time, "example_3d_grillage.exe")
    check("线性 3D 阶段说明改为按相邻正龄期施加且 TIME=0 明示不发展",
          "按相邻正龄期" in note and "徐变松弛" in note
          and "没有按这条曲线" not in note and "TIME=0" in note0,
          f"{note[-36:]} / {note0[-30:]}")


def group_real_kernel() -> None:
    print("\n[4] 真实 FEM-Eigen 3D 内核：建造器/ModelDoc 龄期曲线对拍")
    import fem_eigen_3d

    if not fem_eigen_3d.fem_eigen_3d_available():
        print("  SKIP 未找到 example_3d_grillage.exe（CI 源码检出环境不计为通过）")
        return
    base_kwargs = dict(spans=(10.0, 10.0, 10.0), B=12.0, n_lines=5,
                       panel=5.0, q_deck=10e3, staged=True, lane_code="")
    ma = build_box_grillage_3d(
        **base_kwargs, age_creep=PHI0,
        stage_times_days=(7.0, 30.0, 100.0))
    mm = build_box_grillage_3d(
        **base_kwargs, stage_times_days=(7.0, 30.0, 100.0))
    phi = lambda t: 2.0 * ((max(0.0, t - 7.0)
                            / (700.0 + max(0.0, t - 7.0))) ** 0.3)
    mm.stages[1].creep_dphi = phi(30.0) - phi(7.0)
    mm.stages[2].creep_dphi = phi(100.0) - phi(30.0)
    me = build_box_grillage_3d(
        **base_kwargs, stage_times_days=(7.0, 30.0, 100.0))
    with tempfile.TemporaryDirectory(prefix="bs_stage_creep3d_") as td:
        tmp = Path(td)
        ra = fem_eigen_3d.solve_3d(ma, tmp / "a", "a.dat")
        rm = fem_eigen_3d.solve_3d(mm, tmp / "m", "m.dat")
        re = fem_eigen_3d.solve_3d(me, tmp / "e", "e.dat")
        comps = ("N", "Vy", "Vz", "T", "My", "Mz")
        d_man = max(abs(ra["final_beam"][s][c] - rm["final_beam"][s][c])
                    for s in ra["final_beam"] for c in comps)
        d_el = max(abs(ra["final_beam"][s][c] - re["final_beam"][s][c])
                   for s in ra["final_beam"] for c in comps)
        check("建造器 PHI0 龄期模型与逐阶段手写 DPHI 真跑一致且不同于弹性",
              d_man < 5e-2 and d_el > 1.0,
              f"manual_diff={d_man:.3g} elastic_diff={d_el:.3g}")

        node = min(ma.nodes, key=lambda n: (n.x - 15.0) ** 2 + n.y ** 2)
        act = A3.LoadDeltaAction3D("P", (
            A3.NodalLoadCase3D("P1", (
                NodalLoad3D(node=node.id, dof=3, value=-5e3),)),))
        rule = CombinationRule(
            "ULS", "3D建造器龄期", 1.2, 1.0, {"P": 1.4}, "建造器龄期真跑")
        res = A3.solve_action_combinations_3d(
            ma, [act], [rule], tmp / "combo", max_states=200_000)
        comp = A3._completion_base_3d(ma)
        A3._add_nodal_loads(comp, act.cases[0].nodal_loads)
        inc = fem_eigen_3d.solve_3d(comp, tmp / "inc", "inc.dat")
        g_ok = all(
            abs(res.permanent_states[s][0].components[c]
                - ra["final_beam"][s][c]) <= max(1e-2, 2e-4 * max(
                    1.0, abs(ra["final_beam"][s][c])))
            for s in res.permanent_states for c in comps)
        p_ok = all(
            abs(res.action_states["P"][s][0].components[c]
                - inc["final_beam"][s][c]) <= max(1e-2, 2e-4 * max(
                    1.0, abs(inc["final_beam"][s][c])))
            for s in res.permanent_states for c in comps)
        check("ModelDoc/建造器 PHI0 模型进入命名组合 G/增量对拍",
              g_ok and p_ok
              and (res.data.get("base_time_effects") or {}).get("age_curve") is True,
              f"sections={len(res.permanent_states)}")

        doc = ModelDoc("grillage3d")
        doc.params.update({
            "sp1": 10.0, "sp2": 10.0, "B": 12.0, "h": 2.5,
            "n_lines": 5, "panel": 5.0, "q": 10.0, "lane": False,
            "stage_time_days": "7,30,100",
            "age_creep_json": json.dumps(JTG, ensure_ascii=False),
        })
        errs = doc.validate()
        mj = doc.build().model
        mj_el = copy.deepcopy(mj)
        mj_el.creep_rh = 0.0
        mj_el.creep_fcm = 0.0
        mj_el.creep_h = 0.0
        for st in mj_el.stages:
            st.time = 0.0
        rj = fem_eigen_3d.solve_3d(mj, tmp / "j", "j.dat")
        rje = fem_eigen_3d.solve_3d(mj_el, tmp / "je", "je.dat")
        d_jtg = max(abs(rj["final_beam"][s][c] - rje["final_beam"][s][c])
                    for s in rj["final_beam"] for c in comps)
        check("ModelDoc JTG 模型校验并真实改变成桥六分量",
              not errs and d_jtg > 1.0,
              f"jtg_diff={d_jtg:.3g}")


def main() -> int:
    group_offline()
    group_real_kernel()
    bad = [n for n, ok, _ in CHECKS if not ok]
    print(f"\n{len(CHECKS) - len(bad)}/{len(CHECKS)} 通过")
    if bad:
        print("失败项：" + "、".join(bad))
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
