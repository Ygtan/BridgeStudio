#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""2D 梁桥阶段龄期徐变/收缩前处理与工作台入口守卫（无内核离线）。"""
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

from bridge_spec import NodalLoadDef, build_beam_bridge  # noqa: E402
from model_doc import ModelDoc  # noqa: E402
import action_combinations_2d as A2  # noqa: E402
from load_combination import CombinationRule  # noqa: E402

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


PHI0 = {"mode": "PHI0", "creep_phi0": 2.0, "creep_t0": 7.0,
        "creep_beta_h": 700.0, "creep_power": 0.3}
JTG = {"mode": "JTG", "creep_rh": 55.0, "creep_h": 200.0,
       "creep_fcm": 40.0, "creep_t0": 7.0, "shrinkage_ts": 7.0}


def base_kwargs(**over):
    kw = dict(span=10.0, n_spans=2, n_elem=4, udl_kN=10.0,
              gravity=0.0, staged=True, lane=False)
    kw.update(over)
    return kw


def group_offline() -> None:
    print("[1] 2D 梁桥默认零污染与 PHI0/JTG 龄期曲线自动阶段")
    m0 = build_beam_bridge(**base_kwargs())
    d0 = m0.to_dat()
    check("2D 梁桥默认不写徐变/收缩/阶段 TIME",
          "*CREEP_MODEL" not in d0 and "*CREEP_CURVE" not in d0
          and "*SHRINKAGE_MODEL" not in d0 and "TIME=" not in d0,
          f"bytes={len(d0)}")

    mp = build_beam_bridge(**base_kwargs(age_creep=PHI0,
                                         creep_t_end=100.0))
    dp = mp.to_dat()
    eff_p = A2._validate_base_spec(mp).get("base_time_effects") or {}
    check("2D 梁桥 PHI0 曲线自动生成加载/中间/读数阶段并写 .dat",
          mp.creep_phi0 == 2.0 and mp.creep_beta_h == 700.0
          and mp.creep_power == 0.3 and mp.creep_t0 == 7.0
          and [s.time for s in mp.stages] == [7.0, 14.0, 100.0]
          and "*CREEP_MODEL" in dp and "PHI0=2" in dp
          and "BETA_H=700" in dp and "POWER=0.3" in dp
          and dp.count("TIME=") == 3
          and eff_p.get("creep") is True
          and eff_p.get("model_creep") is True
          and eff_p.get("stage_times") == [7.0, 14.0, 100.0],
          str(eff_p))

    mj = build_beam_bridge(**base_kwargs(age_creep=JTG,
                                         creep_t_end=100.0))
    dj = mj.to_dat()
    eff_j = A2._validate_base_spec(mj).get("base_time_effects") or {}
    check("2D 梁桥 JTG RH/H/FCM/TS 曲线自动阶段并写 .dat",
          mj.creep_rh == 55.0 and mj.creep_h == 200.0
          and mj.creep_fcm == 40.0 and mj.shrinkage_ts == 7.0
          and [s.time for s in mj.stages] == [7.0, 14.0, 100.0]
          and all(x in dj for x in ("*CREEP_MODEL MODEL=JTG3362",
                                    "RH=55", "H=200", "FCM=40", "TS=7"))
          and dj.count("TIME=") == 3
          and eff_j.get("creep") is True and eff_j.get("shrinkage") is True
          and eff_j.get("stage_times") == [7.0, 14.0, 100.0],
          str(eff_j))

    m1 = build_beam_bridge(span=10.0, n_spans=1, n_elem=4, udl_kN=10.0,
                           gravity=0.0, staged=False, lane=False,
                           age_creep=PHI0, creep_t_end=100.0)
    check("2D 非逐跨梁桥启用龄期曲线自动拆成加载/读数两阶段",
          [s.time for s in m1.stages] == [7.0, 100.0]
          and len(m1.stages[0].elem_loads) == 1 and not m1.elem_loads,
          str([s.time for s in m1.stages]))

    bad = [
        raises(lambda: build_beam_bridge(**base_kwargs(
            age_creep=PHI0, creep_t_end=100.0, creep_rh=55.0)), "只能取一"),
        raises(lambda: build_beam_bridge(**base_kwargs(
            age_creep=PHI0, creep_t_end=0.0)), "creep_t_end > t0"),
        raises(lambda: build_beam_bridge(**base_kwargs(
            age_creep=PHI0, creep_t_end=7.0)), "creep_t_end > t0"),
        raises(lambda: build_beam_bridge(**base_kwargs(
            age_creep=PHI0, creep_t_end=100.0,
            creep_t0=14.0)), "不一致"),
        raises(lambda: build_beam_bridge(**base_kwargs(
            age_creep=PHI0, creep_t_end=100.0, stage_tension_kN=1000.0,
            stage_lifecycle=[{"stage": 5, "release": [[1, 1]]}])),
            "每个施工阶段 TIME 必须 >0"),
    ]
    check("2D 龄期曲线拒绝旧参数混用/缺读数龄期/冲突 t0/生命周期缺 time",
          all(bad), str(bad))

    print("\n[2] ModelDoc 2D 梁桥控件、校验与工程 JSON 往返")
    doc0 = ModelDoc("beam_bridge")
    keys = [f["key"] for row in doc0.param_rows() for f in row]
    check("ModelDoc beam_bridge 新增龄期 JSON 与读数龄期控件可达",
          "age_creep_json" in keys and "creep_t_end" in keys
          and not doc0.validate(),
          str([k for k in keys if "creep" in k]))

    doc = ModelDoc("beam_bridge")
    doc.params.update({
        "span": 10.0, "n_spans": 2, "n_elem": 4, "staged": True,
        "udl": 10.0, "self_weight": False,
        "age_creep_json": json.dumps(JTG, ensure_ascii=False),
        "creep_t_end": 100.0,
    })
    errs = doc.validate()
    built = doc.build().model
    check("ModelDoc 2D JTG 龄期曲线通过校验并自动生成三阶段 TIME",
          not errs and built.creep_rh == 55.0 and built.creep_h == 200.0
          and built.creep_fcm == 40.0 and built.shrinkage_ts == 7.0
          and [s.time for s in built.stages] == [7.0, 14.0, 100.0],
          "；".join(errs))

    payload = json.loads(json.dumps(doc.to_dict(), ensure_ascii=False))
    doc2 = ModelDoc.from_dict(payload)
    check("2D 梁桥工程 JSON 往返保留龄期参数且重建 .dat 逐位一致",
          doc2.params["age_creep_json"] == doc.params["age_creep_json"]
          and doc2.params["creep_t_end"] == 100.0
          and doc2.build().model.to_dat() == built.to_dat())

    bad_docs = []
    for mutate, needle in (
        (lambda d: d.params.__setitem__("age_creep_json", "{bad"), "JSON"),
        (lambda d: d.params.__setitem__("creep_t_end", 0.0), "creep_t_end > t0"),
        (lambda d: d.params.__setitem__("creep_rh", 55.0), "只能取一"),
        (lambda d: d.params.__setitem__(
            "stage_lifecycle_json",
            json.dumps([{"stage": 5, "release": [[1, 1]]}])), "time"),
    ):
        d = copy.deepcopy(doc)
        d.params["stage_tension_kN"] = 1000.0 if needle == "time" else 0.0
        mutate(d)
        bad_docs.append(any(needle in e for e in d.validate()))
    check("ModelDoc 2D 对坏 JSON/缺读数龄期/旧参数混用/生命周期缺 time 报中文错",
          all(bad_docs), str(bad_docs))


def group_real_kernel() -> None:
    print("\n[3] 真实 FEM-Eigen 2D：PHI0/JTG 建造器与命名组合对拍")
    from solve_2d import solve_2d, static_solver_available

    if not static_solver_available():
        print("  SKIP 真实 2D（缺 example_stage.exe / example_mixed.exe）")
        return
    mp = build_beam_bridge(**base_kwargs(age_creep=PHI0,
                                         creep_t_end=100.0))
    mj = build_beam_bridge(**base_kwargs(age_creep=JTG,
                                         creep_t_end=100.0))
    me = build_beam_bridge(**base_kwargs())
    with tempfile.TemporaryDirectory(prefix="bs_stage_creep2d_") as td:
        tmp = Path(td)
        rp = solve_2d(mp, out_dir=tmp / "p", dat_name="p.dat")
        rj = solve_2d(mj, out_dir=tmp / "j", dat_name="j.dat")
        re = solve_2d(me, out_dir=tmp / "e", dat_name="e.dat")
        comps = ("N", "My", "Vz")
        # 均匀截面全桥一致徐变时连续梁弯矩只取决于相对刚度，内力可不变；
        # 位移仍按 Eeff 放大，用它检验曲线真正进入 2D 求解。
        d_p = max(abs(rp.final_disp[k] - re.final_disp[k])
                  for k in rp.final_disp if k in re.final_disp)
        d_j = max(abs(rj.final_disp[k] - re.final_disp[k])
                  for k in rj.final_disp if k in re.final_disp)
        check("2D 建造器 PHI0/JTG 曲线真实改变成桥位移",
              d_p > 1e-8 and d_j > 1e-6,
              f"phi0_diff={d_p:.3g} jtg_diff={d_j:.3g}")

        constrained = {int(b.node) for b in mp.boundaries}
        free_node = next(int(n.id) for n in mp.nodes
                         if int(n.id) not in constrained)
        act = A2.LoadDeltaAction2D("P", (
            A2.LoadDeltaCase2D("P1", nodal_loads=(
                NodalLoadDef(node=free_node, dof=2, value=-5000.0),)),))
        rule = CombinationRule(
            "ULS", "2D建造器龄期", 1.2, 1.0, {"P": 1.4}, "2D龄期真跑")
        res = A2.solve_action_combinations_2d(mp, [act], [rule], tmp / "combo")
        comp = A2._completion_base_2d(mp)
        comp.nodal_loads.extend(act.cases[0].nodal_loads)
        inc = solve_2d(comp, out_dir=tmp / "inc", dat_name="inc.dat")
        sec = sorted(res.envelopes)[0]
        g_ok = all(
            abs(res.permanent_states[sec][0].components[c]
                - rp.final_beam[sec][c]) <= max(1e-2, 2e-4 * max(
                    1.0, abs(rp.final_beam[sec][c])))
            for c in comps)
        p_ok = all(
            abs(res.action_states["P"][sec][0].components[c]
                - inc.final_beam[sec][c]) <= max(1e-2, 2e-4 * max(
                    1.0, abs(inc.final_beam[sec][c])))
            for c in comps)
        eff = res.data.get("base_time_effects") or {}
        check("2D 建造器 PHI0 模型进入命名组合 G/增量对拍",
              g_ok and p_ok and eff.get("creep") is True
              and eff.get("stage_times") == [7.0, 14.0, 100.0],
              f"sec={sec} eff={eff}")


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
