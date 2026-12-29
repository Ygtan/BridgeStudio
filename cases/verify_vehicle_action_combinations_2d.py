#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""实际 2D 车辆完整状态 → 命名作用组合守卫。

离线部分用合成 state_scan + 替身静力结果验证提取、截面收敛、负例、状态 ID
保留与计算书接线；本机有 FEM-Eigen 时追加真实车辆列阵求解 → 组合 → 独立
控制状态回算。无内核时明确 SKIP，不用合成结果冒充真跑。
"""
from __future__ import annotations

import copy
import json
import os
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from console_utf8 import setup_console  # noqa: E402

setup_console()

from bridgestudio.solve import action_combinations_2d as AC  # noqa: E402
import action_combination_report as ACR  # noqa: E402
from bridge_spec import InfluenceDef, NodalLoadDef, build_beam_bridge  # noqa: E402
from load_combination import EffectState, verify_controlling_state  # noqa: E402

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


def close(a: float, b: float, rel: float = 1e-9, abs_tol: float = 1e-9) -> bool:
    return abs(float(a) - float(b)) <= max(abs_tol, rel * max(abs(float(a)), abs(float(b))))


def _scan(elem: int, end: int, rows: list[list[float]]) -> dict:
    return {
        "status": "ok",
        "group": {"kind": "FORCE", "elem": elem, "end": end},
        "components": ["N", "My", "Vz"],
        "tracer": rows,
    }


def _moving_synthetic() -> dict:
    return {
        "status": "ok",
        "cases": [
            {"name": "CAR", "label": "1", "lane": 1,
             "state_scan": _scan(2, 1, [
                 [0.0, 10.0, 20.0, 3.0],
                 [1.0, 11.0, -25.0, 4.0],
             ])},
            {"name": "SCALAR", "label": "2", "lane": 1},
        ],
        "groups": [
            {"name": "SYNC", "label": "1", "mode": "synchronous_convoy",
             "state_scan": _scan(2, 1, [
                 [0.0, 5.0, -6.0, 7.0],
                 [2.0, 8.0, 9.0, -10.0],
             ])},
        ],
    }


def offline_checks() -> None:
    print("[1] 从已算车辆列阵提取完整状态")
    spec = build_beam_bridge(span=10.0, n_elem=4, gravity=0.0, lane=True)
    moving = _moving_synthetic()
    vr = SimpleNamespace(moving_load=moving)
    got = AC.vehicle_action_states_2d(spec, vr)
    sec = (2, "i")
    sec_obj = AC._section_for_elem(spec, 2)
    probe = AC._effect_state(sec_obj, {"N": 10.0, "My": 20.0, "Vz": 3.0}, "probe")
    car = got.get("CAR", {}).get(sec, [])
    sync = got.get("SYNC", {}).get(sec, [])
    check("只收集可用 case/group 完整状态，标量项不冒充完整状态",
          list(got) == ["CAR", "SYNC"] and len(car) == 2 and len(sync) == 2
          and [s.state_id for s in car] == ["CAR@s0", "CAR@s1"]
          and [s.state_id for s in sync] == ["SYNC@s0", "SYNC@s2"])
    check("转换后的分量模式与永久状态一致（N/My/Vz + 线性应力/剪应力）",
          set(car[0].components) == set(probe.components)
          and close(car[0].components["N"], 10.0)
          and close(car[0].components["My"], 20.0)
          and close(car[0].components["Vz"], 3.0)
          and close(car[0].components["sigma_top_pa"],
                    probe.components["sigma_top_pa"]))

    merged = AC.vehicle_action_states_2d(
        spec, vr, names=["CAR", "SYNC"], action_key="Q")
    one = AC.vehicle_action_states_2d(spec, vr, names=["CAR"], action_key="Q")
    check("names 精确选择、action_key 可合并多工况且状态 ID 不丢",
          list(one) == ["Q"] and len(one["Q"][sec]) == 2
          and len(merged["Q"][sec]) == 4
          and {s.state_id for s in merged["Q"][sec]}
          == {"CAR@s0", "CAR@s1", "SYNC@s0", "SYNC@s2"}
          and raises(lambda: AC.vehicle_action_states_2d(
              spec, vr, names=["SYNC"], include_groups=False),
              AC.ActionCombinationError, "找不到"))
    check("缺失/标量/重复名称与非法 names 显式拒绝",
          raises(lambda: AC.vehicle_action_states_2d(
              spec, vr, names=["NOPE"]), AC.ActionCombinationError, "找不到")
          and raises(lambda: AC.vehicle_action_states_2d(
              spec, vr, names=["SCALAR"]), AC.ActionCombinationError, "完整状态扫描")
          and raises(lambda: AC.vehicle_action_states_2d(
              spec, vr, names="CAR"), AC.ActionCombinationError, "名称数组")
          and raises(lambda: AC.vehicle_action_states_2d(
              spec, vr, names=["CAR", "CAR"]), AC.ActionCombinationError, "重复")
          and raises(lambda: AC.vehicle_action_states_2d(
              spec, SimpleNamespace(moving_load={"status": "skipped",
                                                  "detail": "缺影响线"})),
              AC.ActionCombinationError, "缺影响线"))
    dup_moving = _moving_synthetic()
    dup_moving["cases"].append(dict(dup_moving["cases"][0]))
    check("重复车辆工况名拒绝而不是静默覆盖",
          raises(lambda: AC.vehicle_action_states_2d(
              spec, SimpleNamespace(moving_load=dup_moving)),
              AC.ActionCombinationError, "name 重复"))

    print("[2] 离线组合主链：已有车辆状态直接进组合，截面范围不补零")
    q_states = AC.vehicle_action_states_2d(spec, vr, names=["CAR"], action_key="Q")

    def _fake_solve(model, out_dir, stem, timeout):
        del out_dir, stem, timeout
        beam = {}
        for eid in range(1, 5):
            for end in ("i", "j"):
                beam[(eid, end)] = {
                    "N": 1000.0 * eid, "My": 2000.0 * eid, "Vz": 300.0 * eid,
                }
        if getattr(model, "nodal_loads", None):
            # 截面 (2,i) 的基准是 N=2000/My=4000/Vz=600；附加作用增量为
            # N=+100 / My=+200 / Vz=+30。
            beam[(2, "i")] = {"N": 2100.0, "My": 4200.0, "Vz": 630.0}
        return SimpleNamespace(final_beam=beam)

    actions = [
        AC.LiveLoadAction2D(key="Q", impact_mode="exclude"),
        AC.LoadDeltaAction2D(
            key="P", description="附加荷载",
            cases=(AC.LoadDeltaCase2D(
                state_id="P1",
                nodal_loads=(NodalLoadDef(node=2, dof=2, value=-1.0),)),)),
    ]
    rules = AC.jtg_d60_2015_basic_rules(
        {"Q": "vehicle", "P": "other"}, safety_class="II",
        vehicle_impact_factor=1.3).rules
    orig_solve = AC._solve_variant
    try:
        AC._solve_variant = _fake_solve
        with tempfile.TemporaryDirectory(prefix="bs_veh_ac_") as td:
            res = AC.solve_action_combinations_2d(
                spec, actions, rules, td, vehicle_action_states=q_states)
    finally:
        AC._solve_variant = orig_solve
    data = res.to_dict()
    q_meta = next(a for a in data["actions"] if a["key"] == "Q")
    p_states = res.action_states.get("P", {}).get(sec, [])
    envs = res.envelopes.get(sec) or {}
    first_env = next(iter(envs.values()))
    independent = verify_controlling_state(
        first_env, "My", "max", {"G": res.permanent_states[sec]},
        {k: res.action_states[k][sec] for k in ("Q", "P")})
    check("预计算车辆作用只进入对应截面并保留 source/位置状态 ID",
          list(data["sections"]) == ["E2_i"]
          and q_meta.get("kind") == "vehicle_scan"
          and q_meta.get("source") == "precomputed_vehicle_state_scan"
          and q_meta.get("state_count") == 2 and q_meta.get("section_count") == 1
          and [s.state_id for s in res.action_states["Q"][sec]]
          == ["CAR@s0", "CAR@s1"])
    check("非车辆作用仍按静力解差值生成，组合控制状态可独立回算",
          close(p_states[0].components["N"], 100.0)
          and close(p_states[0].components["My"], 200.0)
          and close(p_states[0].components["Vz"], 30.0)
          and close(independent, first_env.max_values["My"])
          and first_env.max_states["My"].get("G") == "G:base"
          and first_env.max_states["My"].get("Q", "").startswith("CAR@s")
          and first_env.max_states["My"].get("P") == "P1")
    tables = ACR.action_combination_tables(res)
    rep = ACR.build_action_combination_document(res)
    check("既有组合计算书识别预计算车辆状态来源且四表齐全",
          "来源=已算车辆完整状态扫描" in tables["action_states_table"]["rows"][0][4]
          and len(rep.tables) == 4 and rep.kind == "2d_action_combination"
          and all(b.get("key") in rep.tables for b in rep.blocks
                  if b.get("type") == "table"))
    # 负例同样必须使用替身求解器：CI 无 FEM-Eigen exe，不能误入真实求解。
    two_actions = [
        AC.LiveLoadAction2D(key="Q1", impact_mode="exclude"),
        AC.LiveLoadAction2D(key="Q2", impact_mode="exclude"),
    ]
    two_rules = [AC.CombinationRule(
        key="ULS", name="test", permanent_unfavorable=1.2,
        permanent_favorable=1.0, variable_coefficients={"Q1": 1.4, "Q2": 0.0},
        basis="test")]
    q2_states = {(3, "i"): [EffectState(
        s.state_id, dict(s.components)) for s in q_states["Q"][sec]]}
    orig_solve = AC._solve_variant
    try:
        AC._solve_variant = _fake_solve
        with tempfile.TemporaryDirectory(prefix="bs_veh_ac_neg_") as neg_td:
            check("未知作用 key/不存在截面/空状态/作用截面不一致均拒绝",
                  raises(lambda: AC.solve_action_combinations_2d(
                      spec, actions, rules, neg_td,
                      vehicle_action_states={"NOPE": q_states["Q"]}),
                      AC.ActionCombinationError, "没有对应")
                  and raises(lambda: AC.solve_action_combinations_2d(
                      spec, actions, rules, neg_td,
                      vehicle_action_states={"Q": {(99, "i"): q_states["Q"][sec]}}),
                      AC.ActionCombinationError, "没有的 BEAM")
                  and raises(lambda: AC.solve_action_combinations_2d(
                      spec, actions, rules, neg_td,
                      vehicle_action_states={"Q": {sec: []}}),
                      AC.ActionCombinationError, "至少需要一个"))
        # 两个覆盖作用给出不同截面集合 → 在组合前拒绝，避免某截面被补零。
        with tempfile.TemporaryDirectory(prefix="bs_veh_ac_scope_") as scope_td:
            mismatch_rejected = raises(
                lambda: AC.solve_action_combinations_2d(
                    spec, two_actions, two_rules, scope_td,
                    vehicle_action_states={"Q1": q_states["Q"], "Q2": q2_states}),
                AC.ActionCombinationError, "截面集合必须一致")
    finally:
        AC._solve_variant = orig_solve
    check("两个预计算车辆作用截面集合不同时显式拒绝", mismatch_rejected)

    print("[3] 预计算车辆状态工程 JSON / CLI / 主界面入口")
    ser = AC.serialize_vehicle_action_states_2d(merged)
    parsed = AC.parse_vehicle_action_states_2d(ser)
    check("车辆状态序列化/回读保留作用、截面、状态 ID 与全部分量",
          ser["Q"]["E2_i"][0]["state_id"] == "CAR@s0"
          and len(ser["Q"]["E2_i"]) == 4
          and [st.state_id for st in parsed["Q"][sec]]
          == [st.state_id for st in merged["Q"][sec]]
          and all(st.components == orig.components
                  for st, orig in zip(parsed["Q"][sec], merged["Q"][sec]))
          and raises(lambda: AC.parse_vehicle_action_states_2d(
              {"Q": {"bad": ser["Q"]["E2_i"]}}),
              AC.ActionCombinationError, "截面键")
          and raises(lambda: AC.parse_vehicle_action_states_2d(
              {"Q": {"E2_i": [ser["Q"]["E2_i"][0], ser["Q"]["E2_i"][0]]}}),
              AC.ActionCombinationError, "重复")
          and raises(lambda: AC.parse_vehicle_action_states_2d(
              {"G": ser["Q"]}), AC.ActionCombinationError, "保留名 G"))

    plain_project = AC.action_project_to_dict(spec, actions, rules)
    project = AC.action_project_to_dict(
        spec, actions, rules, vehicle_action_states=merged)
    loaded_spec, loaded_actions, loaded_rules = AC.load_action_project_2d(project)
    _, _, _, loaded_vehicle = AC.load_action_project_2d_full(project)
    bad_project = copy.deepcopy(project)
    bad_project["vehicle_action_states"]["NOPE"] = copy.deepcopy(ser["Q"])
    check("工程 JSON 可选车辆状态字段往返，默认工程无该字段且未知 key 拒绝",
          "vehicle_action_states" not in plain_project
          and len(loaded_actions) == 2 and len(loaded_rules) == 2
          and loaded_vehicle is not None
          and [st.state_id for st in loaded_vehicle["Q"][sec]]
          == [st.state_id for st in merged["Q"][sec]]
          and raises(lambda: AC.load_action_project_2d_full(bad_project),
                     AC.ActionCombinationError, "没有对应"))

    orig_solve = AC._solve_variant
    try:
        AC._solve_variant = _fake_solve
        with tempfile.TemporaryDirectory(prefix="bs_veh_ac_project_") as ptd:
            ptd = Path(ptd)
            project_path = ptd / "project.json"
            audit_path = ptd / "audit.json"
            cli_path = ptd / "cli_audit.json"
            project_path.write_text(
                json.dumps(project, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8")
            run_res = AC.run_action_project_2d(
                project_path, ptd / "work" / "run", audit_path)
            audit = json.loads(audit_path.read_text(encoding="utf-8"))
            rc = AC._cli([str(project_path), "-o", str(cli_path)])
            cli_doc = (json.loads(cli_path.read_text(encoding="utf-8"))
                       if cli_path.is_file() else {})
            ui_payload = {
                "actions": [{
                    "kind": "live", "key": "Q",
                    "impact_mode": "exclude",
                }, {
                    "kind": "load_delta", "key": "P",
                    "cases": [{
                        "state_id": "P1",
                        "nodal_loads": [{"node": 2, "dof": 2,
                                         "value": -1.0}],
                    }],
                }],
                "rules": [{
                    "key": "ULS", "name": "test",
                    "permanent_unfavorable": 1.2,
                    "permanent_favorable": 1.0,
                    "variable_coefficients": {"Q": 1.4, "P": 1.0},
                    "basis": "test",
                }],
                "vehicle_action_states": ser,
            }
            import ui_action_combinations as UI
            ui_res = UI.run_from_ui(spec, ui_payload, "2d", ptd / "work" / "ui")
            ui_proj = UI.build_project_payload(spec, ui_payload, "2d")
            ui_3d_rejected = raises(
                lambda: UI.build_project_payload(spec, ui_payload, "3d"),
                UI.ActionCombinationUIError, "只支持 2D")
    finally:
        AC._solve_variant = orig_solve
    check("工程 JSON 经 run_action_project_2d 与 CLI 运行后保留车辆扫描来源",
          list(run_res.to_dict()["sections"]) == ["E2_i"]
          and list(audit.get("sections") or {}) == ["E2_i"]
          and rc == 0 and list(cli_doc.get("sections") or {}) == ["E2_i"]
          and any(a.get("source") == "precomputed_vehicle_state_scan"
                  for a in cli_doc.get("actions") or [])
          and any(a.get("key") == "Q" and a.get("kind") == "vehicle_scan"
                  for a in audit.get("actions") or []))
    check("主界面 payload 透传 vehicle_action_states 运行并拒绝 3D 字段",
          "vehicle_action_states" in ui_proj
          and list(ui_res.to_dict()["sections"]) == ["E2_i"]
          and any(a.get("source") == "precomputed_vehicle_state_scan"
                  for a in ui_res.to_dict().get("actions") or [])
          and ui_3d_rejected)


def real_fem_checks() -> None:
    from solve_2d import solve_2d, solve_2d_available
    if not solve_2d_available():
        print("  SKIP 真实 2D 车辆状态组合：FEM-Eigen 2D 内核不可用")
        return
    print("[4] 真实 FEM-Eigen：车辆列阵完整状态 → JTG 命名作用组合")
    import vehicle_load_2d as vl

    spec = build_beam_bridge(span=20.0, n_spans=2, n_elem=8, udl_kN=10.0,
                             gravity=-9.81, lane=True)
    spec.influences = [
        InfluenceDef(id=1, kind="FORCE", elem=4, component="M", end=2),
        InfluenceDef(id=2, kind="FORCE", elem=4, component="N", end=2),
        InfluenceDef(id=3, kind="FORCE", elem=4, component="V", end=2),
    ]
    spec.moving_load_cases = [vl.MovingLoadCase2D(
        name="CAR", label="1", step_m=1.0,
        axles=[vl.Axle2D(load=200e3, offset=0.0),
               vl.Axle2D(load=200e3, offset=4.0)])]
    with tempfile.TemporaryDirectory(prefix="bs_veh_ac_real_") as td:
        td = Path(td)
        vr = solve_2d(spec, out_dir=td / "veh", dat_name="veh.dat")
        car = vr.moving_load.get("cases", [{}])[0]
        check("真实 2D 车辆列阵产出 FORCE N/M/V 同位置完整状态",
              vr.moving_load.get("status") == "ok"
              and car.get("state_scan", {}).get("status") == "ok"
              and len(car["state_scan"].get("tracer") or []) >= 10,
              str(car.get("state_scan", {}).get("status")))
        states = AC.vehicle_action_states_2d(
            spec, vr, names=["CAR"], action_key="Q")
        sec = (4, "j")
        check("真实结果提取为组合用 EffectState 且保留车头位置 ID",
              list(states) == ["Q"] and sec in states["Q"]
              and states["Q"][sec][0].state_id == "CAR@s0"
              and set(states["Q"][sec][0].components)
              == set(AC._effect_state(
                  AC._section_for_elem(spec, 4),
                  {"N": 0.0, "My": 0.0, "Vz": 0.0}, "x").components))
        actions = [
            AC.LiveLoadAction2D(key="Q", impact_mode="exclude"),
            AC.LoadDeltaAction2D(
                key="P", description="附加节点荷载",
                cases=(AC.LoadDeltaCase2D(
                    state_id="P1",
                    nodal_loads=(NodalLoadDef(node=5, dof=2, value=-50e3),)),)),
        ]
        rules = AC.jtg_d60_2015_basic_rules(
            {"Q": "vehicle", "P": "other"}, safety_class="II",
            vehicle_impact_factor=1.3).rules
        # 原 spec 含 lanes/influences/moving_load_cases；_clean_base 必须清掉
        # influences，否则静力基准求解会被 *INFLUENCE 无车道校验拒绝。
        res = AC.solve_action_combinations_2d(
            spec, actions, rules, td / "combo", vehicle_action_states=states)
        data = res.to_dict()
        q_meta = next(a for a in data["actions"] if a["key"] == "Q")
        envs = res.envelopes.get(sec) or {}
        ok_recalc = True
        for env in envs.values():
            for side in ("min", "max"):
                val = verify_controlling_state(
                    env, "My", side,
                    {"G": res.permanent_states[sec]},
                    {k: res.action_states[k][sec] for k in ("Q", "P")})
                target = (env.min_values if side == "min" else env.max_values)["My"]
                ok_recalc = ok_recalc and close(val, target, 1e-9, 1e-3)
        check("真实车辆状态进入 JTG 组合，控制状态含 G/Q/P 且可独立回算",
              list(data["sections"]) == ["E4_j"]
              and q_meta.get("kind") == "vehicle_scan"
              and q_meta.get("source") == "precomputed_vehicle_state_scan"
              and q_meta.get("state_count") == len(states["Q"][sec])
              and ok_recalc
              and all(env.max_states["My"].get("Q", "").startswith("CAR@s")
                      for env in envs.values()),
              f"rules={len(envs)}")
        rep = ACR.build_action_combination_document(res)
        tables = ACR.action_combination_tables(res)
        check("真实结果接入既有 2D 组合计算书，显示车辆状态来源",
              rep.kind == "2d_action_combination" and len(rep.tables) == 4
              and len(tables["combination_control_table"]["rows"]) > 0
              and any("已算车辆完整状态扫描" in r[4]
                      for r in tables["action_states_table"]["rows"]
                      if r[0] == "Q"))


def _write_step_summary(extra: str = "") -> None:
    """在 GitHub Actions 中把逐项结果写入 check-run summary（不依赖管理员日志权限）。"""
    dest = os.environ.get("GITHUB_STEP_SUMMARY")
    if not dest:
        return
    lines = ["## 2D 实际车辆完整状态 → 命名作用组合守卫", ""]
    for name, ok, detail in CHECKS:
        lines.append(f"- {'PASS' if ok else 'FAIL'} {name}" +
                     (f" — {detail}" if detail else ""))
    if extra:
        lines.extend(["", "```", extra, "```"])
    with open(dest, "a", encoding="utf-8") as fh:
        fh.write("\n".join(lines) + "\n")


def _gh_error(title: str, message: str) -> None:
    """输出 GitHub Actions 错误注解（本地也可见，便于 CI 无日志权限时定位）。"""
    safe_title = str(title).replace("%", "%25").replace("\r", "%0D").replace("\n", "%0A")
    safe_msg = str(message).replace("%", "%25").replace("\r", "%0D").replace("\n", "%0A")
    print(f"::error title={safe_title}::{safe_msg[:1500]}")


def main() -> int:
    print("2D 实际车辆完整状态 → 命名作用组合守卫")
    try:
        offline_checks()
        real_fem_checks()
    except Exception as exc:                       # noqa: BLE001
        import traceback
        tb = traceback.format_exc()
        print(tb)
        check("守卫执行未抛出未处理异常", False, f"{type(exc).__name__}: {exc}")
        _write_step_summary(tb)
        _gh_error("车辆状态组合守卫异常", f"{type(exc).__name__}: {exc} | {tb[-1300:]}")
        return 1
    bad = [n for n, ok, _ in CHECKS if not ok]
    for n, ok, d in CHECKS:
        if not ok:
            _gh_error("车辆状态组合守卫失败", f"{n} | {d}")
    print(f"\n汇总: {len(CHECKS) - len(bad)}/{len(CHECKS)} 通过"
          + (f"；失败: {bad}" if bad else ""))
    _write_step_summary()
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
