#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""阶段 2 第七十批：阶段预应力生命周期（PRESTRESS_OFF/ON）与
STAGEEVOL=1 联动、ACTIVE=0 状态及终态校核守卫。

离线部分验证 2D BridgeSpec / 3D ModelSpec3D 的字段、.dat 序列化、引用与状态
转换校验，生命周期可选 time、STAGEEVOL 与生命周期同用、ACTIVE=0 解析与
终态 PSC/校核，以及命名作用组合对生命周期的接纳和审计元数据。
本机有 FEM-Eigen 内核时追加真实 2D/3D 求解：张拉→放张→重新激活必须与
等效荷载线性叠加一致，STAGEEVOL 放张保留理论龄期状态但结构卸载、重新激活
按当前龄期恢复，最终放张束不参与 PSC 比较。
"""
from __future__ import annotations

import copy
import json
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from console_utf8 import setup_console  # noqa: E402

setup_console()

from bridgestudio.solve import action_combinations_2d as A2  # noqa: E402
from bridgestudio.solve import action_combinations_3d as A3  # noqa: E402
import action_combination_report as ACR  # noqa: E402
from bridge_spec import (NodalLoadDef, PrestressLoss2D, Stage2D,  # noqa: E402
                         StagePrestressDef, _dof_set, build_beam_bridge)
from grillage_3d import build_box_grillage_3d  # noqa: E402
from load_combination import CombinationRule  # noqa: E402
from model_spec_3d import (ModelSpec3D, NodalLoad3D, PrestressLoss3D,  # noqa: E402
                           Stage3D, validate_model_3d)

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


def close(a: float, b: float, rel: float = 1e-7, abs_tol: float = 1e-3) -> bool:
    return abs(float(a) - float(b)) <= max(abs_tol, rel * max(abs(float(a)), abs(float(b))))


def _base_2d():
    spec = build_beam_bridge(
        span=10.0, n_spans=1, n_elem=4, udl_kN=0.0, gravity=0.0,
        staged=False, lane=False)
    ids = [int(e.id) for e in spec.elements]
    return spec, ids


def _model_2d(lifecycle: bool = True):
    spec, ids = _base_2d()
    ps1 = StagePrestressDef(elems=ids, P=1.0e6, E1=-0.25, E2=-0.25, loss=0.85)
    ps2 = StagePrestressDef(elems=ids, P=0.4e6, E1=0.15, E2=0.15, loss=1.0)
    stages = [Stage2D(id=1, activate=ids, prestresses=[ps1, ps2])]
    if lifecycle:
        stages.append(Stage2D(id=2, prestress_release=[(1, 2)]))
        stages.append(Stage2D(id=3, prestress_reactivate=[(1, 2)]))
    spec.stages = stages
    return spec


def _base_3d():
    return build_box_grillage_3d(
        spans=(10.0, 10.0, 10.0), B=12.0, n_lines=3, panel=5.0,
        q_deck=0.0, staged=True, stage_tension_kN=900.0,
        stage_tension_e=-0.4, stage_tension_s=0.15, lane_code="")


def _flat_3d_models():
    seed = _base_3d()
    all_ids = [int(e.id) for e in seed.elements]
    all_ps = [copy.deepcopy(ps) for st in seed.stages for ps in st.prestress]
    n_ps = len(all_ps)
    refs = [(1, j) for j in range(1, n_ps + 1)]
    s1 = Stage3D(id=1, activate=all_ids, prestress=all_ps)

    def clone_with(stages):
        m = copy.deepcopy(seed)
        m.stages = stages
        m.tendons = []
        return m

    m_ref = clone_with([copy.deepcopy(s1), Stage3D(id=2)])
    m_off = clone_with([
        copy.deepcopy(s1), Stage3D(id=2, prestress_release=refs)])
    m_on = clone_with([
        copy.deepcopy(s1),
        Stage3D(id=2, prestress_release=refs),
        Stage3D(id=3, prestress_reactivate=refs),
    ])
    m_partial = clone_with([
        copy.deepcopy(s1), Stage3D(id=2, prestress_release=[refs[0]])])
    s1_no_first = Stage3D(id=1, activate=all_ids, prestress=[copy.deepcopy(p) for p in all_ps[1:]])
    m_no_first = clone_with([s1_no_first, Stage3D(id=2)])
    return m_ref, m_off, m_on, m_partial, m_no_first, refs


def group_serialization() -> None:
    print("\n[1] 2D/3D 字段序列化、默认零污染与 .dat 往返（离线）")
    plain2 = build_beam_bridge(
        span=10.0, n_spans=1, n_elem=4, udl_kN=10.0, gravity=0.0,
        staged=False, lane=False)
    plain2.stages = [Stage2D(id=1, activate=[1, 2, 3, 4])]
    plain_dat = plain2.to_dat()
    check("2D 默认模型不写 PRESTRESS_OFF/ON",
          "PRESTRESS_OFF=" not in plain_dat and "PRESTRESS_ON=" not in plain_dat)

    m2 = _model_2d(True)
    # 故意逆序输入，检查输出排序确定性。
    m2.stages[1].prestress_release = [(1, 2), (1, 1)]
    m2.stages[2].prestress_reactivate = [(1, 1), (1, 2)]
    errs = m2.validate_model()
    dat2 = m2.to_dat()
    check("2D BridgeSpec 生命周期模型通过校验", not errs, "; ".join(errs))
    check("2D .dat 输出 PRESTRESS_OFF/ON 且排序",
          "PRESTRESS_OFF=1:1,1:2" in dat2
          and "PRESTRESS_ON=1:1,1:2" in dat2)
    m2_round = type(m2).model_validate_json(m2.model_dump_json())
    check("2D JSON 往返保留生命周期引用",
          m2_round.stages[1].prestress_release == [(1, 2), (1, 1)]
          and m2_round.stages[2].prestress_reactivate == [(1, 1), (1, 2)])

    plain3 = _base_3d()
    plain3_dat = plain3.to_dat()
    check("3D 默认模型不写 PRESTRESS_OFF/ON",
          "PRESTRESS_OFF=" not in plain3_dat and "PRESTRESS_ON=" not in plain3_dat)

    m3 = _base_3d()
    m3.stages.append(Stage3D(id=4, prestress_release=[(2, 1), (1, 1)]))
    m3.stages.append(Stage3D(id=5, prestress_reactivate=[(1, 1), (2, 1)]))
    dat3 = m3.to_dat()
    check("3D .dat 输出 PRESTRESS_OFF/ON 且排序",
          "PRESTRESS_OFF=1:1,2:1" in dat3
          and "PRESTRESS_ON=1:1,2:1" in dat3)
    m3_round = ModelSpec3D.model_validate_json(m3.model_dump_json())
    check("3D JSON 往返保留生命周期引用",
          set(m3_round.stages[3].prestress_release) == {(1, 1), (2, 1)}
          and set(m3_round.stages[4].prestress_reactivate) == {(1, 1), (2, 1)})

    prof2 = {"profile": "PARABOLIC", "e0": -0.25, "e1": -0.25, "sag": 0.45}
    ml2 = build_beam_bridge(
        span=10.0, n_spans=2, n_elem=4, udl_kN=0.0, gravity=0.0,
        staged=True, stage_tension_kN=1000.0,
        stage_tension_profile=prof2,
        stage_lifecycle=[
            {"stage": 3, "release": [[1, 1], [2, 1]]},
            {"stage": 4, "reactivate": [[1, 1], [2, 1]]},
        ], lane=False)
    dat_l2 = ml2.to_dat()
    check("2D PROFILE + 生命周期通过校验并写 PROFILE/PRESTRESS_OFF/ON",
          ml2.validate_model() == [] and len(ml2.stages) == 4
          and "PROFILE=" in dat_l2 and "PRESTRESS_OFF=1:1,2:1" in dat_l2
          and "PRESTRESS_ON=1:1,2:1" in dat_l2,
          "; ".join(ml2.validate_model()))
    ml3 = build_box_grillage_3d(
        spans=(10.0, 10.0, 10.0), B=12.0, n_lines=3, panel=5.0,
        q_deck=0.0, staged=True, stage_tension_kN=900.0,
        stage_tension_profile=prof2,
        stage_lifecycle=[
            {"stage": 4, "release": [[1, 1], [2, 1], [3, 1]]},
            {"stage": 5, "reactivate": [[1, 1], [2, 1], [3, 1]]},
        ], lane_code="")
    dat_l3 = ml3.to_dat()
    check("3D PROFILE + 生命周期通过校验并写 PROFILE/PRESTRESS_OFF/ON",
          validate_model_3d(ml3)[0] == [] and len(ml3.stages) == 5
          and "PROFILE=" in dat_l3 and "PRESTRESS_OFF=1:1,2:1,3:1" in dat_l3
          and "PRESTRESS_ON=1:1,2:1,3:1" in dat_l3,
          str(validate_model_3d(ml3)[0])[:80])


def group_2d_validation() -> None:
    print("\n[2] 2D 生命周期引用/状态/STAGEEVOL 校验（离线）")
    base = _model_2d(True)
    cases: list[tuple[str, list, str]] = []

    b = copy.deepcopy(base); b.stages[1].prestress_release = [(2, 1)]
    cases.append(("未来/同阶段引用", b.validate_model(), "只能引用更早阶段"))
    b = copy.deepcopy(base); b.stages[1].prestress_release = [(1, 3)]
    cases.append(("不存在束号", b.validate_model(), "不存在的阶段束"))
    b = copy.deepcopy(base); b.stages[1].prestress_release = [(1, 2), (1, 2)]
    cases.append(("同阶段重复引用", b.validate_model(), "重复引用"))
    b = copy.deepcopy(base); b.stages[1].prestress_reactivate = [(1, 2)]
    cases.append(("同阶段同时放张与激活", b.validate_model(), "同时放张和重新激活"))
    b = copy.deepcopy(base); b.stages[2].prestress_release = [(1, 2)]
    cases.append(("连续两次放张", b.validate_model(), "已处于放张状态"))
    b = copy.deepcopy(base); b.stages[1].prestress_release = []
    b.stages[1].prestress_reactivate = [(1, 2)]
    cases.append(("未放张就重新激活", b.validate_model(), "尚未放张"))
    b = copy.deepcopy(base)
    b.stages[1].deactivate = [int(b.elements[-1].id)]
    cases.append(("放张阶段束单元未激活", b.validate_model(), "未激活单元"))

    results = []
    for label, errs, needle in cases:
        results.append(any(needle in e for e in errs))
    check("2D 非法引用/状态全部拦截",
          all(results), str([(c[0], r) for c, r in zip(cases, results)]))

    evo = copy.deepcopy(base)
    evo.prestress_losses = {1: PrestressLoss2D(
        sigma_con=1.39e9, final_effective=True, c2d=1, stage_evolve=True)}
    evo.stages[0].prestresses[0].loss_ref = 1
    for i, st in enumerate(evo.stages):
        st.time = [7.0, 28.0, 100.0][i]
    errs_evo = evo.validate_model()
    dat_evo = evo.to_dat()
    check("2D STAGEEVOL=1 与生命周期同用通过校验并写两开关",
          not errs_evo and "STAGEEVOL=1" in dat_evo
          and "PRESTRESS_OFF=1:2" in dat_evo and "PRESTRESS_ON=1:2" in dat_evo,
          "; ".join(errs_evo))
    bad_zero = copy.deepcopy(evo); bad_zero.stages[1].time = 0.0
    bad_back = copy.deepcopy(evo); bad_back.stages[2].time = 20.0
    bad_app = copy.deepcopy(evo)
    bad_app.stages.append(Stage2D(id=4, prestress_release=[(1, 2)]))
    check("2D STAGEEVOL 生命周期阶段缺 TIME/倒退被拦截",
          any("TIME>0" in e for e in bad_zero.validate_model())
          and any("不能小于前一阶段" in e for e in bad_back.validate_model())
          and any("TIME>0" in e for e in bad_app.validate_model()))


def group_3d_validation() -> None:
    print("\n[3] 3D 生命周期引用/状态/STAGEEVOL 校验（离线）")
    base = _base_3d()
    base.stages.append(Stage3D(id=4, prestress_release=[(1, 1)]))
    base.stages.append(Stage3D(id=5, prestress_reactivate=[(1, 1)]))
    ModelSpec3D.model_validate(base.model_dump())

    def rejected(mutate, needle: str) -> bool:
        b = copy.deepcopy(base)
        mutate(b)
        try:
            ModelSpec3D.model_validate(b.model_dump())
        except ValueError as err:
            return needle in str(err)
        return False

    results = [
        rejected(lambda b: setattr(b.stages[3], "prestress_release", [(4, 1)]),
                 "只能引用更早阶段"),
        rejected(lambda b: setattr(b.stages[3], "prestress_release", [(1, 4)]),
                 "不存在的阶段束"),
        rejected(lambda b: setattr(b.stages[3], "prestress_release", [(1, 1), (1, 1)]),
                 "重复引用"),
        rejected(lambda b: setattr(b.stages[3], "prestress_reactivate", [(1, 1)]),
                 "同时放张和重新激活"),
        rejected(lambda b: (setattr(b.stages[4], "prestress_release", [(1, 1)]),
                            setattr(b.stages[4], "prestress_reactivate", [])),
                 "已处于放张状态"),
        rejected(lambda b: (setattr(b.stages[3], "prestress_release", []),
                            setattr(b.stages[3], "prestress_reactivate", [(1, 1)])),
                 "尚未放张"),
        rejected(lambda b: setattr(b.stages[3], "deactivate",
                                   [b.stages[0].prestress[0].elems[0]]),
                 "未激活单元"),
    ]

    def mix_evolve(b):
        b.prestress_losses = {1: PrestressLoss3D(
            sigma_con=1.39e9, final_effective=True, c2d=1, stage_evolve=True)}
        b.stages[0].prestress[0].loss_ref = 1
        for i, st in enumerate(b.stages):
            st.time = [7.0, 28.0, 100.0, 110.0, 120.0][i]

    check("3D 非法引用/状态全部拦截",
          all(results), str(results))

    evo3 = copy.deepcopy(base)
    mix_evolve(evo3)
    ModelSpec3D.model_validate(evo3.model_dump())
    errs_evo3, _ = validate_model_3d(evo3)
    dat_evo3 = evo3.to_dat()
    check("3D STAGEEVOL=1 与生命周期同用通过 Pydantic/模型校验并写两开关",
          not errs_evo3 and "STAGEEVOL=1" in dat_evo3
          and "PRESTRESS_OFF=1:1" in dat_evo3 and "PRESTRESS_ON=1:1" in dat_evo3,
          "; ".join(errs_evo3))
    bad3_zero = copy.deepcopy(evo3); bad3_zero.stages[3].time = 0.0
    bad3_back = copy.deepcopy(evo3); bad3_back.stages[4].time = 50.0
    check("3D STAGEEVOL 生命周期阶段缺 TIME/倒退被拦截",
          raises(lambda: ModelSpec3D.model_validate(bad3_zero.model_dump()),
                 ValueError, "TIME>0")
          and raises(lambda: ModelSpec3D.model_validate(bad3_back.model_dump()),
                     ValueError, "不能小于前一阶段"))

    # 界面/调用方可能在 Pydantic 构造后改阶段字段：validate_model_3d 必须再拦截。
    bm = copy.deepcopy(base)
    bm.stages[3].prestress_release = [(4, 1)]
    errs, _ = validate_model_3d(bm)
    check("3D validate_model_3d 拦截改字段后的非法生命周期",
          any("只能引用更早阶段" in e for e in errs), str(errs[-2:]))


def group_action_metadata() -> None:
    print("\n[4] 命名作用组合接纳生命周期并写审计元数据（离线）")
    m2 = _model_2d(True)
    info2 = A2._validate_base_spec(m2)
    expected2 = [
        {"stage": 2, "release": [[1, 2]], "reactivate": []},
        {"stage": 3, "release": [], "reactivate": [[1, 2]]},
    ]
    check("2D 阶段组合校验接受生命周期并返回元数据",
          info2.get("staged") is True
          and info2.get("stage_prestress_lifecycle") == expected2,
          str(info2.get("stage_prestress_lifecycle")))

    evo2 = copy.deepcopy(m2)
    evo2.prestress_losses = {1: PrestressLoss2D(
        sigma_con=1.39e9, final_effective=True, c2d=1, stage_evolve=True)}
    for ps in evo2.stages[0].prestresses:
        ps.loss_ref = 1
    for st, tm in zip(evo2.stages, (7.0, 30.0, 60.0)):
        st.time = tm
    info2e = A2._validate_base_spec(evo2)
    check("2D 命名作用组合接纳 STAGEEVOL+生命周期并记录阶段 TIME",
          info2e.get("stage_prestress_evolve") is True
          and info2e.get("stage_times") == [7.0, 30.0, 60.0]
          and info2e.get("stage_prestress_lifecycle") == expected2,
          str(info2e))
    bad2t = copy.deepcopy(evo2); bad2t.stages[1].time = 0.0
    bad2b = copy.deepcopy(evo2); bad2b.stages[2].time = 20.0
    check("2D STAGEEVOL 阶段组合拒绝缺 TIME 或倒退",
          raises(lambda: A2._validate_base_spec(bad2t), A2.ActionCombinationError,
                 "TIME>0")
          and raises(lambda: A2._validate_base_spec(bad2b), A2.ActionCombinationError,
                     "不能倒退"))
    bad_ref = copy.deepcopy(m2); bad_ref.stages[1].prestress_release = [(1, 9)]
    check("2D 阶段组合拒绝修改后的非法生命周期引用",
          raises(lambda: A2._validate_base_spec(bad_ref), A2.ActionCombinationError,
                 "不存在的阶段束"))

    m3 = _base_3d()
    m3.stages.append(Stage3D(id=4, prestress_release=[(2, 1), (1, 1)]))
    m3.stages.append(Stage3D(id=5, prestress_reactivate=[(1, 1)]))
    info3 = A3._validate_base_spec(m3)
    expected3 = [
        {"stage": 4, "release": [[1, 1], [2, 1]], "reactivate": []},
        {"stage": 5, "release": [], "reactivate": [[1, 1]]},
    ]
    check("3D 阶段组合校验接受生命周期并返回元数据",
          info3.get("staged") is True
          and info3.get("stage_prestress_lifecycle") == expected3,
          str(info3.get("stage_prestress_lifecycle")))
    bad3 = copy.deepcopy(m3)
    bad3.stages[3].prestress_release = [(4, 1)]
    check("3D 阶段组合拒绝修改后的非法生命周期引用",
          raises(lambda: A3._validate_base_spec(bad3), A3.ActionCombination3DError,
                 "只能引用更早阶段"))
    evo3 = copy.deepcopy(m3)
    evo3.prestress_losses = {1: PrestressLoss3D(
        sigma_con=1.39e9, final_effective=True, c2d=1, stage_evolve=True)}
    for st in evo3.stages[:3]:
        for ps in st.prestress:
            ps.loss_ref = 1
    for st, tm in zip(evo3.stages, (7.0, 30.0, 100.0, 120.0, 150.0)):
        st.time = tm
    info3e = A3._validate_base_spec(evo3)
    check("3D 命名作用组合接纳 STAGEEVOL+生命周期并记录阶段 TIME",
          info3e.get("stage_prestress_evolve") is True
          and info3e.get("stage_times") == [7.0, 30.0, 100.0, 120.0, 150.0]
          and info3e.get("stage_prestress_lifecycle") == expected3,
          str(info3e))
    bad3t = copy.deepcopy(evo3); bad3t.stages[3].time = 0.0
    bad3b = copy.deepcopy(evo3); bad3b.stages[4].time = 50.0
    check("3D STAGEEVOL 阶段组合拒绝缺 TIME 或倒退",
          raises(lambda: A3._validate_base_spec(bad3t), A3.ActionCombination3DError,
                 "TIME>0")
          and raises(lambda: A3._validate_base_spec(bad3b), A3.ActionCombination3DError,
                     "不能倒退"))

    # 审计文本：替身求解不重算物理，只确认组合结果与计算书会标出生命周期。
    kinds = {int(t.id): str(getattr(t.kind, "value", t.kind)).upper()
             for t in m2.elem_types}
    secs = sorted((int(e.id), end) for e in m2.elements
                  if kinds.get(int(e.type_id)) == "BEAM" for end in ("i", "j"))
    support_nodes = {int(b.node) for b in m2.boundaries
                     if 2 in _dof_set(b.dofs)}
    node = next(int(n.id) for n in m2.nodes if int(n.id) not in support_nodes)
    act = A2.LoadDeltaAction2D("P", (
        A2.LoadDeltaCase2D("P1", nodal_loads=(
            NodalLoadDef(node=node, dof=2, value=-1000.0),)),))
    rule = CombinationRule("ULS", "生命周期组合", 1.2, 1.0, {"P": 1.4}, "测试")
    seen = []

    def fake_solve(sp, out_dir, stem, timeout):
        del out_dir, stem, timeout
        seen.append(len(sp.stages))
        if len(sp.stages) > 1:
            return type("R", (), {"final_beam": {
                sec: {"N": 10.0, "My": 20.0, "Vz": 30.0} for sec in secs}})()
        return type("R", (), {"final_beam": {
            sec: {"N": 0.0, "My": 0.0, "Vz": 0.0} for sec in secs}})()

    orig = A2._solve_variant
    try:
        A2._solve_variant = fake_solve
        with tempfile.TemporaryDirectory(prefix="bs_lifecycle_combo_") as td:
            res = A2.solve_action_combinations_2d(m2, [act], [rule], Path(td) / "w")
    finally:
        A2._solve_variant = orig
    tables = ACR.action_combination_tables(res)
    note = tables["action_states_table"].get("note", "")
    check("2D 组合结果携带生命周期元数据且报告注明放张/重新激活",
          seen and seen[0] == 3
          and res.data.get("stage_prestress_lifecycle") == expected2
          and "阶段预应力生命周期" in note
          and "放张 1:2" in note and "重新激活 1:2" in note,
          note[-120:])


def group_frontend_config() -> None:
    print("\n[5] ModelDoc / 工作台阶段生命周期 JSON 前处理（离线）")
    from model_doc import ModelDoc
    from stage_lifecycle import StageLifecycleError, parse_stage_lifecycle

    lifecycle_json = (
        '[{"stage":4,"release":[[2,1],[1,1]]},'
        '{"stage":5,"reactivate":[[1,1]]}]')
    parsed = parse_stage_lifecycle(lifecycle_json)
    check("生命周期 JSON 规范化阶段顺序与引用",
          parsed == [
              {"stage": 4, "release": [(1, 1), (2, 1)], "reactivate": []},
              {"stage": 5, "release": [], "reactivate": [(1, 1)]},
          ], str(parsed))
    parsed_time = parse_stage_lifecycle(
        '[{"stage":4,"release":[[1,1]],"time":150},'
        '{"stage":5,"reactivate":[[1,1]],"time":200}]')
    check("生命周期 JSON 可选 time 规范化",
          parsed_time == [
              {"stage": 4, "release": [(1, 1)], "reactivate": [],
               "time": 150.0},
              {"stage": 5, "release": [], "reactivate": [(1, 1)],
               "time": 200.0},
          ], str(parsed_time))
    bad_payloads = [
        "not json", "{}", '[{"stage":0,"release":[[1,1]]}]',
        '[{"stage":4,"release":[[1,1,2]]}]',
        '[{"stage":4,"release":[[1,1]],"unknown":1}]',
        '[{"stage":4,"release":[]}]',
        '[{"stage":4,"release":[[1,1]]},{"stage":4,"reactivate":[[1,1]]}]',
        '[{"stage":4,"release":[[1,0]]}]',
        '[{"stage":4,"release":[[1,1]],"time":0}]',
        '[{"stage":4,"release":[[1,1]],"time":-5}]',
        '[{"stage":4,"release":[[1,1]],"time":"x"}]',
        '[{"stage":4,"release":[[1,1]],"time":true}]',
    ]
    rejected = []
    for raw in bad_payloads:
        try:
            parse_stage_lifecycle(raw)
        except StageLifecycleError:
            rejected.append(True)
        else:
            rejected.append(False)
    check("生命周期 JSON 非法格式/未知键/非正引用全部拒绝",
          all(rejected), str(rejected))

    from stage_lifecycle import apply_stage_lifecycle
    a_stages = [Stage2D(id=1), Stage2D(id=2)]
    apply_stage_lifecycle(
        a_stages,
        [{"stage": 2, "release": [[1, 1]], "time": 20.0},
         {"stage": 4, "reactivate": [[1, 1]], "time": 50.0}],
        lambda sid: Stage2D(id=sid))
    check("apply_stage_lifecycle 设置零龄期已有阶段与追加阶段 TIME",
          len(a_stages) == 4 and a_stages[1].time == 20.0
          and a_stages[3].time == 50.0)
    c_stages = [Stage2D(id=1, time=7.0), Stage2D(id=2, time=28.0)]
    check("apply_stage_lifecycle 不静默覆盖已有正龄期",
          raises(lambda: apply_stage_lifecycle(
              c_stages,
              [{"stage": 2, "release": [[1, 1]], "time": 30.0}],
              lambda sid: Stage2D(id=sid)),
              StageLifecycleError, "冲突"))

    p2 = {
        "span": 10.0, "n_spans": 3, "udl": 0.0, "self_weight": False,
        "staged": True, "stage_tension_kN": 500.0,
        "stage_tension_e": -0.25, "stage_tension_loss": 0.85,
        "lane": False, "stage_lifecycle_json": lifecycle_json,
    }
    doc2 = ModelDoc("beam_bridge", p2, dimension="2d")
    errs2 = doc2.validate()
    model2 = doc2.model
    dat2 = doc2.to_dat()
    check("2D ModelDoc 生命周期模型校验通过并追加阶段 4/5",
          not errs2 and len(model2.stages) == 5
          and model2.stages[3].prestress_release == [(1, 1), (2, 1)]
          and model2.stages[4].prestress_reactivate == [(1, 1)],
          "; ".join(errs2))
    check("2D ModelDoc .dat 写出 PRESTRESS_OFF/ON",
          "PRESTRESS_OFF=1:1,2:1" in dat2 and "PRESTRESS_ON=1:1" in dat2)
    doc2_plain = ModelDoc("beam_bridge", {**p2, "stage_lifecycle_json": ""},
                          dimension="2d")
    dat2_plain = doc2_plain.to_dat()
    check("2D ModelDoc 默认空生命周期零污染",
          "PRESTRESS_OFF=" not in dat2_plain
          and "PRESTRESS_ON=" not in dat2_plain
          and len(doc2_plain.model.stages) == 3)
    restored = ModelDoc.from_dict(doc2.to_dict())
    check("2D ModelDoc 工程 JSON 往返保留生命周期配置",
          restored.params.get("stage_lifecycle_json") == lifecycle_json
          and restored.to_dat() == dat2)
    check("2D ModelDoc 参数面板包含生命周期控件",
          any(f["key"] == "stage_lifecycle_json"
              for row in doc2.param_rows() for f in row))
    bad_ref2 = ModelDoc("beam_bridge", {
        **p2, "stage_lifecycle_json": '[{"stage":4,"release":[[1,2]]}]',
    }, dimension="2d")
    check("2D ModelDoc 拦截越界束号引用",
          any("不存在" in e for e in bad_ref2.validate()))
    bad_double2 = ModelDoc("beam_bridge", {
        **p2, "stage_lifecycle_json": (
            '[{"stage":4,"release":[[1,1]]},'
            '{"stage":5,"release":[[1,1]]}]'),
    }, dimension="2d")
    check("2D ModelDoc 拦截连续两次放张",
          any("已处于放张状态" in e for e in bad_double2.validate()))
    bad_no_tension = ModelDoc("beam_bridge", {
        **p2, "stage_tension_kN": 0.0, "stage_lifecycle_json": lifecycle_json,
    }, dimension="2d")
    check("2D ModelDoc 生命周期缺张拉力时明确拒绝",
          any("逐跨张拉力 > 0" in e for e in bad_no_tension.validate()))
    bad_json = ModelDoc("beam_bridge", {
        **p2, "stage_lifecycle_json": "not json",
    }, dimension="2d")
    check("2D ModelDoc 非法 JSON 返回中文错误而不抛异常",
          any("解析失败" in e for e in bad_json.validate()))
    prof_json = json.dumps(
        {"profile": "PARABOLIC", "e0": -0.25, "e1": -0.25, "sag": 0.45})
    doc2_prof = ModelDoc("beam_bridge", {
        **p2, "stage_tension_e": 0.0,
        "stage_tension_profile_json": prof_json,
    }, dimension="2d")
    dat2_prof = doc2_prof.to_dat()
    check("2D ModelDoc PROFILE+生命周期校验通过并写 PROFILE",
          doc2_prof.validate() == [] and "PROFILE=" in dat2_prof
          and "PRESTRESS_OFF=1:1,2:1" in dat2_prof,
          "; ".join(doc2_prof.validate())[:90])

    p3 = {
        "sp1": 10.0, "sp2": 10.0, "B": 12.0, "h": 2.5, "q": 20.0,
        "panel": 5.0, "n_lines": 3, "staged": True, "lane": False,
        "stage_tension_kN": 900.0, "stage_tension_e": -0.4,
        "stage_tension_s": 0.15, "stage_lifecycle_json": lifecycle_json,
    }
    doc3 = ModelDoc("beam_bridge", p3, dimension="3d")
    errs3 = doc3.validate()
    model3 = doc3.model
    dat3 = doc3.to_dat()
    check("3D ModelDoc 生命周期模型校验通过并追加阶段 4/5",
          not errs3 and len(model3.stages) == 5
          and model3.stages[3].prestress_release == [(1, 1), (2, 1)]
          and model3.stages[4].prestress_reactivate == [(1, 1)],
          "; ".join(errs3))
    check("3D ModelDoc .dat 写出 PRESTRESS_OFF/ON",
          "PRESTRESS_OFF=1:1,2:1" in dat3 and "PRESTRESS_ON=1:1" in dat3)
    doc3_prof = ModelDoc("beam_bridge", {
        **p3, "stage_tension_e": 0.0, "stage_tension_s": 0.0,
        "stage_tension_profile_json": prof_json,
    }, dimension="3d")
    dat3_prof = doc3_prof.to_dat()
    check("3D ModelDoc PROFILE+生命周期校验通过并写 PROFILE",
          doc3_prof.validate() == [] and "PROFILE=" in dat3_prof
          and "PRESTRESS_OFF=1:1,2:1" in dat3_prof,
          "; ".join(doc3_prof.validate())[:90])
    doc3_plain = ModelDoc("beam_bridge", {**p3, "stage_lifecycle_json": ""},
                          dimension="3d")
    check("3D ModelDoc 默认空生命周期零污染",
          "PRESTRESS_OFF=" not in doc3_plain.to_dat()
          and "PRESTRESS_ON=" not in doc3_plain.to_dat()
          and len(doc3_plain.model.stages) == 3)
    bad_ref3 = ModelDoc("beam_bridge", {
        **p3, "stage_lifecycle_json": '[{"stage":4,"release":[[1,4]]}]',
    }, dimension="3d")
    check("3D ModelDoc 拦截越界束号引用",
          any("不存在" in e for e in bad_ref3.validate()))
    check("3D ModelDoc 参数面板包含生命周期控件",
          any(f["key"] == "stage_lifecycle_json"
              for row in doc3.param_rows() for f in row))

    # 3D STAGEEVOL=1 与放张/重新激活：前 3 跨由 stage_time_days 给出，
    # 生命周期追加的阶段 4/5 用 entry.time 给龄期。
    age_loss = {
        "sigma_con": 1395e6, "Ep": 1.95e11, "Ec": 3.45e10, "fpk": 1860e6,
        "mu": 0.0, "k": 0.0, "theta": 0.0, "x": 0.0, "delta_l": 0.0,
        "l": 30.0, "t1": 0.0, "t2": 0.0, "sigma_pc4": 0.0,
        "sigma_pc6": 8e6, "psi": 0.0, "zeta": 0.3, "eps_cs": 0.0,
        "phi": 0.0, "rho": 0.005, "rho_ps": 1.0, "post": True,
        "rebar": False, "c2d": 1, "eps0": 0.529e-3, "phi0": 2.0,
        "c_rh": 55.0, "c_h": 100.0, "c_t0": 7.0, "c_ts": 3.0,
        "c_t": 100.0, "final_effective": True, "stage_evolve": True,
    }
    age_life = (
        '[{"stage":4,"release":[[1,1],[2,1],[3,1]],"time":150},'
        '{"stage":5,"reactivate":[[1,1],[2,1],[3,1]],"time":200}]')
    p3_age = {
        **p3, "stage_tension_loss": 1.0,
        "stage_loss_json": json.dumps(age_loss),
        "stage_time_days": "7, 30, 100",
        "stage_lifecycle_json": age_life,
    }
    doc3_age = ModelDoc("beam_bridge", p3_age, dimension="3d")
    errs3_age = doc3_age.validate()
    m3_age = doc3_age.model
    dat3_age = doc3_age.to_dat()
    check("3D ModelDoc STAGEEVOL+生命周期校验通过并写 5 阶段 TIME",
          not errs3_age
          and [s.time for s in m3_age.stages] == [7.0, 30.0, 100.0, 150.0, 200.0]
          and "STAGEEVOL=1" in dat3_age
          and "PRESTRESS_OFF=1:1,2:1,3:1" in dat3_age
          and "PRESTRESS_ON=1:1,2:1,3:1" in dat3_age,
          "; ".join(errs3_age))
    p3_no_time = {**p3_age, "stage_lifecycle_json":
                  '[{"stage":4,"release":[[1,1]]}]'}
    check("3D ModelDoc STAGEEVOL 生命周期追加阶段缺 time 被拦截",
          any("TIME" in e and ("> 0" in e or ">0" in e or "time" in e)
              for e in ModelDoc("beam_bridge", p3_no_time,
                                dimension="3d").validate()))
    p3_conflict = {**p3_age, "stage_lifecycle_json":
                   '[{"stage":3,"release":[[1,1]],"time":120}]'}
    check("3D ModelDoc STAGEEVOL 生命周期 time 冲突被拦截",
          any("冲突" in e for e in ModelDoc("beam_bridge", p3_conflict,
                                           dimension="3d").validate()))


def group_lifecycle_audit() -> None:
    print("\n[6] 生命周期审计、阶段预加力/PSC 与校核口径（离线）")
    import psc_stage_2d
    import tendon_geometry
    import workbench_config as WC
    from result_3d import SolveResult
    from solve_2d import Solve2DResult
    from stage_lifecycle import (final_status_text, lifecycle_report_table,
                                 lifecycle_summary)

    m_off = _model_2d(True)
    m_off.stages = m_off.stages[:2]
    for ps in m_off.stages[0].prestresses:
        ps.Ap = 1400e-6
        ps.Ep = 1.95e11
        ps.fpk = 1.86e9
    life_off = lifecycle_summary(m_off.stages, "prestresses")
    check("2D 生命周期摘要识别最终放张",
          life_off.get("has_lifecycle") is True
          and life_off["final_active"][(1, 1)] is True
          and life_off["final_active"][(1, 2)] is False
          and final_status_text(life_off, (1, 2)) == "最终已放张"
          and len(lifecycle_report_table(life_off)["rows"]) == 1)

    m_on = _model_2d(True)
    for ps in m_on.stages[0].prestresses:
        ps.Ap = 1400e-6
        ps.Ep = 1.95e11
        ps.fpk = 1.86e9
    life_on = lifecycle_summary(m_on.stages, "prestresses")
    check("2D 生命周期摘要识别重新激活",
          life_on["final_active"][(1, 2)] is True
          and (1, 2) in life_on["reactivated"]
          and final_status_text(life_on, (1, 2)) == "最终有效（重新激活）")

    force = {"status": "force_ok", "rows": [
        {"stage": 1, "id": 1, "P": 1.0e6, "PE": 850000.0},
        {"stage": 1, "id": 2, "P": 4.0e5, "PE": 400000.0},
    ]}
    psc_off = psc_stage_2d.evaluate(m_off, force)
    psc_on = psc_stage_2d.evaluate(m_on, force)
    psc_off_tab = psc_stage_2d.table(psc_off) or {}
    check("2D 阶段 PSC 表不把最终放张束判为信息性通过",
          psc_off.get("status") == "ok"
          and psc_off["rows"][0][-1] == "信息性通过"
          and psc_off["rows"][1][-1] == "最终已放张（不评估）"
          and psc_off["rows"][1][4] == "—"
          and "最终已放张" in str(psc_off_tab.get("note")),
          str(psc_off.get("rows")))
    check("2D 重新激活束恢复 PSC 比较",
          psc_on["rows"][1][-1] == "信息性通过")

    sf = Solve2DResult(
        prestress_lifecycle=life_off,
        prestress_stage_force={"status": "force_ok", "rows": [
            {"stage": 1, "id": 1, "SIGMA_CON": 1395e6,
             "P": 1.0e6, "LOSS": 0.85, "PE": 850000.0},
            {"stage": 1, "id": 2, "SIGMA_CON": 1395e6,
             "P": 4.0e5, "LOSS": 1.0, "PE": 400000.0},
        ]})
    sf_tab = sf.prestress_stage_force_tables()["prestress_stage_force_table"]
    check("2D 阶段有效预加力表增加最终状态列",
          sf_tab["headers"][-1] == "最终状态"
          and sf_tab["rows"][0][-1] == "最终有效"
          and sf_tab["rows"][1][-1] == "最终已放张"
          and len(sf.prestress_lifecycle_tables()) == 1)

    m3 = _base_3d()
    m3.stages.append(Stage3D(id=4, prestress_release=[(1, 1)]))
    m3.stages.append(Stage3D(id=5, prestress_reactivate=[(1, 2)]))
    life3 = lifecycle_summary(m3.stages, "prestress")
    check("3D 生命周期摘要保留最终状态与重新激活记录",
          life3["final_active"][(1, 1)] is False
          and life3["final_active"][(1, 2)] is True
          and (1, 2) in life3["reactivated"]
          and len(life3["events"]) == 2)

    t1 = tendon_geometry.TendonDef(
        id="G1-1", x0=0.0, x1=10.0, stage=1, ordinal=1, P=3.0e5,
        Ap=1400e-6, fpk=1.86e9)
    t2 = tendon_geometry.TendonDef(
        id="G1-2", x0=0.0, x1=10.0, stage=1, ordinal=2, P=3.0e5,
        Ap=1400e-6, fpk=1.86e9)
    tpsc = tendon_geometry.psc_check_table(
        [t1, t2], {(1, 1): {"Pe": 3.0e5}, (1, 2): {"Pe": 3.0e5}},
        final_active=life3["final_active"], lifecycle_used=True)
    check("3D PSC 表最终放张束不评估、重新激活束正常比较",
          tpsc["rows"][0][-1] == "最终已放张（不评估）"
          and tpsc["rows"][1][-1] == "信息性通过"
          and "最终已放张" in tpsc["note"], str(tpsc["rows"]))

    m3.tendons = [t1, t2]
    m3.stages[0].prestress[0].Ap = 1400e-6
    m3.stages[0].prestress[0].fpk = 1.86e9
    m3.stages[0].prestress[1].Ap = 1400e-6
    m3.stages[0].prestress[1].fpk = 1.86e9
    res3 = SolveResult(kind="grillage3d", solver="test", stage_prestress={
        (1, 1): {"Pe": 3.0e5}, (1, 2): {"Pe": 3.0e5}})
    tabs3 = res3.tables(m3)
    st3 = tabs3.get("stage_prestress_table") or {}
    check("3D 施工阶段预应力表与生命周期审计表同源",
          st3.get("headers", [])[-1] == "最终状态"
          and st3["rows"][0][-1] == "最终已放张"
          and st3["rows"][1][-1] == "最终有效（重新激活）"
          and len((tabs3.get("stage_prestress_lifecycle_table") or {}).get("rows") or []) == 2)
    checks3 = res3._checks_stage_prestress(m3)
    names3 = {c.name for c in checks3}
    strand = next((c for c in checks3 if c.name == "有效预应力未超过 0.75 fpk"), None)
    check("3D 校核区分最终有效与已放张束",
          "阶段预应力生命周期" in names3
          and "最终有效预应力合计" in names3
          and "阶段 1 有效预加力合计" not in names3
          and strand is not None and "1 束最终已放张" in strand.detail,
          getattr(strand, "detail", ""))

    # ACTIVE=0：状态行可选字段，默认兼容；PSC 表不得把最终放张束判为通过。
    import prestress_stage_state as PSS
    row_valid = ("STAGE1 T1 P1 SIGMA_CON=1395e6 T0=7 T=7 P=1000000 "
                 "LOSS=1 PE=1000000 SPE=1395e6 SL6=0")
    row_off = ("STAGE2 T1 P1 SIGMA_CON=1395e6 T0=7 T=100 P=1000000 "
               "LOSS=0.94 PE=940000 SPE=1311300000 SL6=0 ACTIVE=0")
    parsed_off = PSS.parse_rows([row_valid, row_off], source="test",
                                basis="2d_stage")
    tab_off = PSS.table(parsed_off) or {}
    check("状态解析 ACTIVE=0 为 inactive，缺省 ACTIVE 默认为有效",
          parsed_off.get("status") == "state_ok"
          and parsed_off["rows"][0]["active"] is True
          and parsed_off["rows"][1]["active"] is False)
    check("状态表有 ACTIVE=0 时增加状态列并说明理论值保留",
          len(tab_off.get("headers") or []) == 11
          and tab_off["headers"][-1] == "状态"
          and tab_off["rows"][1][-1] == "放张（ACTIVE=0）"
          and "理论龄期状态" in str(tab_off.get("note")))
    tab_plain = PSS.table(PSS.parse_rows([row_valid], source="test",
                                         basis="2d_stage")) or {}
    check("无 ACTIVE=0 时状态表保持原 10 列与旧说明",
          len(tab_plain.get("headers") or []) == 10
          and "状态" not in (tab_plain.get("headers") or [])
          and "ACTIVE" not in str(tab_plain.get("note")))
    bad_act = PSS.parse_rows([row_valid + " ACTIVE=2"], source="test",
                             basis="2d_stage")
    check("状态解析拒绝非法 ACTIVE 值",
          bad_act.get("status") == "state_invalid_value",
          str(bad_act.get("reason")))

    state_rows = [
        {"stage": 2, "tension_stage": 1, "id": 1,
         "SIGMA_CON": 1395e6, "T0": 7.0, "T": 100.0, "P": 1.0e6,
         "LOSS": 0.94, "PE": 940000.0, "SPE": 1311300000.0,
         "SL6": 0.0, "active": True},
        {"stage": 2, "tension_stage": 1, "id": 2,
         "SIGMA_CON": 1395e6, "T0": 7.0, "T": 100.0, "P": 4.0e5,
         "LOSS": 0.94, "PE": 376000.0, "SPE": 1311300000.0,
         "SL6": 0.0, "active": False},
    ]
    m_plain = _model_2d(False)
    for ps in m_plain.stages[0].prestresses:
        ps.Ap = 1400e-6
        ps.Ep = 1.95e11
        ps.fpk = 1.86e9
    ep_state = {"status": "state_ok", "source": "test",
                "basis": "2d_stage", "rows": state_rows}
    psc_state = psc_stage_2d.evaluate_state(m_plain, ep_state)
    check("2D evaluate_state 由 ACTIVE=0 标最终放张且保留理论 Pe",
          psc_state.get("status") == "ok"
          and psc_state["rows"][1][-1] == "最终已放张（不评估）"
          and psc_state["rows"][1][3] == "376.0"
          and psc_state["rows"][1][4] == "—"
          and psc_state.get("lifecycle_used") is True,
          str(psc_state.get("rows")))
    psc_state_tab = psc_stage_2d.state_table(psc_state) or {}
    check("2D 最终状态 PSC 表注明最终放张不评估",
          "最终已放张" in str(psc_state_tab.get("note")))

    e_rows = [
        {"stage": 2, "tension_stage": 1, "id": 1, "P": 3.0e5,
         "LOSS": 0.9, "PE": 270000.0, "SPE": 1255.5e6, "SL6": 0.0,
         "active": False},
        {"stage": 2, "tension_stage": 1, "id": 2, "P": 3.0e5,
         "LOSS": 0.9, "PE": 270000.0, "SPE": 1255.5e6, "SL6": 0.0,
         "active": True},
    ]
    e_tab = tendon_geometry.evolved_psc_check_table(
        [t1, t2], {"status": "state_ok", "rows": e_rows})
    check("3D evolved_psc_check_table 识别 ACTIVE=0 并保留理论 Pe",
          e_tab is not None
          and e_tab["rows"][0][-1] == "最终已放张（不评估）"
          and e_tab["rows"][0][3] == "270.0"
          and e_tab["rows"][1][-1] == "信息性通过"
          and "ACTIVE=0" in str(e_tab.get("note")),
          str(e_tab.get("rows") if e_tab else "None"))

    # 3D STAGEEVOL=1 + 生命周期：最终合计/张拉应力取最后阶段当前 PE，
    # 最终已放张束不参与比较；状态表/PSC 表同步显示 ACTIVE=0。
    loss3_age = PrestressLoss3D(
        sigma_con=1395e6, Ep=1.95e11, Ec=3.45e10, fpk=1860e6,
        mu=0.0, k=0.0, theta=0.0, x=0.0, delta_l=0.0, l=30.0,
        t1=0.0, t2=0.0, sigma_pc4=0.0, sigma_pc6=8e6, psi=0.0, zeta=0.3,
        eps_cs=0.0, phi=0.0, rho=0.005, rho_ps=1.0, post=True, rebar=False,
        c2d=1, eps0=0.529e-3, phi0=2.0, c_rh=55.0, c_h=100.0,
        c_t0=7.0, c_ts=3.0, c_t=100.0, final_effective=True,
        stage_evolve=True)
    m3e = copy.deepcopy(_base_3d())
    m3e.prestress_losses = {1: loss3_age}
    times3 = [7.0, 30.0, 60.0, 90.0, 120.0]
    for idx, st in enumerate(m3e.stages):
        st.time = times3[idx]
        for ps in st.prestress:
            ps.loss_ref = 1
            ps.loss = 1.0
            ps.Ap = 1400e-6
            ps.fpk = 1.86e9
    m3e.stages.append(Stage3D(id=4, time=90.0,
                              prestress_release=[(1, 1), (1, 2)]))
    m3e.stages.append(Stage3D(id=5, time=120.0,
                              prestress_reactivate=[(1, 2)]))
    for td in m3e.tendons:
        td.Ap = 1400e-6
        td.fpk = 1.86e9
    declared_ps = [(int(st.id), i, ps) for st in m3e.stages
                   for i, ps in enumerate(st.prestress, 1)]
    stage_pre = {(sid, i): {"Pe": float(ps.P)}
                 for sid, i, ps in declared_ps}
    st_rows = []
    for sid, i, ps in declared_ps:
        active = (sid, i) != (1, 1)
        ratio = 0.90 if (sid, i) == (1, 2) else 0.80
        pe = float(ps.P) * ratio
        st_rows.append({
            "stage": 5, "tension_stage": sid, "id": i,
            "SIGMA_CON": 1395e6, "T0": times3[sid - 1], "T": 120.0,
            "P": float(ps.P), "LOSS": ratio, "PE": pe,
            "SPE": 1395e6 * ratio, "SL6": 0.0, "active": active,
        })
    res3e = SolveResult(
        kind="grillage3d", solver="test", stage_prestress=stage_pre,
        stage_prestress_state={"status": "state_ok", "source": "test",
                               "rows": st_rows})
    checks3e = res3e._checks_stage_prestress(m3e)
    life3e = next((c for c in checks3e
                   if c.name == "阶段预应力生命周期"), None)
    total3e = next((c for c in checks3e if c.name == "最终有效预应力合计"), None)
    want_total = sum(r["PE"] for r in st_rows if r["active"])
    check("3D STAGEEVOL+生命周期最终有效合计取末阶段 PE 并排除放张束",
          total3e is not None
          and life3e is not None
          and close(total3e.value or 0.0, want_total, 1e-12, 1e-3)
          and "取 STAGEEVOL 最后阶段当前 PE" in total3e.detail
          and "最终已放张 1 束" in life3e.detail,
          f"{getattr(life3e, 'detail', '')}; {getattr(total3e, 'detail', '')}")
    strand3e = next((c for c in res3e._checks_strand_stress(m3e)
                     if c.name == "有效预应力未超过 0.75 fpk"), None)
    check("3D STAGEEVOL+生命周期张拉应力用末阶段 PE 并说明排除数量",
          strand3e is not None
          and "另有 1 束最终已放张" in strand3e.detail
          and "终态有效预加力取 STAGEEVOL 最后阶段当前 PE" in strand3e.detail,
          getattr(strand3e, "detail", ""))
    tabs3e = res3e.tables(m3e)
    pst3e = tabs3e.get("prestress_stage_state_table") or {}
    psc3e = tabs3e.get("prestress_state_psc_table") or {}
    check("3D STAGEEVOL+生命周期状态表与最终 PSC 表同步标出放张",
          pst3e.get("headers", [])[-1:] == ["状态"]
          and any(r[-1] == "放张（ACTIVE=0）" for r in pst3e.get("rows") or [])
          and any(r[-1] == "最终已放张（不评估）" for r in psc3e.get("rows") or [])
          and any(r[-1] == "信息性通过" for r in psc3e.get("rows") or []))
    check("工作台高级表清单登记生命周期审计表",
          "stage_prestress_lifecycle_table" in WC.ADVANCED_TABLE_KEYS
          and "prestress_lifecycle_tables" in WC._TABLE_METHODS_2D
          and any("stage_prestress_lifecycle_table" in names
                  for _label, names in WC.TABLE_GROUPS))


def group_real_kernels() -> None:
    print("\n[7] 真实 FEM-Eigen 2D/3D 生命周期求解与组合对拍")
    from solve_2d import solve_2d, stage_solver_available
    from stage_lifecycle import apply_stage_lifecycle
    if not stage_solver_available():
        print("  SKIP 真实 2D 生命周期（缺 example_stage.exe）")
    else:
        base, ids = _base_2d()
        ps1 = StagePrestressDef(elems=ids, P=1.0e6, E1=-0.25, E2=-0.25, loss=0.85)
        ps2 = StagePrestressDef(elems=ids, P=0.4e6, E1=0.15, E2=0.15, loss=1.0)
        s1 = Stage2D(id=1, activate=ids, prestresses=[ps1, ps2])

        def with_stages(stages):
            sp = copy.deepcopy(base)
            sp.stages = stages
            return sp

        sp_ref = with_stages([copy.deepcopy(s1), Stage2D(id=2)])
        sp_off = with_stages([
            copy.deepcopy(s1), Stage2D(id=2, prestress_release=[(1, 2)])])
        sp_on = with_stages([
            copy.deepcopy(s1),
            Stage2D(id=2, prestress_release=[(1, 2)]),
            Stage2D(id=3, prestress_reactivate=[(1, 2)]),
        ])
        sp_all_off = with_stages([
            copy.deepcopy(s1),
            Stage2D(id=2, prestress_release=[(1, 1), (1, 2)]),
        ])
        s1_only1 = Stage2D(id=1, activate=ids, prestresses=[ps1])
        sp_only1 = with_stages([copy.deepcopy(s1_only1), Stage2D(id=2)])

        with tempfile.TemporaryDirectory(prefix="bs_lifecycle_2d_") as td:
            tmp = Path(td)
            r_ref = solve_2d(sp_ref, out_dir=tmp / "ref", dat_name="ref.dat")
            r_off = solve_2d(sp_off, out_dir=tmp / "off", dat_name="off.dat")
            r_on = solve_2d(sp_on, out_dir=tmp / "on", dat_name="on.dat")
            r_alloff = solve_2d(sp_all_off, out_dir=tmp / "alloff", dat_name="alloff.dat")
            r_only1 = solve_2d(sp_only1, out_dir=tmp / "only1", dat_name="only1.dat")

            def same_beam(a, b):
                if set(a.final_beam) != set(b.final_beam):
                    return False
                return all(close(a.final_beam[sec][c], b.final_beam[sec][c], 1e-5, 1e-2)
                           for sec in a.final_beam for c in ("N", "My", "Vz"))

            ref_scale = max(abs(v) for f in r_ref.final_beam.values()
                            for v in f.values())
            off_scale = max(abs(v) for f in r_alloff.final_beam.values()
                            for v in f.values())
            check("真实 2D 张拉→放张→重新激活恢复参考试件",
                  ref_scale > 1e3 and same_beam(r_ref, r_on),
                  f"ref_scale={ref_scale:.6g}")
            check("真实 2D 选择性放张只移除目标束（与仅第1束试件一致）",
                  same_beam(r_off, r_only1),
                  f"offN={r_off.final_beam[ids[0],'i']['N']:.6g}")
            check("真实 2D 全部放张后成桥内力归零",
                  off_scale < 1e-2, f"max={off_scale:.3e}")

            info = A2._validate_base_spec(sp_on)
            support_nodes = {int(b.node) for b in sp_on.boundaries
                             if 2 in _dof_set(b.dofs)}
            free_node = next(int(n.id) for n in sp_on.nodes
                             if int(n.id) not in support_nodes)
            act = A2.LoadDeltaAction2D("P", (A2.LoadDeltaCase2D("P1", nodal_loads=(
                NodalLoadDef(node=free_node, dof=2, value=-100.0),)),))
            rule = CombinationRule("ULS", "真实2D生命周期", 1.2, 1.0,
                                   {"P": 1.4}, "生命周期真跑")
            combo = A2.solve_action_combinations_2d(sp_on, [act], [rule], tmp / "combo")
            sec = sorted(combo.permanent_states)[0]
            ok_g = all(close(combo.permanent_states[sec][0].components[c],
                             r_on.final_beam[sec][c], 1e-5, 1e-2)
                       for c in ("N", "My", "Vz"))
            check("真实 2D 命名组合 G 直接消费重新激活后的最终累计",
                  ok_g and combo.data.get("stage_prestress_lifecycle") == info.get(
                      "stage_prestress_lifecycle"), f"sec={sec}")

            # 2D 非线性正装：等价预张拉放张/激活同样由累计荷载闭环。
            nl_on = copy.deepcopy(sp_on)
            nl_on.analysis = "NONLINEAR"
            nl_on.nonlinear_load_steps = 2
            nl_ref = copy.deepcopy(sp_ref)
            nl_ref.analysis = "NONLINEAR"
            nl_ref.nonlinear_load_steps = 2
            nl_off = copy.deepcopy(sp_all_off)
            nl_off.analysis = "NONLINEAR"
            nl_off.nonlinear_load_steps = 2
            r_nl_on = solve_2d(nl_on, out_dir=tmp / "nl_on", dat_name="nl_on.dat")
            r_nl_ref = solve_2d(nl_ref, out_dir=tmp / "nl_ref", dat_name="nl_ref.dat")
            r_nl_off = solve_2d(nl_off, out_dir=tmp / "nl_off", dat_name="nl_off.dat")
            nl_off_scale = max(abs(v) for f in r_nl_off.final_beam.values()
                               for v in f.values())
            check("真实 2D 非线性正装放张/重新激活恢复参考试件",
                  same_beam(r_nl_ref, r_nl_on),
                  f"onN={r_nl_on.final_beam[ids[0],'i']['N']:.6g}")
            check("真实 2D 非线性正装全部放张归零",
                  nl_off_scale < 1e-2, f"max={nl_off_scale:.3e}")

        # ModelDoc 前处理链：JSON → Stage2D → .dat → 真实阶段求解。
        from model_doc import ModelDoc
        p_doc = {
            "span": 10.0, "n_spans": 2, "udl": 0.0, "self_weight": False,
            "staged": True, "stage_tension_kN": 500.0,
            "stage_tension_e": -0.25, "stage_tension_loss": 0.85, "lane": False,
        }
        doc_off = ModelDoc("beam_bridge", {
            **p_doc, "stage_lifecycle_json":
                '[{"stage":3,"release":[[1,1],[2,1]]}]',
        }, dimension="2d")
        doc_on = ModelDoc("beam_bridge", {
            **p_doc, "stage_lifecycle_json":
                '[{"stage":3,"release":[[1,1],[2,1]]},'
                '{"stage":4,"reactivate":[[1,1]]}]',
        }, dimension="2d")
        with tempfile.TemporaryDirectory(prefix="bs_lifecycle_doc2d_") as td:
            tmp = Path(td)
            r_off = solve_2d(doc_off.model, out_dir=tmp / "off", dat_name="off.dat")
            r_on = solve_2d(doc_on.model, out_dir=tmp / "on", dat_name="on.dat")
            ref_spec = copy.deepcopy(doc_on.model)
            ref_spec.stages = ref_spec.stages[:2]
            ref_spec.stages[1].prestresses = []
            r_ref = solve_2d(ref_spec, out_dir=tmp / "ref", dat_name="ref.dat")

            def same(a, b):
                return set(a.final_beam) == set(b.final_beam) and all(
                    close(a.final_beam[sec][c], b.final_beam[sec][c], 1e-5, 1e-2)
                    for sec in a.final_beam for c in ("N", "My", "Vz"))

            off_scale = max(abs(v) for f in r_off.final_beam.values()
                            for v in f.values())
            check("真实 2D ModelDoc 生命周期 JSON 全部放张归零",
                  off_scale < 1e-2, f"max={off_scale:.3e}")
            check("真实 2D ModelDoc 重新激活最终 G 与对应参考模型一致",
                  same(r_on, r_ref))

            # 真实 example_stage --stage-prestress-force：最终放张束在 PSC/预览表
            # 中不得再被标成信息性通过。
            rel_spec = copy.deepcopy(base)
            rel_ids = [int(e.id) for e in rel_spec.elements]
            rel_spec.stages = [
                Stage2D(id=1, activate=rel_ids, prestresses=[
                    StagePrestressDef(elems=rel_ids, P=1.0e6, E1=-0.25,
                                      E2=-0.25, loss=0.85, Ap=1400e-6,
                                      Ep=1.95e11, fpk=1.86e9)]),
                Stage2D(id=2, prestress_release=[(1, 1)]),
            ]
            r_rel = solve_2d(rel_spec, out_dir=tmp / "rel", dat_name="rel.dat",
                             stage_force_detail=True)
            rt_force = r_rel.prestress_stage_force_tables().get(
                "prestress_stage_force_table") or {}
            rt_psc = r_rel.prestress_stage_psc_tables().get(
                "prestress_stage_psc_table") or {}
            check("真实 2D 阶段预加力/PSC 表识别最终已放张",
                  rt_force.get("headers", [])[-1] == "最终状态"
                  and rt_force["rows"][0][-1] == "最终已放张"
                  and rt_psc["rows"][0][-1] == "最终已放张（不评估）"
                  and bool(r_rel.prestress_lifecycle_tables()),
                  str(rt_psc.get("rows")))

            # 2D STAGEEVOL=1 + 生命周期：放张阶段仅保留理论龄期状态，结构归零；
            # 重新激活按 t=200 当前有效力恢复，与直接在 t=200 张拉的参考一致。
            age_loss2 = PrestressLoss2D(
                sigma_con=1395e6, Ep=1.95e11, Ec=3.45e10, fpk=1860e6,
                mu=0.0, k=0.0, theta=0.0, x=0.0, delta_l=0.0, l=30.0,
                t1=0.0, t2=0.0, sigma_pc4=0.0, sigma_pc6=8e6, psi=0.0,
                zeta=0.3, eps_cs=0.0, phi=0.0, rho=0.005, rho_ps=1.0,
                post=True, rebar=False, c2d=1, eps0=0.529e-3, phi0=2.0,
                c_rh=55.0, c_h=100.0, c_t0=7.0, c_ts=3.0, c_t=100.0,
                final_effective=True, stage_evolve=True)
            age_ps = StagePrestressDef(
                elems=ids, P=1.0e6, E1=-0.25, E2=-0.25, loss=1.0,
                loss_ref=1, Ap=1400e-6, Ep=1.95e11, fpk=1.86e9)

            def age_spec2(stages):
                sp = copy.deepcopy(base)
                sp.prestress_losses = {1: age_loss2}
                sp.stages = stages
                return sp

            sp_age_ref = age_spec2([
                Stage2D(id=1, activate=ids, time=7.0,
                        prestresses=[copy.deepcopy(age_ps)]),
                Stage2D(id=2, time=200.0),
            ])
            sp_age_off = age_spec2([
                Stage2D(id=1, activate=ids, time=7.0,
                        prestresses=[copy.deepcopy(age_ps)]),
                Stage2D(id=2, time=100.0, prestress_release=[(1, 1)]),
            ])
            sp_age_on = age_spec2([
                Stage2D(id=1, activate=ids, time=7.0,
                        prestresses=[copy.deepcopy(age_ps)]),
                Stage2D(id=2, time=100.0, prestress_release=[(1, 1)]),
                Stage2D(id=3, time=200.0, prestress_reactivate=[(1, 1)]),
            ])
            r_age_ref = solve_2d(sp_age_ref, out_dir=tmp / "age_ref",
                                 dat_name="age_ref.dat")
            r_age_off = solve_2d(sp_age_off, out_dir=tmp / "age_off",
                                 dat_name="age_off.dat")
            r_age_on = solve_2d(sp_age_on, out_dir=tmp / "age_on",
                                dat_name="age_on.dat")
            off_age_scale = max(abs(v) for f in r_age_off.final_beam.values()
                                for v in f.values())
            check("真实 2D STAGEEVOL+生命周期放张后结构归零",
                  off_age_scale < 1e-2, f"max={off_age_scale:.3e}")
            check("真实 2D STAGEEVOL+生命周期重新激活按 t=200 恢复参考",
                  same_beam(r_age_ref, r_age_on))
            st_off_rows = r_age_off.prestress_stage_state.get("rows") or []
            st_off_tab = r_age_off.prestress_stage_state_tables().get(
                "prestress_stage_state_table") or {}
            psc_off_ev = r_age_off.prestress_stage_state_psc_tables().get(
                "prestress_state_psc_table") or {}
            check("真实 2D STAGEEVOL 放张阶段状态解析为 inactive 且保留理论 Pe",
                  r_age_off.prestress_stage_state.get("status") == "state_ok"
                  and bool(st_off_rows) and st_off_rows[-1]["active"] is False
                  and 0.0 < st_off_rows[-1]["PE"] < 1.0e6
                  and st_off_tab.get("headers", [])[-1:] == ["状态"]
                  and st_off_tab["rows"][-1][-1] == "放张（ACTIVE=0）"
                  and psc_off_ev["rows"][0][-1] == "最终已放张（不评估）"
                  and psc_off_ev["rows"][0][3] != "—",
                  str(psc_off_ev.get("rows")))
            state_file = tmp / "age_off" / "age_off.stage.state.txt"
            check("真实 2D example_stage 状态文件写出 ACTIVE=0",
                  state_file.is_file()
                  and "ACTIVE=0" in state_file.read_text(encoding="utf-8"))
            st_on_rows = r_age_on.prestress_stage_state.get("rows") or []
            check("真实 2D STAGEEVOL 重新激活后状态恢复 active",
                  bool(st_on_rows) and st_on_rows[-1]["active"] is True
                  and st_on_rows[-1]["tension_stage"] == 1
                  and abs(st_on_rows[-1]["T0"] - 7.0) < 1e-12
                  and abs(st_on_rows[-1]["T"] - 200.0) < 1e-12)

            # 2D 非线性正装同一组合。
            nl_age_on = copy.deepcopy(sp_age_on)
            nl_age_on.analysis = "NONLINEAR"
            nl_age_on.nonlinear_load_steps = 2
            nl_age_ref = copy.deepcopy(sp_age_ref)
            nl_age_ref.analysis = "NONLINEAR"
            nl_age_ref.nonlinear_load_steps = 2
            r_nl_age_on = solve_2d(nl_age_on, out_dir=tmp / "nl_age_on",
                                   dat_name="nl_age_on.dat")
            r_nl_age_ref = solve_2d(nl_age_ref, out_dir=tmp / "nl_age_ref",
                                    dat_name="nl_age_ref.dat")
            check("真实 2D 非线性 STAGEEVOL+生命周期恢复参考试件",
                  same_beam(r_nl_age_ref, r_nl_age_on))

            # 2D PROFILE + 生命周期：同一组逐节点荷载精确反向/恢复，
            # 并与 STAGEEVOL 当前龄期有效力联动。
            prof_json = json.dumps({"profile": "PARABOLIC", "e0": -0.25, "e1": -0.25, "sag": 0.45})
            prof_base = build_beam_bridge(
                span=10.0, n_spans=2, n_elem=4, udl_kN=0.0, gravity=0.0,
                staged=True, stage_tension_kN=1000.0,
                stage_tension_profile=prof_json, lane=False)
            prof_off = copy.deepcopy(prof_base)
            apply_stage_lifecycle(
                prof_off.stages,
                [{"stage": 3, "release": [[1, 1], [2, 1]]}],
                lambda sid: Stage2D(id=sid))
            prof_on = copy.deepcopy(prof_base)
            apply_stage_lifecycle(
                prof_on.stages,
                [{"stage": 3, "release": [[1, 1], [2, 1]]},
                 {"stage": 4, "reactivate": [[1, 1], [2, 1]]}],
                lambda sid: Stage2D(id=sid))
            r_p_base = solve_2d(prof_base, out_dir=tmp / "p_ref", dat_name="p_ref.dat")
            r_p_off = solve_2d(prof_off, out_dir=tmp / "p_off", dat_name="p_off.dat",
                               stage_force_detail=True)
            r_p_on = solve_2d(prof_on, out_dir=tmp / "p_on", dat_name="p_on.dat")
            p_off_scale = max(abs(v) for f in r_p_off.final_beam.values() for v in f.values())
            check("真实 2D PROFILE 生命周期放张归零并重新激活恢复参考",
                  p_off_scale < 1e-2 and same_beam(r_p_base, r_p_on)
                  and "PROFILE=" in prof_on.to_dat()
                  and "PRESTRESS_OFF=1:1,2:1" in prof_on.to_dat()
                  and "PRESTRESS_ON=1:1,2:1" in prof_on.to_dat(),
                  f"off={p_off_scale:.3e}")
            psc_p_off = r_p_off.prestress_stage_psc_tables().get(
                "prestress_stage_psc_table") or {}
            check("真实 2D PROFILE 放张束 PSC 表标最终已放张且束长可算",
                  bool(psc_p_off.get("rows"))
                  and all(row[-1] == "最终已放张（不评估）" for row in psc_p_off["rows"])
                  and all(row[6] != "—" for row in psc_p_off["rows"]),
                  str(psc_p_off.get("rows")))

            nl_prof_ref = copy.deepcopy(prof_base)
            nl_prof_ref.analysis = "NONLINEAR"
            nl_prof_ref.nonlinear_load_steps = 2
            nl_prof_on = copy.deepcopy(prof_on)
            nl_prof_on.analysis = "NONLINEAR"
            nl_prof_on.nonlinear_load_steps = 2
            r_nlp_ref = solve_2d(nl_prof_ref, out_dir=tmp / "nlp_ref", dat_name="nlp_ref.dat")
            r_nlp_on = solve_2d(nl_prof_on, out_dir=tmp / "nlp_on", dat_name="nlp_on.dat")
            check("真实 2D 非线性 PROFILE 生命周期恢复参考",
                  same_beam(r_nlp_ref, r_nlp_on),
                  f"onN={r_nlp_on.final_beam[ids[0],'i']['N']:.6g}")

            def prof_age_spec(stages):
                sp = copy.deepcopy(prof_base)
                sp.prestress_losses = {1: age_loss2}
                sp.stages = stages
                for st in sp.stages:
                    for ps in st.prestresses:
                        ps.loss_ref = 1
                        ps.loss = 1.0
                        ps.Ap = 1400e-6
                        ps.Ep = 1.95e11
                        ps.fpk = 1.86e9
                return sp

            p_age_s1 = copy.deepcopy(prof_base.stages[0])
            p_age_s2 = copy.deepcopy(prof_base.stages[1])
            p_age_s1.time = 7.0
            p_age_s2.time = 30.0
            p_age_ref = prof_age_spec([
                copy.deepcopy(p_age_s1), copy.deepcopy(p_age_s2),
                Stage2D(id=3, time=200.0)])
            p_age_off = prof_age_spec([
                copy.deepcopy(p_age_s1), copy.deepcopy(p_age_s2),
                Stage2D(id=3, time=100.0, prestress_release=[(1, 1), (2, 1)])])
            p_age_on = prof_age_spec([
                copy.deepcopy(p_age_s1), copy.deepcopy(p_age_s2),
                Stage2D(id=3, time=100.0, prestress_release=[(1, 1), (2, 1)]),
                Stage2D(id=4, time=200.0, prestress_reactivate=[(1, 1), (2, 1)])])
            r_pa_ref = solve_2d(p_age_ref, out_dir=tmp / "pa_ref", dat_name="pa_ref.dat")
            r_pa_off = solve_2d(p_age_off, out_dir=tmp / "pa_off", dat_name="pa_off.dat")
            r_pa_on = solve_2d(p_age_on, out_dir=tmp / "pa_on", dat_name="pa_on.dat")
            p_age_off_scale = max(abs(v) for f in r_pa_off.final_beam.values() for v in f.values())
            check("真实 2D STAGEEVOL+PROFILE 生命周期放张归零/按 t=200 恢复",
                  p_age_off_scale < 1e-2 and same_beam(r_pa_ref, r_pa_on),
                  f"off={p_age_off_scale:.3e}")

    import fem_eigen_3d
    if not fem_eigen_3d.fem_eigen_3d_available():
        print("  SKIP 真实 3D 生命周期（缺 example_3d_grillage.exe）")
    else:
        m_ref, m_off, m_on, m_partial, m_no_first, refs = _flat_3d_models()
        with tempfile.TemporaryDirectory(prefix="bs_lifecycle_3d_") as td:
            tmp = Path(td)
            r_ref = fem_eigen_3d.solve_3d(m_ref, tmp / "ref", "ref.dat")
            r_off = fem_eigen_3d.solve_3d(m_off, tmp / "off", "off.dat")
            r_on = fem_eigen_3d.solve_3d(m_on, tmp / "on", "on.dat")
            r_part = fem_eigen_3d.solve_3d(m_partial, tmp / "part", "part.dat")
            r_nofirst = fem_eigen_3d.solve_3d(m_no_first, tmp / "nofirst", "nofirst.dat")

            comps = ("N", "Vy", "Vz", "T", "My", "Mz")

            def same_beam(a, b):
                if set(a["final_beam"]) != set(b["final_beam"]):
                    return False
                return all(close(a["final_beam"][sec].get(c, 0.0),
                                 b["final_beam"][sec].get(c, 0.0), 1e-5, 1e-2)
                           for sec in a["final_beam"] for c in comps)

            def max_abs(raw):
                return max(abs(f.get(c, 0.0)) for f in raw["final_beam"].values()
                           for c in comps)

            check("真实 3D 直线/曲线束张拉→放张→重新激活恢复参考试件",
                  max_abs(r_ref) > 1e3 and same_beam(r_ref, r_on),
                  f"max_ref={max_abs(r_ref):.6g}, n={len(refs)}")
            check("真实 3D 全部放张后累计六分量归零",
                  max_abs(r_off) < 1e-2, f"max={max_abs(r_off):.3e}")
            check("真实 3D 选择性放张只移除目标束",
                  same_beam(r_part, r_nofirst))

            info = A3._validate_base_spec(m_on)
            check("真实 3D 阶段组合校验返回生命周期审计清单",
                  info.get("stage_prestress_lifecycle") == [
                      {"stage": 2, "release": [[1, j] for j in range(1, len(refs) + 1)],
                       "reactivate": []},
                      {"stage": 3, "release": [],
                       "reactivate": [[1, j] for j in range(1, len(refs) + 1)]},
                  ])
            node = min(m_on.nodes, key=lambda n: (n.x - 15.0) ** 2 + n.y ** 2)
            act = A3.LoadDeltaAction3D("P", (A3.NodalLoadCase3D("P1", (
                NodalLoad3D(node=node.id, dof=3, value=-10e3),)),))
            rule = CombinationRule("ULS", "真实3D生命周期", 1.2, 1.0,
                                   {"P": 1.4}, "生命周期真跑")
            combo = A3.solve_action_combinations_3d(m_on, [act], [rule], tmp / "combo")
            sec = sorted(combo.envelopes)[0]
            ok_g = all(close(combo.permanent_states[sec][0].components[c],
                             r_on["final_beam"][sec].get(c, 0.0), 1e-5, 1e-2)
                       for c in comps)
            check("真实 3D 命名组合 G 直接消费重新激活后的最终六分量",
                  ok_g and combo.data.get("stage_prestress_lifecycle") == info.get(
                      "stage_prestress_lifecycle"), f"sec={sec}")

            # 3D 非线性正装（example_3d_stage_nl）：全量平衡 psKeep 下放张/激活。
            import fem_eigen_stage_nl
            if fem_eigen_stage_nl.stage_nl_available():
                r_nl_ref = fem_eigen_stage_nl.solve_staged_result(
                    m_ref, tmp / "nl_ref", "nl_ref.dat")
                r_nl_off = fem_eigen_stage_nl.solve_staged_result(
                    m_off, tmp / "nl_off", "nl_off.dat")
                r_nl_on = fem_eigen_stage_nl.solve_staged_result(
                    m_on, tmp / "nl_on", "nl_on.dat")

                def nl_max(raw):
                    return max(abs(f.get(c, 0.0)) for f in raw.final_beam.values()
                               for c in comps)

                check("真实 3D 非线性正装放张/重新激活恢复参考试件",
                      r_nl_ref.converged and r_nl_on.converged
                      and same_beam({"final_beam": r_nl_ref.final_beam},
                                    {"final_beam": r_nl_on.final_beam}),
                      f"ok={r_nl_ref.ok}/{r_nl_on.ok}")
                check("真实 3D 非线性正装全部放张归零",
                      r_nl_off.converged and nl_max(r_nl_off) < 1e-2,
                      f"max={nl_max(r_nl_off):.3e}")
            else:
                print("  SKIP 真实 3D 非线性生命周期（缺 example_3d_stage_nl.exe）")

            # 3D PROFILE + 生命周期：固定有效系数（线性/非线性正装）放张/恢复。
            p3_prof_json = json.dumps({"profile": "PARABOLIC", "e0": -0.25, "e1": -0.25, "sag": 0.45})
            p3_base = build_box_grillage_3d(
                spans=(10.0, 10.0, 10.0), B=12.0, n_lines=3, panel=5.0,
                q_deck=0.0, staged=True, stage_tension_kN=900.0,
                stage_tension_profile=p3_prof_json, lane_code="")
            p3_refs = [[k, j] for k in (1, 2, 3) for j in (1, 2, 3)]
            p3_off = copy.deepcopy(p3_base)
            p3_off.stages.append(Stage3D(id=4, prestress_release=p3_refs))
            p3_on = copy.deepcopy(p3_off)
            p3_on.stages.append(Stage3D(id=5, prestress_reactivate=p3_refs))
            r3_base = fem_eigen_3d.solve_3d(p3_base, tmp / "p3_ref", "p3_ref.dat")
            r3_off = fem_eigen_3d.solve_3d(p3_off, tmp / "p3_off", "p3_off.dat")
            r3_on = fem_eigen_3d.solve_3d(p3_on, tmp / "p3_on", "p3_on.dat")
            r3_off_axial = max(abs(f.get("N", 0.0))
                               for f in r3_off["final_beam"].values())
            check("真实 3D PROFILE 生命周期放张归零并重新激活恢复参考",
                  validate_model_3d(p3_on)[0] == []
                  and r3_off_axial < 1e-2 and same_beam(r3_base, r3_on)
                  and "PROFILE=" in p3_on.to_dat()
                  and "PRESTRESS_OFF=1:1,1:2,1:3,2:1,2:2,2:3,3:1,3:2,3:3" in p3_on.to_dat()
                  and "PRESTRESS_ON=1:1,1:2,1:3,2:1,2:2,2:3,3:1,3:2,3:3" in p3_on.to_dat(),
                  f"off_axial={r3_off_axial:.3e}")
            import fem_eigen_stage_nl
            if fem_eigen_stage_nl.stage_nl_available():
                rn3_ref = fem_eigen_stage_nl.solve_staged_result(
                    p3_base, tmp / "p3_nl_ref", "p3_nl_ref.dat")
                rn3_off = fem_eigen_stage_nl.solve_staged_result(
                    p3_off, tmp / "p3_nl_off", "p3_nl_off.dat")
                rn3_on = fem_eigen_stage_nl.solve_staged_result(
                    p3_on, tmp / "p3_nl_on", "p3_nl_on.dat")
                rn3_off_scale = max(abs(f.get(c, 0.0))
                                    for f in rn3_off.final_beam.values()
                                    for c in comps)
                check("真实 3D 非线性 PROFILE 生命周期放张归零/恢复参考",
                      rn3_ref.converged and rn3_on.converged
                      and rn3_off_scale < 1e-2
                      and same_beam({"final_beam": rn3_ref.final_beam},
                                    {"final_beam": rn3_on.final_beam}),
                      f"off={rn3_off_scale:.3e}")
            else:
                print("  SKIP 真实 3D 非线性 PROFILE 生命周期（缺 exe）")

        # ModelDoc 3D 前处理链：JSON → Stage3D → .dat → 真实三维阶段求解。
        from model_doc import ModelDoc
        p_doc3 = {
            "sp1": 10.0, "sp2": 10.0, "B": 12.0, "h": 2.5, "q": 20.0,
            "panel": 5.0, "n_lines": 3, "staged": True, "lane": False,
            "stage_tension_kN": 900.0, "stage_tension_e": -0.4,
            "stage_tension_s": 0.15,
        }
        all_refs3 = [[k, j] for k in (1, 2, 3) for j in (1, 2, 3)]
        import json as _json
        doc3_life = ModelDoc("beam_bridge", {
            **p_doc3, "stage_lifecycle_json": _json.dumps(
                [{"stage": 4, "release": all_refs3}]),
        }, dimension="3d")
        doc3_plain = ModelDoc("beam_bridge", p_doc3, dimension="3d")
        with tempfile.TemporaryDirectory(prefix="bs_lifecycle_doc3d_") as td:
            tmp = Path(td)
            r_life = fem_eigen_3d.solve_3d(doc3_life.model, tmp / "life", "life.dat")
            r_plain = fem_eigen_3d.solve_3d(doc3_plain.model, tmp / "plain", "plain.dat")
            diff = max(abs((r_life["final_beam"].get(sec, {}).get(c, 0.0))
                           - (r_plain["final_beam"].get(sec, {}).get(c, 0.0)))
                       for sec in set(r_life["final_beam"]) | set(r_plain["final_beam"])
                       for c in comps)
            check("真实 3D ModelDoc 生命周期 JSON 进入 .dat 并改变最终六分量",
                  bool(r_life.get("final_beam")) and diff > 1.0,
                  f"max_diff={diff:.6g}")

        # 真实 3D STAGEEVOL=1 + 生命周期：前 3 跨 t0=7/30/100，阶段 4 在
        # t=150 全放张，阶段 5 在 t=200 重新激活；参考模型直接在 t=200
        # 取当前龄期有效力。
        age_loss3 = PrestressLoss3D(
            sigma_con=1395e6, Ep=1.95e11, Ec=3.45e10, fpk=1860e6,
            mu=0.0, k=0.0, theta=0.0, x=0.0, delta_l=0.0, l=30.0,
            t1=0.0, t2=0.0, sigma_pc4=0.0, sigma_pc6=8e6, psi=0.0,
            zeta=0.3, eps_cs=0.0, phi=0.0, rho=0.005, rho_ps=1.0,
            post=True, rebar=False, c2d=1, eps0=0.529e-3, phi0=2.0,
            c_rh=55.0, c_h=100.0, c_t0=7.0, c_ts=3.0, c_t=100.0,
            final_effective=True, stage_evolve=True)
        age_all_refs = [[k, j] for k in (1, 2, 3) for j in (1, 2, 3)]

        def age_3d_base():
            return build_box_grillage_3d(
                spans=(10.0, 10.0, 10.0), B=12.0, n_lines=3, panel=5.0,
                q_deck=0.0, staged=True, stage_times_days=(7.0, 30.0, 100.0),
                stage_tension_kN=900.0, stage_tension_e=-0.4,
                stage_tension_s=0.15, stage_tension_loss=1.0,
                stage_tension_loss_table=age_loss3,
                stage_tension_Ap_mm2=1400.0, stage_tension_Ep_GPa=195.0,
                stage_tension_fpk_MPa=1860.0, lane_code="")

        m_age_ref = age_3d_base()
        m_age_ref.stages.append(Stage3D(id=4, time=200.0))
        m_age_off = age_3d_base()
        apply_stage_lifecycle(
            m_age_off.stages,
            [{"stage": 4, "release": age_all_refs, "time": 150.0}],
            lambda sid: Stage3D(id=sid))
        m_age_on = age_3d_base()
        apply_stage_lifecycle(
            m_age_on.stages,
            [{"stage": 4, "release": age_all_refs, "time": 150.0},
             {"stage": 5, "reactivate": age_all_refs, "time": 200.0}],
            lambda sid: Stage3D(id=sid))
        check("真实 3D STAGEEVOL+生命周期模型校验通过且 TIME 递增",
              not validate_model_3d(m_age_on)[0]
              and [s.time for s in m_age_on.stages]
              == [7.0, 30.0, 100.0, 150.0, 200.0]
              and "STAGEEVOL=1" in m_age_on.to_dat()
              and "PRESTRESS_OFF=1:1" in m_age_on.to_dat(),
              str(validate_model_3d(m_age_on)[0])[:90])

        with tempfile.TemporaryDirectory(prefix="bs_lifecycle_age3d_") as td:
            tmp = Path(td)
            r_age_ref = fem_eigen_3d.solve_3d(
                m_age_ref, tmp / "age_ref", "age_ref.dat")
            r_age_off = fem_eigen_3d.solve_3d(
                m_age_off, tmp / "age_off", "age_off.dat")
            r_age_on = fem_eigen_3d.solve_3d(
                m_age_on, tmp / "age_on", "age_on.dat")

            def age_axial(raw):
                return max(abs(f.get("N", 0.0))
                           for f in raw["final_beam"].values())

            # 逐跨激活的三跨梁格在成桥构型上放张后，分期施工形成的次内力
            # 仍可保留；应消失的是全部束产生的轴压合计。
            check("真实 3D STAGEEVOL+生命周期放张后轴力归零",
                  age_axial(r_age_off) < 1e-2,
                  f"max|N|={age_axial(r_age_off):.3e}")
            check("真实 3D STAGEEVOL+生命周期重新激活按 t=200 恢复参考",
                  same_beam(r_age_ref, r_age_on))
            s_off = r_age_off.get("stage_prestress_state") or {}
            s_on = r_age_on.get("stage_prestress_state") or {}
            off_final = [r for r in s_off.get("rows") or []
                         if r.get("stage") == 4]
            on_final = [r for r in s_on.get("rows") or []
                        if r.get("stage") == 5]
            check("真实 3D summary 状态段解析 ACTIVE=0 与理论 Pe",
                  s_off.get("status") == "state_ok"
                  and len(off_final) == len(age_all_refs)
                  and all(r.get("active") is False for r in off_final)
                  and all(0.0 < float(r.get("PE", 0.0)) < 1.0e6
                          for r in off_final)
                  and s_on.get("status") == "state_ok"
                  and len(on_final) == len(age_all_refs)
                  and all(r.get("active") is True for r in on_final)
                  and all(abs(float(r.get("T", 0.0)) - 200.0) < 1e-9
                          for r in on_final))
            summary_off = Path(str(r_age_off.get("summary") or ""))
            check("真实 3D example_3d_grillage summary 写出 ACTIVE=0",
                  summary_off.is_file()
                  and "ACTIVE=0" in summary_off.read_text(
                      encoding="utf-8", errors="replace"))

            import solver_3d
            res_off = solver_3d.solve(
                m_age_off, kind="grillage3d",
                out_dir=tmp / "res_off", dat_name="res_off.dat")
            res_on = solver_3d.solve(
                m_age_on, kind="grillage3d",
                out_dir=tmp / "res_on", dat_name="res_on.dat")
            tabs_off = res_off.tables(m_age_off)
            tabs_on = res_on.tables(m_age_on)
            pst_off = tabs_off.get("prestress_stage_state_table") or {}
            psc_off = tabs_off.get("prestress_state_psc_table") or {}
            psc_on = tabs_on.get("prestress_state_psc_table") or {}
            check("真实 3D STAGEEVOL 放张后状态表/PSC 表标不评估",
                  pst_off.get("headers", [])[-1:] == ["状态"]
                  and any(r[-1] == "放张（ACTIVE=0）"
                          for r in pst_off.get("rows") or [])
                  and psc_off.get("rows")
                  and all(r[-1] == "最终已放张（不评估）"
                          for r in psc_off.get("rows") or [])
                  and "最终已放张" in str(psc_off.get("note")))
            check("真实 3D STAGEEVOL 重新激活后最终 PSC 表正常比较",
                  psc_on.get("rows")
                  and all(r[-1] != "最终已放张（不评估）"
                          for r in psc_on.get("rows") or []))
            c_off = res_off._checks_stage_prestress(m_age_off)
            c_on = res_on._checks_stage_prestress(m_age_on)
            life_off = next((c for c in c_off
                             if c.name == "阶段预应力生命周期"), None)
            tot_off = next((c for c in c_off
                            if c.name == "最终有效预应力合计"), None)
            tot_on = next((c for c in c_on
                           if c.name == "最终有效预应力合计"), None)
            want_on = sum(float(r["PE"]) for r in on_final)
            check("真实 3D STAGEEVOL 生命周期最终合计消费末阶段 PE",
                  tot_off is not None and tot_on is not None
                  and life_off is not None
                  and close(tot_off.value or 0.0, 0.0, 0.0, 1e-3)
                  and "最终已放张 9 束" in life_off.detail
                  and close(tot_on.value or 0.0, want_on, 1e-9, 1.0)
                  and "取 STAGEEVOL 最后阶段当前 PE" in tot_on.detail,
                  f"off={getattr(life_off, 'detail', '')} / "
                  f"{getattr(tot_off, 'detail', '')}; "
                  f"on={getattr(tot_on, 'detail', '')}")
            strand_on = next((c for c in res_on._checks_strand_stress(m_age_on)
                              if c.name == "有效预应力未超过 0.75 fpk"), None)
            check("真实 3D STAGEEVOL 生命周期张拉应力使用末阶段 PE",
                  strand_on is not None
                  and "终态有效预加力取 STAGEEVOL 最后阶段当前 PE"
                  in strand_on.detail,
                  getattr(strand_on, "detail", ""))

            import fem_eigen_stage_nl
            if fem_eigen_stage_nl.stage_nl_available():
                nl_age_ref = fem_eigen_stage_nl.solve_staged_result(
                    m_age_ref, tmp / "nl_age_ref", "nl_age_ref.dat")
                nl_age_off = fem_eigen_stage_nl.solve_staged_result(
                    m_age_off, tmp / "nl_age_off", "nl_age_off.dat")
                nl_age_on = fem_eigen_stage_nl.solve_staged_result(
                    m_age_on, tmp / "nl_age_on", "nl_age_on.dat")

                def nl_age_max(raw):
                    return max(abs(f.get(c, 0.0))
                               for f in raw.final_beam.values() for c in comps)

                check("真实 3D 非线性 STAGEEVOL+生命周期放张后归零",
                      nl_age_off.converged and nl_age_max(nl_age_off) < 1e-2,
                      f"max={nl_age_max(nl_age_off):.3e}")
                check("真实 3D 非线性 STAGEEVOL+生命周期重新激活恢复参考",
                      nl_age_ref.converged and nl_age_on.converged
                      and same_beam({"final_beam": nl_age_ref.final_beam},
                                    {"final_beam": nl_age_on.final_beam}))
            else:
                print("  SKIP 真实 3D 非线性 STAGEEVOL+生命周期（缺 exe）")

            # 3D STAGEEVOL + PROFILE + 生命周期：按当前龄期有效力放张/恢复。
            age_prof_json = json.dumps({"profile": "PARABOLIC", "e0": -0.25, "e1": -0.25, "sag": 0.45})
            def age_prof_3d_base():
                return build_box_grillage_3d(
                    spans=(10.0, 10.0, 10.0), B=12.0, n_lines=3, panel=5.0,
                    q_deck=0.0, staged=True, stage_times_days=(7.0, 30.0, 100.0),
                    stage_tension_kN=900.0, stage_tension_profile=age_prof_json,
                    stage_tension_loss=1.0, stage_tension_loss_table=age_loss3,
                    stage_tension_Ap_mm2=1400.0, stage_tension_Ep_GPa=195.0,
                    stage_tension_fpk_MPa=1860.0, lane_code="")
            ap_base = age_prof_3d_base()
            ap_ref = copy.deepcopy(ap_base)
            ap_ref.stages.append(Stage3D(id=4, time=200.0))
            ap_off = copy.deepcopy(ap_base)
            apply_stage_lifecycle(
                ap_off.stages,
                [{"stage": 4, "release": age_all_refs, "time": 150.0}],
                lambda sid: Stage3D(id=sid))
            ap_on = copy.deepcopy(ap_base)
            apply_stage_lifecycle(
                ap_on.stages,
                [{"stage": 4, "release": age_all_refs, "time": 150.0},
                 {"stage": 5, "reactivate": age_all_refs, "time": 200.0}],
                lambda sid: Stage3D(id=sid))
            rap_ref = fem_eigen_3d.solve_3d(ap_ref, tmp / "ap_ref", "ap_ref.dat")
            rap_off = fem_eigen_3d.solve_3d(ap_off, tmp / "ap_off", "ap_off.dat")
            rap_on = fem_eigen_3d.solve_3d(ap_on, tmp / "ap_on", "ap_on.dat")
            rap_off_axial = max(abs(f.get("N", 0.0))
                                for f in rap_off["final_beam"].values())
            check("真实 3D STAGEEVOL+PROFILE 生命周期放张归零/按 t=200 恢复",
                  validate_model_3d(ap_on)[0] == []
                  and rap_off_axial < 1e-2 and same_beam(rap_ref, rap_on)
                  and "STAGEEVOL=1" in ap_on.to_dat()
                  and "PROFILE=" in ap_on.to_dat()
                  and "PRESTRESS_OFF=1:1,1:2,1:3,2:1,2:2,2:3,3:1,3:2,3:3" in ap_on.to_dat(),
                  f"off_axial={rap_off_axial:.3e}")
            if fem_eigen_stage_nl.stage_nl_available():
                rnap_ref = fem_eigen_stage_nl.solve_staged_result(
                    ap_ref, tmp / "nap_ref", "nap_ref.dat")
                rnap_off = fem_eigen_stage_nl.solve_staged_result(
                    ap_off, tmp / "nap_off", "nap_off.dat")
                rnap_on = fem_eigen_stage_nl.solve_staged_result(
                    ap_on, tmp / "nap_on", "nap_on.dat")
                rnap_off_scale = max(abs(f.get(c, 0.0))
                                     for f in rnap_off.final_beam.values()
                                     for c in comps)
                check("真实 3D 非线性 STAGEEVOL+PROFILE 生命周期放张归零/恢复",
                      rnap_ref.converged and rnap_on.converged
                      and rnap_off_scale < 1e-2
                      and same_beam({"final_beam": rnap_ref.final_beam},
                                    {"final_beam": rnap_on.final_beam}),
                      f"off={rnap_off_scale:.3e}")
            else:
                print("  SKIP 真实 3D 非线性 STAGEEVOL+PROFILE（缺 exe）")


def main() -> int:
    group_serialization()
    group_2d_validation()
    group_3d_validation()
    group_action_metadata()
    group_frontend_config()
    group_lifecycle_audit()
    group_real_kernels()
    bad = [n for n, ok, _ in CHECKS if not ok]
    print(f"\n{len(CHECKS) - len(bad)}/{len(CHECKS)} 通过")
    if bad:
        print("失败项：" + "；".join(bad))
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
