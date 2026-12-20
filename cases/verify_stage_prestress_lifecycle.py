#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""阶段 2 第六十六批：阶段预应力放张/重新激活（PRESTRESS_OFF/ON）守卫。

离线部分验证 2D BridgeSpec / 3D ModelSpec3D 的字段、.dat 序列化、引用与状态
转换校验，以及命名作用组合对生命周期的接纳和审计元数据。
本机有 FEM-Eigen 内核时追加真实 2D/3D 求解：张拉→放张→重新激活必须与
等效荷载线性叠加一致，最终放张归零、重新激活恢复、选择性放张只移除目标束。
"""
from __future__ import annotations

import copy
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from console_utf8 import setup_console  # noqa: E402

setup_console()

import action_combinations_2d as A2  # noqa: E402
import action_combinations_3d as A3  # noqa: E402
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
    b.prestress_losses = {1: PrestressLoss2D(
        sigma_con=1.39e9, final_effective=True, c2d=1, stage_evolve=True)}
    b.stages[0].prestresses[0].loss_ref = 1
    for i, st in enumerate(b.stages):
        st.time = [7.0, 28.0, 100.0][i]
    cases.append(("STAGEEVOL 混用", b.validate_model(), "STAGEEVOL"))
    b = copy.deepcopy(base)
    b.stages[1].deactivate = [int(b.elements[-1].id)]
    cases.append(("放张阶段束单元未激活", b.validate_model(), "未激活单元"))

    results = []
    for label, errs, needle in cases:
        results.append(any(needle in e for e in errs))
    check("2D 非法引用/状态/STAGEEVOL 全部拦截",
          all(results), str([(c[0], r) for c, r in zip(cases, results)]))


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

    results.append(rejected(mix_evolve, "STAGEEVOL"))
    check("3D 非法引用/状态/STAGEEVOL 全部拦截",
          all(results), str(results))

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

    bad2 = copy.deepcopy(m2)
    bad2.prestress_losses = {1: PrestressLoss2D(
        sigma_con=1.39e9, final_effective=True, c2d=1, stage_evolve=True)}
    bad2.stages[0].prestresses[0].loss_ref = 1
    check("2D 阶段组合拒绝 STAGEEVOL 与生命周期混用",
          raises(lambda: A2._validate_base_spec(bad2), A2.ActionCombinationError,
                 "STAGEEVOL"))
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
    bad3e = copy.deepcopy(m3)
    bad3e.prestress_losses = {1: PrestressLoss3D(
        sigma_con=1.39e9, final_effective=True, c2d=1, stage_evolve=True)}
    bad3e.stages[0].prestress[0].loss_ref = 1
    check("3D 阶段组合拒绝 STAGEEVOL 与生命周期混用",
          raises(lambda: A3._validate_base_spec(bad3e), A3.ActionCombination3DError,
                 "STAGEEVOL"))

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
    bad_payloads = [
        "not json", "{}", '[{"stage":0,"release":[[1,1]]}]',
        '[{"stage":4,"release":[[1,1,2]]}]',
        '[{"stage":4,"release":[[1,1]],"unknown":1}]',
        '[{"stage":4,"release":[]}]',
        '[{"stage":4,"release":[[1,1]]},{"stage":4,"reactivate":[[1,1]]}]',
        '[{"stage":4,"release":[[1,0]]}]',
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


def group_real_kernels() -> None:
    print("\n[6] 真实 FEM-Eigen 2D/3D 生命周期求解与组合对拍")
    from solve_2d import solve_2d, stage_solver_available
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


def main() -> int:
    group_serialization()
    group_2d_validation()
    group_3d_validation()
    group_action_metadata()
    group_frontend_config()
    group_real_kernels()
    bad = [n for n, ok, _ in CHECKS if not ok]
    print(f"\n{len(CHECKS) - len(bad)}/{len(CHECKS)} 通过")
    if bad:
        print("失败项：" + "；".join(bad))
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
