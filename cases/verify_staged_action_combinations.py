#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""阶段 2 第九十三批：施工阶段成桥态（含徐变/收缩/龄期、阶段温度、阶段支座、阶段卸荷、阶段节点/单元分布荷载审计）
接入 2D/3D 命名作用组合守卫。

离线部分用替身静力变体验证：阶段模型的最终累计梁端内力作为永久 G，
温度/沉降/附加荷载/活载/追加永久分量只在成桥线性零永久模型上增量求解。
本机有 FEM-Eigen 内核时追加真实 2D/3D 阶段求解、STAGEEVOL+生命周期、
阶段时变、阶段温度梯度、2D/3D 阶段支座增减、2D/3D 阶段卸荷、2D/3D 阶段荷载审计与 3D 阶段单元分布荷载成桥基准和对拍；
无内核 SKIP。
"""
from __future__ import annotations

import copy
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from console_utf8 import setup_console  # noqa: E402

setup_console()

import action_combination_report as ACR  # noqa: E402
import action_combinations_2d as A2  # noqa: E402
import action_combinations_3d as A3  # noqa: E402
import ui_action_combinations as UI  # noqa: E402
from bridge_spec import (NodalLoadDef, PrestressLoss2D, Stage2D,  # noqa: E402
                         StageBoundaryDef, StageCreepDef, StageLoadDef,
                         StagePrestressDef, StageShrinkageDef, StageUnloadDef,
                         TempProfileDef, TopCreepDef, _dof_set,
                         build_beam_bridge)
from grillage_3d import build_box_grillage_3d  # noqa: E402
from load_combination import (CombinationRule, EffectState,  # noqa: E402
                              verify_controlling_state)
from model_spec_3d import (Boundary3D, Element3D, ElemTypeDef3D,  # noqa: E402
                           Material3D, ModelSpec3D, NodalLoad3D, Node3D,
                           PrestressLoss3D, RealConst3D, Release3D, Stage3D,
                           StageBoundary3D, StageElemLoad3D, StageElemTemp3D,
                           StageGravity3D, StageSelfWeight3D, StageUnload3D,
                           TempProfile3D,
                           validate_model_3d)
from temperature_gradient import (apply_profile_to_bridge_spec,  # noqa: E402
                                  apply_profile_to_model3d,
                                  jtg_d60_profile_values)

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


def _beam_sections_2d(spec) -> list[tuple[int, str]]:
    kinds = {int(t.id): str(getattr(t.kind, "value", t.kind)).upper()
             for t in spec.elem_types}
    return sorted((int(e.id), end) for e in spec.elements
                  if kinds.get(int(e.type_id)) == "BEAM" for end in ("i", "j"))


def _beam_sections_3d(spec) -> list[tuple[int, str]]:
    kinds = {int(t.id): str(getattr(t.kind, "value", t.kind)).upper()
             for t in spec.etypes}
    return sorted((int(e.id), end) for e in spec.elements
                  if kinds.get(int(e.etype)) == "BEAM" for end in ("i", "j"))


def _staged_2d_model():
    return build_beam_bridge(
        span=10.0, n_spans=2, n_elem=2, udl_kN=10.0, gravity=0.0,
        staged=True, lane=False)


def _staged_3d_model():
    return build_box_grillage_3d(
        spans=(10.0, 10.0, 10.0), B=12.0, n_lines=5, panel=5.0,
        q_deck=10e3, staged=True, lane_code="JTG_D60",
        lane_ys=(-3.0, 3.0), lane_impacts=(1.25, 1.25))


def _staged_3d_boundary_model():
    """两阶段三节点悬臂：阶段 2 解除基础临时支座并新增带 VALUE 的中间支座。"""
    return ModelSpec3D(
        title="3D阶段支座增减",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=5.0, y=0.0, z=0.0),
               Node3D(id=3, x=10.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=3.0e10, dens=0.0)],
        reals=[RealConst3D(id=1, A=0.25, IY=1.0, IZ=1.0, J=0.1,
                           G=1.25e10, WT=1.0, WB=1.0, AW=0.2)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=1, n1=2, n2=3)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6)),
                    Boundary3D(node=3, dofs=(3, 3))],
        stages=[
            Stage3D(id=1, activate=[1], loads=[
                NodalLoad3D(node=2, dof=3, value=-10e3)]),
            Stage3D(id=2, activate=[2], loads=[
                NodalLoad3D(node=3, dof=3, value=-20e3)],
                removed_boundaries=[StageBoundary3D(node=3, dofs=(3, 3))],
                added_boundaries=[StageBoundary3D(
                    node=2, dofs=(3, 3), value=-0.001)]),
        ],
    )


def _staged_3d_unload_model():
    """两阶段三节点悬臂：阶段 1 施加临时节点荷载，阶段 2 按 NODE/DOF 卸除。"""
    return ModelSpec3D(
        title="3D阶段卸荷",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=5.0, y=0.0, z=0.0),
               Node3D(id=3, x=10.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=3.0e10, dens=0.0)],
        reals=[RealConst3D(id=1, A=0.25, IY=1.0, IZ=1.0, J=0.1,
                           G=1.25e10, WT=1.0, WB=1.0, AW=0.2)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=1, n1=2, n2=3)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
        stages=[
            Stage3D(id=1, activate=[1, 2], loads=[
                NodalLoad3D(node=3, dof=3, value=-5000.0)]),
            Stage3D(id=2, unloads=[StageUnload3D(node=3, dofs=(3, 3))]),
        ],
    )


def _staged_3d_elem_load_model():
    """两阶段三节点悬臂：阶段 1 单元 1 分布荷载，阶段 2 按 ELEM 卸除并施加单元 2 分布荷载。"""
    return ModelSpec3D(
        title="3D阶段单元分布荷载与卸荷",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=5.0, y=0.0, z=0.0),
               Node3D(id=3, x=10.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=3.0e10, dens=0.0)],
        reals=[RealConst3D(id=1, A=0.25, IY=1.0, IZ=1.0, J=0.1,
                           G=1.25e10, WT=1.0, WB=1.0, AW=0.2)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=1, n1=2, n2=3)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
        stages=[
            Stage3D(id=1, activate=[1], elem_loads=[
                StageElemLoad3D(elems=[1], dir="GZ", q1=-1000.0, q2=-2000.0)]),
            Stage3D(id=2, activate=[2], elem_loads=[
                StageElemLoad3D(elems=[2], dir="GZ", q1=-500.0, q2=-500.0)],
                unloads=[StageUnload3D(elems=[1])]),
        ],
    )


def _staged_3d_gravity_model():
    """两阶段三节点悬臂：阶段 1 重力+自动密度自重，阶段 2 增量显式自重。"""
    return ModelSpec3D(
        title="3D阶段重力与显式自重",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=5.0, y=0.0, z=0.0),
               Node3D(id=3, x=10.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=3.0e10, dens=2500.0)],
        reals=[RealConst3D(id=1, A=0.25, IY=1.0, IZ=1.0, J=0.1,
                           G=1.25e10, WT=1.0, WB=1.0, AW=0.2)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=1, n1=2, n2=3)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
        stages=[
            Stage3D(id=1, activate=[1], gravity=StageGravity3D(
                gx=0.0, gy=0.0, gz=-9.81)),
            Stage3D(id=2, activate=[2], self_weights=[
                StageSelfWeight3D(elems=[1], rule="MASS", value=1000.0)]),
        ],
    )


def _staged_3d_temperature_model():
    """两阶段两端固结三节点梁：阶段 1 均匀升温，阶段 2 单元 1 梯度升温。"""
    return ModelSpec3D(
        title="3D阶段均匀与线性温度",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=5.0, y=0.0, z=0.0),
               Node3D(id=3, x=10.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=3.0e10, dens=0.0)],
        reals=[RealConst3D(id=1, A=0.25, IY=1.0, IZ=1.0, J=0.1,
                           G=1.25e10, WT=1.0, WB=1.0, AW=0.2,
                           ALPHA=1.0e-5, H=2.0)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=1, n1=2, n2=3)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6)),
                    Boundary3D(node=3, dofs=(1, 6))],
        stages=[
            Stage3D(id=1, activate=[1], uniform_temperature=15.0),
            Stage3D(id=2, activate=[2], element_temperatures=[
                StageElemTemp3D(elems=[1], kind="GRADIENT", dt=10.0)]),
        ],
    )


def _evolved_2d_model():
    loss = PrestressLoss2D(
        sigma_con=1395e6, Ep=1.95e11, Ec=3.45e10, fpk=1860e6,
        mu=0.0, k=0.0, theta=0.0, x=0.0, delta_l=0.0, l=30.0,
        t1=0.0, t2=0.0, sigma_pc4=0.0, sigma_pc6=8e6, psi=0.0,
        zeta=0.3, eps_cs=0.0, phi=0.0, rho=0.005, rho_ps=1.0,
        post=True, rebar=False, c2d=1, eps0=0.529e-3, phi0=2.0,
        c_rh=55.0, c_h=100.0, c_t0=7.0, c_ts=3.0, c_t=100.0,
        final_effective=True, stage_evolve=True)
    spec = build_beam_bridge(
        span=10.0, n_spans=2, n_elem=2, udl_kN=10.0, gravity=0.0,
        staged=True, stage_tension_kN=1000.0, stage_tension_e=-0.3,
        lane=False)
    spec.prestress_losses = {1: loss}
    for st in spec.stages[:2]:
        for ps in st.prestresses:
            ps.loss_ref = 1
            ps.loss = 1.0
    spec.stages[0].time = 7.0
    spec.stages[1].time = 30.0
    spec.stages[1].prestress_release = [(1, 1)]
    return spec


def _evolved_3d_model():
    loss = PrestressLoss3D(
        sigma_con=1395e6, Ep=1.95e11, Ec=3.45e10, fpk=1860e6,
        mu=0.0, k=0.0, theta=0.0, x=0.0, delta_l=0.0, l=30.0,
        t1=0.0, t2=0.0, sigma_pc4=0.0, sigma_pc6=8e6, psi=0.0,
        zeta=0.3, eps_cs=0.0, phi=0.0, rho=0.005, rho_ps=1.0,
        post=True, rebar=False, c2d=1, eps0=0.529e-3, phi0=2.0,
        c_rh=55.0, c_h=100.0, c_t0=7.0, c_ts=3.0, c_t=100.0,
        final_effective=True, stage_evolve=True)
    return build_box_grillage_3d(
        spans=(10.0, 10.0, 10.0), B=12.0, n_lines=5, panel=5.0,
        q_deck=10e3, staged=True, stage_times_days=(7.0, 30.0, 100.0),
        stage_tension_kN=1000.0, stage_tension_e=-0.5,
        stage_tension_s=0.2, stage_tension_loss=1.0,
        stage_tension_loss_table=loss, lane_code="",
        stage_lifecycle=[
            {"stage": 4, "release": [[1, 1]], "time": 150.0},
            {"stage": 5, "reactivate": [[1, 1]], "time": 200.0},
        ])


def _free_node_2d(spec) -> int:
    supports = {int(b.node) for b in spec.boundaries if 2 in _dof_set(b.dofs)}
    return next(int(n.id) for n in spec.nodes if int(n.id) not in supports)


def group_validation() -> None:
    print("\n[1] 2D/3D 施工阶段基准校验与成桥增量模型（离线）")
    spec2 = _staged_2d_model()
    info2 = A2._validate_base_spec(spec2)
    comp2 = A2._completion_base_2d(spec2)
    check("2D 施工阶段固定线性基准可接受并构造零永久无阶段成桥模型",
          info2.get("staged") is True
          and info2.get("stage_count") == len(spec2.stages)
          and info2.get("stage_ids") == [int(s.id) for s in spec2.stages]
          and comp2.stages == [] and comp2.nodal_loads == []
          and comp2.elem_loads == [] and comp2.self_weights == []
          and comp2.prestresses == [] and comp2.lanes == []
          and float(comp2.gravity) == 0.0)

    bad_bound_node = copy.deepcopy(spec2)
    bad_bound_node.stages[0].added_boundaries = [StageBoundaryDef(node=999, dofs="2")]
    bad_bound_dof = copy.deepcopy(spec2)
    bad_bound_dof.stages[0].added_boundaries = [StageBoundaryDef(node=2, dofs="9")]
    bad_remove_missing = copy.deepcopy(spec2)
    bad_remove_missing.stages[1].removed_boundaries = [
        StageBoundaryDef(node=2, dofs="2")]
    bad_add_existing = copy.deepcopy(spec2)
    bad_add_existing.stages[0].added_boundaries = [StageBoundaryDef(node=1, dofs="2")]
    bad_deact = copy.deepcopy(spec2)
    bad_deact.stages[-1].deactivate = [bad_deact.stages[-1].activate[-1]]
    bad_temp = copy.deepcopy(spec2)
    bad_temp.stages[0].temp_profiles = [object()]
    rej2 = [
        raises(lambda s=bad_bound_node: A2._validate_base_spec(s), A2.ActionCombinationError, "节点"),
        raises(lambda s=bad_bound_dof: A2._validate_base_spec(s), A2.ActionCombinationError, "1~3"),
        raises(lambda s=bad_remove_missing: A2._validate_base_spec(s), A2.ActionCombinationError, "不存在于基础"),
        raises(lambda s=bad_add_existing: A2._validate_base_spec(s), A2.ActionCombinationError, "已存在于基础"),
        raises(lambda s=bad_deact: A2._validate_base_spec(s), A2.ActionCombinationError, "最终阶段必须激活全部单元"),
        raises(lambda s=bad_temp: A2._validate_base_spec(s), A2.ActionCombinationError, "温度"),
    ]
    check("2D 阶段非法支座增减/最终未全激活/非法阶段温度对象拒绝",
          all(rej2), str(rej2))

    sup2 = copy.deepcopy(spec2)
    sup2.stages[0].added_boundaries = [StageBoundaryDef(node=2, dofs="2")]
    sup2.stages[1].removed_boundaries = [StageBoundaryDef(node=3, dofs="2")]
    sup2.stages[1].added_boundaries = [
        StageBoundaryDef(node=4, dofs="2", value=-0.001)]
    info_sup2 = A2._validate_base_spec(sup2)
    comp_sup2 = A2._completion_base_2d(sup2)
    sup_audit = info_sup2.get("base_stage_boundary_changes") or {}
    comp_sup_bounds = sorted(
        (int(b.node), str(b.dofs), float(b.value), float(b.k))
        for b in comp_sup2.boundaries)
    inter_sup = copy.deepcopy(spec2)
    inter_sup.stages[0].added_boundaries = [StageBoundaryDef(node=2, dofs="2")]
    info_inter = A2._validate_base_spec(inter_sup)
    comp_inter = A2._completion_base_2d(inter_sup)
    inter_bounds = sorted((int(b.node), str(b.dofs)) for b in comp_inter.boundaries)
    rep_sup = copy.deepcopy(spec2)
    rep_sup.stages[1].removed_boundaries = [StageBoundaryDef(node=3, dofs="2")]
    rep_sup.stages[1].added_boundaries = [
        StageBoundaryDef(node=3, dofs="2", value=-0.002)]
    info_rep = A2._validate_base_spec(rep_sup)
    comp_rep = A2._completion_base_2d(rep_sup)
    check("2D 阶段支座增减计入 G 审计，成桥增量仅沿用最终约束并归零约束值",
          sup_audit.get("enabled") is True
          and sup_audit.get("stage_ids") == [1, 2]
          and sup_audit.get("changes")[0].get("added") == [
              {"node": 2, "dof": 2, "value": 0.0}]
          and sup_audit.get("changes")[1].get("removed") == [[3, 2]]
          and sup_audit.get("changes")[1].get("added") == [
              {"node": 4, "dof": 2, "value": -0.001}]
          and sup_audit.get("final_stage") == int(spec2.stages[-1].id)
          and sup_audit.get("final_removed") == [[3, 2]]
          and sup_audit.get("final_added") == [
              {"node": 4, "dof": 2, "value": -0.001}]
          and sup_audit.get("base_boundary_dof_count") == 4
          and sup_audit.get("final_boundary_dof_count") == 4
          and comp_sup_bounds == [
              (1, "1-2", 0.0, 0.0), (4, "2", 0.0, 0.0), (5, "2", 0.0, 0.0)]
          and (info_inter.get("base_stage_boundary_changes") or {}).get(
              "final_added") == []
          and inter_bounds == [(1, "1-2"), (3, "2"), (5, "2")]
          and (info_rep.get("base_stage_boundary_changes") or {}).get(
              "final_removed") == [[3, 2]]
          and sorted((int(b.node), str(b.dofs), float(b.value))
                     for b in comp_rep.boundaries)
          == [(1, "1-2", 0.0), (3, "2", 0.0), (5, "2", 0.0)],
          f"{sup_audit} / comp={comp_sup_bounds}")

    un2 = copy.deepcopy(spec2)
    un2.stages[0].loads.append(StageLoadDef(node=3, dof=2, value=-1000.0))
    un2.stages[1].unloads = [
        StageUnloadDef(elems=[1, 2]),
        StageUnloadDef(node=3, dofs="2"),
    ]
    info_un2 = A2._validate_base_spec(un2)
    comp_un2 = A2._completion_base_2d(un2)
    un2_audit = info_un2.get("base_stage_unloads") or {}
    un2_dat = un2.to_dat()
    bad_un_node2 = copy.deepcopy(un2)
    bad_un_node2.stages[1].unloads = [StageUnloadDef(node=999, dofs="2")]
    bad_un_elem2 = copy.deepcopy(un2)
    bad_un_elem2.stages[1].unloads = [StageUnloadDef(elems=[999])]
    bad_un_mix2 = copy.deepcopy(un2)
    bad_un_mix2.stages[1].unloads = [
        StageUnloadDef(elems=[1], node=3, dofs="2")]
    bad_un_dup_elem2 = copy.deepcopy(un2)
    bad_un_dup_elem2.stages[1].unloads = [
        StageUnloadDef(elems=[1]), StageUnloadDef(elems=[1])]
    bad_un_dup_dof2 = copy.deepcopy(un2)
    bad_un_dup_dof2.stages[1].unloads = [
        StageUnloadDef(node=3, dofs="1-2"),
        StageUnloadDef(node=3, dofs="2")]
    bad_un_single2 = copy.deepcopy(un2)
    bad_un_single2.stages = [copy.deepcopy(un2.stages[0])]
    bad_un_single2.stages[0].unloads = [StageUnloadDef(elems=[1])]
    check("2D 阶段卸荷计入 G 审计（elems/node-dofs 清载荷）/默认零污染与非法输入拒绝",
          un2_audit.get("enabled") is True
          and un2_audit.get("stage_ids") == [2]
          and un2_audit.get("changes") == [{
              "stage": 2,
              "unloads": [{"elems": [1, 2]}, {"node": 3, "dof": 2}],
              "cleared": [{"elems": [1, 2], "load_count": 2},
                          {"node": 3, "dof": 2, "value": -1000.0}]}]
          and un2_audit.get("total_unloaded_dofs") == 1
          and un2_audit.get("total_unloaded_elems") == 2
          and un2_audit.get("total_cleared_nodal_loads") == 1
          and un2_audit.get("total_cleared_elem_loads") == 2
          and un2_audit.get("final_nodal_load_dof_count") == 0
          and un2_audit.get("final_elem_load_count") == 2
          and comp_un2.stages == []
          and un2_dat.count("*STAGE_UNLOAD") == 1
          and "2 ELEM=1-2" in un2_dat and "2 NODE=3 DOF=2" in un2_dat
          and raises(lambda: A2._validate_base_spec(bad_un_node2),
                     A2.ActionCombinationError, "节点")
          and raises(lambda: A2._validate_base_spec(bad_un_elem2),
                     A2.ActionCombinationError, "单元")
          and raises(lambda: A2._validate_base_spec(bad_un_mix2),
                     A2.ActionCombinationError, "只能取一")
          and raises(lambda: A2._validate_base_spec(bad_un_dup_elem2),
                     A2.ActionCombinationError, "重复卸荷单元")
          and raises(lambda: A2._validate_base_spec(bad_un_dup_dof2),
                     A2.ActionCombinationError, "重复卸荷")
          and raises(lambda: A2._validate_base_spec(bad_un_single2),
                     A2.ActionCombinationError, "单阶段"),
          f"{un2_audit}")

    un2_load_audit = info_un2.get("base_stage_loads") or {}
    un2_elem_audit = info_un2.get("base_stage_elem_loads") or {}
    bad_el2_dir = copy.deepcopy(spec2)
    bad_el2_dir.stages[0].elem_loads[0].dir = "GZ"
    check("2D 阶段节点荷载与单元分布荷载写 base_stage_loads/base_stage_elem_loads 审计",
          un2_load_audit.get("enabled") is True
          and un2_load_audit.get("stage_ids") == [1]
          and un2_load_audit.get("changes") == [{
              "stage": 1,
              "loads": [{"node": 3, "dof": 2, "value": -1000.0}]}]
          and un2_load_audit.get("load_entry_count") == 1
          and un2_load_audit.get("final_nodal_load_dof_count") == 0
          and un2_elem_audit.get("enabled") is True
          and un2_elem_audit.get("stage_ids") == [1, 2]
          and un2_elem_audit.get("changes") == [
              {"stage": 1, "loads": [{"elems": [1, 2], "dir": "GY",
                                        "q1": -10000.0, "q2": -10000.0}]},
              {"stage": 2, "loads": [{"elems": [3, 4], "dir": "GY",
                                        "q1": -10000.0, "q2": -10000.0}]},
          ]
          and un2_elem_audit.get("load_entry_count") == 2
          and un2_elem_audit.get("element_load_count") == 4
          and un2_elem_audit.get("final_element_load_count") == 2
          and raises(lambda: A2._validate_base_spec(bad_el2_dir),
                     A2.ActionCombinationError, "方向"),
          f"loads={un2_load_audit} elem={un2_elem_audit}")

    temp2 = copy.deepcopy(spec2)
    temp2.stages[-1].temp_profiles = [TempProfileDef(
        elements="ALL", T1=14.0, T2=5.5, A=0.1, B=0.3, H=2.0)]
    info_temp2 = A2._validate_base_spec(temp2)
    comp_temp2 = A2._completion_base_2d(temp2)
    bad_sel2 = copy.deepcopy(spec2)
    bad_sel2.stages[0].temp_profiles = [TempProfileDef(
        elements="4", T1=14.0, T2=5.5, A=0.1, B=0.3, H=2.0)]
    bad_val2 = copy.deepcopy(temp2)
    bad_val2.stages[-1].temp_profiles[0].B = 0.05
    nan_temp2 = copy.deepcopy(temp2)
    nan_temp2.stages[-1].temp_profiles[0].T1 = float("nan")
    top_temp2 = copy.deepcopy(temp2)
    top_temp2.temp_profiles = [TempProfileDef(
        elements="ALL", T1=14.0, T2=5.5, A=0.1, B=0.3, H=2.0)]
    check("2D 阶段温度梯度计入 G 并写审计，成桥增量清空；非法选择/参数/顶层温度拒绝",
          info_temp2.get("base_temperature_effects", {}).get("enabled") is True
          and info_temp2["base_temperature_effects"].get("profile_count") == 1
          and info_temp2["base_temperature_effects"].get("stage_ids")
          == [int(temp2.stages[-1].id)]
          and info_temp2["base_temperature_effects"]["profiles"][0].get(
              "resolved_element_count") == len(spec2.elements)
          and comp_temp2.stages == [] and comp_temp2.temp_profiles == []
          and getattr(comp_temp2, "uniform_temperature", None) is None
          and not comp_temp2.element_temperatures
          and raises(lambda: A2._validate_base_spec(bad_sel2),
                     A2.ActionCombinationError, "未选中")
          and raises(lambda: A2._validate_base_spec(bad_val2),
                     A2.ActionCombinationError, "不能小于 A")
          and raises(lambda: A2._validate_base_spec(nan_temp2),
                     A2.ActionCombinationError, "有限")
          and raises(lambda: A2._validate_base_spec(top_temp2),
                     A2.ActionCombinationError, "顶层"),
          str(info_temp2.get("base_temperature_effects")))

    time2 = copy.deepcopy(spec2)
    time2.creep_model = "USER"
    time2.creep_phi0 = 2.0
    time2.shrinkage_model = "USER"
    time2.shrinkage_ecs_inf = 3.0e-4
    for st, tm in zip(time2.stages, (7.0, 100.0)):
        st.time = tm
    info_t2 = A2._validate_base_spec(time2)
    comp_t2 = A2._completion_base_2d(time2)
    jtg2 = copy.deepcopy(time2)
    jtg2.creep_model = ""
    jtg2.creep_phi0 = 0.0
    jtg2.shrinkage_model = ""
    jtg2.shrinkage_ecs_inf = 0.0
    jtg2.creep_rh = 55.0
    jtg2.creep_fcm = 40.0
    jtg2.shrinkage_ts = 0.0
    info_jtg2 = A2._validate_base_spec(jtg2)
    check("2D 施工阶段徐变/收缩/龄期纳入永久 G 审计且成桥增量清除时变",
          info_t2.get("base_time_effects", {}).get("enabled") is True
          and info_t2["base_time_effects"].get("creep") is True
          and info_t2["base_time_effects"].get("shrinkage") is True
          and info_t2["base_time_effects"].get("stage_times") == [7.0, 100.0]
          and info_jtg2.get("base_time_effects", {}).get("creep") is True
          and info_jtg2.get("base_time_effects", {}).get("shrinkage") is True
          and comp_t2.creep_model == "" and comp_t2.creep_phi0 == 0.0
          and comp_t2.shrinkage_model == "" and comp_t2.shrinkage_ecs_inf == 0.0
          and comp_t2.creep_specs == [] and comp_t2.shrinkage_specs == [],
          str(info_t2.get("base_time_effects")))

    stage_sc2 = copy.deepcopy(spec2)
    stage_sc2.stages[0].creep_specs = [StageCreepDef(
        elems=[int(e.id) for e in spec2.elements[:2]], phi=0.5, chi=0.8)]
    stage_sc2.stages[0].shrinkage_specs = [StageShrinkageDef(
        elems=[int(e.id) for e in spec2.elements[:2]], ecs=1.0e-4)]
    info_sc2 = A2._validate_base_spec(stage_sc2)
    mix_time = copy.deepcopy(stage_sc2)
    mix_time.stages[0].time = 7.0
    check("2D 阶段级徐变/收缩可进入 G，但与 TIME 混用显式拒绝",
          info_sc2.get("base_time_effects", {}).get("stage_creep") is True
          and info_sc2.get("base_time_effects", {}).get("stage_shrinkage") is True
          and raises(lambda: A2._validate_base_spec(mix_time),
                     A2.ActionCombinationError, "二者只能取一"))

    top_only2 = copy.deepcopy(spec2)
    top_only2.creep_specs = [TopCreepDef(
        elems=[int(e.id) for e in spec2.elements[:2]], phi=0.5)]
    no_time2 = copy.deepcopy(time2)
    for st in no_time2.stages:
        st.time = 0.0
    back_time2 = copy.deepcopy(time2)
    back_time2.stages[1].time = 5.0
    dead_time2 = copy.deepcopy(spec2)
    dead_time2.stages[-1].time = 28.0
    check("2D 阶段时变拒绝顶层 *CREEP、缺/倒退/无曲线 TIME",
          raises(lambda: A2._validate_base_spec(top_only2),
                 A2.ActionCombinationError, "顶层")
          and raises(lambda: A2._validate_base_spec(no_time2),
                     A2.ActionCombinationError, "均未设置 TIME>0")
          and raises(lambda: A2._validate_base_spec(back_time2),
                     A2.ActionCombinationError, "不能倒退")
          and raises(lambda: A2._validate_base_spec(dead_time2),
                     A2.ActionCombinationError, "不会生效"))

    evo2 = _evolved_2d_model()
    info2e = A2._validate_base_spec(evo2)
    check("2D 阶段基准接纳 STAGEEVOL+生命周期并记录阶段时间",
          info2e.get("staged") is True
          and info2e.get("stage_prestress_evolve") is True
          and info2e.get("stage_times") == [7.0, 30.0]
          and info2e.get("stage_prestress_lifecycle") == [
              {"stage": 2, "release": [[1, 1]], "reactivate": []}],
          str(info2e))
    bad_e_time = copy.deepcopy(evo2); bad_e_time.stages[0].time = 0.0
    bad_e_back = copy.deepcopy(evo2); bad_e_back.stages[1].time = 2.0
    bad_e_creep = copy.deepcopy(evo2); bad_e_creep.creep_phi0 = 1.0
    info_e_creep = A2._validate_base_spec(bad_e_creep)
    check("2D STAGEEVOL 阶段组合拒绝缺 TIME/倒退且允许叠加徐变/收缩",
          raises(lambda: A2._validate_base_spec(bad_e_time),
                 A2.ActionCombinationError, "TIME>0")
          and raises(lambda: A2._validate_base_spec(bad_e_back),
                     A2.ActionCombinationError, "不能倒退")
          and info_e_creep.get("base_time_effects", {}).get("creep") is True,
          str(info_e_creep.get("base_time_effects")))

    model3 = _staged_3d_model()
    info3 = A3._validate_base_spec(model3)
    comp3 = A3._completion_base_3d(model3)
    all_ids3 = {int(e.id) for e in model3.elements}
    check("3D 施工阶段固定线性基准可接受并构造单阶段全激活零荷载成桥模型",
          info3.get("staged") is True
          and info3.get("stage_count") == len(model3.stages)
          and info3.get("stage_ids") == [int(s.id) for s in model3.stages]
          and len(comp3.stages) == 1
          and set(comp3.stages[0].activate) == all_ids3
          and comp3.stages[0].loads == [] and comp3.stages[0].prestress == []
          and comp3.loads == [] and comp3.elem_loads == []
          and comp3.self_weights == [] and comp3.lanes == []
          and tuple(float(x) for x in comp3.gravity) == (0.0, 0.0, 0.0)
          and float(comp3.creep_phi) == 0.0)

    time3 = copy.deepcopy(model3)
    time3.creep_phi = 0.2
    time3.creep_chi = 0.8
    time3.shrinkage_ecs = 1.0e-4
    time3.stages[1].creep_dphi = 0.1
    info_t3 = A3._validate_base_spec(time3)
    comp_t3 = A3._completion_base_3d(time3)
    check("3D 施工阶段徐变/收缩/DPHI 纳入永久 G 审计且成桥增量清除时变",
          info_t3.get("base_time_effects", {}).get("enabled") is True
          and info_t3["base_time_effects"].get("creep") is True
          and info_t3["base_time_effects"].get("shrinkage") is True
          and info_t3["base_time_effects"].get("stage_dphis") == [0.0, 0.1, 0.0]
          and comp_t3.creep_phi == 0.0 and comp_t3.creep_chi == 0.8
          and comp_t3.shrinkage_ecs == 0.0
          and comp_t3.stages[0].creep_dphi == 0.0
          and comp_t3.stages[0].time == 0.0,
          str(info_t3.get("base_time_effects")))

    age3 = copy.deepcopy(model3)
    age3.creep_phi0 = 2.0
    age3.creep_t0 = 7.0
    age3.creep_beta_h = 700.0
    age3.creep_power = 0.3
    for st, tm in zip(age3.stages, (7.0, 30.0, 100.0)):
        st.time = tm
    info_age3 = A3._validate_base_spec(age3)
    comp_age3 = A3._completion_base_3d(age3)
    jtg3 = copy.deepcopy(age3)
    jtg3.creep_phi0 = 0.0
    jtg3.creep_rh = 55.0
    jtg3.creep_fcm = 40.0
    jtg3.creep_h = 200.0
    jtg3.shrinkage_ts = 0.0
    info_jtg3 = A3._validate_base_spec(jtg3)
    comp_jtg3 = A3._completion_base_3d(jtg3)
    jtg_hth = copy.deepcopy(jtg3)
    jtg_hth.creep_h = 0.0
    beam_et = next(et for et in jtg_hth.etypes
                   if str(getattr(et, "kind", "")).upper() == "BEAM")
    beam_real = next(r for r in jtg_hth.reals if int(r.id) == int(beam_et.real))
    beam_real.HTH = 200.0
    info_hth = A3._validate_base_spec(jtg_hth)
    check("3D 模型龄期徐变/JTG 收缩按阶段 TIME 纳入 G 审计且成桥增量清除",
          info_age3.get("base_time_effects", {}).get("creep") is True
          and info_age3["base_time_effects"].get("shrinkage") is False
          and info_age3["base_time_effects"].get("age_curve") is True
          and info_age3["base_time_effects"].get("stage_times")
          == [7.0, 30.0, 100.0]
          and info_jtg3.get("base_time_effects", {}).get("creep") is True
          and info_jtg3["base_time_effects"].get("shrinkage") is True
          and info_jtg3["base_time_effects"].get("jtg_curve") is True
          and info_hth.get("base_time_effects", {}).get("jtg_curve") is True
          and comp_age3.creep_phi0 == 0.0 and comp_age3.creep_t0 == 7.0
          and comp_age3.creep_beta_h == 700.0 and comp_age3.creep_power == 0.3
          and comp_jtg3.creep_rh == 0.0 and comp_jtg3.creep_h == 0.0
          and comp_jtg3.creep_fcm == 0.0 and comp_jtg3.shrinkage_ts == 0.0,
          f"{info_age3.get('base_time_effects')} / {info_jtg3.get('base_time_effects')}")

    model3p = build_box_grillage_3d(
        spans=(10.0, 10.0, 10.0), B=12.0, n_lines=5, panel=5.0,
        q_deck=10e3, staged=True, stage_tension_kN=1000.0,
        stage_tension_e=-0.5, stage_tension_s=0.2, lane_code="JTG_D60",
        lane_ys=(-3.0, 3.0), lane_impacts=(1.25, 1.25))
    info3p = A3._validate_base_spec(model3p)
    comp3p = A3._completion_base_3d(model3p)
    check("3D 阶段基准允许固定有效系数等效预张拉并忽略信息性 tendons",
          info3p.get("staged") is True
          and len(getattr(model3p, "tendons", []) or []) > 0
          and len(comp3p.tendons) == 0 and len(comp3p.stages) == 1
          and comp3p.stages[0].prestress == [])

    model3e = _evolved_3d_model()
    info3e = A3._validate_base_spec(model3e)
    check("3D 阶段基准接纳 STAGEEVOL+生命周期并记录阶段时间",
          info3e.get("staged") is True
          and info3e.get("stage_prestress_evolve") is True
          and info3e.get("stage_times") == [7.0, 30.0, 100.0, 150.0, 200.0]
          and len(info3e.get("stage_prestress_lifecycle") or []) == 2,
          str(info3e))
    bad_3_time = copy.deepcopy(model3e); bad_3_time.stages[3].time = 0.0
    bad_3_back = copy.deepcopy(model3e); bad_3_back.stages[4].time = 50.0
    bad_3_creep = copy.deepcopy(model3e); bad_3_creep.creep_phi = 0.2
    bad_3_sc = copy.deepcopy(model3e); bad_3_sc.stages[3].creep_dphi = 0.2
    info_3_creep = A3._validate_base_spec(bad_3_creep)
    info_3_sc = A3._validate_base_spec(bad_3_sc)
    check("3D STAGEEVOL 阶段组合拒绝缺 TIME/倒退且允许叠加徐变/DPHI",
          raises(lambda: A3._validate_base_spec(bad_3_time),
                 A3.ActionCombination3DError, "TIME>0")
          and raises(lambda: A3._validate_base_spec(bad_3_back),
                     A3.ActionCombination3DError, "不能倒退")
          and info_3_creep.get("base_time_effects", {}).get("creep") is True
          and info_3_sc.get("base_time_effects", {}).get("creep") is True,
          f"{info_3_creep.get('base_time_effects')} / {info_3_sc.get('base_time_effects')}")

    bads = []
    for mutate, needle in (
        (lambda m: setattr(m.stages[1], "ce_constants", {1: 0.01}), "CE"),
        (lambda m: setattr(m.stages[1], "tensions", {1: 1000.0}), "索张拉"),
        (lambda m: setattr(m.stages[1], "temp_profiles", [object()]), "温度"),
        (lambda m: setattr(m.stages[-1], "deactivate",
                           [m.stages[-1].activate[-1]]), "最终阶段必须激活全部单元"),
    ):
        badm = copy.deepcopy(model3)
        mutate(badm)
        bads.append(raises(lambda b=badm: A3._validate_base_spec(b),
                           A3.ActionCombination3DError, needle))
    check("3D 阶段 CE 覆盖/索张拉/非法阶段温差/最终未全激活全部拒绝",
          all(bads), str(bads))

    temp3 = copy.deepcopy(model3)
    temp3.stages[-1].temp_profiles = [TempProfile3D(
        elements="ALL", T1=14.0, T2=5.5, A=0.1, B=0.3, H=2.5)]
    info_temp3 = A3._validate_base_spec(temp3)
    comp_temp3 = A3._completion_base_3d(temp3)
    bad_sel3 = copy.deepcopy(model3)
    bad_sel3.stages[0].temp_profiles = [TempProfile3D(
        elements="999", T1=14.0, T2=5.5, A=0.1, B=0.3, H=2.5)]
    bad_val3 = copy.deepcopy(temp3)
    bad_val3.stages[-1].temp_profiles[0].B = 0.05
    nan_temp3 = copy.deepcopy(temp3)
    nan_temp3.stages[-1].temp_profiles[0].T1 = float("nan")
    top_temp3 = copy.deepcopy(temp3)
    top_temp3.temp_profiles = [TempProfile3D(
        elements="ALL", T1=14.0, T2=5.5, A=0.1, B=0.3, H=2.5)]
    one_stage_temp3 = copy.deepcopy(model3)
    one_stage_temp3.stages = [Stage3D(
        id=1, activate=[int(e.id) for e in model3.elements],
        temp_profiles=[TempProfile3D(
            elements="ALL", T1=14.0, T2=5.5, A=0.1, B=0.3, H=2.5)])]
    both3 = copy.deepcopy(time3)
    both3.stages[-1].temp_profiles = [TempProfile3D(
        elements="ALL", T1=14.0, T2=5.5, A=0.1, B=0.3, H=2.5)]
    info_both3 = A3._validate_base_spec(both3)
    check("3D 多阶段温度梯度计入 G 审计并清空增量；单阶段/顶层/非法选择参数拒绝",
          info_temp3.get("base_temperature_effects", {}).get("enabled") is True
          and info_temp3["base_temperature_effects"].get("profile_count") == 1
          and info_temp3["base_temperature_effects"].get("stage_ids")
          == [int(temp3.stages[-1].id)]
          and info_temp3["base_temperature_effects"]["profiles"][0].get(
              "resolved_element_count") == len(model3.elements)
          and comp_temp3.temp_profiles == []
          and comp_temp3.uniform_temperature is None
          and comp_temp3.element_temperatures == []
          and len(comp_temp3.stages) == 1
          and comp_temp3.stages[0].temp_profiles == []
          and info_both3.get("base_time_effects", {}).get("creep") is True
          and info_both3.get("base_temperature_effects", {}).get("enabled") is True
          and raises(lambda: A3._validate_base_spec(bad_sel3),
                     A3.ActionCombination3DError, "未选中")
          and raises(lambda: A3._validate_base_spec(bad_val3),
                     A3.ActionCombination3DError, "不能小于 A")
          and raises(lambda: A3._validate_base_spec(nan_temp3),
                     A3.ActionCombination3DError, "有限")
          and raises(lambda: A3._validate_base_spec(top_temp3),
                     A3.ActionCombination3DError, "顶层")
          and raises(lambda: A3._validate_base_spec(one_stage_temp3),
                     A3.ActionCombination3DError, "单阶段"),
          str(info_temp3.get("base_temperature_effects")))

    mb3 = _staged_3d_boundary_model()
    info_mb3 = A3._validate_base_spec(mb3)
    comp_mb3 = A3._completion_base_3d(mb3)
    mb3_audit = info_mb3.get("base_stage_boundary_changes") or {}
    comp_mb3_bounds = sorted(
        (int(b.node), tuple(b.dofs), float(b.value), float(b.k))
        for b in comp_mb3.boundaries)
    bad_sb_rem = copy.deepcopy(mb3)
    bad_sb_rem.stages[1].removed_boundaries = [StageBoundary3D(node=2, dofs=(3, 3))]
    bad_sb_add = copy.deepcopy(mb3)
    bad_sb_add.stages[1].added_boundaries = [StageBoundary3D(node=1, dofs=(3, 3))]
    bad_sb_dup = copy.deepcopy(mb3)
    bad_sb_dup.stages[1].added_boundaries = [
        StageBoundary3D(node=2, dofs=(3, 3)),
        StageBoundary3D(node=2, dofs=(3, 3))]
    bad_sb_node = copy.deepcopy(mb3)
    bad_sb_node.stages[1].added_boundaries = [StageBoundary3D(node=999, dofs=(3, 3))]
    bad_sb_single = copy.deepcopy(mb3)
    bad_sb_single.stages = [Stage3D(
        id=1, activate=[1, 2],
        added_boundaries=[StageBoundary3D(node=2, dofs=(3, 3))])]
    mut_mb3 = copy.deepcopy(mb3)
    mut_mb3.stages[1].removed_boundaries = [StageBoundary3D(node=2, dofs=(3, 3))]
    errs_mb3, _ = validate_model_3d(mut_mb3)
    mb3_dat = mb3.to_dat()
    check("3D 多阶段支座增减计入 G 审计，成桥增量用最终约束且值归零，非法输入拒绝",
          mb3_audit.get("enabled") is True
          and mb3_audit.get("stage_ids") == [2]
          and mb3_audit.get("changes") == [{
              "stage": 2, "removed": [[3, 3]],
              "added": [{"node": 2, "dof": 3, "value": -0.001}]}]
          and mb3_audit.get("final_stage") == 2
          and mb3_audit.get("final_removed") == [[3, 3]]
          and mb3_audit.get("final_added") == [
              {"node": 2, "dof": 3, "value": -0.001}]
          and mb3_audit.get("base_boundary_dof_count") == 7
          and mb3_audit.get("final_boundary_dof_count") == 7
          and comp_mb3_bounds == [
              (1, (1, 6), 0.0, 0.0), (2, (3, 3), 0.0, 0.0)]
          and len(comp_mb3.stages) == 1
          and comp_mb3.stages[0].activate == [1, 2]
          and comp_mb3.stages[0].added_boundaries == []
          and comp_mb3.stages[0].removed_boundaries == []
          and mb3_dat.count("*STAGE_BOUNDARY") == 1
          and mb3_dat.count("*STAGE_UNBOUNDARY") == 1
          and "2 NODE=2 DOF=3 VALUE=-0.001" in mb3_dat
          and "2 NODE=3 DOF=3" in mb3_dat
          and raises(lambda: A3._validate_base_spec(bad_sb_rem),
                     A3.ActionCombination3DError, "不存在于基础")
          and raises(lambda: A3._validate_base_spec(bad_sb_add),
                     A3.ActionCombination3DError, "已存在于基础")
          and raises(lambda: A3._validate_base_spec(bad_sb_dup),
                     A3.ActionCombination3DError, "重复新增")
          and raises(lambda: A3._validate_base_spec(bad_sb_node),
                     A3.ActionCombination3DError, "节点")
          and raises(lambda: A3._validate_base_spec(bad_sb_single),
                     A3.ActionCombination3DError, "单阶段")
          and any("不存在于基础" in e for e in errs_mb3),
          f"{mb3_audit} / comp={comp_mb3_bounds}")

    mu3 = _staged_3d_unload_model()
    info_mu3 = A3._validate_base_spec(mu3)
    comp_mu3 = A3._completion_base_3d(mu3)
    mu3_audit = info_mu3.get("base_stage_unloads") or {}
    mu3_load_audit = info_mu3.get("base_stage_loads") or {}
    mu3_dat = mu3.to_dat()
    bad_un_node = copy.deepcopy(mu3)
    bad_un_node.stages[1].unloads = [StageUnload3D(node=999, dofs=(3, 3))]
    bad_un_dof7 = copy.deepcopy(mu3)
    bad_un_dof7.stages[1].unloads = [StageUnload3D(node=3, dofs=(7, 7))]
    bad_un_dup = copy.deepcopy(mu3)
    bad_un_dup.stages[1].unloads = [
        StageUnload3D(node=3, dofs=(2, 3)),
        StageUnload3D(node=3, dofs=(3, 3))]
    bad_un_single = copy.deepcopy(mu3)
    bad_un_single.stages = [Stage3D(
        id=1, activate=[1, 2],
        loads=[NodalLoad3D(node=3, dof=3, value=-5000.0)],
        unloads=[StageUnload3D(node=3, dofs=(3, 3))])]
    mut_mu3 = copy.deepcopy(mu3)
    mut_mu3.stages[1].unloads = [StageUnload3D(node=3, dofs=(7, 7))]
    errs_mu3, _ = validate_model_3d(mut_mu3)
    check("3D 多阶段卸荷审计/清载荷值/.dat 与单阶段拒绝，非法输入拒绝",
          mu3_audit.get("enabled") is True
          and mu3_audit.get("stage_ids") == [2]
          and mu3_audit.get("changes") == [{
              "stage": 2,
              "unloads": [{"node": 3, "dof": 3}],
              "cleared": [{"node": 3, "dof": 3, "value": -5000.0}]}]
          and mu3_audit.get("total_unloaded_dofs") == 1
          and mu3_audit.get("total_cleared_loads") == 1
          and mu3_audit.get("final_nodal_load_dof_count") == 0
          and len(comp_mu3.stages) == 1
          and comp_mu3.stages[0].activate == [1, 2]
          and comp_mu3.stages[0].loads == []
          and comp_mu3.stages[0].unloads == []
          and mu3_load_audit.get("enabled") is True
          and mu3_load_audit.get("stage_ids") == [1]
          and mu3_load_audit.get("changes") == [{
              "stage": 1,
              "loads": [{"node": 3, "dof": 3, "value": -5000.0}]}]
          and mu3_load_audit.get("load_entry_count") == 1
          and mu3_load_audit.get("final_nodal_load_dof_count") == 0
          and mu3_dat.count("*STAGE_UNLOAD") == 1
          and "2 NODE=3 DOF=3" in mu3_dat
          and raises(lambda: A3._validate_base_spec(bad_un_node),
                     A3.ActionCombination3DError, "节点")
          and raises(lambda: A3._validate_base_spec(bad_un_dof7),
                     A3.ActionCombination3DError, "上限")
          and raises(lambda: A3._validate_base_spec(bad_un_dup),
                     A3.ActionCombination3DError, "重复卸荷")
          and raises(lambda: A3._validate_base_spec(bad_un_single),
                     A3.ActionCombination3DError, "单阶段")
          and any("上限" in e for e in errs_mu3),
          f"{mu3_audit} / comp_stages={len(comp_mu3.stages)}")

    me3 = _staged_3d_elem_load_model()
    info_me3 = A3._validate_base_spec(me3)
    comp_me3 = A3._completion_base_3d(me3)
    me3_elem_audit = info_me3.get("base_stage_elem_loads") or {}
    me3_unload_audit = info_me3.get("base_stage_unloads") or {}
    me3_dat = me3.to_dat()
    bad_el_inactive = copy.deepcopy(me3)
    bad_el_inactive.stages[0].elem_loads = [
        StageElemLoad3D(elems=[2], dir="GZ", q1=-1.0, q2=-1.0)]
    bad_el_missing = copy.deepcopy(me3)
    bad_el_missing.stages[1].elem_loads = [
        StageElemLoad3D(elems=[999], dir="GZ", q1=-1.0, q2=-1.0)]
    bad_el_dir = copy.deepcopy(me3)
    bad_el_dir.stages[1].elem_loads[0].dir = "XX"
    bad_un_elems_inactive = copy.deepcopy(me3)
    bad_un_elems_inactive.stages[0].unloads = [StageUnload3D(elems=[2])]
    bad_un_elems_dup = copy.deepcopy(me3)
    bad_un_elems_dup.stages[1].unloads = [
        StageUnload3D(elems=[1]), StageUnload3D(elems=[1])]
    bad_el_single = copy.deepcopy(me3)
    bad_el_single.stages = [Stage3D(
        id=1, activate=[1, 2],
        elem_loads=[StageElemLoad3D(elems=[1], dir="GZ", q1=-1.0, q2=-1.0)])]
    check("3D 阶段单元分布荷载/ELEM 卸荷审计/.dat 与非法输入拒绝",
          me3_elem_audit.get("enabled") is True
          and me3_elem_audit.get("stage_ids") == [1, 2]
          and me3_elem_audit.get("changes") == [
              {"stage": 1, "loads": [{"elems": [1], "dir": "GZ",
                                        "q1": -1000.0, "q2": -2000.0}]},
              {"stage": 2, "loads": [{"elems": [2], "dir": "GZ",
                                        "q1": -500.0, "q2": -500.0}]},
          ]
          and me3_elem_audit.get("load_entry_count") == 2
          and me3_elem_audit.get("element_load_count") == 2
          and me3_elem_audit.get("final_element_load_count") == 1
          and me3_unload_audit.get("enabled") is True
          and me3_unload_audit.get("changes") == [{
              "stage": 2, "unloads": [{"elems": [1]}],
              "cleared": [{"elems": [1], "load_count": 1}]}]
          and me3_unload_audit.get("total_unloaded_dofs") == 0
          and me3_unload_audit.get("total_unloaded_elems") == 1
          and me3_unload_audit.get("total_cleared_elem_loads") == 1
          and me3_unload_audit.get("final_elem_load_count") == 1
          and comp_me3.stages[0].elem_loads == []
          and comp_me3.stages[0].unloads == []
          and me3_dat.count("*STAGE_ELEMENT_LOAD") == 1
          and me3_dat.count("*STAGE_UNLOAD") == 1
          and "1 ELEM=1 DIR=GZ Q1=-1000 Q2=-2000" in me3_dat
          and "2 ELEM=2 DIR=GZ Q1=-500 Q2=-500" in me3_dat
          and "2 ELEM=1" in me3_dat
          and raises(lambda: A3._validate_base_spec(bad_el_inactive),
                     A3.ActionCombination3DError, "未激活")
          and raises(lambda: A3._validate_base_spec(bad_el_missing),
                     A3.ActionCombination3DError, "不存在")
          and raises(lambda: A3._validate_base_spec(bad_el_dir),
                     A3.ActionCombination3DError, "方向")
          and raises(lambda: A3._validate_base_spec(bad_un_elems_inactive),
                     A3.ActionCombination3DError, "未激活")
          and raises(lambda: A3._validate_base_spec(bad_un_elems_dup),
                     A3.ActionCombination3DError, "重复卸荷单元")
          and raises(lambda: A3._validate_base_spec(bad_el_single),
                     A3.ActionCombination3DError, "单阶段"),
          f"elem={me3_elem_audit} unload={me3_unload_audit}")

    mg3 = _staged_3d_gravity_model()
    info_mg3 = A3._validate_base_spec(mg3)
    comp_mg3 = A3._completion_base_3d(mg3)
    mg3_grav = info_mg3.get("base_stage_gravity") or {}
    mg3_sw = info_mg3.get("base_stage_self_weights") or {}
    mg3_dat = mg3.to_dat()
    bad_sw_nograv = copy.deepcopy(mg3)
    bad_sw_nograv.stages[0].gravity = None
    bad_sw_inactive = copy.deepcopy(mg3)
    bad_sw_inactive.stages[0].self_weights = [
        StageSelfWeight3D(elems=[2], rule="RHO", value=2500.0)]
    bad_sw_missing = copy.deepcopy(mg3)
    bad_sw_missing.stages[1].self_weights = [
        StageSelfWeight3D(elems=[999], rule="MASS", value=1.0)]
    bad_sw_rule = copy.deepcopy(mg3)
    bad_sw_rule.stages[1].self_weights[0].rule = "WEIGHT"
    bad_sw_nan = copy.deepcopy(mg3)
    bad_sw_nan.stages[1].self_weights[0].value = float("nan")
    bad_g_nan = copy.deepcopy(mg3)
    bad_g_nan.stages[0].gravity.gz = float("nan")
    bad_g_single = copy.deepcopy(mg3)
    bad_g_single.stages = [Stage3D(
        id=1, activate=[1, 2], gravity=StageGravity3D(gz=-9.81))]
    errs_mg3, _ = validate_model_3d(bad_sw_inactive)
    check("3D 阶段重力/自重进入审计，成桥增量清空，单阶段/非法输入拒绝",
          mg3_grav.get("enabled") is True
          and mg3_grav.get("stage_ids") == [1]
          and mg3_grav.get("changes") == [{
              "stage": 1, "gravity": [0.0, 0.0, -9.81],
              "magnitude": 9.81}]
          and mg3_grav.get("auto_weight_element_count") == 2
          and mg3_grav.get("auto_weight_elements") == [1, 2]
          and mg3_sw.get("enabled") is True
          and mg3_sw.get("stage_ids") == [2]
          and mg3_sw.get("changes") == [{
              "stage": 2, "weights": [
                  {"elems": [1], "rule": "MASS", "value": 1000.0}]}]
          and mg3_sw.get("rule_count") == 1
          and mg3_sw.get("all_rule_count") == 0
          and mg3_sw.get("element_rule_count") == 1
          and mg3_sw.get("explicit_element_count") == 1
          and mg3_sw.get("targeted_element_count") == 1
          and mg3_sw.get("targeted_elements") == [1]
          and len(comp_mg3.stages) == 1
          and comp_mg3.stages[0].gravity is None
          and comp_mg3.stages[0].self_weights == []
          and mg3_dat.count("*STAGE_GRAVITY") == 1
          and mg3_dat.count("*STAGE_SELF_WEIGHT") == 1
          and "1 GX=0 GY=0 GZ=-9.81" in mg3_dat
          and "2 ELEM=1 RULE=MASS VALUE=1000" in mg3_dat
          and raises(lambda: A3._validate_base_spec(bad_sw_nograv),
                     A3.ActionCombination3DError, "阶段重力")
          and raises(lambda: A3._validate_base_spec(bad_sw_inactive),
                     A3.ActionCombination3DError, "未激活")
          and raises(lambda: A3._validate_base_spec(bad_sw_missing),
                     A3.ActionCombination3DError, "不存在")
          and raises(lambda: A3._validate_base_spec(bad_sw_rule),
                     A3.ActionCombination3DError, "RULE")
          and raises(lambda: A3._validate_base_spec(bad_sw_nan),
                     A3.ActionCombination3DError, "有限")
          and raises(lambda: A3._validate_base_spec(bad_g_nan),
                     A3.ActionCombination3DError, "有限")
          and raises(lambda: A3._validate_base_spec(bad_g_single),
                     A3.ActionCombination3DError, "单阶段")
          and any("未激活" in e for e in errs_mg3),
          f"grav={mg3_grav} sw={mg3_sw}")

    mt3 = _staged_3d_temperature_model()
    info_mt3 = A3._validate_base_spec(mt3)
    comp_mt3 = A3._completion_base_3d(mt3)
    mt3_audit = info_mt3.get("base_stage_temperatures") or {}
    mt3_dat = mt3.to_dat()
    bad_t_single = copy.deepcopy(mt3)
    bad_t_single.stages = [Stage3D(id=1, activate=[1, 2],
                                   uniform_temperature=15.0)]
    bad_t_inactive = copy.deepcopy(mt3)
    bad_t_inactive.stages[0].element_temperatures = [
        StageElemTemp3D(elems=[2], kind="UNIFORM", dt=5.0)]
    bad_t_missing = copy.deepcopy(mt3)
    bad_t_missing.stages[1].element_temperatures[0].elems = [999]
    bad_t_kind = copy.deepcopy(mt3)
    bad_t_kind.stages[1].element_temperatures[0].kind = "XX"
    bad_t_nan = copy.deepcopy(mt3)
    bad_t_nan.stages[0].uniform_temperature = float("nan")
    errs_mt3, _ = validate_model_3d(bad_t_inactive)
    check("3D 阶段均匀/逐单元温度进入审计，成桥增量清空，单阶段/非法输入拒绝",
          mt3_audit.get("enabled") is True
          and mt3_audit.get("stage_ids") == [1, 2]
          and mt3_audit.get("stage_count") == 2
          and mt3_audit.get("uniform_changes") == [{"stage": 1, "dt": 15.0}]
          and mt3_audit.get("element_changes") == [{
              "stage": 2, "loads": [
                  {"elems": [1], "kind": "GRADIENT", "dt": 10.0}]}]
          and mt3_audit.get("uniform_entry_count") == 1
          and mt3_audit.get("element_entry_count") == 1
          and mt3_audit.get("element_reference_count") == 1
          and len(comp_mt3.stages) == 1
          and comp_mt3.stages[0].uniform_temperature is None
          and comp_mt3.stages[0].element_temperatures == []
          and mt3_dat.count("*STAGE_TEMPERATURE") == 1
          and mt3_dat.count("*STAGE_ELEMENT_TEMPERATURE") == 1
          and "1 DT=15" in mt3_dat
          and "2 ELEM=1 KIND=GRADIENT DT=10" in mt3_dat
          and raises(lambda: A3._validate_base_spec(bad_t_single),
                     A3.ActionCombination3DError, "单阶段")
          and raises(lambda: A3._validate_base_spec(bad_t_inactive),
                     A3.ActionCombination3DError, "未激活")
          and raises(lambda: A3._validate_base_spec(bad_t_missing),
                     A3.ActionCombination3DError, "不存在")
          and raises(lambda: A3._validate_base_spec(bad_t_kind),
                     A3.ActionCombination3DError, "UNIFORM/GRADIENT")
          and raises(lambda: A3._validate_base_spec(bad_t_nan),
                     A3.ActionCombination3DError, "有限")
          and any("未激活" in e for e in errs_mt3),
          f"temp={mt3_audit}")

    bad_3_time_plain = copy.deepcopy(model3)
    bad_3_time_plain.stages[1].time = 28.0
    check("3D 未配置龄期曲线时阶段 TIME 仍显式拒绝，配置曲线后同字段可接受",
          raises(lambda: A3._validate_base_spec(bad_3_time_plain),
                 A3.ActionCombination3DError, "DPHI")
          and not raises(lambda: A3._validate_base_spec(age3),
                         A3.ActionCombination3DError))

    bad_age_zero = copy.deepcopy(age3); bad_age_zero.stages[1].time = 0.0
    bad_age_back = copy.deepcopy(age3); bad_age_back.stages[2].time = 20.0
    bad_age_mix = copy.deepcopy(age3); bad_age_mix.stages[1].creep_dphi = 0.1
    bad_partial_jtg = copy.deepcopy(jtg3); bad_partial_jtg.creep_fcm = 0.0
    bad_no_h = copy.deepcopy(jtg3); bad_no_h.creep_h = 0.0
    bad_ts = copy.deepcopy(age3); bad_ts.shrinkage_ts = 7.0
    check("3D 龄期曲线拒绝缺/倒退/混用 TIME/DPHI、残缺 JTG/无厚度/孤立 TS",
          raises(lambda: A3._validate_base_spec(bad_age_zero),
                 A3.ActionCombination3DError, "TIME>0")
          and raises(lambda: A3._validate_base_spec(bad_age_back),
                     A3.ActionCombination3DError, "不能倒退")
          and raises(lambda: A3._validate_base_spec(bad_age_mix),
                     A3.ActionCombination3DError, "二者只能取一")
          and raises(lambda: A3._validate_base_spec(bad_partial_jtg),
                     A3.ActionCombination3DError, "同时大于 0")
          and raises(lambda: A3._validate_base_spec(bad_no_h),
                     A3.ActionCombination3DError, "理论厚度")
          and raises(lambda: A3._validate_base_spec(bad_ts),
                     A3.ActionCombination3DError, "shrinkage_ts"))


def group_2d_fake() -> None:
    print("\n[2] 2D 阶段成桥基准：G=最终阶段累计，动作在成桥零模型增量（替身）")
    spec = _staged_2d_model()
    spec_evo = _evolved_2d_model()
    spec_temp = copy.deepcopy(spec)
    spec_temp.stages[-1].temp_profiles = [TempProfileDef(
        elements="ALL", T1=14.0, T2=5.5, A=0.1, B=0.3, H=2.0)]
    spec_sup = copy.deepcopy(spec)
    spec_sup.stages[0].added_boundaries = [StageBoundaryDef(node=2, dofs="2")]
    spec_sup.stages[1].removed_boundaries = [StageBoundaryDef(node=3, dofs="2")]
    spec_sup.stages[1].added_boundaries = [
        StageBoundaryDef(node=4, dofs="2", value=-0.001)]
    secs = _beam_sections_2d(spec)
    node = _free_node_2d(spec)
    comp = A2.PermanentLoadComponent2D(
        "G_pav", (NodalLoadDef(node=node, dof=2, value=-1000.0),),
        description="铺装")
    act = A2.LoadDeltaAction2D("P", (
        A2.LoadDeltaCase2D("P1", nodal_loads=(
            NodalLoadDef(node=node, dof=2, value=-500.0),)),))
    rule = CombinationRule(
        "ULS", "阶段基准组合", 1.2, 1.0, {"P": 1.4}, "阶段基准测试",
        permanent_coefficients={"G": (1.2, 1.0), "G_pav": (1.4, 1.0)})
    seen: list[tuple[int, int, int, float]] = []
    seen_temp: list[int] = []
    seen_bounds: list[list[tuple[int, str, float]]] = []

    def fake_solve(sp, out_dir, stem, timeout):
        del out_dir, stem, timeout
        seen.append((len(sp.stages), len(sp.nodal_loads), len(sp.elem_loads),
                     float(sp.gravity)))
        seen_temp.append(sum(
            len(getattr(st, "temp_profiles", []) or [])
            for st in (getattr(sp, "stages", []) or [])))
        seen_bounds.append(sorted(
            (int(b.node), str(b.dofs), float(getattr(b, "value", 0.0) or 0.0))
            for b in (getattr(sp, "boundaries", []) or [])))
        if len(sp.stages) > 1:
            return SimpleNamespace(final_beam={
                sec: {"N": 10.0, "My": 100.0, "Vz": 50.0} for sec in secs})
        vals = {sec: {"N": 0.0, "My": 0.0, "Vz": 0.0} for sec in secs}
        for ld in sp.nodal_loads:
            v = float(ld.value)
            delta = ({"N": 5.0, "My": 20.0, "Vz": 10.0}
                     if abs(v + 1000.0) < 1e-9 else
                     {"N": 2.0, "My": 6.0, "Vz": -1.0}
                     if abs(v + 500.0) < 1e-9 else None)
            if delta:
                for sec in secs:
                    for c, dv in delta.items():
                        vals[sec][c] += dv
        return SimpleNamespace(final_beam=vals)

    orig = A2._solve_variant
    try:
        A2._solve_variant = fake_solve
        with tempfile.TemporaryDirectory(prefix="bs_staged2d_") as td:
            res = A2.solve_action_combinations_2d(
                spec, [act], [rule], Path(td) / "work",
                permanent_components=[comp])
            seen_first = list(seen)
            project = A2.action_project_to_dict(
                spec, [act], [rule], permanent_components=[comp])
            bundle = A2.load_action_project_2d_bundle(project)
            run_res = A2.run_action_project_2d(project, Path(td) / "run")
            ui_payload = {"actions": project["actions"], "rules": project["rules"],
                          "permanent_components": project["permanent_components"]}
            ui_res = UI.run_from_ui(spec, ui_payload, "2d", Path(td) / "ui")
            evo_start = len(seen)
            res_evo = A2.solve_action_combinations_2d(
                spec_evo, [act], [rule], Path(td) / "evo",
                permanent_components=[comp])
            proj_evo = A2.action_project_to_dict(
                spec_evo, [act], [rule], permanent_components=[comp])
            bundle_evo = A2.load_action_project_2d_bundle(proj_evo)
            evo_calls = seen[evo_start:]
            temp_start = len(seen_temp)
            res_temp = A2.solve_action_combinations_2d(
                spec_temp, [act], [rule], Path(td) / "temp",
                permanent_components=[comp])
            temp_calls = seen_temp[temp_start:]
            proj_temp = A2.action_project_to_dict(
                spec_temp, [act], [rule], permanent_components=[comp])
            bundle_temp = A2.load_action_project_2d_bundle(proj_temp)
            run_temp = A2.run_action_project_2d(
                proj_temp, Path(td) / "run_temp")
            bound_start = len(seen_bounds)
            res_sup = A2.solve_action_combinations_2d(
                spec_sup, [act], [rule], Path(td) / "sup",
                permanent_components=[comp])
            sup_calls = seen_bounds[bound_start:]
            proj_sup = A2.action_project_to_dict(
                spec_sup, [act], [rule], permanent_components=[comp])
            bundle_sup = A2.load_action_project_2d_bundle(proj_sup)
            run_sup = A2.run_action_project_2d(
                proj_sup, Path(td) / "run_sup")
    finally:
        A2._solve_variant = orig

    sec = secs[0]
    env = res.envelopes[sec]["ULS"]
    check("2D 阶段 G 取最终累计而非成桥零模型，追加永久分量与可变作用为增量",
          res.permanent_states[sec][0].components["My"] == 100.0
          and res.permanent_states[sec][1].components["My"] == 20.0
          and res.action_states["P"][sec][0].components["Vz"] == -1.0
          and close(env.max_values["N"], 21.8)
          and close(env.min_values["N"], 17.8)
          and close(env.max_values["My"], 156.4)
          and close(env.max_values["Vz"], 72.6)
          and close(env.min_values["Vz"], 58.6))
    check("2D 阶段基准仅解一次原阶段模型，后续变体均在零阶段零永久模型上求解",
          len(seen_first) == 3 and seen_first[0][0] == 2
          and all(x[0] == 0 for x in seen_first[1:])
          and all(x[3] == 0.0 for x in seen_first)
          and seen_first[1][1] == 1 and seen_first[2][1] == 1,
          str(seen_first))
    check("2D 阶段组合元数据与同源计算书标注最终累计基准",
          res.data.get("base_stages") == 2
          and res.data.get("stage_ids") == [int(s.id) for s in spec.stages]
          and res.data.get("base_permanent_source") == "staged_final_cumulative"
          and res.data.get("variable_increment_basis") == "completed_structure_linear_elastic"
          and "stage_prestress_evolve" not in res.data
          and "stage_times" not in res.data
          and "施工阶段最终阶段累计成桥内力" in ACR.action_combination_tables(res)[
              "action_states_table"]["note"])
    check("2D 阶段工程 JSON/run/主界面保留阶段模型并输出同源阶段元数据",
          len(bundle.spec.stages) == len(spec.stages)
          and run_res.data.get("base_permanent_source") == "staged_final_cumulative"
          and ui_res.data.get("base_permanent_source") == "staged_final_cumulative"
          and ui_res.data.get("base_stages") == len(spec.stages))
    check("2D STAGEEVOL 阶段组合记录阶段时间、只解一次并进入计算书",
          res_evo.data.get("stage_prestress_evolve") is True
          and res_evo.data.get("stage_times") == [7.0, 30.0]
          and "STAGEEVOL=1" in ACR.action_combination_tables(res_evo)[
              "action_states_table"]["note"]
          and len(evo_calls) == 3 and evo_calls[0][0] == 2
          and all(x[0] == 0 for x in evo_calls[1:]),
          str(evo_calls))
    check("2D STAGEEVOL 组合工程往返保留阶段时间、损失表与生命周期",
          [float(s.time) for s in bundle_evo.spec.stages] == [7.0, 30.0]
          and bundle_evo.spec.stages[1].prestress_release == [(1, 1)]
          and bundle_evo.spec.prestress_losses[1].stage_evolve is True
          and bundle_evo.spec.stages[0].prestresses[0].loss_ref == 1)
    temp_note = ACR.action_combination_tables(res_temp)[
        "action_states_table"]["note"]
    check("2D 阶段温度梯度替身：仅原阶段模型带温度，成桥增量清除并贯通工程/计算书",
          len(temp_calls) == 3 and temp_calls[0] == 1
          and all(x == 0 for x in temp_calls[1:])
          and res_temp.data.get("base_temperature_effects", {}).get(
              "profile_count") == 1
          and res_temp.data["base_temperature_effects"].get("stage_ids")
          == [int(spec_temp.stages[-1].id)]
          and len(bundle_temp.spec.stages[-1].temp_profiles) == 1
          and run_temp.data.get("base_temperature_effects")
          == res_temp.data.get("base_temperature_effects")
          and "阶段温度梯度" in temp_note
          and "组合侧不重算阶段温度" in temp_note,
          f"temp_calls={temp_calls}")
    sup_note = ACR.action_combination_tables(res_sup)[
        "action_states_table"]["note"]
    sup_audit = res_sup.data.get("base_stage_boundary_changes") or {}
    base_b = [(1, "1-2", 0.0), (3, "2", 0.0), (5, "2", 0.0)]
    final_b = [(1, "1-2", 0.0), (4, "2", 0.0), (5, "2", 0.0)]
    check("2D 阶段支座增减替身：永久模型保留原约束，变体用最终约束且值归零",
          len(sup_calls) == 3 and sup_calls[0] == base_b
          and all(x == final_b for x in sup_calls[1:])
          and sup_audit.get("enabled") is True
          and sup_audit.get("final_removed") == [[3, 2]]
          and sup_audit.get("final_added") == [
              {"node": 4, "dof": 2, "value": -0.001}]
          and len(bundle_sup.spec.stages[0].added_boundaries) == 1
          and bundle_sup.spec.stages[0].added_boundaries[0].node == 2
          and bundle_sup.spec.stages[1].removed_boundaries[0].node == 3
          and bundle_sup.spec.stages[1].added_boundaries[0].node == 4
          and run_sup.data.get("base_stage_boundary_changes") == sup_audit
          and "阶段支座增减" in sup_note
          and "解除 N3/DOF2" in sup_note
          and "新增 N4/DOF2" in sup_note
          and "约束值归零" in sup_note
          and "组合侧不重演阶段支座变换" in sup_note,
          f"sup_calls={sup_calls}")


def group_3d_fake() -> None:
    print("\n[3] 3D 阶段成桥基准：六分量 G、增量动作与车辆目标响应（替身）")
    model = _staged_3d_model()
    model_evo = _evolved_3d_model()
    model_temp = copy.deepcopy(model)
    model_temp.stages[-1].temp_profiles = [TempProfile3D(
        elements="ALL", T1=14.0, T2=5.5, A=0.1, B=0.3, H=2.5)]
    model_bound = _staged_3d_boundary_model()
    model_unload = _staged_3d_unload_model()
    act_bound = A3.LoadDeltaAction3D("P", (
        A3.NodalLoadCase3D("P1", (
            NodalLoad3D(node=3, dof=3, value=-500.0),)),))
    rule_bound = CombinationRule(
        "ULS", "3D阶段支座", 1.2, 1.0, {"P": 1.4}, "阶段支座测试")
    act_unload = A3.LoadDeltaAction3D("P", (
        A3.NodalLoadCase3D("P1", (
            NodalLoad3D(node=3, dof=3, value=-5000.0),)),))
    rule_unload = CombinationRule(
        "ULS", "3D阶段卸荷", 1.2, 1.0, {"P": 1.4}, "阶段卸荷测试")
    secs = _beam_sections_3d(model)
    node = min(model.nodes, key=lambda n: (n.x - 15.0) ** 2 + n.y ** 2)
    comp = A3.PermanentLoadComponent3D(
        "G_pav", (NodalLoad3D(node=node.id, dof=3, value=-1000.0),), "铺装")
    act = A3.LoadDeltaAction3D("P", (
        A3.NodalLoadCase3D("P1", (NodalLoad3D(node=node.id, dof=3, value=-500.0),)),))
    rule = CombinationRule(
        "ULS", "阶段基准组合", 1.2, 1.0, {"P": 1.4}, "阶段基准测试",
        permanent_coefficients={"G": (1.2, 1.0), "G_pav": (1.4, 1.0)})
    seen: list[tuple[int, int, int]] = []
    seen_temp: list[int] = []
    seen_bounds: list[list[tuple[int, tuple[int, int], float]]] = []
    seen_unloads: list[int] = []

    def fake_solve(sp, out_dir, stem, timeout):
        del out_dir, stem, timeout
        seen.append((len(sp.stages), len(sp.stages[0].loads),
                     len(sp.stages[0].prestress)))
        seen_temp.append(sum(
            len(getattr(st, "temp_profiles", []) or [])
            for st in (getattr(sp, "stages", []) or [])))
        seen_bounds.append(sorted(
            (int(b.node), tuple(int(x) for x in b.dofs),
             float(getattr(b, "value", 0.0) or 0.0))
            for b in (getattr(sp, "boundaries", []) or [])))
        seen_unloads.append(sum(
            len(getattr(st, "unloads", []) or [])
            for st in (getattr(sp, "stages", []) or [])))
        if len(sp.stages) > 1:
            return {"final_beam": {
                sec: {"N": 10.0, "Vy": 5.0, "Vz": 20.0, "T": 3.0,
                      "My": 100.0, "Mz": 40.0} for sec in secs}}
        vals = {sec: {"N": 0.0, "Vy": 0.0, "Vz": 0.0, "T": 0.0,
                      "My": 0.0, "Mz": 0.0} for sec in secs}
        loads = sp.stages[0].loads
        if any(abs(float(ld.value) + 1000.0) < 1e-9 for ld in loads):
            delta = {"N": 1.0, "Vy": 2.0, "Vz": 4.0, "T": 1.0,
                     "My": 20.0, "Mz": 5.0}
            for sec in secs:
                for c, dv in delta.items():
                    vals[sec][c] += dv
        if any(abs(float(ld.value) + 500.0) < 1e-9 for ld in loads):
            delta = {"N": 2.0, "Vy": 1.0, "Vz": -2.0, "T": -1.0,
                     "My": 6.0, "Mz": 3.0}
            for sec in secs:
                for c, dv in delta.items():
                    vals[sec][c] += dv
        return {"final_beam": vals}

    orig = A3._solve_variant
    try:
        A3._solve_variant = fake_solve
        with tempfile.TemporaryDirectory(prefix="bs_staged3d_") as td:
            res = A3.solve_action_combinations_3d(
                model, [act], [rule], Path(td) / "work",
                permanent_components=[comp])
            seen_first = list(seen)
            project = A3.action_project_to_dict(
                model, [act], [rule], permanent_components=[comp])
            bundle = A3.load_action_project_3d_bundle(project)
            run_res = A3.run_action_project_3d(project, Path(td) / "run")
            ui_payload = {"actions": project["actions"], "rules": project["rules"],
                          "permanent_components": project["permanent_components"]}
            ui_res = UI.run_from_ui(model, ui_payload, "3d", Path(td) / "ui")
            evo_start = len(seen)
            res_evo = A3.solve_action_combinations_3d(
                model_evo, [act], [rule], Path(td) / "evo",
                permanent_components=[comp])
            proj_evo = A3.action_project_to_dict(
                model_evo, [act], [rule], permanent_components=[comp])
            bundle_evo = A3.load_action_project_3d_bundle(proj_evo)
            evo_calls = seen[evo_start:]
            temp_start = len(seen_temp)
            res_temp = A3.solve_action_combinations_3d(
                model_temp, [act], [rule], Path(td) / "temp",
                permanent_components=[comp])
            temp_calls = seen_temp[temp_start:]
            proj_temp = A3.action_project_to_dict(
                model_temp, [act], [rule], permanent_components=[comp])
            bundle_temp = A3.load_action_project_3d_bundle(proj_temp)
            run_temp = A3.run_action_project_3d(
                proj_temp, Path(td) / "run_temp")
            bound_start = len(seen_bounds)
            res_bound = A3.solve_action_combinations_3d(
                model_bound, [act_bound], [rule_bound], Path(td) / "bound")
            bound_calls = seen_bounds[bound_start:]
            proj_bound = A3.action_project_to_dict(
                model_bound, [act_bound], [rule_bound])
            bundle_bound = A3.load_action_project_3d_bundle(proj_bound)
            run_bound = A3.run_action_project_3d(
                proj_bound, Path(td) / "run_bound")
            unload_start = len(seen_unloads)
            res_unload = A3.solve_action_combinations_3d(
                model_unload, [act_unload], [rule_unload],
                Path(td) / "unload")
            unload_calls = seen_unloads[unload_start:]
            proj_unload = A3.action_project_to_dict(
                model_unload, [act_unload], [rule_unload])
            bundle_unload = A3.load_action_project_3d_bundle(proj_unload)
            run_unload = A3.run_action_project_3d(
                proj_unload, Path(td) / "run_unload")
    finally:
        A3._solve_variant = orig

    sec = secs[0]
    env = res.envelopes[sec]["ULS"]
    check("3D 阶段 G 为最终累计六分量，追加永久分量与可变作用为成桥增量",
          res.permanent_states[sec][0].components["Vy"] == 5.0
          and res.permanent_states[sec][0].components["Mz"] == 40.0
          and res.permanent_states[sec][1].components["Vy"] == 2.0
          and res.action_states["P"][sec][0].components["T"] == -1.0
          and close(env.max_values["N"], 1.2 * 10 + 1.4 * 1 + 1.4 * 2)
          and close(env.max_values["Vy"], 1.2 * 5 + 1.4 * 2 + 1.4 * 1)
          and close(env.max_values["Mz"], 1.2 * 40 + 1.4 * 5 + 1.4 * 3)
          and env.max_states["My"]["G"] == "G:base"
          and env.max_states["My"]["G_pav"] == "G_pav:base"
          and env.max_states["My"]["P"] == "P1")
    check("3D 阶段组合元数据/六分量范围/计算书概要标注最终累计基准",
          res.data.get("base_stages") == 3
          and res.data.get("base_permanent_source") == "staged_final_cumulative"
          and res.data.get("component_scope") == ["N", "Vy", "Vz", "T", "My", "Mz"]
          and "stage_prestress_evolve" not in res.data
          and "stage_times" not in res.data
          and len(seen_first) == 3 and seen_first[0][0] == 3
          and seen_first[0][1] >= 3
          and all(x[0] == 1 and x[1] == 1 and x[2] == 0
                  for x in seen_first[1:]),
          str(seen_first))
    rep = ACR.build_action_combination_document(res)
    check("3D 阶段基准计算书概要写入永久基准来源且不重新求解",
          dict(rep.meta).get("永久基准") == "施工阶段最终累计（3 阶段，未用阶段包络）"
          and "施工阶段最终阶段累计成桥内力" in ACR.action_combination_tables(res)[
              "action_states_table"]["note"])
    check("3D 阶段工程 JSON/run/主界面保留阶段模型并输出同源阶段元数据",
          len(bundle.spec.stages) == len(model.stages)
          and run_res.data.get("base_permanent_source") == "staged_final_cumulative"
          and ui_res.data.get("base_permanent_source") == "staged_final_cumulative"
          and ui_res.data.get("base_stages") == len(model.stages))
    check("3D STAGEEVOL 阶段组合记录阶段时间、只解一次并进入计算书",
          res_evo.data.get("stage_prestress_evolve") is True
          and res_evo.data.get("stage_times") == [7.0, 30.0, 100.0, 150.0, 200.0]
          and "STAGEEVOL=1" in ACR.action_combination_tables(res_evo)[
              "action_states_table"]["note"]
          and len(evo_calls) == 3 and evo_calls[0][0] == 5
          and all(x[0] == 1 and x[1] == 1 and x[2] == 0
                  for x in evo_calls[1:]),
          str(evo_calls))
    check("3D STAGEEVOL 组合工程往返保留阶段 TIME、损失表与生命周期",
          [float(s.time) for s in bundle_evo.spec.stages]
          == [7.0, 30.0, 100.0, 150.0, 200.0]
          and bundle_evo.spec.stages[3].prestress_release == [(1, 1)]
          and bundle_evo.spec.stages[4].prestress_reactivate == [(1, 1)]
          and bundle_evo.spec.prestress_losses[1].stage_evolve is True
          and bundle_evo.spec.stages[0].prestress[0].loss_ref == 1)
    temp_note = ACR.action_combination_tables(res_temp)[
        "action_states_table"]["note"]
    check("3D 阶段温度梯度替身：原阶段模型带温，成桥增量清阶段温并贯通工程/计算书",
          len(temp_calls) == 3 and temp_calls[0] == 1
          and all(x == 0 for x in temp_calls[1:])
          and res_temp.data.get("base_temperature_effects", {}).get(
              "profile_count") == 1
          and res_temp.data["base_temperature_effects"].get("stage_ids")
          == [int(model_temp.stages[-1].id)]
          and len(bundle_temp.spec.stages[-1].temp_profiles) == 1
          and run_temp.data.get("base_temperature_effects")
          == res_temp.data.get("base_temperature_effects")
          and "阶段温度梯度" in temp_note
          and "组合侧不重算阶段温度" in temp_note,
          f"temp_calls={temp_calls}")
    bound_note = ACR.action_combination_tables(res_bound)[
        "action_states_table"]["note"]
    bound_audit = res_bound.data.get("base_stage_boundary_changes") or {}
    base_b3 = [(1, (1, 6), 0.0), (3, (3, 3), 0.0)]
    final_b3 = [(1, (1, 6), 0.0), (2, (3, 3), 0.0)]
    check("3D 阶段支座增减替身：永久模型保留原约束，变体用最终约束且值归零",
          len(bound_calls) == 2 and bound_calls[0] == base_b3
          and all(x == final_b3 for x in bound_calls[1:])
          and bound_audit.get("enabled") is True
          and bound_audit.get("final_removed") == [[3, 3]]
          and bound_audit.get("final_added") == [
              {"node": 2, "dof": 3, "value": -0.001}]
          and len(bundle_bound.spec.stages[1].removed_boundaries) == 1
          and len(bundle_bound.spec.stages[1].added_boundaries) == 1
          and bundle_bound.spec.stages[1].removed_boundaries[0].node == 3
          and bundle_bound.spec.stages[1].added_boundaries[0].node == 2
          and run_bound.data.get("base_stage_boundary_changes") == bound_audit
          and "阶段支座增减" in bound_note
          and "解除 N3/DOF3" in bound_note
          and "新增 N2/DOF3" in bound_note
          and "约束值归零" in bound_note
          and "组合侧不重演阶段支座变换" in bound_note,
          f"bound_calls={bound_calls}")
    unload_note = ACR.action_combination_tables(res_unload)[
        "action_states_table"]["note"]
    unload_audit = res_unload.data.get("base_stage_unloads") or {}
    check("3D 阶段卸荷替身：永久模型带卸荷审计，成桥增量清阶段卸荷并贯通工程/计算书",
          unload_calls == [1, 0]
          and unload_audit.get("enabled") is True
          and unload_audit.get("changes") == [{
              "stage": 2,
              "unloads": [{"node": 3, "dof": 3}],
              "cleared": [{"node": 3, "dof": 3, "value": -5000.0}]}]
          and len(bundle_unload.spec.stages[1].unloads) == 1
          and bundle_unload.spec.stages[1].unloads[0].node == 3
          and run_unload.data.get("base_stage_unloads") == unload_audit
          and "施工阶段卸荷" in unload_note
          and "卸除 N3/DOF3" in unload_note
          and "组合侧不重演阶段卸荷" in unload_note,
          f"unload_calls={unload_calls} audit={unload_audit}")

    # 3D 车辆目标响应组合同口径：G 取阶段最终位移，车辆/静态增量在成桥零模型上求差。
    near = sorted(model.nodes, key=lambda n: (n.x - 15.0) ** 2 + n.y ** 2)[:2]
    targets = [int(n.id) for n in near]
    comps = [f"T{n}_3" for n in targets]
    cmap = {f"T{n}_3": {"component": f"T{n}_3", "label": f"目标{n}",
                         "node": int(n), "dof": 3} for n in targets}
    scan = {
        "case": "CAR_A", "status": "ok", "simultaneous_positions": True,
        "components": comps, "component_map": cmap,
        "tracer": [[0.0, 1.0, 2.0], [1.0, 3.0, 4.0]], "x_positions": [0.0, 1.0],
    }
    vr = SimpleNamespace(surface_vehicle={"status": "ok", "state_scans": [scan]})
    vehicle = A3.vehicle_scan_action_3d(vr, key="Q", impact_mode="exclude")
    act_p = A3.LoadDeltaAction3D("P", (
        A3.NodalLoadCase3D("P1", (NodalLoad3D(node=targets[0], dof=3, value=-500.0),)),))
    rule_r = CombinationRule("ULS", "响应阶段", 1.2, 1.0, {"Q": 1.4, "P": 1.0}, "阶段响应")
    vr_project = A3.vehicle_response_project_to_dict(
        model, [vehicle, act_p], [rule_r])
    vr_bundle = A3.load_vehicle_response_project_3d_bundle(vr_project)
    check("3D 阶段车辆目标响应工程 JSON 往返保留施工阶段模型",
          len(vr_bundle.spec.stages) == len(model.stages)
          and len(vr_bundle.actions) == 2
          and vr_bundle.rules[0].variable_coefficients == {"Q": 1.4, "P": 1.0})

    def fake_resp(sp, out_dir, stem, timeout):
        del out_dir, stem, timeout
        if len(sp.stages) > 1:
            fd = {(targets[0], 3): -10.0, (targets[1], 3): -20.0}
        else:
            fd = {(targets[0], 3): 0.0, (targets[1], 3): 0.0}
            loads = sp.stages[0].loads
            if any(abs(float(ld.value) + 500.0) < 1e-9 for ld in loads):
                fd[(targets[0], 3)] = -0.5
                fd[(targets[1], 3)] = -0.25
        return {"final_disp": fd}

    orig = A3._solve_variant
    try:
        A3._solve_variant = fake_resp
        with tempfile.TemporaryDirectory(prefix="bs_stagedresp_") as td:
            combo = A3.combine_vehicle_response_actions_3d(
                model, [vehicle, act_p], [rule_r], Path(td) / "work")
            combo_evo = A3.combine_vehicle_response_actions_3d(
                model_evo, [vehicle, act_p], [rule_r], Path(td) / "work_evo")
            combo_temp = A3.combine_vehicle_response_actions_3d(
                model_temp, [vehicle, act_p], [rule_r], Path(td) / "work_temp")
    finally:
        A3._solve_variant = orig

    c0 = f"T{targets[0]}_3"
    env_r = combo.envelopes["ULS"]
    check("3D 车辆目标响应阶段基准：G=最终位移，P 为成桥增量且可回算",
          combo.permanent_state.components[c0] == -10.0
          and combo.action_states["P"][0].components[c0] == -0.5
          and close(verify_controlling_state(
              env_r, c0, "max",
              {k: [v] for k, v in combo.permanent_states.items()},
              {k: combo.action_states[k] for k in ("Q", "P")}),
              env_r.max_values[c0])
          and combo.permanent_state.components[c0] == -10.0
          and combo.data.get("base_permanent_source") == "staged_final_cumulative")
    check("3D 车辆目标响应阶段组合保留 STAGEEVOL 审计元数据",
          combo_evo.data.get("stage_prestress_evolve") is True
          and combo_evo.data.get("stage_times") == [7.0, 30.0, 100.0, 150.0, 200.0]
          and "STAGEEVOL=1" in ACR.action_combination_tables(combo_evo)[
              "action_states_table"]["note"])
    check("3D 车辆目标响应阶段组合透传阶段温度审计并写报告",
          combo_temp.data.get("base_temperature_effects", {}).get("enabled") is True
          and "阶段温度梯度" in ACR.action_combination_tables(combo_temp)[
              "action_states_table"]["note"]
          and "组合侧不重算阶段温度" in ACR.action_combination_tables(
              combo_temp)["action_states_table"]["note"])


def group_real_kernels() -> None:
    print("\n[4] 真实 FEM-Eigen 2D/3D 阶段基准 → 最终累计 G → 增量动作对拍")
    from solve_2d import solve_2d, static_solver_available
    if not static_solver_available():
        print("  SKIP 真实 2D 阶段组合（缺 example_stage.exe / example_mixed.exe）")
    else:
        spec = _staged_2d_model()
        node = _free_node_2d(spec)
        act = A2.LoadDeltaAction2D("P", (
            A2.LoadDeltaCase2D("P1", nodal_loads=(
                NodalLoadDef(node=node, dof=2, value=-2000.0),)),))
        rule = CombinationRule(
            "ULS", "真实2D阶段", 1.2, 1.0, {"P": 1.4}, "阶段基准真跑")
        with tempfile.TemporaryDirectory(prefix="bs_staged2d_live_") as td:
            tmp = Path(td)
            res = A2.solve_action_combinations_2d(spec, [act], [rule], tmp / "res")
            sec = sorted(res.envelopes)[0]
            g_res = solve_2d(spec, out_dir=tmp / "g", dat_name="g.dat")
            comp_spec = A2._completion_base_2d(spec)
            comp_spec.nodal_loads.extend(act.cases[0].nodal_loads)
            v_res = solve_2d(comp_spec, out_dir=tmp / "v", dat_name="v.dat")
            g = g_res.final_beam[sec]
            v = v_res.final_beam[sec]
            env = res.envelopes[sec]["ULS"]
            ok_g = all(close(res.permanent_states[sec][0].components[c], g[c], 1e-5, 1e-3)
                       for c in ("N", "My", "Vz"))
            ok_v = all(close(res.action_states["P"][sec][0].components[c], v[c], 1e-5, 1e-3)
                       for c in ("N", "My", "Vz"))
            ok_env = all(
                close(env.max_values[c], max(1.2 * g[c] + 1.4 * v[c],
                                             1.0 * g[c] + 1.4 * v[c]), 1e-5, 2e-2)
                and close(env.min_values[c], min(1.2 * g[c] + 1.4 * v[c],
                                                 1.0 * g[c] + 1.4 * v[c]), 1e-5, 2e-2)
                for c in ("N", "My", "Vz"))
            check("真实 2D 阶段 G=阶段最终累计、P=成桥增量且包络闭式一致",
                  ok_g and ok_v and ok_env,
                  f"G={g} P={v} env={env.max_values}")

            spec_p = build_beam_bridge(
                span=10.0, n_spans=2, n_elem=2, udl_kN=10.0, gravity=0.0,
                staged=True, stage_tension_kN=1000.0, stage_tension_e=-0.3,
                lane=False)
            node_p = _free_node_2d(spec_p)
            act_p = A2.LoadDeltaAction2D("P", (
                A2.LoadDeltaCase2D("P1", nodal_loads=(
                    NodalLoadDef(node=node_p, dof=2, value=-100.0),)),))
            rule_p = CombinationRule(
                "ULS", "真实2D预张拉", 1.2, 1.0, {"P": 1.4}, "阶段预张拉真跑")
            res_p = A2.solve_action_combinations_2d(
                spec_p, [act_p], [rule_p], tmp / "resp")
            sec_p = sorted(res_p.envelopes)[0]
            g_p = solve_2d(spec_p, out_dir=tmp / "gp", dat_name="gp.dat").final_beam[sec_p]
            check("真实 2D 阶段等效预张拉进入最终累计 G",
                  abs(g_p["N"]) > 1.0
                  and all(close(res_p.permanent_states[sec_p][0].components[c],
                                g_p[c], 1e-5, 1e-3) for c in ("N", "My", "Vz")))

            spec_l = build_beam_bridge(
                span=10.0, n_spans=2, n_elem=2, udl_kN=10.0, gravity=0.0,
                staged=True, lane=True)
            rule_l = CombinationRule(
                "Q", "真实2D阶段活载", 1.2, 1.0, {"Q": 1.4}, "阶段活载真跑")
            res_l = A2.solve_action_combinations_2d(
                spec_l, [A2.LiveLoadAction2D("Q", impact_mode="exclude")],
                [rule_l], tmp / "resl")
            sec_l = sorted(res_l.envelopes)[0]
            g_l = solve_2d(spec_l, out_dir=tmp / "gl", dat_name="gl.dat").final_beam[sec_l]
            check("真实 2D 阶段基准支持成桥线性活载完整状态增量",
                  len(res_l.action_states["Q"][sec_l]) > 0
                  and all(close(res_l.permanent_states[sec_l][0].components[c],
                                g_l[c], 1e-5, 1e-3) for c in ("N", "My", "Vz"))
                  and res_l.data.get("base_permanent_source") == "staged_final_cumulative")

            spec_e = _evolved_2d_model()
            node_e = _free_node_2d(spec_e)
            act_e = A2.LoadDeltaAction2D("P", (
                A2.LoadDeltaCase2D("P1", nodal_loads=(
                    NodalLoadDef(node=node_e, dof=2, value=-100.0),)),))
            rule_e = CombinationRule(
                "ULS", "真实2D STAGEEVOL", 1.2, 1.0, {"P": 1.4},
                "STAGEEVOL 阶段真跑")
            res_e = A2.solve_action_combinations_2d(
                spec_e, [act_e], [rule_e], tmp / "reso")
            sec_e = sorted(res_e.envelopes)[0]
            g_e = solve_2d(spec_e, out_dir=tmp / "go",
                           dat_name="go.dat").final_beam[sec_e]
            comp_e = A2._completion_base_2d(spec_e)
            comp_e.nodal_loads.extend(act_e.cases[0].nodal_loads)
            v_e = solve_2d(comp_e, out_dir=tmp / "vo",
                           dat_name="vo.dat").final_beam[sec_e]
            check("真实 2D STAGEEVOL+生命周期阶段模型进入命名组合 G/增量",
                  res_e.data.get("stage_prestress_evolve") is True
                  and res_e.data.get("stage_times") == [7.0, 30.0]
                  and all(close(res_e.permanent_states[sec_e][0].components[c],
                                g_e[c], 1e-5, 1e-2)
                          for c in ("N", "My", "Vz"))
                  and all(close(res_e.action_states["P"][sec_e][0].components[c],
                                v_e[c], 1e-5, 1e-2)
                          for c in ("N", "My", "Vz")),
                  f"G={g_e} P={v_e}")

        # 2D 阶段徐变/收缩纳入永久 G；可变作用在清除时变参数后的成桥弹性模型增量。
        base_t2 = build_beam_bridge(
            span=10.0, n_spans=2, n_elem=4, udl_kN=0.0, gravity=0.0,
            staged=False, lane=False)
        ids_t2 = [int(e.id) for e in base_t2.elements]
        m_t2 = copy.deepcopy(base_t2)
        m_t2.stages = [
            Stage2D(id=1, activate=ids_t2,
                    loads=[StageLoadDef(node=2, dof=2, value=-10000.0)],
                    creep_specs=[StageCreepDef(elems=[3, 4], phi=0.5, chi=0.8)],
                    shrinkage_specs=[StageShrinkageDef(elems=[3, 4], ecs=1.0e-4)]),
            Stage2D(id=2),
        ]
        m_t2_plain = copy.deepcopy(m_t2)
        m_t2_plain.stages[0].creep_specs = []
        m_t2_plain.stages[0].shrinkage_specs = []
        with tempfile.TemporaryDirectory(prefix="bs_staged_time2d_") as td_t2:
            tmp_t2 = Path(td_t2)
            r_t2 = solve_2d(m_t2, out_dir=tmp_t2 / "base", dat_name="base.dat")
            r_t2_plain = solve_2d(m_t2_plain, out_dir=tmp_t2 / "plain",
                                  dat_name="plain.dat")
            act_t2 = A2.LoadDeltaAction2D("P", (
                A2.LoadDeltaCase2D("P1", nodal_loads=(
                    NodalLoadDef(node=2, dof=2, value=-7000.0),)),))
            rule_t2 = CombinationRule(
                "ULS", "2D阶段徐变", 1.2, 1.0, {"P": 1.4}, "阶段时变真跑")
            res_t2 = A2.solve_action_combinations_2d(
                m_t2, [act_t2], [rule_t2], tmp_t2 / "combo")
            comp_t2 = A2._completion_base_2d(m_t2)
            comp_t2.nodal_loads.extend(act_t2.cases[0].nodal_loads)
            r_t2_inc = solve_2d(comp_t2, out_dir=tmp_t2 / "inc",
                                dat_name="inc.dat")
            sec_t2 = next(
                s for s in sorted(res_t2.envelopes)
                if abs(r_t2.final_beam[s]["My"]) > 1.0)
            g_ok = all(close(res_t2.permanent_states[sec_t2][0].components[c],
                             r_t2.final_beam[sec_t2][c], 1e-5, 1e-2)
                       for c in ("N", "My", "Vz"))
            inc_ok = all(close(res_t2.action_states["P"][sec_t2][0].components[c],
                               r_t2_inc.final_beam[sec_t2][c], 1e-5, 1e-2)
                         for c in ("N", "My", "Vz"))
            creep_diff = max(abs(r_t2.final_beam[sec_t2][c]
                                 - r_t2_plain.final_beam[sec_t2][c])
                             for c in ("N", "My", "Vz"))
            check("真实 2D 阶段徐变/收缩进入永久 G、可变作用按成桥弹性增量求解",
                  res_t2.data.get("base_time_effects", {}).get("creep") is True
                  and res_t2.data.get("base_time_effects", {}).get("shrinkage") is True
                  and res_t2.data["base_time_effects"].get("stage_creep") is True
                  and res_t2.data["base_time_effects"].get("stage_shrinkage") is True
                  and creep_diff > 1.0 and g_ok and inc_ok
                  and comp_t2.creep_specs == [] and comp_t2.shrinkage_specs == [],
                  f"G={r_t2.final_beam[sec_t2]['My']:.3f} "
                  f"plain={r_t2_plain.final_beam[sec_t2]['My']:.3f} "
                  f"creep_diff={creep_diff:.3g}")

        # 2D 阶段温度梯度进入永久 G；可变温度作用在清阶段温度后的成桥弹性模型独立增量。
        spec_tg = _staged_2d_model()
        vals2_tg = jtg_d60_profile_values(2.0, paving="asphalt_100")
        apply_profile_to_bridge_spec(
            spec_tg, vals2_tg, elements="ALL", target="final")
        spec_tg_plain = copy.deepcopy(spec_tg)
        for st in spec_tg_plain.stages:
            st.temp_profiles = []
        with tempfile.TemporaryDirectory(prefix="bs_staged_temp2d_") as td_tg:
            tmp_tg = Path(td_tg)
            r_tg_plain = solve_2d(
                spec_tg_plain, out_dir=tmp_tg / "plain", dat_name="plain.dat")
            r_tg = solve_2d(
                spec_tg, out_dir=tmp_tg / "base", dat_name="base.dat")
            spec_tg_sections = sorted(r_tg.final_beam)
            sec_tg = max(
                spec_tg_sections,
                key=lambda s: max(
                    abs(r_tg.final_beam[s][c] - r_tg_plain.final_beam[s][c])
                    for c in ("N", "My", "Vz")))
            temp_diff2 = max(
                abs(r_tg.final_beam[sec_tg][c]
                    - r_tg_plain.final_beam[sec_tg][c])
                for c in ("N", "My", "Vz"))
            act_tg = A2.TemperatureAction2D("T", (
                A2.TemperatureProfileCase2D("T_pos", vals2_tg, "ALL"),))
            rule_tg = CombinationRule(
                "ULS", "2D阶段温度", 1.2, 1.0, {"T": 1.4}, "阶段温度真跑")
            res_tg = A2.solve_action_combinations_2d(
                spec_tg, [act_tg], [rule_tg], tmp_tg / "combo")
            comp_tg = A2._completion_base_2d(spec_tg)
            r_tg_zero = solve_2d(
                comp_tg, out_dir=tmp_tg / "zero", dat_name="zero.dat")
            comp_tg_var = copy.deepcopy(comp_tg)
            apply_profile_to_bridge_spec(
                comp_tg_var, vals2_tg, elements="ALL", target="final")
            r_tg_inc = solve_2d(
                comp_tg_var, out_dir=tmp_tg / "inc", dat_name="inc.dat")
            g2_tg_ok = all(
                close(res_tg.permanent_states[s][0].components[c],
                      r_tg.final_beam[s][c], 1e-5, 1e-2)
                for s in res_tg.permanent_states for c in ("N", "My", "Vz"))
            t2_tg_ok = all(
                close(res_tg.action_states["T"][s][0].components[c],
                      r_tg_inc.final_beam[s][c] - r_tg_zero.final_beam[s][c],
                      1e-5, 1e-2)
                for s in res_tg.permanent_states for c in ("N", "My", "Vz"))
            env2_tg_ok = all(
                close(env.max_values[c],
                      max(1.2 * r_tg.final_beam[s][c],
                          1.0 * r_tg.final_beam[s][c])
                      + 1.4 * (r_tg_inc.final_beam[s][c]
                               - r_tg_zero.final_beam[s][c]), 1e-5, 5e-2)
                and close(env.min_values[c],
                          min(1.2 * r_tg.final_beam[s][c],
                              1.0 * r_tg.final_beam[s][c])
                          + 1.4 * (r_tg_inc.final_beam[s][c]
                                   - r_tg_zero.final_beam[s][c]), 1e-5, 5e-2)
                for s in res_tg.envelopes
                for c in ("N", "My", "Vz")
                for env in [res_tg.envelopes[s]["ULS"]])
            proj_tg = A2.action_project_to_dict(
                spec_tg, [act_tg], [rule_tg])
            bundle_tg = A2.load_action_project_2d_bundle(proj_tg)
            tg_eff = res_tg.data.get("base_temperature_effects") or {}
            check("真实 2D 阶段温度梯度进入最终累计 G，可变温度按成桥弹性增量并写审计",
                  tg_eff.get("enabled") is True
                  and tg_eff.get("profile_count") == 1
                  and tg_eff.get("stage_ids") == [int(spec_tg.stages[-1].id)]
                  and temp_diff2 > 1.0 and g2_tg_ok and t2_tg_ok and env2_tg_ok
                  and comp_tg.stages == [] and comp_tg.temp_profiles == []
                  and getattr(comp_tg, "uniform_temperature", None) is None
                  and comp_tg.element_temperatures == []
                  and len(bundle_tg.spec.stages[-1].temp_profiles) == 1
                  and bundle_tg.spec.stages[-1].temp_profiles[0].T1 == 14.0
                  and "阶段温度梯度" in ACR.action_combination_tables(res_tg)[
                      "action_states_table"]["note"],
                  f"temp_diff={temp_diff2:.3g} sec={sec_tg}")

        # 2D 阶段支座增减进入永久 G；成桥增量只沿用最终阶段约束且约束值归零。
        spec_sb = _staged_2d_model()
        spec_sb.stages[0].added_boundaries = [StageBoundaryDef(node=2, dofs="2")]
        spec_sb.stages[1].removed_boundaries = [StageBoundaryDef(node=3, dofs="2")]
        spec_sb.stages[1].added_boundaries = [
            StageBoundaryDef(node=4, dofs="2", value=-0.001)]
        spec_sb_plain = copy.deepcopy(spec_sb)
        for st in spec_sb_plain.stages:
            st.added_boundaries = []
            st.removed_boundaries = []
        with tempfile.TemporaryDirectory(prefix="bs_staged_bound2d_") as td_sb:
            tmp_sb = Path(td_sb)
            r_sb_plain = solve_2d(
                spec_sb_plain, out_dir=tmp_sb / "plain", dat_name="plain.dat")
            r_sb = solve_2d(
                spec_sb, out_dir=tmp_sb / "base", dat_name="base.dat")
            sup_diff = max(
                abs(r_sb.final_beam[s][c] - r_sb_plain.final_beam[s][c])
                for s in r_sb.final_beam for c in ("N", "My", "Vz"))
            act_sb = A2.LoadDeltaAction2D("P", (
                A2.LoadDeltaCase2D("P1", nodal_loads=(
                    NodalLoadDef(node=2, dof=2, value=-2000.0),)),))
            rule_sb = CombinationRule(
                "ULS", "2D阶段支座", 1.2, 1.0, {"P": 1.4}, "阶段支座真跑")
            res_sb = A2.solve_action_combinations_2d(
                spec_sb, [act_sb], [rule_sb], tmp_sb / "combo")
            comp_sb = A2._completion_base_2d(spec_sb)
            comp_sb.nodal_loads.extend(act_sb.cases[0].nodal_loads)
            r_sb_inc = solve_2d(
                comp_sb, out_dir=tmp_sb / "inc", dat_name="inc.dat")
            comp_old = copy.deepcopy(comp_sb)
            comp_old.boundaries = copy.deepcopy(spec_sb_plain.boundaries)
            r_old = solve_2d(
                comp_old, out_dir=tmp_sb / "old", dat_name="old.dat")
            ghost_diff = max(
                abs(r_old.final_beam[s][c] - r_sb_inc.final_beam[s][c])
                for s in r_sb_inc.final_beam for c in ("N", "My", "Vz"))
            g2_sb_ok = all(
                close(res_sb.permanent_states[s][0].components[c],
                      r_sb.final_beam[s][c], 1e-5, 1e-2)
                for s in res_sb.permanent_states for c in ("N", "My", "Vz"))
            p2_sb_ok = all(
                close(res_sb.action_states["P"][s][0].components[c],
                      r_sb_inc.final_beam[s][c], 1e-5, 1e-2)
                for s in res_sb.permanent_states for c in ("N", "My", "Vz"))
            env2_sb_ok = all(
                close(env.max_values[c],
                      max(1.2 * r_sb.final_beam[s][c],
                          1.0 * r_sb.final_beam[s][c])
                      + 1.4 * r_sb_inc.final_beam[s][c], 1e-5, 5e-2)
                and close(env.min_values[c],
                          min(1.2 * r_sb.final_beam[s][c],
                              1.0 * r_sb.final_beam[s][c])
                          + 1.4 * r_sb_inc.final_beam[s][c], 1e-5, 5e-2)
                for s in res_sb.envelopes for c in ("N", "My", "Vz")
                for env in [res_sb.envelopes[s]["ULS"]])
            sb_audit = res_sb.data.get("base_stage_boundary_changes") or {}
            comp_sb_bounds = sorted(
                (int(b.node), str(b.dofs), float(b.value))
                for b in comp_sb.boundaries)
            check("真实 2D 阶段支座增减进入永久 G，成桥增量用最终约束且约束值归零",
                  sb_audit.get("enabled") is True
                  and sb_audit.get("stage_ids") == [1, 2]
                  and sb_audit.get("final_removed") == [[3, 2]]
                  and sb_audit.get("final_added") == [
                      {"node": 4, "dof": 2, "value": -0.001}]
                  and sb_audit.get("final_boundary_dof_count") == 4
                  and sup_diff > 1.0 and ghost_diff > 1.0
                  and g2_sb_ok and p2_sb_ok and env2_sb_ok
                  and comp_sb_bounds == [
                      (1, "1-2", 0.0), (4, "2", 0.0), (5, "2", 0.0)]
                  and "阶段支座增减" in ACR.action_combination_tables(res_sb)[
                      "action_states_table"]["note"]
                  and "约束值归零" in ACR.action_combination_tables(res_sb)[
                      "action_states_table"]["note"],
                  f"sup_diff={sup_diff:.3g} ghost_diff={ghost_diff:.3g} "
                  f"bounds={comp_sb_bounds}")

        # 2D 阶段卸荷（*STAGE_UNLOAD）：阶段 1 卸除边跨 1 号单元累计均布荷载。
        spec_un2 = build_beam_bridge(
            span=10.0, n_spans=2, n_elem=2, udl_kN=10.0, gravity=0.0,
            staged=True, lane=False,
            stage_unloads=[{"stage": 2, "elems": [1, 2]}])
        spec_un2_keep = _staged_2d_model()
        with tempfile.TemporaryDirectory(prefix="bs_staged_unload2d_") as td_un:
            tmp_un = Path(td_un)
            act_un2 = A2.LoadDeltaAction2D("P", (
                A2.LoadDeltaCase2D("P1", nodal_loads=(
                    NodalLoadDef(node=_free_node_2d(spec_un2), dof=2,
                                 value=-2000.0),)),))
            rule_un2 = CombinationRule(
                "ULS", "2D阶段卸荷", 1.2, 1.0, {"P": 1.4}, "阶段卸荷真跑")
            res_un2 = A2.solve_action_combinations_2d(
                spec_un2, [act_un2], [rule_un2], tmp_un / "combo")
            res_keep2 = A2.solve_action_combinations_2d(
                spec_un2_keep, [act_un2], [rule_un2], tmp_un / "keep")
            diff_un2 = max(
                abs(res_keep2.permanent_states[s][0].components[c]
                    - res_un2.permanent_states[s][0].components[c])
                for s in res_un2.permanent_states for c in ("N", "My", "Vz"))
            spec_ref2 = copy.deepcopy(spec_un2)
            spec_ref2.stages[0].elem_loads = []
            spec_ref2.stages[1].unloads = []
            r_ref2 = solve_2d(spec_ref2, out_dir=tmp_un / "ref", dat_name="ref.dat")
            g2_un_ok = all(
                close(res_un2.permanent_states[s][0].components[c],
                      r_ref2.final_beam[s][c], 1e-5, 1e-2)
                for s in res_un2.permanent_states for c in ("N", "My", "Vz"))
            un2_res_audit = res_un2.data.get("base_stage_unloads") or {}
            un2_note = ACR.action_combination_tables(res_un2)[
                "action_states_table"]["note"]
            check("真实 2D 阶段卸荷进入永久 G，与直接删载模型对拍并写审计/报告",
                  un2_res_audit.get("enabled") is True
                  and un2_res_audit.get("stage_ids") == [2]
                  and un2_res_audit.get("changes") == [{
                      "stage": 2,
                      "unloads": [{"elems": [1, 2]}],
                      "cleared": [{"elems": [1, 2], "load_count": 2}]}]
                  and un2_res_audit.get("total_unloaded_elems") == 2
                  and un2_res_audit.get("total_cleared_elem_loads") == 2
                  and un2_res_audit.get("final_elem_load_count") == 2
                  and diff_un2 > 1.0 and g2_un_ok
                  and "施工阶段卸荷" in un2_note
                  and "卸除 单元 1,2" in un2_note
                  and "组合侧不重演阶段卸荷" in un2_note,
                  f"diff={diff_un2:.3g} audit={un2_res_audit}")

    import fem_eigen_3d
    if not fem_eigen_3d.fem_eigen_3d_available():
        print("  SKIP 真实 3D 阶段组合（缺 example_3d_grillage.exe）")
    else:
        model = _staged_3d_model()
        node = min(model.nodes, key=lambda n: (n.x - 15.0) ** 2 + n.y ** 2)
        act = A3.LoadDeltaAction3D("P", (
            A3.NodalLoadCase3D("P1", (NodalLoad3D(node=node.id, dof=3, value=-10e3),)),))
        rule = CombinationRule(
            "ULS", "真实3D阶段", 1.2, 1.0, {"P": 1.4}, "阶段基准真跑")
        with tempfile.TemporaryDirectory(prefix="bs_staged3d_live_") as td:
            tmp = Path(td)
            res = A3.solve_action_combinations_3d(model, [act], [rule], tmp / "res")
            sec = sorted(res.envelopes)[0]
            g_res = A3._solve_variant(model, tmp / "g", "g", 120.0)
            comp_spec = A3._completion_base_3d(model)
            A3._add_nodal_loads(comp_spec, act.cases[0].nodal_loads)
            v_res = A3._solve_variant(comp_spec, tmp / "v", "v", 120.0)
            g = g_res["final_beam"][sec]
            v = v_res["final_beam"][sec]
            env = res.envelopes[sec]["ULS"]
            ok_g = all(close(res.permanent_states[sec][0].components[c], g[c], 1e-5, 1e-2)
                       for c in ("N", "Vy", "Vz", "T", "My", "Mz"))
            ok_v = all(close(res.action_states["P"][sec][0].components[c], v[c], 1e-5, 1e-2)
                       for c in ("N", "Vy", "Vz", "T", "My", "Mz"))
            ok_env = all(
                close(env.max_values[c], max(1.2 * g[c] + 1.4 * v[c],
                                             1.0 * g[c] + 1.4 * v[c]), 1e-5, 5e-2)
                and close(env.min_values[c], min(1.2 * g[c] + 1.4 * v[c],
                                                 1.0 * g[c] + 1.4 * v[c]), 1e-5, 5e-2)
                for c in ("N", "Vy", "Vz", "T", "My", "Mz"))
            check("真实 3D 阶段 G=最终累计六分量、P=成桥增量且包络闭式一致",
                  ok_g and ok_v and ok_env,
                  f"sec={sec}")

            rel_model = copy.deepcopy(model)
            node_by_id = {n.id: n for n in rel_model.nodes}
            center_elems = []
            for elem in rel_model.elements:
                n1, n2 = node_by_id[elem.n1], node_by_id[elem.n2]
                if abs(n1.y) < 1e-9 and abs(n2.y) < 1e-9:
                    center_elems.append((elem.id, n1.x, n2.x))
            left = next(e for e in center_elems if abs(e[2] - 10.0) < 1e-9)
            right = next(e for e in center_elems if abs(e[1] - 10.0) < 1e-9)
            rel_model.releases = [
                Release3D(elem=left[0], end="J", types=["MY"]),
                Release3D(elem=right[0], end="I", types=["MY"]),
            ]
            res_r = A3.solve_action_combinations_3d(
                rel_model, [act], [rule], tmp / "release_staged",
                max_states=200_000)
            rc_r = res_r.data.get("release_condensation") or {}
            zc_r = rc_r.get("zero_check") or {}
            rel_secs = [(left[0], "j"), (right[0], "i")]
            fixed_secs = [(left[0], "i"), (right[0], "j")]
            zero_ok_r = all(
                abs(res_r.permanent_states[s][0].components["My"]) <= 1e-6
                and all(abs(st.components["My"]) <= 1e-6
                        for by_sec in res_r.action_states.values()
                        for st in by_sec.get(s, []))
                and all(abs(env.min_values["My"]) <= 1e-6
                        and abs(env.max_values["My"]) <= 1e-6
                        for env in res_r.envelopes[s].values())
                for s in rel_secs)
            fixed_ok_r = all(
                max(abs(res_r.permanent_states[s][0].components["My"]),
                    max(abs(env.max_values["My"]) for env in res_r.envelopes[s].values()),
                    max(abs(env.min_values["My"]) for env in res_r.envelopes[s].values())) > 1.0
                for s in fixed_secs)
            check("真实 3D 施工阶段释放模型：G/增量释放端归零且固定端非零",
                  rc_r.get("enabled") is True
                  and zc_r.get("ok") is True
                  and zc_r.get("all_checked") is True
                  and zero_ok_r and fixed_ok_r,
                  f"release={rc_r.get('release_count')}")

            # 3D 阶段徐变/收缩/DPHI 纳入永久 G；可变作用清时变后的成桥弹性增量。
            m3_t = build_box_grillage_3d(
                spans=(10.0, 10.0, 10.0), B=12.0, n_lines=5, panel=5.0,
                q_deck=10e3, staged=True, lane_code="")
            m3_t.creep_phi = 0.2
            m3_t.creep_chi = 0.8
            m3_t.shrinkage_ecs = 1.0e-4
            m3_t.stages[1].creep_dphi = 0.1
            m3_t.stages[2].creep_dphi = 0.1
            m3_t_plain = copy.deepcopy(m3_t)
            m3_t_plain.creep_phi = 0.0
            m3_t_plain.shrinkage_ecs = 0.0
            for st in m3_t_plain.stages:
                st.creep_dphi = 0.0
            r3_t = fem_eigen_3d.solve_3d(
                m3_t, tmp / "t3base", "t3base.dat")
            r3_t_plain = fem_eigen_3d.solve_3d(
                m3_t_plain, tmp / "t3plain", "t3plain.dat")
            node_t3 = min(m3_t.nodes,
                          key=lambda n: (n.x - 15.0) ** 2 + n.y ** 2)
            act_t3 = A3.LoadDeltaAction3D("P", (
                A3.NodalLoadCase3D("P1", (
                    NodalLoad3D(node=node_t3.id, dof=3, value=-5e3),)),))
            rule_t3 = CombinationRule(
                "ULS", "3D阶段徐变", 1.2, 1.0, {"P": 1.4}, "阶段时变真跑")
            res_t3 = A3.solve_action_combinations_3d(
                m3_t, [act_t3], [rule_t3], tmp / "combo_t3",
                max_states=200_000)
            comp_t3 = A3._completion_base_3d(m3_t)
            A3._add_nodal_loads(comp_t3, act_t3.cases[0].nodal_loads)
            r3_t_inc = fem_eigen_3d.solve_3d(
                comp_t3, tmp / "t3inc", "t3inc.dat")
            comps3 = ("N", "Vy", "Vz", "T", "My", "Mz")
            g3_ok = all(
                close(res_t3.permanent_states[sec][0].components[c],
                      r3_t["final_beam"][sec][c], 1e-5, 1e-2)
                for sec in res_t3.permanent_states for c in comps3)
            p3_ok = all(
                close(res_t3.action_states["P"][sec][0].components[c],
                      r3_t_inc["final_beam"][sec][c], 1e-5, 1e-2)
                for sec in res_t3.permanent_states for c in comps3)
            creep_diff3 = max(
                abs(r3_t["final_beam"][sec][c]
                    - r3_t_plain["final_beam"][sec][c])
                for sec in r3_t["final_beam"] for c in comps3)
            check("真实 3D 阶段徐变/收缩进入永久 G、可变作用按成桥弹性增量求解",
                  res_t3.data.get("base_time_effects", {}).get("creep") is True
                  and res_t3.data.get("base_time_effects", {}).get("shrinkage") is True
                  and creep_diff3 > 1.0 and g3_ok and p3_ok
                  and comp_t3.creep_phi == 0.0
                  and comp_t3.shrinkage_ecs == 0.0,
                  f"creep_diff={creep_diff3:.3g}")

            # 3D 多阶段温度梯度进入最终累计 G；可变温度在清阶段温度后的成桥弹性模型增量。
            m3_tg = build_box_grillage_3d(
                spans=(10.0, 10.0, 10.0), B=12.0, n_lines=3, panel=5.0,
                q_deck=10e3, staged=True, lane_code="")
            vals3_tg = jtg_d60_profile_values(2.5, paving="asphalt_100")
            apply_profile_to_model3d(
                m3_tg, vals3_tg, elements=None, target="final")
            m3_tg_plain = copy.deepcopy(m3_tg)
            for st in m3_tg_plain.stages:
                st.temp_profiles = []
            r3_tg_plain = fem_eigen_3d.solve_3d(
                m3_tg_plain, tmp / "t3tgplain", "t3tgplain.dat")
            r3_tg = fem_eigen_3d.solve_3d(
                m3_tg, tmp / "t3tg", "t3tg.dat")
            temp_diff3 = max(
                abs(r3_tg["final_beam"][s][c]
                    - r3_tg_plain["final_beam"][s][c])
                for s in r3_tg["final_beam"] for c in comps3)
            vals3_tg_profile = {k: vals3_tg[k]
                                for k in ("T1", "T2", "A", "B", "H")}
            act3_tg = A3.TemperatureAction3D("T", (
                A3.TemperatureProfileCase3D(
                    "T_pos", vals3_tg_profile, None),))
            rule3_tg = CombinationRule(
                "ULS", "3D阶段温度", 1.2, 1.0, {"T": 1.4}, "阶段温度真跑")
            res3_tg = A3.solve_action_combinations_3d(
                m3_tg, [act3_tg], [rule3_tg], tmp / "combo_tg",
                max_states=200_000)
            comp3_tg = A3._completion_base_3d(m3_tg)
            r3_tg_zero = fem_eigen_3d.solve_3d(
                comp3_tg, tmp / "t3tgzero", "t3tgzero.dat")
            comp3_tg_var = copy.deepcopy(comp3_tg)
            apply_profile_to_model3d(
                comp3_tg_var, vals3_tg, elements=None, target="final")
            r3_tg_inc = fem_eigen_3d.solve_3d(
                comp3_tg_var, tmp / "t3tginc", "t3tginc.dat")
            g3_tg_ok = all(
                close(res3_tg.permanent_states[s][0].components[c],
                      r3_tg["final_beam"][s][c], 1e-5, 1e-2)
                for s in res3_tg.permanent_states for c in comps3)
            t3_tg_ok = all(
                close(res3_tg.action_states["T"][s][0].components[c],
                      r3_tg_inc["final_beam"][s][c]
                      - r3_tg_zero["final_beam"][s][c], 1e-5, 1e-2)
                for s in res3_tg.permanent_states for c in comps3)
            env3_tg_ok = all(
                close(env.max_values[c],
                      max(1.2 * r3_tg["final_beam"][s][c],
                          1.0 * r3_tg["final_beam"][s][c])
                      + 1.4 * (r3_tg_inc["final_beam"][s][c]
                               - r3_tg_zero["final_beam"][s][c]), 1e-5, 5e-2)
                and close(env.min_values[c],
                          min(1.2 * r3_tg["final_beam"][s][c],
                              1.0 * r3_tg["final_beam"][s][c])
                          + 1.4 * (r3_tg_inc["final_beam"][s][c]
                                   - r3_tg_zero["final_beam"][s][c]), 1e-5, 5e-2)
                for s in res3_tg.envelopes
                for c in comps3
                for env in [res3_tg.envelopes[s]["ULS"]])
            proj3_tg = A3.action_project_to_dict(
                m3_tg, [act3_tg], [rule3_tg])
            bundle3_tg = A3.load_action_project_3d_bundle(proj3_tg)
            tg3_eff = res3_tg.data.get("base_temperature_effects") or {}
            check("真实 3D 多阶段温度梯度进入最终累计 G，可变温度按成桥弹性增量并写审计",
                  tg3_eff.get("enabled") is True
                  and tg3_eff.get("profile_count") == 1
                  and tg3_eff.get("stage_ids") == [int(m3_tg.stages[-1].id)]
                  and tg3_eff.get("profiles", [{}])[0].get(
                      "resolved_element_count", 0) > 0
                  and temp_diff3 > 1.0 and g3_tg_ok and t3_tg_ok and env3_tg_ok
                  and comp3_tg.temp_profiles == []
                  and comp3_tg.uniform_temperature is None
                  and comp3_tg.element_temperatures == []
                  and len(comp3_tg.stages) == 1
                  and comp3_tg.stages[0].temp_profiles == []
                  and len(bundle3_tg.spec.stages[-1].temp_profiles) == 1
                  and bundle3_tg.spec.stages[-1].temp_profiles[0].T1 == 14.0
                  and "阶段温度梯度" in ACR.action_combination_tables(res3_tg)[
                      "action_states_table"]["note"],
                  f"temp_diff={temp_diff3:.3g}")

            # 同口径释放模型：阶段温度下释放端归零审计仍通过。
            rel_tg = copy.deepcopy(m3_tg)
            node_by_id_tg = {n.id: n for n in rel_tg.nodes}
            mid_tg = next(
                e for e in rel_tg.elements
                if abs(node_by_id_tg[e.n1].y) < 1e-9
                and abs(node_by_id_tg[e.n2].y) < 1e-9
                and abs(node_by_id_tg[e.n1].x - 10.0) < 1e-9
                and abs(node_by_id_tg[e.n2].x - 15.0) < 1e-9)
            rel_tg.releases = [Release3D(elem=mid_tg.id, end="I", types=["MY"])]
            res3_tg_rel = A3.solve_action_combinations_3d(
                rel_tg, [act3_tg], [rule3_tg], tmp / "combo_tg_rel",
                max_states=200_000)
            rc3_tg = res3_tg_rel.data.get("release_condensation") or {}
            zc3_tg = rc3_tg.get("zero_check") or {}
            rel_sec3 = (mid_tg.id, "i")
            fixed_sec3 = (mid_tg.id, "j")
            check("真实 3D 阶段温度梯度释放模型：释放端归零、固定端仍有温度内力",
                  rc3_tg.get("enabled") is True and zc3_tg.get("ok") is True
                  and abs(res3_tg_rel.permanent_states[rel_sec3][0].components["My"])
                  <= 1e-6
                  and all(abs(st.components["My"]) <= 1e-6
                          for by_sec in res3_tg_rel.action_states.values()
                          for st in by_sec.get(rel_sec3, []))
                  and abs(res3_tg_rel.permanent_states[fixed_sec3][0].components["My"])
                  > 1.0,
                  f"rc={rc3_tg.get('release_count')} zc={zc3_tg.get('ok')}")

            # 3D 多阶段支座增减进入永久 G；成桥增量沿用最终约束且约束值归零。
            m3_sb = _staged_3d_boundary_model()
            m3_sb_plain = copy.deepcopy(m3_sb)
            for st_sb in m3_sb_plain.stages:
                st_sb.added_boundaries = []
                st_sb.removed_boundaries = []
            r3_sb_plain = fem_eigen_3d.solve_3d(
                m3_sb_plain, tmp / "t3sbplain", "t3sbplain.dat")
            r3_sb = fem_eigen_3d.solve_3d(
                m3_sb, tmp / "t3sb", "t3sb.dat")
            sup_diff3 = max(
                abs(r3_sb["final_beam"][s][c]
                    - r3_sb_plain["final_beam"][s][c])
                for s in r3_sb["final_beam"] for c in comps3)
            act_sb3 = A3.LoadDeltaAction3D("P", (
                A3.NodalLoadCase3D("P1", (
                    NodalLoad3D(node=3, dof=3, value=-5e3),)),))
            rule_sb3 = CombinationRule(
                "ULS", "3D阶段支座", 1.2, 1.0, {"P": 1.4}, "阶段支座真跑")
            res_sb3 = A3.solve_action_combinations_3d(
                m3_sb, [act_sb3], [rule_sb3], tmp / "combo_sb3")
            comp_sb3 = A3._completion_base_3d(m3_sb)
            r3_sb_zero = fem_eigen_3d.solve_3d(
                comp_sb3, tmp / "t3sbzero", "t3sbzero.dat")
            comp_sb3_var = copy.deepcopy(comp_sb3)
            A3._add_nodal_loads(comp_sb3_var, act_sb3.cases[0].nodal_loads)
            r3_sb_inc = fem_eigen_3d.solve_3d(
                comp_sb3_var, tmp / "t3sbinc", "t3sbinc.dat")
            g3_sb_ok = all(
                close(res_sb3.permanent_states[s][0].components[c],
                      r3_sb["final_beam"][s][c], 1e-5, 1e-2)
                for s in res_sb3.permanent_states for c in comps3)
            p3_sb_ok = all(
                close(res_sb3.action_states["P"][s][0].components[c],
                      r3_sb_inc["final_beam"][s][c]
                      - r3_sb_zero["final_beam"][s][c], 1e-5, 1e-2)
                for s in res_sb3.permanent_states for c in comps3)
            env3_sb_ok = all(
                close(env.max_values[c],
                      max(1.2 * r3_sb["final_beam"][s][c],
                          1.0 * r3_sb["final_beam"][s][c])
                      + 1.4 * (r3_sb_inc["final_beam"][s][c]
                               - r3_sb_zero["final_beam"][s][c]), 1e-5, 5e-2)
                and close(env.min_values[c],
                          min(1.2 * r3_sb["final_beam"][s][c],
                              1.0 * r3_sb["final_beam"][s][c])
                          + 1.4 * (r3_sb_inc["final_beam"][s][c]
                                   - r3_sb_zero["final_beam"][s][c]), 1e-5, 5e-2)
                for s in res_sb3.envelopes for c in comps3
                for env in [res_sb3.envelopes[s]["ULS"]])
            sb_audit3 = res_sb3.data.get("base_stage_boundary_changes") or {}
            comp_sb3_bounds = sorted(
                (int(b.node), tuple(b.dofs), float(b.value))
                for b in comp_sb3.boundaries)
            check("真实 3D 多阶段支座增减进入永久 G，成桥增量用最终约束且值归零",
                  sb_audit3.get("enabled") is True
                  and sb_audit3.get("final_removed") == [[3, 3]]
                  and sb_audit3.get("final_added") == [
                      {"node": 2, "dof": 3, "value": -0.001}]
                  and sup_diff3 > 1e-2 and g3_sb_ok and p3_sb_ok and env3_sb_ok
                  and comp_sb3_bounds == [
                      (1, (1, 6), 0.0), (2, (3, 3), 0.0)]
                  and "阶段支座增减" in ACR.action_combination_tables(res_sb3)[
                      "action_states_table"]["note"]
                  and "约束值归零" in ACR.action_combination_tables(res_sb3)[
                      "action_states_table"]["note"],
                  f"sup_diff={sup_diff3:.3g} bounds={comp_sb3_bounds}")

            # 3D 多阶段卸荷进入永久 G：阶段 1 临时荷载在阶段 2 按 NODE/DOF 卸除。
            m3_un = _staged_3d_unload_model()
            m3_un_keep = copy.deepcopy(m3_un)
            m3_un_keep.stages[1].unloads = []
            r3_un = fem_eigen_3d.solve_3d(
                m3_un, tmp / "t3un", "t3un.dat")
            r3_un_keep = fem_eigen_3d.solve_3d(
                m3_un_keep, tmp / "t3unkeep", "t3unkeep.dat")
            un_diff = max(
                abs(r3_un_keep["final_beam"][s][c]
                    - r3_un["final_beam"][s][c])
                for s in r3_un["final_beam"] for c in comps3)
            un_zero = max(
                abs(r3_un["final_beam"][s][c])
                for s in r3_un["final_beam"] for c in comps3)
            act_un3 = A3.LoadDeltaAction3D("P", (
                A3.NodalLoadCase3D("P1", (
                    NodalLoad3D(node=3, dof=3, value=-5e3),)),))
            rule_un3 = CombinationRule(
                "ULS", "3D阶段卸荷", 1.2, 1.0, {"P": 1.4}, "阶段卸荷真跑")
            res_un3 = A3.solve_action_combinations_3d(
                m3_un, [act_un3], [rule_un3], tmp / "combo_un3")
            comp_un3 = A3._completion_base_3d(m3_un)
            r3_un_zero = fem_eigen_3d.solve_3d(
                comp_un3, tmp / "t3unzero", "t3unzero.dat")
            comp_un3_var = copy.deepcopy(comp_un3)
            A3._add_nodal_loads(comp_un3_var, act_un3.cases[0].nodal_loads)
            r3_un_inc = fem_eigen_3d.solve_3d(
                comp_un3_var, tmp / "t3uninc", "t3uninc.dat")
            g3_un_ok = all(
                close(res_un3.permanent_states[s][0].components[c],
                      r3_un["final_beam"][s][c], 1e-5, 1e-2)
                for s in res_un3.permanent_states for c in comps3)
            p3_un_ok = all(
                close(res_un3.action_states["P"][s][0].components[c],
                      r3_un_inc["final_beam"][s][c]
                      - r3_un_zero["final_beam"][s][c], 1e-5, 1e-2)
                for s in res_un3.permanent_states for c in comps3)
            env3_un_ok = all(
                close(env.max_values[c],
                      max(1.2 * r3_un["final_beam"][s][c],
                          1.0 * r3_un["final_beam"][s][c])
                      + 1.4 * (r3_un_inc["final_beam"][s][c]
                               - r3_un_zero["final_beam"][s][c]), 1e-5, 5e-2)
                and close(env.min_values[c],
                          min(1.2 * r3_un["final_beam"][s][c],
                              1.0 * r3_un["final_beam"][s][c])
                          + 1.4 * (r3_un_inc["final_beam"][s][c]
                                   - r3_un_zero["final_beam"][s][c]), 1e-5, 5e-2)
                for s in res_un3.envelopes for c in comps3
                for env in [res_un3.envelopes[s]["ULS"]])
            un_audit3 = res_un3.data.get("base_stage_unloads") or {}
            un_note3 = ACR.action_combination_tables(res_un3)[
                "action_states_table"]["note"]
            check("真实 3D 多阶段卸荷进入永久 G，成桥增量清除阶段卸荷并写审计",
                  un_audit3.get("enabled") is True
                  and un_audit3.get("stage_ids") == [2]
                  and un_audit3.get("total_unloaded_dofs") == 1
                  and un_audit3.get("final_nodal_load_dof_count") == 0
                  and abs(un_audit3["changes"][0]["cleared"][0]["value"]
                          + 5000.0) < 1e-9
                  and un_diff > 1.0 and un_zero < 1e-6
                  and g3_un_ok and p3_un_ok and env3_un_ok
                  and "施工阶段卸荷" in un_note3
                  and "卸除 N3/DOF3" in un_note3
                  and "组合侧不重演阶段卸荷" in un_note3,
                  f"un_diff={un_diff:.3g} un_zero={un_zero:.3g}")

            # 3D 阶段单元分布荷载 + ELEM 卸荷进入永久 G、审计与报告。
            m3_el = _staged_3d_elem_load_model()
            m3_el_keep = copy.deepcopy(m3_el)
            m3_el_keep.stages[1].unloads = []
            r3_el = fem_eigen_3d.solve_3d(m3_el, tmp / "t3el", "t3el.dat")
            r3_el_keep = fem_eigen_3d.solve_3d(
                m3_el_keep, tmp / "t3elkeep", "t3elkeep.dat")
            el_diff = max(
                abs(r3_el_keep["final_beam"][s][c]
                    - r3_el["final_beam"][s][c])
                for s in r3_el["final_beam"] for c in comps3)
            act_el = A3.LoadDeltaAction3D("P", (
                A3.NodalLoadCase3D("P1", (
                    NodalLoad3D(node=3, dof=3, value=-1000.0),)),))
            rule_el = CombinationRule(
                "ULS", "3D阶段单元分布荷载", 1.2, 1.0, {"P": 1.4}, "阶段分布荷载真跑")
            res_el = A3.solve_action_combinations_3d(
                m3_el, [act_el], [rule_el], tmp / "combo_el")
            el_audit = res_el.data.get("base_stage_elem_loads") or {}
            un_el_audit = res_el.data.get("base_stage_unloads") or {}
            el_note = ACR.action_combination_tables(res_el)[
                "action_states_table"]["note"]
            check("真实 3D 阶段单元分布荷载与 ELEM 卸荷进入永久 G 并写审计/报告",
                  el_audit.get("enabled") is True
                  and el_audit.get("stage_ids") == [1, 2]
                  and el_audit.get("load_entry_count") == 2
                  and el_audit.get("element_load_count") == 2
                  and el_audit.get("final_element_load_count") == 1
                  and un_el_audit.get("enabled") is True
                  and un_el_audit.get("total_unloaded_elems") == 1
                  and un_el_audit.get("total_cleared_elem_loads") == 1
                  and el_diff > 1.0
                  and "施工阶段单元分布荷载" in el_note
                  and "组合侧不重演阶段荷载" in el_note
                  and "阶段 2 卸除 单元 1" in el_note,
                  f"el_diff={el_diff:.3g} elem={el_audit} unload={un_el_audit}")

            # 3D 阶段重力/自重进入永久 G、审计与报告。
            m3_g = _staged_3d_gravity_model()
            r3_g = fem_eigen_3d.solve_3d(
                m3_g, tmp / "t3grav", "t3grav.dat")
            g_diff = max(
                abs(r3_g["final_beam"][s][c])
                for s in r3_g["final_beam"] for c in comps3)
            act_g = A3.LoadDeltaAction3D("P", (
                A3.NodalLoadCase3D("P1", (
                    NodalLoad3D(node=3, dof=3, value=-1000.0),)),))
            rule_g = CombinationRule(
                "ULS", "3D阶段重力自重", 1.2, 1.0, {"P": 1.4}, "阶段重力真跑")
            res_g = A3.solve_action_combinations_3d(
                m3_g, [act_g], [rule_g], tmp / "combo_g")
            g_audit3 = res_g.data.get("base_stage_gravity") or {}
            sw_audit3 = res_g.data.get("base_stage_self_weights") or {}
            g_note3 = ACR.action_combination_tables(res_g)[
                "action_states_table"]["note"]
            g3_grav_ok = all(
                close(res_g.permanent_states[s][0].components[c],
                      r3_g["final_beam"][s][c], 1e-5, 1e-2)
                for s in res_g.permanent_states for c in comps3)
            check("真实 3D 多阶段重力/自重进入永久 G 并写审计/报告",
                  g_audit3.get("enabled") is True
                  and g_audit3.get("stage_ids") == [1]
                  and g_audit3.get("auto_weight_element_count") == 2
                  and sw_audit3.get("enabled") is True
                  and sw_audit3.get("stage_ids") == [2]
                  and sw_audit3.get("rule_count") == 1
                  and sw_audit3.get("targeted_elements") == [1]
                  and g_diff > 1.0 and g3_grav_ok
                  and "施工阶段重力/自重" in g_note3
                  and "施工阶段显式自重" in g_note3
                  and "组合侧不重演阶段重力/自重" in g_note3,
                  f"g_diff={g_diff:.3g} grav={g_audit3} sw={sw_audit3}")

            # 3D 阶段均匀/逐单元温度进入永久 G、审计与报告。
            m3_t = _staged_3d_temperature_model()
            r3_t = fem_eigen_3d.solve_3d(
                m3_t, tmp / "t3temp", "t3temp.dat")
            t_diff = max(
                abs(r3_t["final_beam"][s][c])
                for s in r3_t["final_beam"] for c in comps3)
            act_t = A3.LoadDeltaAction3D("P", (
                A3.NodalLoadCase3D("P1", (
                    NodalLoad3D(node=3, dof=3, value=-1000.0),)),))
            rule_t = CombinationRule(
                "ULS", "3D阶段温度", 1.2, 1.0, {"P": 1.4}, "阶段温度真跑")
            res_t = A3.solve_action_combinations_3d(
                m3_t, [act_t], [rule_t], tmp / "combo_t")
            t_audit3 = res_t.data.get("base_stage_temperatures") or {}
            t_note3 = ACR.action_combination_tables(res_t)[
                "action_states_table"]["note"]
            t3_ok = all(
                close(res_t.permanent_states[s][0].components[c],
                      r3_t["final_beam"][s][c], 1e-5, 1e-2)
                for s in res_t.permanent_states for c in comps3)
            check("真实 3D 多阶段均匀/线性温度进入永久 G 并写审计/报告",
                  t_audit3.get("enabled") is True
                  and t_audit3.get("stage_ids") == [1, 2]
                  and t_audit3.get("uniform_entry_count") == 1
                  and t_audit3.get("element_entry_count") == 1
                  and t_diff > 1.0 and t3_ok
                  and "施工阶段均匀/线性温度" in t_note3
                  and "阶段 1 均匀 DT=15" in t_note3
                  and "阶段 2 单元 1 GRADIENT DT=10" in t_note3
                  and "组合侧不重演阶段温度" in t_note3,
                  f"t_diff={t_diff:.3g} temp={t_audit3}")

            # 3D 模型龄期徐变曲线（PHI0 + TIME）真实核：与逐阶段手写 DPHI 对拍。
            m3_age = build_box_grillage_3d(
                spans=(10.0, 10.0, 10.0), B=12.0, n_lines=5, panel=5.0,
                q_deck=10e3, staged=True, lane_code="")
            m3_age.creep_phi0 = 2.0
            m3_age.creep_t0 = 7.0
            m3_age.creep_beta_h = 700.0
            m3_age.creep_power = 0.3
            for st, tm in zip(m3_age.stages, (7.0, 30.0, 100.0)):
                st.time = tm
            phi_age = lambda t: 2.0 * ((max(0.0, t - 7.0)
                                        / (700.0 + max(0.0, t - 7.0))) ** 0.3)
            m3_manual = copy.deepcopy(m3_age)
            m3_manual.creep_phi0 = 0.0
            for st in m3_manual.stages:
                st.time = 0.0
                st.creep_dphi = 0.0
            m3_manual.stages[1].creep_dphi = phi_age(30.0) - phi_age(7.0)
            m3_manual.stages[2].creep_dphi = phi_age(100.0) - phi_age(30.0)
            m3_elastic = copy.deepcopy(m3_age)
            m3_elastic.creep_phi0 = 0.0
            for st in m3_elastic.stages:
                st.time = 0.0
            r3_age = fem_eigen_3d.solve_3d(
                m3_age, tmp / "t3age", "t3age.dat")
            r3_manual = fem_eigen_3d.solve_3d(
                m3_manual, tmp / "t3manual", "t3manual.dat")
            r3_elastic = fem_eigen_3d.solve_3d(
                m3_elastic, tmp / "t3elastic", "t3elastic.dat")
            age_manual_diff = max(
                abs(r3_age["final_beam"][s][c]
                    - r3_manual["final_beam"][s][c])
                for s in r3_age["final_beam"] for c in comps3)
            age_elastic_diff = max(
                abs(r3_age["final_beam"][s][c]
                    - r3_elastic["final_beam"][s][c])
                for s in r3_age["final_beam"] for c in comps3)
            act_age = A3.LoadDeltaAction3D("P", (
                A3.NodalLoadCase3D("P1", (
                    NodalLoad3D(node=node_t3.id, dof=3, value=-5e3),)),))
            rule_age = CombinationRule(
                "ULS", "3D龄期曲线", 1.2, 1.0, {"P": 1.4}, "阶段龄期曲线真跑")
            res_age = A3.solve_action_combinations_3d(
                m3_age, [act_age], [rule_age], tmp / "combo_age",
                max_states=200_000)
            comp_age = A3._completion_base_3d(m3_age)
            A3._add_nodal_loads(comp_age, act_age.cases[0].nodal_loads)
            r3_age_inc = fem_eigen_3d.solve_3d(
                comp_age, tmp / "t3ageinc", "t3ageinc.dat")
            g3_age_ok = all(
                close(res_age.permanent_states[s][0].components[c],
                      r3_age["final_beam"][s][c], 1e-5, 1e-2)
                for s in res_age.permanent_states for c in comps3)
            p3_age_ok = all(
                close(res_age.action_states["P"][s][0].components[c],
                      r3_age_inc["final_beam"][s][c], 1e-5, 1e-2)
                for s in res_age.permanent_states for c in comps3)
            check("真实 3D 模型龄期徐变曲线：G 与逐阶段 DPHI 对拍、增量按成桥弹性",
                  res_age.data.get("base_time_effects", {}).get("age_curve") is True
                  and res_age.data["base_time_effects"].get("stage_times")
                  == [7.0, 30.0, 100.0]
                  and age_manual_diff < 5e-2 and age_elastic_diff > 1.0
                  and g3_age_ok and p3_age_ok,
                  f"manual_diff={age_manual_diff:.3g} "
                  f"elastic_diff={age_elastic_diff:.3g}")

            # 3D JTG RH/FCM 曲线（阶段 TIME）：徐变 + 收缩增量进入 G。
            m3_jtg = build_box_grillage_3d(
                spans=(10.0, 10.0, 10.0), B=12.0, n_lines=5, panel=5.0,
                q_deck=10e3, staged=True, lane_code="")
            m3_jtg.creep_rh = 55.0
            m3_jtg.creep_fcm = 40.0
            m3_jtg.creep_h = 200.0
            m3_jtg.creep_t0 = 7.0
            for st, tm in zip(m3_jtg.stages, (7.0, 30.0, 100.0)):
                st.time = tm
            m3_jtg_el = copy.deepcopy(m3_jtg)
            m3_jtg_el.creep_rh = 0.0
            m3_jtg_el.creep_fcm = 0.0
            m3_jtg_el.creep_h = 0.0
            for st in m3_jtg_el.stages:
                st.time = 0.0
            r3_jtg = fem_eigen_3d.solve_3d(
                m3_jtg, tmp / "t3jtg", "t3jtg.dat")
            r3_jtg_el = fem_eigen_3d.solve_3d(
                m3_jtg_el, tmp / "t3jtgel", "t3jtgel.dat")
            jtg_diff = max(
                abs(r3_jtg["final_beam"][s][c]
                    - r3_jtg_el["final_beam"][s][c])
                for s in r3_jtg["final_beam"] for c in comps3)
            res_jtg = A3.solve_action_combinations_3d(
                m3_jtg, [act_age], [rule_age], tmp / "combo_jtg",
                max_states=200_000)
            g3_jtg_ok = all(
                close(res_jtg.permanent_states[s][0].components[c],
                      r3_jtg["final_beam"][s][c], 1e-5, 1e-2)
                for s in res_jtg.permanent_states for c in comps3)
            eff_jtg = res_jtg.data.get("base_time_effects") or {}
            check("真实 3D JTG 徐变/收缩曲线按阶段 TIME 进入永久 G 并记审计",
                  eff_jtg.get("jtg_curve") is True
                  and eff_jtg.get("creep") is True
                  and eff_jtg.get("shrinkage") is True
                  and eff_jtg.get("stage_times") == [7.0, 30.0, 100.0]
                  and jtg_diff > 1.0 and g3_jtg_ok,
                  f"jtg_diff={jtg_diff:.3g}")

            # 阶段基准上的真实六分量活载路径（成桥单阶段零荷载模型）。
            rule_q = CombinationRule(
                "Q", "阶段活载", 0.0, 0.0, {"Q": 1.0}, "阶段基准活载真跑")
            rx = A3.solve_action_combinations_3d(
                model, [A3.LiveLoadAction3D("Q", impact_mode="exclude",
                                            joint_lane_ids=None)],
                [rule_q], tmp / "live", max_states=200_000)
            q_states = rx.action_states["Q"][sec]
            check("真实 3D 阶段基准支持成桥线性模型六分量活载增量",
                  len(q_states) == 2 * 9 * 2
                  and {"N", "Vy", "Vz", "T", "My", "Mz"} <= set(q_states[0].components)
                  and rx.data.get("base_permanent_source") == "staged_final_cumulative")

            model_e = _evolved_3d_model()
            node_e = min(model_e.nodes,
                         key=lambda n: (n.x - 15.0) ** 2 + n.y ** 2)
            act_e = A3.LoadDeltaAction3D("P", (
                A3.NodalLoadCase3D("P1", (
                    NodalLoad3D(node=node_e.id, dof=3, value=-10e3),)),))
            rule_e = CombinationRule(
                "ULS", "真实3D STAGEEVOL", 1.2, 1.0, {"P": 1.4},
                "STAGEEVOL 阶段真跑")
            res_e = A3.solve_action_combinations_3d(
                model_e, [act_e], [rule_e], tmp / "reso")
            sec_e = sorted(res_e.envelopes)[0]
            g_e = A3._solve_variant(model_e, tmp / "go", "go", 120.0)[
                "final_beam"][sec_e]
            comp_e = A3._completion_base_3d(model_e)
            A3._add_nodal_loads(comp_e, act_e.cases[0].nodal_loads)
            v_e = A3._solve_variant(comp_e, tmp / "vo", "vo", 120.0)[
                "final_beam"][sec_e]
            check("真实 3D STAGEEVOL+生命周期阶段模型进入命名组合 G/增量",
                  res_e.data.get("stage_prestress_evolve") is True
                  and res_e.data.get("stage_times")
                  == [7.0, 30.0, 100.0, 150.0, 200.0]
                  and all(close(res_e.permanent_states[sec_e][0].components[c],
                                g_e[c], 1e-5, 1e-2)
                          for c in ("N", "Vy", "Vz", "T", "My", "Mz"))
                  and all(close(res_e.action_states["P"][sec_e][0].components[c],
                                v_e[c], 1e-5, 1e-2)
                          for c in ("N", "Vy", "Vz", "T", "My", "Mz")),
                  f"sec={sec_e}")

    if fem_eigen_3d.fem_eigen_3d_available():
        model_p = build_box_grillage_3d(
            spans=(10.0, 10.0, 10.0), B=12.0, n_lines=5, panel=5.0,
            q_deck=10e3, staged=True, stage_tension_kN=1000.0,
            stage_tension_e=-0.5, stage_tension_s=0.2,
            lane_code="JTG_D60", lane_ys=(-3.0, 3.0),
            lane_impacts=(1.25, 1.25))
        node_p = min(model_p.nodes, key=lambda n: (n.x - 15.0) ** 2 + n.y ** 2)
        act_p = A3.LoadDeltaAction3D("P", (
            A3.NodalLoadCase3D("P1", (
                NodalLoad3D(node=node_p.id, dof=3, value=-10e3),)),))
        rule_p = CombinationRule(
            "ULS", "真实3D预张拉", 1.2, 1.0, {"P": 1.4}, "阶段预张拉真跑")
        with tempfile.TemporaryDirectory(prefix="bs_staged3d_pre_") as td:
            tmp = Path(td)
            res_p = A3.solve_action_combinations_3d(
                model_p, [act_p], [rule_p], tmp / "resp")
            sec_p = sorted(res_p.envelopes)[0]
            g_p = A3._solve_variant(model_p, tmp / "gp", "gp", 120.0)[
                "final_beam"][sec_p]
            check("真实 3D 阶段等效预张拉进入最终六分量 G",
                  abs(g_p["N"]) > 1.0
                  and all(close(res_p.permanent_states[sec_p][0].components[c],
                                g_p[c], 1e-5, 1e-2)
                          for c in ("N", "Vy", "Vz", "T", "My", "Mz")))


def main() -> int:
    group_validation()
    group_2d_fake()
    group_3d_fake()
    group_real_kernels()
    bad = [n for n, ok, _ in CHECKS if not ok]
    print(f"\n{len(CHECKS) - len(bad)}/{len(CHECKS)} 通过")
    if bad:
        print("失败项：" + "、".join(bad))
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
