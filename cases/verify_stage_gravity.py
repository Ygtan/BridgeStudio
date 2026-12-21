#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 94 批：3D 线性阶段重力/自重前处理、工作台与组合入口守卫。

覆盖 `StageGravity3D` / `StageSelfWeight3D` 与严格 JSON 解析、`Stage3D`
字段/双通道校验/`.dat` 输出、`build_box_grillage_3d(stage_gravity=...,
stage_self_weights=...)`、`ModelDoc` 控件/工程 JSON 往返与默认零污染；本机
有 3D 内核时追加真实求解等价对拍（自动密度自重 ≡ 逐阶段显式 RHO 自重），
无内核 SKIP。
"""
from __future__ import annotations

import copy
import json
import math
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from console_utf8 import setup_console  # noqa: E402

setup_console()

from grillage_3d import build_box_grillage_3d  # noqa: E402
from model_doc import FIELDS, ModelDoc  # noqa: E402
from model_spec_3d import (  # noqa: E402
    Boundary3D, Element3D, ElemTypeDef3D, Material3D, ModelSpec3D, Node3D,
    RealConst3D, Stage3D, StageGravity3D, StageSelfWeight3D,
    parse_stage_gravities_3d, parse_stage_self_weights_3d, validate_model_3d,
)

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


def _base_model(stages: list[Stage3D]) -> ModelSpec3D:
    return ModelSpec3D(
        title="阶段重力",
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
        stages=stages,
    )


def group_parser() -> None:
    print("[1] 3D 阶段重力/自重 JSON 严格解析")
    gs = parse_stage_gravities_3d(
        '[{"stage":1,"gx":0,"gy":0,"gz":-9.81},'
        '{"stage":3,"gx":1.5,"gy":-0.4,"gz":-9.81}]')
    check("解析阶段重力 JSON 数组并返回 StageGravity3D",
          len(gs) == 2 and gs[0][0] == 1
          and isinstance(gs[0][1], StageGravity3D)
          and gs[0][1].gz == -9.81 and gs[1][0] == 3
          and gs[1][1].gx == 1.5 and gs[1][1].gy == -0.4,
          str(gs))
    sws = parse_stage_self_weights_3d(
        '[{"stage":1,"elems":"all","rule":"mass","value":12000},'
        '{"stage":2,"elems":[1,2],"rule":"rho","value":2500},'
        '{"stage":3,"elems":5,"rule":"RHO","value":100}]')
    check("解析阶段显式自重 ALL/数组/单元素并归一规则大写",
          len(sws) == 3 and sws[0][1].elems is None
          and sws[0][1].rule == "MASS" and sws[0][1].value == 12000.0
          and sws[1][1].elems == [1, 2] and sws[1][1].rule == "RHO"
          and sws[2][1].elems == [5]
          and parse_stage_gravities_3d(None) == []
          and parse_stage_gravities_3d("") == []
          and parse_stage_self_weights_3d(None) == []
          and parse_stage_self_weights_3d("") == [],
          str(sws))
    bad_g = [
        raises(lambda: parse_stage_gravities_3d("{bad"), "JSON"),
        raises(lambda: parse_stage_gravities_3d({"stage": 1}), "数组"),
        raises(lambda: parse_stage_gravities_3d(["x"]), "对象"),
        raises(lambda: parse_stage_gravities_3d([
            {"stage": 1, "gx": 0, "gy": 0, "gz": -9.81, "x": 1}]), "未知键"),
        raises(lambda: parse_stage_gravities_3d([
            {"stage": 1, "gx": 0, "gy": 0}]), "缺少 gz"),
        raises(lambda: parse_stage_gravities_3d([
            {"stage": 0, "gx": 0, "gy": 0, "gz": -9.81}]), "正整数"),
        raises(lambda: parse_stage_gravities_3d([
            {"stage": 1, "gx": 0, "gy": 0, "gz": -9.81},
            {"stage": 1, "gx": 0, "gy": 0, "gz": -10.0}]), "重复定义"),
        raises(lambda: parse_stage_gravities_3d([
            {"stage": 1, "gx": 0, "gy": 0, "gz": float("nan")}]), "有限"),
    ]
    check("拒绝坏阶段重力 JSON/未知键/缺字段/坏阶段/重复/非有限值",
          all(bad_g), str(bad_g))
    bad_sw = [
        raises(lambda: parse_stage_self_weights_3d("{bad"), "JSON"),
        raises(lambda: parse_stage_self_weights_3d({"stage": 1}), "数组"),
        raises(lambda: parse_stage_self_weights_3d(["x"]), "对象"),
        raises(lambda: parse_stage_self_weights_3d([
            {"stage": 1, "elems": "ALL", "rule": "RHO", "value": 1,
             "x": 1}]), "未知键"),
        raises(lambda: parse_stage_self_weights_3d([
            {"stage": 1, "elems": "ALL", "rule": "RHO"}]), "缺少 value"),
        raises(lambda: parse_stage_self_weights_3d([
            {"stage": 0, "elems": "ALL", "rule": "RHO", "value": 1}]),
            "正整数"),
        raises(lambda: parse_stage_self_weights_3d([
            {"stage": 1, "elems": "NONE", "rule": "RHO", "value": 1}]),
            "ALL"),
        raises(lambda: parse_stage_self_weights_3d([
            {"stage": 1, "elems": [], "rule": "RHO", "value": 1}]),
            "不能为空"),
        raises(lambda: parse_stage_self_weights_3d([
            {"stage": 1, "elems": [1, 1], "rule": "RHO", "value": 1}]),
            "不能重复"),
        raises(lambda: parse_stage_self_weights_3d([
            {"stage": 1, "elems": [0], "rule": "RHO", "value": 1}]),
            "正整数"),
        raises(lambda: parse_stage_self_weights_3d([
            {"stage": 1, "elems": "ALL", "rule": "XX", "value": 1}]),
            "RHO/MASS"),
        raises(lambda: parse_stage_self_weights_3d([
            {"stage": 1, "elems": "ALL", "rule": "RHO",
             "value": float("inf")}]), "有限"),
    ]
    check("拒绝坏阶段自重 JSON/未知键/缺字段/坏 elems/坏规则/非有限值",
          all(bad_sw), str(bad_sw))


def group_model_spec() -> None:
    print("\n[2] ModelSpec3D 阶段重力/自重双通道校验与 .dat 输出")
    m0 = _base_model([Stage3D(id=1, activate=[1]), Stage3D(id=2, activate=[2])])
    d0 = m0.to_dat()
    errs0, _ = validate_model_3d(m0)
    check("默认无阶段重力/自重不写新段且校验通过",
          "*STAGE_GRAVITY" not in d0 and "*STAGE_SELF_WEIGHT" not in d0
          and not errs0 and all(s.gravity is None and not s.self_weights
                                for s in m0.stages),
          "；".join(errs0))

    m = _base_model([
        Stage3D(id=1, activate=[1], gravity=StageGravity3D(gz=-9.81)),
        Stage3D(id=2, activate=[2], self_weights=[
            StageSelfWeight3D(elems=None, rule="MASS", value=12000.0)]),
    ])
    dat = m.to_dat()
    errs, _ = validate_model_3d(m)
    check("阶段重力/自重输出 .dat 且 Pydantic/validate_model_3d 均通过",
          not errs
          and dat.count("*STAGE_GRAVITY") == 1
          and dat.count("*STAGE_SELF_WEIGHT") == 1
          and "1 GX=0 GY=0 GZ=-9.81" in dat
          and "2 ELEM=ALL RULE=MASS VALUE=12000" in dat,
          f"errs={errs[:2]}")

    bad_ctor = [
        raises(lambda: StageGravity3D(gz=float("nan")), "有限"),
        raises(lambda: StageSelfWeight3D(elems=[], value=1.0), "不能为空"),
        raises(lambda: StageSelfWeight3D(elems=[1, 1], value=1.0), "不能重复"),
        raises(lambda: StageSelfWeight3D(rule="XX", value=1.0), "RHO/MASS"),
        raises(lambda: StageSelfWeight3D(value=float("inf")), "有限"),
    ]
    mut_nan = copy.deepcopy(m)
    mut_nan.stages[0].gravity.gz = float("nan")
    errs_nan, _ = validate_model_3d(mut_nan)
    mut_sw_inactive = copy.deepcopy(m)
    mut_sw_inactive.stages[0].self_weights = [
        StageSelfWeight3D(elems=[2], rule="RHO", value=2500.0)]
    errs_inactive, _ = validate_model_3d(mut_sw_inactive)
    mut_sw_nograv = copy.deepcopy(m)
    mut_sw_nograv.stages[0].gravity = None
    errs_nograv, _ = validate_model_3d(mut_sw_nograv)
    check("Pydantic 构造器与 validate_model_3d 双通道拒绝非法重力/自重",
          all(bad_ctor)
          and any("重力分量" in e for e in errs_nan)
          and any("未激活" in e for e in errs_inactive)
          and any("非零" in e for e in errs_nograv),
          f"{bad_ctor} / {errs_nan[:1]} {errs_inactive[:1]} {errs_nograv[:1]}")


def group_builder() -> None:
    print("\n[3] 3D 梁格建造器阶段重力/自重入口")
    base = dict(spans=(10.0, 10.0, 10.0), B=6.0, n_lines=3, panel=5.0,
                q_deck=0.0, staged=True, lane_code="")
    m0 = build_box_grillage_3d(**base)
    d0 = m0.to_dat()
    check("3D 梁格默认与显式 None 不写阶段重力/自重",
          "*STAGE_GRAVITY" not in d0 and "*STAGE_SELF_WEIGHT" not in d0
          and build_box_grillage_3d(**base, stage_gravity=None,
                                    stage_self_weights=None).to_dat() == d0
          and all(s.gravity is None and not s.self_weights
                  for s in m0.stages))

    spec_g = [{"stage": 1, "gx": 0, "gy": 0, "gz": -9.81}]
    spec_sw = [{"stage": 2, "elems": "ALL", "rule": "MASS", "value": 12000}]
    m = build_box_grillage_3d(**base, stage_gravity=json.dumps(spec_g),
                              stage_self_weights=spec_sw)
    dat = m.to_dat()
    errs, _ = validate_model_3d(m)
    check("建造器挂接阶段重力与显式自重并输出新段",
          not errs and len(m.stages) == 3
          and m.stages[0].gravity is not None
          and m.stages[0].gravity.gz == -9.81
          and len(m.stages[1].self_weights) == 1
          and m.stages[1].self_weights[0].elems is None
          and m.stages[1].self_weights[0].rule == "MASS"
          and dat.count("*STAGE_GRAVITY") == 1
          and dat.count("*STAGE_SELF_WEIGHT") == 1
          and "1 GX=0 GY=0 GZ=-9.81" in dat
          and "2 ELEM=ALL RULE=MASS VALUE=12000" in dat,
          "；".join(errs[:2]))

    m_life = build_box_grillage_3d(
        **base, stage_tension_kN=1000.0,
        stage_lifecycle=[{"stage": 4, "release": [[1, 1]], "time": 150.0}],
        stage_gravity=[{"stage": 4, "gx": 0, "gy": 0, "gz": -9.81}],
        stage_self_weights=[{"stage": 4, "elems": "ALL", "rule": "RHO",
                             "value": 100}])
    check("生命周期追加阶段可挂接阶段重力/自重",
          len(m_life.stages) == 4
          and m_life.stages[3].gravity is not None
          and len(m_life.stages[3].self_weights) == 1
          and "4 GX=0 GY=0 GZ=-9.81" in m_life.to_dat()
          and "4 ELEM=ALL RULE=RHO VALUE=100" in m_life.to_dat())

    e2 = m0.stages[1].activate[0]
    bad = [
        raises(lambda: build_box_grillage_3d(
            **{**base, "staged": False}, stage_gravity=spec_g),
            "至少两个施工阶段"),
        raises(lambda: build_box_grillage_3d(
            **base, stage_gravity=[{"stage": 9, "gx": 0, "gy": 0,
                                    "gz": -9.81}]), "不存在的施工阶段"),
        raises(lambda: build_box_grillage_3d(
            **base, stage_self_weights=spec_sw), "非零阶段重力"),
        raises(lambda: build_box_grillage_3d(
            **base, stage_gravity=spec_g,
            stage_self_weights=[{"stage": 1, "elems": [e2], "rule": "RHO",
                                 "value": 2500}]), "未激活"),
        raises(lambda: build_box_grillage_3d(
            **base, stage_gravity=spec_g,
            stage_self_weights=[{"stage": 1, "elems": [999999], "rule": "RHO",
                                 "value": 2500}]), "不存在的单元"),
        raises(lambda: build_box_grillage_3d(
            **base, stage_gravity=spec_g + spec_g), "重复定义"),
        raises(lambda: build_box_grillage_3d(**base, stage_gravity="{bad"),
               "JSON"),
    ]
    check("建造器拒绝无阶段/坏阶段/无重力自重/未激活/不存在/重复/坏 JSON",
          all(bad), str(bad))


def group_model_doc() -> None:
    print("\n[4] ModelDoc grillage3d 阶段重力/自重控件与工程 JSON")
    keys = [f["key"] for row in FIELDS["grillage3d"] for f in row]
    doc0 = ModelDoc("grillage3d")
    check("FIELDS grillage3d 暴露两个新控件且默认零污染",
          "stage_gravity_json" in keys and "stage_self_weights_json" in keys
          and not doc0.validate()
          and "*STAGE_GRAVITY" not in doc0.build().model.to_dat()
          and "*STAGE_SELF_WEIGHT" not in doc0.build().model.to_dat())

    doc = ModelDoc("grillage3d")
    doc.params.update({
        "lane": False,
        "stage_gravity_json": json.dumps([
            {"stage": 1, "gx": 0, "gy": 0, "gz": -9.81}]),
        "stage_self_weights_json": json.dumps([
            {"stage": 2, "elems": "ALL", "rule": "MASS", "value": 12000}]),
    })
    errs = doc.validate()
    built = doc.build().model
    payload = json.loads(json.dumps(doc.to_dict(), ensure_ascii=False))
    doc2 = ModelDoc.from_dict(payload)
    check("ModelDoc 校验通过、工程 JSON 往返且重建 .dat 逐位一致",
          not errs
          and "1 GX=0 GY=0 GZ=-9.81" in built.to_dat()
          and "2 ELEM=ALL RULE=MASS VALUE=12000" in built.to_dat()
          and doc2.params["stage_gravity_json"] == doc.params["stage_gravity_json"]
          and doc2.params["stage_self_weights_json"] == doc.params["stage_self_weights_json"]
          and doc2.build().model.to_dat() == built.to_dat(),
          "；".join(errs))

    bad_docs = []
    for mutate, needle in (
        (lambda d: d.params.__setitem__("stage_gravity_json", "{bad"), "JSON"),
        (lambda d: d.params.__setitem__("staged", False), "逐跨施工"),
        (lambda d: d.params.__setitem__(
            "stage_gravity_json",
            json.dumps([{"stage": 9, "gx": 0, "gy": 0, "gz": -9.81}])), "不存在"),
        (lambda d: (
            d.params.__setitem__("stage_gravity_json", ""),
            d.params.__setitem__("stage_self_weights_json", json.dumps([
                {"stage": 1, "elems": "ALL", "rule": "RHO", "value": 2500}
            ]))), "非零阶段重力"),
        (lambda d: d.params.__setitem__(
            "stage_self_weights_json",
            json.dumps([{"stage": 2, "elems": "ALL", "rule": "XX",
                         "value": 1}])), "RHO/MASS"),
    ):
        d = copy.deepcopy(doc)
        mutate(d)
        bad_docs.append(any(needle in e for e in d.validate()))
    check("ModelDoc 对坏 JSON/未开逐跨/越界阶段/自重无重力/坏规则给中文校验",
          all(bad_docs), str(bad_docs))


def group_real_kernel() -> None:
    print("\n[5] 真实 FEM-Eigen 3D 内核阶段重力/自重对拍")
    try:
        import fem_eigen_3d
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实 3D 阶段重力/自重（{exc}）")
        return
    if not fem_eigen_3d.fem_eigen_3d_available():
        print("  SKIP 真实 3D 阶段重力/自重（缺 example_3d_grillage.exe）")
        return
    base = dict(spans=(10.0, 20.0, 10.0), B=6.0, n_lines=3, panel=5.0,
                q_deck=0.0, staged=True, lane_code="")
    grav = [{"stage": 1, "gx": 0, "gy": 0, "gz": -9.81}]
    m_auto = build_box_grillage_3d(**base, dens=2500.0, stage_gravity=grav)
    m_exp = build_box_grillage_3d(
        **base, dens=0.0, stage_gravity=grav,
        stage_self_weights=[
            {"stage": int(st.id), "elems": list(st.activate),
             "rule": "RHO", "value": 2500.0}
            for st in m_auto.stages])
    m_zero = build_box_grillage_3d(**base)
    with tempfile.TemporaryDirectory(prefix="bs_stagegravity3d_") as td:
        tmp = Path(td)
        r_auto = fem_eigen_3d.solve_3d(m_auto, tmp / "auto", "auto.dat")
        r_exp = fem_eigen_3d.solve_3d(m_exp, tmp / "exp", "exp.dat")
        r_zero = fem_eigen_3d.solve_3d(m_zero, tmp / "zero", "zero.dat")
        keys = sorted(set(r_auto["final_beam"]) & set(r_exp["final_beam"]))
        beam_diff = max((abs(r_auto["final_beam"][k][c]
                              - r_exp["final_beam"][k][c])
                         for k in keys for c in ("N", "Vy", "Vz", "T", "My", "Mz")),
                        default=0.0)
        disp_keys = sorted(set(r_auto["final_disp"]) & set(r_exp["final_disp"]))
        disp_diff = max((abs(r_auto["final_disp"][k] - r_exp["final_disp"][k])
                         for k in disp_keys), default=0.0)
        scale_beam = max((abs(r_auto["final_beam"][k][c])
                          for k in keys for c in ("N", "Vy", "Vz", "T", "My", "Mz")),
                         default=1.0)
        check("真实 3D 内核：自动密度自重与逐阶段显式 RHO 自重成桥位移/内力一致",
              bool(keys) and bool(disp_keys) and scale_beam > 1.0
              and beam_diff <= 1e-8 * max(1.0, scale_beam)
              and disp_diff <= 1e-10,
              f"beam_diff={beam_diff:.3g} disp_diff={disp_diff:.3g} scale={scale_beam:.3g}")

        g_change = max((abs(r_auto["final_beam"][k][c]
                            - r_zero["final_beam"][k][c])
                        for k in sorted(set(r_auto["final_beam"])
                                        & set(r_zero["final_beam"]))
                        for c in ("N", "Vy", "Vz", "T", "My", "Mz")), default=0.0)
        dz = max((abs(v) for (node, dof), v in r_auto["final_disp"].items()
                  if dof == 3), default=0.0)
        m_sec = build_box_grillage_3d(
            **base, dens=2500.0, stage_gravity=grav,
            stage_self_weights=[{"stage": 3, "elems": "ALL",
                                 "rule": "MASS", "value": 5000.0}])
        r_sec = fem_eigen_3d.solve_3d(m_sec, tmp / "sec", "sec.dat")
        sec_change = max((abs(r_sec["final_beam"][k][c]
                              - r_auto["final_beam"][k][c])
                          for k in keys for c in ("N", "Vy", "Vz", "T", "My", "Mz")),
                         default=0.0)
        check("真实 3D 内核：阶段重力改变成桥响应，后阶段显式自重叠加生效",
              g_change > 1.0 and dz > 1e-6 and sec_change > 1.0,
              f"g_change={g_change:.3g} dz={dz:.3g} sec_change={sec_change:.3g}")


def main() -> int:
    group_parser()
    group_model_spec()
    group_builder()
    group_model_doc()
    group_real_kernel()
    passed = sum(1 for _, ok, _ in CHECKS if ok)
    print("\n" + "=" * 74)
    print(f"  {passed}/{len(CHECKS)} 通过")
    print("=" * 74)
    return 0 if passed == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
