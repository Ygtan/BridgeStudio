#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 95 批：3D 线性阶段均匀/逐单元温度荷载前处理、工作台与组合入口守卫。

覆盖 `StageElemTemp3D`、`Stage3D.uniform_temperature/element_temperatures`、
严格 JSON 解析、Pydantic 与 `validate_model_3d()` 双通道校验、`.dat` 输出、
`build_box_grillage_3d(stage_temperature=..., stage_element_temperatures=...)`、
`ModelDoc` 控件/工程 JSON 往返与默认零污染；本机有 3D 内核时追加真实求解
对拍（均匀阶段温度 ≡ 逐单元 UNIFORM 温度；线性梯度改变成桥响应；温差线性缩放），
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
    RealConst3D, Stage3D, StageElemTemp3D,
    parse_stage_element_temperatures_3d, parse_stage_temperatures_3d,
    validate_model_3d,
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


def _base_model(stages: list[Stage3D], *, ekind: str = "BEAM",
                alpha: float = 1.0e-5, h: float = 2.0) -> ModelSpec3D:
    return ModelSpec3D(
        title="阶段温度",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=5.0, y=0.0, z=0.0),
               Node3D(id=3, x=10.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=3.0e10, dens=0.0)],
        reals=[RealConst3D(id=1, A=0.25, IY=1.0, IZ=1.0, J=0.1,
                           G=1.25e10, WT=1.0, WB=1.0, AW=0.2,
                           ALPHA=alpha, H=h)],
        etypes=[ElemTypeDef3D(id=1, kind=ekind, mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=1, n1=2, n2=3)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
        stages=stages,
    )


def group_parser() -> None:
    print("[1] 3D 阶段均匀/逐单元温度 JSON 严格解析")
    us = parse_stage_temperatures_3d(
        '[{"stage":1,"dt":15},{"stage":3,"dt":-5.5}]')
    check("解析阶段均匀温度 JSON 数组并返回 (stage, dt)",
          us == [(1, 15.0), (3, -5.5)]
          and parse_stage_temperatures_3d(None) == []
          and parse_stage_temperatures_3d("") == [])
    ets = parse_stage_element_temperatures_3d(
        '[{"stage":1,"elems":[1,2],"kind":"gradient","dt":10},'
        '{"stage":2,"elems":5,"kind":"uniform","dt":-3}]')
    check("解析阶段逐单元温度 JSON 并归一 KIND 大写",
          len(ets) == 2 and ets[0][0] == 1
          and isinstance(ets[0][1], StageElemTemp3D)
          and ets[0][1].elems == [1, 2] and ets[0][1].kind == "GRADIENT"
          and ets[0][1].dt == 10.0 and ets[1][1].elems == [5]
          and ets[1][1].kind == "UNIFORM" and ets[1][1].dt == -3.0
          and parse_stage_element_temperatures_3d(None) == []
          and parse_stage_element_temperatures_3d("") == [])
    bad_u = [
        raises(lambda: parse_stage_temperatures_3d("{bad"), "JSON"),
        raises(lambda: parse_stage_temperatures_3d({"stage": 1}), "数组"),
        raises(lambda: parse_stage_temperatures_3d(["x"]), "对象"),
        raises(lambda: parse_stage_temperatures_3d([
            {"stage": 1, "dt": 15, "x": 1}]), "未知键"),
        raises(lambda: parse_stage_temperatures_3d([{"stage": 1}]), "缺少 dt"),
        raises(lambda: parse_stage_temperatures_3d([{"stage": 0, "dt": 1}]),
               "正整数"),
        raises(lambda: parse_stage_temperatures_3d([
            {"stage": 1, "dt": 1}, {"stage": 1, "dt": 2}]), "重复定义"),
        raises(lambda: parse_stage_temperatures_3d([
            {"stage": 1, "dt": float("nan")}]), "有限"),
        raises(lambda: parse_stage_temperatures_3d([
            {"stage": 1, "dt": True}]), "布尔"),
    ]
    check("拒绝坏阶段均匀温度 JSON/未知键/缺字段/坏阶段/重复/非有限值",
          all(bad_u), str(bad_u))
    bad_e = [
        raises(lambda: parse_stage_element_temperatures_3d("{bad"), "JSON"),
        raises(lambda: parse_stage_element_temperatures_3d({"stage": 1}), "数组"),
        raises(lambda: parse_stage_element_temperatures_3d(["x"]), "对象"),
        raises(lambda: parse_stage_element_temperatures_3d([
            {"stage": 1, "elems": [1], "kind": "UNIFORM", "dt": 1,
             "x": 1}]), "未知键"),
        raises(lambda: parse_stage_element_temperatures_3d([
            {"stage": 1, "elems": [1], "kind": "UNIFORM"}]), "缺少 dt"),
        raises(lambda: parse_stage_element_temperatures_3d([
            {"stage": 0, "elems": [1], "kind": "UNIFORM", "dt": 1}]),
            "正整数"),
        raises(lambda: parse_stage_element_temperatures_3d([
            {"stage": 1, "elems": "ALL", "kind": "UNIFORM", "dt": 1}]),
            "数组"),
        raises(lambda: parse_stage_element_temperatures_3d([
            {"stage": 1, "elems": [], "kind": "UNIFORM", "dt": 1}]),
            "不能为空"),
        raises(lambda: parse_stage_element_temperatures_3d([
            {"stage": 1, "elems": [1, 1], "kind": "UNIFORM", "dt": 1}]),
            "不能重复"),
        raises(lambda: parse_stage_element_temperatures_3d([
            {"stage": 1, "elems": [0], "kind": "UNIFORM", "dt": 1}]),
            "正整数"),
        raises(lambda: parse_stage_element_temperatures_3d([
            {"stage": 1, "elems": [1], "kind": "XX", "dt": 1}]),
            "UNIFORM/GRADIENT"),
        raises(lambda: parse_stage_element_temperatures_3d([
            {"stage": 1, "elems": [1], "kind": "UNIFORM",
             "dt": float("inf")}]), "有限"),
        raises(lambda: parse_stage_element_temperatures_3d([
            {"stage": 1, "elems": [1], "kind": "UNIFORM",
             "dt": True}]), "布尔"),
    ]
    check("拒绝坏阶段单元温度 JSON/未知键/缺字段/坏 elems/坏 KIND/非有限值",
          all(bad_e), str(bad_e))


def group_model_spec() -> None:
    print("\n[2] ModelSpec3D 阶段温度双通道校验与 .dat 输出")
    m0 = _base_model([Stage3D(id=1, activate=[1]), Stage3D(id=2, activate=[2])])
    d0 = m0.to_dat()
    errs0, _ = validate_model_3d(m0)
    check("默认无阶段温度不写新段且校验通过",
          "*STAGE_TEMPERATURE" not in d0
          and "*STAGE_ELEMENT_TEMPERATURE" not in d0
          and not errs0
          and all(s.uniform_temperature is None and not s.element_temperatures
                  for s in m0.stages),
          "；".join(errs0))

    m = _base_model([
        Stage3D(id=1, activate=[1], uniform_temperature=15.0),
        Stage3D(id=2, activate=[2], element_temperatures=[
            StageElemTemp3D(elems=[1, 2], kind="GRADIENT", dt=10.0)]),
    ])
    dat = m.to_dat()
    errs, _ = validate_model_3d(m)
    check("阶段均匀/逐单元温度输出 .dat 且双通道校验通过",
          not errs
          and dat.count("*STAGE_TEMPERATURE") == 1
          and dat.count("*STAGE_ELEMENT_TEMPERATURE") == 1
          and "1 DT=15" in dat
          and "2 ELEM=1-2 KIND=GRADIENT DT=10" in dat,
          f"errs={errs[:2]}")

    bad_ctor = [
        raises(lambda: StageElemTemp3D(elems=[], kind="UNIFORM", dt=1.0),
               "不能为空"),
        raises(lambda: StageElemTemp3D(elems=[1, 1], kind="UNIFORM", dt=1.0),
               "不能重复"),
        raises(lambda: StageElemTemp3D(elems=[1], kind="XX", dt=1.0),
               "UNIFORM/GRADIENT"),
        raises(lambda: StageElemTemp3D(elems=[1], kind="UNIFORM", dt=float("nan")),
               "有限"),
        raises(lambda: StageElemTemp3D(elems=[1], kind="UNIFORM", dt=True),
               "布尔"),
    ]
    mut_nan = copy.deepcopy(m)
    mut_nan.stages[0].uniform_temperature = float("nan")
    errs_nan, _ = validate_model_3d(mut_nan)
    mut_missing = copy.deepcopy(m)
    mut_missing.stages[1].element_temperatures[0].elems = [999]
    errs_missing, _ = validate_model_3d(mut_missing)
    mut_inactive = copy.deepcopy(m)
    mut_inactive.stages[0].element_temperatures = [
        StageElemTemp3D(elems=[2], kind="UNIFORM", dt=1.0)]
    errs_inactive, _ = validate_model_3d(mut_inactive)
    mut_noh = copy.deepcopy(m)
    mut_noh.reals[0].H = 0.0
    mut_noh.reals[0].ALPHA = 1.0e-5
    errs_noh, _ = validate_model_3d(mut_noh)
    truss_rejected = raises(lambda: _base_model([
        Stage3D(id=1, activate=[1], element_temperatures=[
            StageElemTemp3D(elems=[1], kind="GRADIENT", dt=5.0)]),
        Stage3D(id=2, activate=[2]),
    ], ekind="TRUSS", h=0.0, alpha=1.0e-5), "只支持 BEAM")
    check("Pydantic 与 validate_model_3d 双通道拒绝非法温度/缺失/未激活/无梁高/非 BEAM 梯度",
          all(bad_ctor)
          and any("均匀温度 DT" in e for e in errs_nan)
          and any("不存在" in e for e in errs_missing)
          and any("未激活" in e for e in errs_inactive)
          and any("梁高 H" in e for e in errs_noh)
          and truss_rejected,
          f"{bad_ctor} / {errs_nan[:1]} {errs_missing[:1]} {errs_inactive[:1]} {errs_noh[:1]} truss={truss_rejected}")


def group_builder() -> None:
    print("\n[3] 3D 梁格建造器阶段温度入口")
    base = dict(spans=(10.0, 10.0, 10.0), B=6.0, n_lines=3, panel=5.0,
                q_deck=0.0, staged=True, lane_code="")
    m0 = build_box_grillage_3d(**base)
    d0 = m0.to_dat()
    check("3D 梁格默认与显式 None 不写阶段温度",
          "*STAGE_TEMPERATURE" not in d0
          and "*STAGE_ELEMENT_TEMPERATURE" not in d0
          and build_box_grillage_3d(**base, stage_temperature=None,
                                    stage_element_temperatures=None).to_dat() == d0
          and all(s.uniform_temperature is None and not s.element_temperatures
                  for s in m0.stages))

    e2 = m0.stages[1].activate[0]
    m = build_box_grillage_3d(
        **base,
        stage_temperature=[{"stage": 1, "dt": 15}],
        stage_element_temperatures=[{
            "stage": 2, "elems": [e2], "kind": "GRADIENT", "dt": 10}])
    dat = m.to_dat()
    errs, _ = validate_model_3d(m)
    check("建造器挂接阶段均匀/逐单元温度并自动补 ALPHA/H",
          not errs and len(m.stages) == 3
          and m.stages[0].uniform_temperature == 15.0
          and len(m.stages[1].element_temperatures) == 1
          and m.stages[1].element_temperatures[0].elems == [e2]
          and m.stages[1].element_temperatures[0].kind == "GRADIENT"
          and dat.count("*STAGE_TEMPERATURE") == 1
          and dat.count("*STAGE_ELEMENT_TEMPERATURE") == 1
          and "1 DT=15" in dat
          and f"2 ELEM={e2} KIND=GRADIENT DT=10" in dat
          and all(r.ALPHA == 1.0e-5 and r.H == 2.5 for r in m.reals),
          f"errs={errs[:2]}")

    m_life = build_box_grillage_3d(
        **base, stage_tension_kN=1000.0,
        stage_lifecycle=[{"stage": 4, "release": [[1, 1]], "time": 150.0}],
        stage_temperature=[{"stage": 4, "dt": 20}],
        stage_element_temperatures=[{"stage": 4, "elems": [e2],
                                     "kind": "UNIFORM", "dt": -5}])
    check("生命周期追加阶段可挂接阶段温度",
          len(m_life.stages) == 4
          and m_life.stages[3].uniform_temperature == 20.0
          and len(m_life.stages[3].element_temperatures) == 1
          and "4 DT=20" in m_life.to_dat()
          and f"4 ELEM={e2} KIND=UNIFORM DT=-5" in m_life.to_dat())

    bad = [
        raises(lambda: build_box_grillage_3d(
            **{**base, "staged": False},
            stage_temperature=[{"stage": 1, "dt": 15}]), "至少两个施工阶段"),
        raises(lambda: build_box_grillage_3d(
            **base, stage_temperature=[{"stage": 9, "dt": 15}]),
            "不存在的施工阶段"),
        raises(lambda: build_box_grillage_3d(
            **base, stage_temperature=[{"stage": 1, "dt": 15}],
            stage_element_temperatures=[{"stage": 1, "elems": [e2],
                                         "kind": "GRADIENT", "dt": 5}]),
            "未激活"),
        raises(lambda: build_box_grillage_3d(
            **base, stage_element_temperatures=[{"stage": 1, "elems": [999999],
                                                 "kind": "UNIFORM", "dt": 5}]),
            "不存在的单元"),
        raises(lambda: build_box_grillage_3d(
            **base, stage_temperature="[{\"stage\":1,\"dt\":1},{\"stage\":1,\"dt\":2}]"),
            "重复定义"),
        raises(lambda: build_box_grillage_3d(**base, stage_temperature="{bad"),
               "JSON"),
    ]
    check("建造器拒绝无阶段/坏阶段/未激活/不存在/重复/坏 JSON",
          all(bad), str(bad))


def group_model_doc() -> None:
    print("\n[4] ModelDoc grillage3d 阶段温度控件与工程 JSON")
    keys = [f["key"] for row in FIELDS["grillage3d"] for f in row]
    doc0 = ModelDoc("grillage3d")
    check("FIELDS grillage3d 暴露两个温度控件且默认零污染",
          "stage_temperature_json" in keys
          and "stage_element_temperatures_json" in keys
          and not doc0.validate()
          and "*STAGE_TEMPERATURE" not in doc0.build().model.to_dat()
          and "*STAGE_ELEMENT_TEMPERATURE" not in doc0.build().model.to_dat())

    doc = ModelDoc("grillage3d")
    doc.params.update({
        "lane": False,
        "stage_temperature_json": json.dumps([{"stage": 1, "dt": 15}]),
    })
    m0 = build_box_grillage_3d(spans=(10, 10, 10), B=6, n_lines=3, panel=5,
                               q_deck=0, staged=True, lane_code="")
    e2 = m0.stages[1].activate[0]
    doc.params.update({
        "stage_element_temperatures_json": json.dumps([
            {"stage": 2, "elems": [e2], "kind": "GRADIENT", "dt": 10}]),
    })
    errs = doc.validate()
    built = doc.build().model
    payload = json.loads(json.dumps(doc.to_dict(), ensure_ascii=False))
    doc2 = ModelDoc.from_dict(payload)
    check("ModelDoc 校验通过、工程 JSON 往返且重建 .dat 逐位一致",
          not errs
          and "1 DT=15" in built.to_dat()
          and f"2 ELEM={e2} KIND=GRADIENT DT=10" in built.to_dat()
          and doc2.params["stage_temperature_json"] == doc.params["stage_temperature_json"]
          and doc2.params["stage_element_temperatures_json"] == doc.params["stage_element_temperatures_json"]
          and doc2.build().model.to_dat() == built.to_dat(),
          "；".join(errs))

    bad_docs = []
    for mutate, needle in (
        (lambda d: d.params.__setitem__("stage_temperature_json", "{bad"), "JSON"),
        (lambda d: d.params.__setitem__("staged", False), "逐跨施工"),
        (lambda d: d.params.__setitem__(
            "stage_temperature_json",
            json.dumps([{"stage": 9, "dt": 15}])), "不存在"),
        (lambda d: d.params.__setitem__(
            "stage_element_temperatures_json",
            json.dumps([{"stage": 1, "elems": [], "kind": "GRADIENT",
                         "dt": 10}])), "不能为空"),
        (lambda d: d.params.__setitem__(
            "stage_element_temperatures_json",
            json.dumps([{"stage": 2, "elems": [e2], "kind": "XX",
                         "dt": 1}])), "UNIFORM/GRADIENT"),
    ):
        d = copy.deepcopy(doc)
        mutate(d)
        bad_docs.append(any(needle in e for e in d.validate()))
    check("ModelDoc 对坏 JSON/未开逐跨/越界阶段/空 elems/坏 KIND 给中文校验",
          all(bad_docs), str(bad_docs))


def group_real_kernel() -> None:
    print("\n[5] 真实 FEM-Eigen 3D 内核阶段温度对拍")
    try:
        import fem_eigen_3d
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实 3D 阶段温度（{exc}）")
        return
    if not fem_eigen_3d.fem_eigen_3d_available():
        print("  SKIP 真实 3D 阶段温度（缺 example_3d_grillage.exe）")
        return
    base = dict(spans=(10.0, 20.0, 10.0), B=6.0, n_lines=3, panel=5.0,
                q_deck=0.0, staged=True, lane_code="", dens=0.0)
    m_zero = build_box_grillage_3d(**base)
    m_uni = build_box_grillage_3d(
        **base, stage_temperature=[{"stage": 1, "dt": 15}])
    act1 = list(m_uni.stages[0].activate)
    m_exp = build_box_grillage_3d(
        **base, stage_element_temperatures=[
            {"stage": 1, "elems": act1, "kind": "UNIFORM", "dt": 15}])
    m_grad = build_box_grillage_3d(
        **base, stage_element_temperatures=[
            {"stage": 1, "elems": act1, "kind": "GRADIENT", "dt": 10}])
    m_uni2 = build_box_grillage_3d(
        **base, stage_temperature=[{"stage": 1, "dt": 30}])
    comps = ("N", "Vy", "Vz", "T", "My", "Mz")
    with tempfile.TemporaryDirectory(prefix="bs_stagetemp3d_") as td:
        tmp = Path(td)
        r_zero = fem_eigen_3d.solve_3d(m_zero, tmp / "zero", "zero.dat")
        r_uni = fem_eigen_3d.solve_3d(m_uni, tmp / "uni", "uni.dat")
        r_exp = fem_eigen_3d.solve_3d(m_exp, tmp / "exp", "exp.dat")
        r_grad = fem_eigen_3d.solve_3d(m_grad, tmp / "grad", "grad.dat")
        r_uni2 = fem_eigen_3d.solve_3d(m_uni2, tmp / "uni2", "uni2.dat")
        keys = sorted(set(r_uni["final_beam"]) & set(r_exp["final_beam"]))
        beam_diff = max((abs(r_uni["final_beam"][k][c]
                             - r_exp["final_beam"][k][c])
                         for k in keys for c in comps), default=0.0)
        disp_keys = sorted(set(r_uni["final_disp"]) & set(r_exp["final_disp"]))
        disp_diff = max((abs(r_uni["final_disp"][k] - r_exp["final_disp"][k])
                         for k in disp_keys), default=0.0)
        scale = max((abs(r_uni["final_beam"][k][c])
                     for k in keys for c in comps), default=1.0)
        check("真实 3D 内核：阶段均匀温度与逐单元 UNIFORM 温度位移/内力一致",
              bool(keys) and bool(disp_keys) and scale > 1.0
              and beam_diff <= 1e-8 * max(1.0, scale) and disp_diff <= 1e-10,
              f"beam_diff={beam_diff:.3g} disp_diff={disp_diff:.3g} scale={scale:.3g}")

        uni2_diff = max((abs(r_uni2["final_beam"][k][c]
                             - 2.0 * r_uni["final_beam"][k][c])
                         for k in keys for c in comps), default=0.0)
        check("真实 3D 内核：阶段均匀温差 15→30℃ 成桥六分量线性缩放",
              scale > 1.0 and uni2_diff <= 1e-5 * max(1.0, scale),
              f"uni2_diff={uni2_diff:.3g}")

        grad_zero = max((abs(v - r_zero["final_disp"].get(k, 0.0))
                         for k, v in r_grad["final_disp"].items()), default=0.0)
        grad_uni = max((abs(r_grad["final_disp"].get(k, 0.0)
                            - r_uni["final_disp"].get(k, 0.0))
                        for k in set(r_grad["final_disp"])
                        | set(r_uni["final_disp"])), default=0.0)
        grad_beam = max((abs(r_grad["final_beam"][k][c]
                             - r_zero["final_beam"][k][c])
                         for k in keys for c in comps), default=0.0)
        check("真实 3D 内核：阶段线性梯度温度产生弯曲位移且不同于均匀温度",
              grad_zero > 1e-5 and grad_uni > 1e-5,
              f"grad_zero={grad_zero:.3g} grad_uni={grad_uni:.3g} grad_beam={grad_beam:.3g}")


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
