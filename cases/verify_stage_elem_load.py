#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 92 批：3D 线性阶段单元分布荷载前处理与工作台入口守卫。

覆盖 `parse_stage_elem_loads_3d`、`StageElemLoad3D`、`build_box_grillage_3d`
的 `stage_elem_loads`、`ModelDoc` 的 `stage_elem_loads_json` 控件/校验/工程
JSON 往返与默认零污染；本机有 3D 内核时追加真实求解对拍，无内核 SKIP。
"""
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

from grillage_3d import build_box_grillage_3d  # noqa: E402
from model_doc import FIELDS, ModelDoc  # noqa: E402
from model_spec_3d import (StageElemLoad3D,  # noqa: E402
                           parse_stage_elem_loads_3d)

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


def group_parser() -> None:
    print("[1] 3D 阶段单元分布荷载 JSON 严格解析")
    parsed = parse_stage_elem_loads_3d(
        '[{"stage":1,"elems":[1,2],"dir":"gz","q1":-1000,"q2":-2000},'
        '{"stage":3,"elems":[5,6],"q1":-500,"q2":-500}]')
    check("解析 stage/elems/dir/Q1/Q2，方向大写归一化且 dir 缺省 GZ",
          len(parsed) == 2
          and parsed[0][0] == 1 and isinstance(parsed[0][1], StageElemLoad3D)
          and parsed[0][1].elems == [1, 2] and parsed[0][1].dir == "GZ"
          and parsed[0][1].q1 == -1000.0 and parsed[0][1].q2 == -2000.0
          and parsed[1][0] == 3 and parsed[1][1].dir == "GZ"
          and parse_stage_elem_loads_3d(None) == []
          and parse_stage_elem_loads_3d("") == [])
    bad = [
        raises(lambda: parse_stage_elem_loads_3d("{bad"), "JSON"),
        raises(lambda: parse_stage_elem_loads_3d({"stage": 1}), "数组"),
        raises(lambda: parse_stage_elem_loads_3d(["x"]), "对象"),
        raises(lambda: parse_stage_elem_loads_3d([
            {"stage": 1, "elems": [1], "q1": -1, "q2": -1, "x": 1}]), "未知键"),
        raises(lambda: parse_stage_elem_loads_3d([
            {"stage": 1, "elems": [1], "q1": -1}]), "缺少 q2"),
        raises(lambda: parse_stage_elem_loads_3d([
            {"stage": 0, "elems": [1], "q1": -1, "q2": -1}]), "正整数"),
        raises(lambda: parse_stage_elem_loads_3d([
            {"stage": 1, "elems": [], "q1": -1, "q2": -1}]), "不能为空"),
        raises(lambda: parse_stage_elem_loads_3d([
            {"stage": 1, "elems": [1, 1], "q1": -1, "q2": -1}]), "不能重复"),
        raises(lambda: parse_stage_elem_loads_3d([
            {"stage": 1, "elems": [0], "q1": -1, "q2": -1}]), "正整数"),
        raises(lambda: parse_stage_elem_loads_3d([
            {"stage": 1, "elems": [1], "dir": "XX", "q1": -1, "q2": -1}]), "方向"),
        raises(lambda: parse_stage_elem_loads_3d([
            {"stage": 1, "elems": [1], "q1": float("nan"), "q2": -1}]), "有限"),
    ]
    check("拒绝坏 JSON/未知键/缺字段/坏阶段或 elems/非法方向/非有限 Q",
          all(bad), str(bad))


def group_builder() -> None:
    print("\n[2] 3D 梁格建造器阶段单元分布荷载入口")
    base = dict(spans=(10.0, 10.0, 10.0), B=6.0, n_lines=3, panel=5.0,
                q_deck=10e3, staged=True, lane_code="")
    m0 = build_box_grillage_3d(**base)
    d0 = m0.to_dat()
    check("3D 梁格默认与显式 None 不写 *STAGE_ELEMENT_LOAD",
          "*STAGE_ELEMENT_LOAD" not in d0
          and build_box_grillage_3d(**base, stage_elem_loads=None).to_dat() == d0
          and all(not s.elem_loads for s in m0.stages))
    e1 = m0.stages[0].activate[0]
    e2 = next(eid for eid in m0.stages[1].activate
              if eid not in set(m0.stages[0].activate))
    spec = [
        {"stage": 1, "elems": [e1], "dir": "gz", "q1": -1000, "q2": -2000},
        {"stage": 2, "elems": [e2], "dir": "LY", "q1": -500, "q2": -500},
    ]
    m = build_box_grillage_3d(**base, stage_elem_loads=json.dumps(spec))
    dat = m.to_dat()
    check("建造器挂接阶段单元分布荷载并输出 *STAGE_ELEMENT_LOAD",
          len(m.stages) == 3
          and m.stages[0].elem_loads[0].elems == [e1]
          and m.stages[0].elem_loads[0].dir == "GZ"
          and m.stages[0].elem_loads[0].q1 == -1000.0
          and m.stages[0].elem_loads[0].q2 == -2000.0
          and m.stages[1].elem_loads[0].elems == [e2]
          and m.stages[1].elem_loads[0].dir == "LY"
          and dat.count("*STAGE_ELEMENT_LOAD") == 1
          and f"1 ELEM={e1} DIR=GZ Q1=-1000 Q2=-2000" in dat
          and f"2 ELEM={e2} DIR=LY Q1=-500 Q2=-500" in dat)

    m_life = build_box_grillage_3d(
        **base, stage_tension_kN=1000.0,
        stage_lifecycle=[{"stage": 4, "release": [[1, 1]], "time": 150.0}],
        stage_elem_loads=[{"stage": 4, "elems": [e1], "dir": "GZ",
                           "q1": -100.0, "q2": -100.0}])
    check("生命周期追加阶段可挂接阶段单元分布荷载",
          len(m_life.stages) == 4
          and m_life.stages[3].elem_loads[0].elems == [e1]
          and f"4 ELEM={e1} DIR=GZ Q1=-100 Q2=-100" in m_life.to_dat())

    bad = [
        raises(lambda: build_box_grillage_3d(
            **{**base, "staged": False},
            stage_elem_loads=[{"stage": 1, "elems": [e1], "dir": "GZ",
                               "q1": -1, "q2": -1}]), "至少两个施工阶段"),
        raises(lambda: build_box_grillage_3d(
            **base,
            stage_elem_loads=[{"stage": 9, "elems": [e1], "dir": "GZ",
                               "q1": -1, "q2": -1}]), "不存在的施工阶段"),
        raises(lambda: build_box_grillage_3d(
            **base,
            stage_elem_loads=[{"stage": 1, "elems": [999999], "dir": "GZ",
                               "q1": -1, "q2": -1}]), "不存在的单元"),
        raises(lambda: build_box_grillage_3d(
            **base,
            stage_elem_loads=[{"stage": 1, "elems": [e2], "dir": "GZ",
                               "q1": -1, "q2": -1}]), "未激活"),
        raises(lambda: build_box_grillage_3d(**base, stage_elem_loads="{bad"), "JSON"),
    ]
    check("建造器拒绝无阶段/坏阶段/坏单元/未激活单元/坏 JSON",
          all(bad), str(bad))


def group_model_doc() -> None:
    print("\n[3] ModelDoc grillage3d 阶段单元分布荷载控件与工程 JSON")
    base = dict(spans=(10.0, 10.0, 10.0), B=6.0, n_lines=3, panel=5.0,
                q_deck=10e3, staged=True, lane_code="")
    m0 = build_box_grillage_3d(**base)
    e1 = m0.stages[0].activate[0]
    keys = [f["key"] for row in FIELDS["grillage3d"] for f in row]
    doc0 = ModelDoc("grillage3d")
    check("FIELDS grillage3d 暴露 stage_elem_loads_json 且默认零污染",
          "stage_elem_loads_json" in keys and not doc0.validate()
          and "*STAGE_ELEMENT_LOAD" not in doc0.build().model.to_dat())

    doc = ModelDoc("grillage3d")
    doc.params.update({
        "lane": False,
        "stage_elem_loads_json": json.dumps([
            {"stage": 1, "elems": [e1], "dir": "GZ", "q1": -1000, "q2": -2000}]),
    })
    errs = doc.validate()
    built = doc.build().model
    payload = json.loads(json.dumps(doc.to_dict(), ensure_ascii=False))
    doc2 = ModelDoc.from_dict(payload)
    check("ModelDoc 3D 阶段单元分布荷载校验通过、工程 JSON 往返且 .dat 逐位一致",
          not errs and "*STAGE_ELEMENT_LOAD" in built.to_dat()
          and f"1 ELEM={e1} DIR=GZ Q1=-1000 Q2=-2000" in built.to_dat()
          and doc2.params["stage_elem_loads_json"] == doc.params["stage_elem_loads_json"]
          and doc2.build().model.to_dat() == built.to_dat(),
          "；".join(errs))

    bad_docs = []
    for mutate, needle in (
        (lambda d: d.params.__setitem__("stage_elem_loads_json", "{bad"), "JSON"),
        (lambda d: d.params.__setitem__("staged", False), "逐跨施工"),
        (lambda d: d.params.__setitem__(
            "stage_elem_loads_json",
            json.dumps([{"stage": 9, "elems": [e1], "dir": "GZ", "q1": -1, "q2": -1}])),
         "不存在"),
        (lambda d: d.params.__setitem__(
            "stage_elem_loads_json",
            json.dumps([{"stage": 1, "elems": [e1], "dir": "XX", "q1": -1, "q2": -1}])),
         "方向"),
    ):
        d = copy.deepcopy(doc)
        mutate(d)
        bad_docs.append(any(needle in e for e in d.validate()))
    check("ModelDoc 3D 对坏 JSON/未开逐跨施工/越界阶段/坏方向给中文校验",
          all(bad_docs), str(bad_docs))


def group_real_kernel() -> None:
    print("\n[4] 真实 FEM-Eigen 3D 内核阶段分布荷载对拍")
    try:
        import fem_eigen_3d
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实 3D 阶段分布荷载（{exc}）")
        return
    if not fem_eigen_3d.fem_eigen_3d_available():
        print("  SKIP 真实 3D 阶段分布荷载（缺 example_3d_grillage.exe）")
        return
    base = dict(spans=(10.0, 10.0, 10.0), B=6.0, n_lines=3, panel=5.0,
                q_deck=10e3, staged=True, lane_code="")
    m0 = build_box_grillage_3d(**base)
    e1 = m0.stages[0].activate[0]
    m_load = build_box_grillage_3d(
        **base, stage_elem_loads=[
            {"stage": 1, "elems": [e1], "dir": "GZ", "q1": -2000, "q2": -2000}])
    with tempfile.TemporaryDirectory(prefix="bs_elemload3d_") as td:
        tmp = Path(td)
        r0 = fem_eigen_3d.solve_3d(m0, tmp / "zero", "zero.dat")
        r1 = fem_eigen_3d.solve_3d(m_load, tmp / "load", "load.dat")
        keys = sorted(set(r0["final_beam"]) & set(r1["final_beam"]))
        diff = max((abs(r1["final_beam"][k][c] - r0["final_beam"][k][c])
                    for k in keys for c in ("N", "Vy", "Vz", "T", "My", "Mz")),
                   default=0.0)
        check("真实 3D 求解消费 *STAGE_ELEMENT_LOAD 并改变成桥六分量",
              bool(keys) and diff > 1.0,
              f"diff={diff:.3g} keys={len(keys)}")


def main() -> int:
    group_parser()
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
