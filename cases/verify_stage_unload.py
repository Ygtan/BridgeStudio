#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 89 批：2D/3D 阶段卸荷前处理与工作台入口守卫。

覆盖 `parse_stage_unloads_2d/3d` 严格 JSON 解析、`build_beam_bridge` /
`build_box_grillage_3d` 的 `stage_unloads` 建造器入口、`ModelDoc` 控件/校验/
工程 JSON 往返与默认零污染；本机有 FEM-Eigen 内核时追加真实 2D/3D 阶段卸荷
与直接删载模型对拍，无内核自动 SKIP。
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

from bridge_spec import (StageUnloadDef, build_beam_bridge,  # noqa: E402
                         parse_stage_unloads_2d)
from grillage_3d import build_box_grillage_3d  # noqa: E402
from model_doc import FIELDS, ModelDoc  # noqa: E402
from model_spec_3d import (NodalLoad3D, StageUnload3D,  # noqa: E402
                           parse_stage_unloads_3d)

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


def group_parsers() -> None:
    print("[1] 2D/3D 阶段卸荷 JSON 严格解析")
    e2 = parse_stage_unloads_2d(
        '[{"stage":2,"elems":[3,4]},{"stage":3,"node":5,"dofs":"1-2"}]')
    check("2D 阶段卸荷解析 elems 与 node/dofs 两种写法并规范化 dofs",
          len(e2) == 2
          and e2[0][0] == 2 and isinstance(e2[0][1], StageUnloadDef)
          and e2[0][1].elems == [3, 4]
          and e2[1][0] == 3 and e2[1][1].node == 5
          and e2[1][1].dofs == "1-2"
          and parse_stage_unloads_2d(None) == []
          and parse_stage_unloads_2d("") == [])
    bad2 = [
        raises(lambda: parse_stage_unloads_2d("{bad"), "JSON"),
        raises(lambda: parse_stage_unloads_2d({"stage": 2}), "数组"),
        raises(lambda: parse_stage_unloads_2d(["x"]), "对象"),
        raises(lambda: parse_stage_unloads_2d([{"stage": 2}]), "需要"),
        raises(lambda: parse_stage_unloads_2d([{"stage": 2, "elems": [1], "x": 1}]), "未知键"),
        raises(lambda: parse_stage_unloads_2d([{"stage": 0, "elems": [1]}]), "正整数"),
        raises(lambda: parse_stage_unloads_2d([{"stage": 2, "elems": [1], "node": 3, "dofs": "2"}]), "只能取一"),
        raises(lambda: parse_stage_unloads_2d([{"stage": 2, "elems": []}]), "非空"),
        raises(lambda: parse_stage_unloads_2d([{"stage": 2, "elems": [1, 1]}]) , "重复"),
        raises(lambda: parse_stage_unloads_2d([{"stage": 2, "node": 5, "dofs": "4"}]), "1~3"),
        raises(lambda: parse_stage_unloads_2d([{"stage": 2, "node": 5, "dofs": "2-3-4"}]), "区间"),
        raises(lambda: parse_stage_unloads_2d([
            {"stage": 2, "node": 5, "dofs": "1-2"},
            {"stage": 2, "node": 5, "dofs": "2"}]), "重复"),
    ]
    check("2D 阶段卸荷拒绝坏 JSON/未知键/混写/非法 dofs 与重复卸荷",
          all(bad2), str(bad2))

    e3 = parse_stage_unloads_3d(
        '[{"stage":2,"node":7,"dofs":"3-4"},'
        '{"stage":3,"node":9,"dofs":[5,6]}]')
    check("3D 阶段卸荷解析单值/区间/二元数组 dofs",
          len(e3) == 2
          and e3[0][0] == 2 and isinstance(e3[0][1], StageUnload3D)
          and e3[0][1].node == 7 and e3[0][1].dofs == (3, 4)
          and e3[1][0] == 3 and e3[1][1].dofs == (5, 6)
          and parse_stage_unloads_3d(None) == []
          and parse_stage_unloads_3d("") == [])
    bad3 = [
        raises(lambda: parse_stage_unloads_3d("{bad"), "JSON"),
        raises(lambda: parse_stage_unloads_3d({"stage": 2}), "数组"),
        raises(lambda: parse_stage_unloads_3d([{"stage": 2, "elems": []}]), "非空"),
        raises(lambda: parse_stage_unloads_3d([{"stage": 2, "elems": [1, 1]}]), "不能重复"),
        raises(lambda: parse_stage_unloads_3d([{"stage": 2, "elems": [1], "node": 7, "dofs": "3"}]), "只能取一"),
        raises(lambda: parse_stage_unloads_3d([
            {"stage": 2, "elems": [1]}, {"stage": 2, "elems": [1]}]), "重复卸荷单元"),
        raises(lambda: parse_stage_unloads_3d([{"stage": 2, "node": 7}]), "缺少 dofs"),
        raises(lambda: parse_stage_unloads_3d([{"stage": 2, "node": 0, "dofs": "3"}]), "node"),
        raises(lambda: parse_stage_unloads_3d([{"stage": 2, "node": 7, "dofs": "8"}]), "1<=a<=b<=7"),
        raises(lambda: parse_stage_unloads_3d([{"stage": 2, "node": 7, "dofs": "4-3"}]), "1<=a<=b<=7"),
        raises(lambda: parse_stage_unloads_3d([
            {"stage": 2, "node": 7, "dofs": "2-3"},
            {"stage": 2, "node": 7, "dofs": "3"}]), "重复"),
    ]
    check("3D 阶段卸荷拒绝坏 JSON/elems/非法节点与 dofs/重复卸荷",
          all(bad3), str(bad3))


def group_2d() -> None:
    print("\n[2] 2D 梁桥建造器与 ModelDoc 阶段卸荷入口")
    base = dict(span=10.0, n_spans=2, n_elem=4, udl_kN=10.0,
                gravity=0.0, staged=True, lane=False)
    m0 = build_beam_bridge(**base)
    m_none = build_beam_bridge(**base, stage_unloads=None)
    d0 = m0.to_dat()
    check("2D 梁桥默认与显式 None 不写 *STAGE_UNLOAD",
          "*STAGE_UNLOAD" not in d0 and m_none.to_dat() == d0
          and all(not s.unloads for s in m0.stages))

    spec = [{"stage": 2, "elems": [3, 4]},
            {"stage": 3, "node": 5, "dofs": "2"}]
    m = build_beam_bridge(**base, q2_kN=5.0, stage_unloads=json.dumps(spec))
    dat = m.to_dat()
    check("2D 建造器挂接阶段 elems/node-dofs 卸荷并输出 *STAGE_UNLOAD",
          len(m.stages) == 3
          and m.stages[0].unloads == []
          and m.stages[1].unloads[0].elems == [3, 4]
          and m.stages[2].unloads[0].node == 5
          and m.stages[2].unloads[0].dofs == "2"
          and dat.count("*STAGE_UNLOAD") == 1
          and "2 ELEM=3-4" in dat and "3 NODE=5 DOF=2" in dat)

    m_age = build_beam_bridge(span=10.0, n_spans=1, n_elem=4, udl_kN=10.0,
                              gravity=0.0, staged=False, lane=False,
                              age_creep=PHI0, creep_t_end=100.0,
                              stage_unloads=[{"stage": 2, "elems": [1, 2]}])
    check("2D 非逐跨龄期两阶段模型可挂接阶段卸荷",
          len(m_age.stages) == 2
          and m_age.stages[1].unloads[0].elems == [1, 2]
          and "2 ELEM=1-2" in m_age.to_dat())

    bad = [
        raises(lambda: build_beam_bridge(**{**base, "staged": False},
                                        stage_unloads=[{"stage": 2, "elems": [1]}]),
               "至少两个阶段"),
        raises(lambda: build_beam_bridge(**base,
                                        stage_unloads=[{"stage": 9, "elems": [1]}]),
               "不存在的施工阶段"),
        raises(lambda: build_beam_bridge(**base,
                                        stage_unloads=[{"stage": 2, "elems": [999]}]),
               "不存在的单元"),
        raises(lambda: build_beam_bridge(**base,
                                        stage_unloads=[{"stage": 2, "node": 999, "dofs": "2"}]),
               "不存在的节点"),
        raises(lambda: build_beam_bridge(**base, stage_unloads="{bad"), "JSON"),
    ]
    check("2D 建造器拒绝无阶段/坏阶段/坏单元节点/坏 JSON",
          all(bad), str(bad))

    doc0 = ModelDoc("beam_bridge")
    field_keys = [f["key"] for row in FIELDS["beam_bridge"] for f in row]
    check("ModelDoc beam_bridge 暴露 stage_unloads_json 且默认零污染",
          "stage_unloads_json" in field_keys and not doc0.validate()
          and "*STAGE_UNLOAD" not in doc0.build().model.to_dat())

    doc = ModelDoc("beam_bridge")
    doc.params.update({
        "span": 10.0, "n_spans": 2, "n_elem": 4, "staged": True,
        "udl": 10.0, "self_weight": False, "q2_kN": 5.0,
        "stage_unloads_json": json.dumps(spec),
    })
    errs = doc.validate()
    built = doc.build().model
    payload = json.loads(json.dumps(doc.to_dict(), ensure_ascii=False))
    doc2 = ModelDoc.from_dict(payload)
    check("ModelDoc 2D 阶段卸荷校验通过、工程 JSON 往返且 .dat 逐位一致",
          not errs and "*STAGE_UNLOAD" in built.to_dat()
          and doc2.params["stage_unloads_json"] == doc.params["stage_unloads_json"]
          and doc2.build().model.to_dat() == built.to_dat(),
          "；".join(errs))

    bad_docs = []
    for mutate, needle in (
        (lambda d: d.params.__setitem__("stage_unloads_json", "{bad"), "JSON"),
        (lambda d: d.params.__setitem__("staged", False), "逐跨施工"),
        (lambda d: d.params.__setitem__(
            "stage_unloads_json", json.dumps([{"stage": 9, "elems": [1]}])), "不存在"),
    ):
        d = copy.deepcopy(doc)
        mutate(d)
        bad_docs.append(any(needle in e for e in d.validate()))
    check("ModelDoc 2D 对坏 JSON/未开逐跨施工/越界阶段给中文校验",
          all(bad_docs), str(bad_docs))


def group_3d() -> None:
    print("\n[3] 3D 梁格建造器与 ModelDoc 阶段卸荷入口")
    base = dict(spans=(10.0, 10.0, 10.0), B=6.0, n_lines=3, panel=5.0,
                q_deck=10e3, staged=True, lane_code="")
    m0 = build_box_grillage_3d(**base)
    d0 = m0.to_dat()
    check("3D 梁格默认与显式 None 不写 *STAGE_UNLOAD",
          "*STAGE_UNLOAD" not in d0
          and build_box_grillage_3d(**base, stage_unloads=None).to_dat() == d0
          and all(not s.unloads for s in m0.stages))
    n1 = m0.stages[0].loads[0].node
    n2 = m0.stages[1].loads[0].node
    e1 = m0.stages[0].activate[0]
    e_span3 = next(
        eid for eid in m0.stages[2].activate
        if eid not in set(m0.stages[0].activate) | set(m0.stages[1].activate))
    spec = [{"stage": 2, "node": n1, "dofs": "3"},
            {"stage": 2, "elems": [e1]},
            {"stage": 3, "node": n2, "dofs": "2-3"}]
    m = build_box_grillage_3d(**base, stage_unloads=json.dumps(spec))
    dat = m.to_dat()
    check("3D 建造器挂接阶段 NODE/DOF 与 ELEM 卸荷并输出 *STAGE_UNLOAD",
          len(m.stages) == 3
          and m.stages[0].unloads == []
          and m.stages[1].unloads[0].node == n1
          and m.stages[1].unloads[0].dofs == (3, 3)
          and m.stages[1].unloads[1].elems == [e1]
          and m.stages[2].unloads[0].node == n2
          and m.stages[2].unloads[0].dofs == (2, 3)
          and dat.count("*STAGE_UNLOAD") == 1
          and f"2 NODE={n1} DOF=3" in dat
          and f"2 ELEM={e1}" in dat
          and f"3 NODE={n2} DOF=2-3" in dat)

    m_life = build_box_grillage_3d(
        **base, stage_tension_kN=1000.0,
        stage_lifecycle=[{"stage": 4, "release": [[1, 1]], "time": 150.0}],
        stage_unloads=[{"stage": 4, "node": n1, "dofs": "3"}])
    check("3D 生命周期追加阶段可挂接阶段卸荷",
          len(m_life.stages) == 4
          and m_life.stages[3].unloads[0].node == n1
          and f"4 NODE={n1} DOF=3" in m_life.to_dat())

    bad = [
        raises(lambda: build_box_grillage_3d(**{**base, "staged": False},
                                             stage_unloads=[{"stage": 2, "node": n1, "dofs": "3"}]),
               "至少两个施工阶段"),
        raises(lambda: build_box_grillage_3d(**base,
                                             stage_unloads=[{"stage": 9, "node": n1, "dofs": "3"}]),
               "不存在的施工阶段"),
        raises(lambda: build_box_grillage_3d(**base,
                                             stage_unloads=[{"stage": 2, "node": 999999, "dofs": "3"}]),
               "不存在的节点"),
        raises(lambda: build_box_grillage_3d(**base,
                                             stage_unloads=[{"stage": 2, "node": n1, "dofs": "7"}]),
               "上限 6"),
        raises(lambda: build_box_grillage_3d(**base,
                                             stage_unloads=[{"stage": 2, "node": n1, "dofs": "3"},
                                                             {"stage": 2, "node": n1, "dofs": "2-3"}]),
               "重复卸荷"),
        raises(lambda: build_box_grillage_3d(**base,
                                             stage_unloads=[{"stage": 2, "elems": [999999]}]),
               "不存在的单元"),
        raises(lambda: build_box_grillage_3d(**base,
                                             stage_unloads=[{"stage": 2, "elems": [e_span3]}]),
               "未激活"),
        raises(lambda: build_box_grillage_3d(**base,
                                             stage_unloads=[{"stage": 2, "elems": [e1]},
                                                             {"stage": 2, "elems": [e1]}]),
               "重复卸荷单元"),
    ]
    check("3D 建造器拒绝无阶段/坏阶段节点/DOF7/重复/坏单元/未激活单元",
          all(bad), str(bad))

    doc0 = ModelDoc("grillage3d")
    keys = [f["key"] for row in doc0.param_rows() for f in row]
    check("ModelDoc grillage3d 暴露 stage_unloads_json 且默认零污染",
          "stage_unloads_json" in keys and not doc0.validate()
          and "*STAGE_UNLOAD" not in doc0.build().model.to_dat())

    doc = ModelDoc("grillage3d")
    doc.params.update({
        "lane": False, "stage_unloads_json": json.dumps(
            [{"stage": 2, "node": n1, "dofs": "3"},
             {"stage": 2, "elems": [e1]}]),
    })
    errs = doc.validate()
    built = doc.build().model
    payload = json.loads(json.dumps(doc.to_dict(), ensure_ascii=False))
    doc2 = ModelDoc.from_dict(payload)
    check("ModelDoc 3D 阶段卸荷校验通过、工程 JSON 往返且 .dat 逐位一致",
          not errs and "*STAGE_UNLOAD" in built.to_dat()
          and f"2 ELEM={e1}" in built.to_dat()
          and doc2.params["stage_unloads_json"] == doc.params["stage_unloads_json"]
          and doc2.build().model.to_dat() == built.to_dat(),
          "；".join(errs))

    bad_docs = []
    for mutate, needle in (
        (lambda d: d.params.__setitem__("stage_unloads_json", "{bad"), "JSON"),
        (lambda d: d.params.__setitem__("staged", False), "逐跨施工"),
        (lambda d: d.params.__setitem__(
            "stage_unloads_json", json.dumps([{"stage": 9, "node": n1, "dofs": "3"}])), "不存在"),
        (lambda d: d.params.__setitem__(
            "stage_unloads_json", json.dumps([{"stage": 2, "node": n1, "dofs": "7"}])), "1~6"),
    ):
        d = copy.deepcopy(doc)
        mutate(d)
        bad_docs.append(any(needle in e for e in d.validate()))
    check("ModelDoc 3D 对坏 JSON/未开逐跨施工/越界阶段/DOF7 给中文校验",
          all(bad_docs), str(bad_docs))


def group_real_kernels() -> None:
    print("\n[4] 真实 FEM-Eigen 2D/3D 阶段卸荷与直接删载/显式反向荷载对拍")
    from solve_2d import solve_2d, static_solver_available
    if not static_solver_available():
        print("  SKIP 真实 2D 阶段卸荷（缺 example_stage.exe / example_mixed.exe）")
    else:
        base = dict(span=10.0, n_spans=2, n_elem=4, udl_kN=10.0,
                    gravity=0.0, staged=True, lane=False)
        keep = build_beam_bridge(**base)
        unload = build_beam_bridge(
            **base, stage_unloads=[{"stage": 2, "elems": [1, 2]}])
        ref = copy.deepcopy(unload)
        ref.stages[0].elem_loads = []
        ref.stages[1].unloads = []
        with tempfile.TemporaryDirectory(prefix="bs_unload2d_") as td:
            tmp = Path(td)
            r_keep = solve_2d(keep, out_dir=tmp / "keep", dat_name="keep.dat")
            r_un = solve_2d(unload, out_dir=tmp / "un", dat_name="un.dat")
            r_ref = solve_2d(ref, out_dir=tmp / "ref", dat_name="ref.dat")
            keys = sorted(set(r_keep.final_beam) & set(r_un.final_beam)
                          & set(r_ref.final_beam))
            diff = max((abs(r_keep.final_beam[k][c] - r_un.final_beam[k][c])
                        for k in keys for c in ("N", "My", "Vz")), default=0.0)
            err = max((abs(r_un.final_beam[k][c] - r_ref.final_beam[k][c])
                       for k in keys for c in ("N", "My", "Vz")), default=1e9)
            check("真实 2D 阶段卸荷改变成桥内力且与直接删载模型对拍",
                  bool(keys) and diff > 1.0 and err < 1e-6,
                  f"diff={diff:.3g} err={err:.3g} keys={len(keys)}")

    try:
        import fem_eigen_3d
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实 3D 阶段卸荷（{exc}）")
        return
    if not fem_eigen_3d.fem_eigen_3d_available():
        print("  SKIP 真实 3D 阶段卸荷（缺 example_3d_grillage.exe）")
        return
    base = dict(spans=(10.0, 10.0, 10.0), B=6.0, n_lines=3, panel=5.0,
                q_deck=10e3, staged=True, lane_code="")
    m_keep = build_box_grillage_3d(**base)
    nxy = {n.id: n for n in m_keep.nodes}
    # 选边跨内非支承节点（x=5），避免选到支点节点上被直接约束掉的竖向荷载。
    node = next(
        ld.node for ld in m_keep.stages[0].loads
        if abs(nxy[ld.node].x - 5.0) < 1e-6 and abs(nxy[ld.node].y) < 1e-6)
    m_un = build_box_grillage_3d(
        **base, stage_unloads=[{"stage": 2, "node": node, "dofs": "3"}])
    # 3D 阶段是增量法：卸荷等价于在卸荷阶段施加被卸除累计值的相反数。
    # 注意它不是“从未施加过该荷载”（改变激活构型后的再分配不同）。
    removed_val = sum(
        float(ld.value) for ld in m_un.stages[0].loads
        if ld.node == node and ld.dof == 3)
    m_ref = copy.deepcopy(m_un)
    m_ref.stages[1].unloads = []
    m_ref.stages[1].loads.append(
        NodalLoad3D(node=node, dof=3, value=-removed_val))
    with tempfile.TemporaryDirectory(prefix="bs_unload3d_") as td:
        tmp = Path(td)
        r_keep = fem_eigen_3d.solve_3d(m_keep, tmp / "keep", "keep.dat")
        r_un = fem_eigen_3d.solve_3d(m_un, tmp / "un", "un.dat")
        r_ref = fem_eigen_3d.solve_3d(m_ref, tmp / "ref", "ref.dat")
        keys = sorted(set(r_keep["final_beam"]) & set(r_un["final_beam"])
                      & set(r_ref["final_beam"]))
        diff = max((abs(r_keep["final_beam"][k][c] - r_un["final_beam"][k][c])
                    for k in keys for c in ("N", "Vy", "Vz", "T", "My", "Mz")),
                   default=0.0)
        err = max((abs(r_un["final_beam"][k][c] - r_ref["final_beam"][k][c])
                   for k in keys for c in ("N", "Vy", "Vz", "T", "My", "Mz")),
                  default=1e9)
        check("真实 3D 阶段卸荷改变成桥内力且与显式反向卸载荷载对拍",
              bool(keys) and diff > 1.0 and err < 1e-6,
              f"node={node} diff={diff:.3g} err={err:.3g} keys={len(keys)}")


def main() -> int:
    group_parsers()
    group_2d()
    group_3d()
    group_real_kernels()
    passed = sum(1 for _, ok, _ in CHECKS if ok)
    print("\n" + "=" * 74)
    print(f"  {passed}/{len(CHECKS)} 通过")
    print("=" * 74)
    return 0 if passed == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
