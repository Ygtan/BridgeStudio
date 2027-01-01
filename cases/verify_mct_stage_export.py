#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 111 批：Midas MCT ``*STAGE`` 施工阶段导出回写守卫。

覆盖：
1. canonical ``stages`` 保留阶段激活/钝化、增量节点/单元荷载、边界启停与不支持特征；
2. 多阶段线性非时变子集写出 ``*GROUP``/``*BNDR-GROUP``/``*CONSTRAINT``/``*LOAD-GROUP``/
   ``*STLDCASE``/``*USE-STLD``/``*STAGE``，并可回读为等价 ``Stage3D``；
3. 单阶段模型保持旧静态导出（不写 ``*STAGE``，零污染）；
4. 卸荷、重力/自重、温度、龄期、新增支座、强制位移、预应力、非 BEAM 分布荷载、
   未激活节点荷载、同节点不同 DOF 边界排程等显式回退静态汇总并告警；
5. 真实 FEM-Eigen 3D：阶段前缀闭式解、边界启停、延迟激活与 MCT 往返逐值一致。
"""
from __future__ import annotations

import math
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
    sys.path.insert(0, str(ROOT / "scripts" / "verify"))  # verify_* 已迁入 scripts/verify（2026-12-28）

from console_utf8 import setup_console  # noqa: E402

setup_console()

import export_formats as EF  # noqa: E402
import mct_io  # noqa: E402
from model_spec_3d import (  # noqa: E402
    Boundary3D, Element3D, ElemTypeDef3D, Material3D, ModelSpec3D,
    NodalLoad3D, Node3D, Prestress3D, RealConst3D, Stage3D, StageBoundary3D,
    StageElemLoad3D, StageElemTemp3D, StageGravity3D, StageSelfWeight3D,
    StageUnload3D, validate_model_3d,
)

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  [{detail}]" if detail else ""))


def near(a: float, b: float, rel: float = 1e-8, abs_: float = 1e-10) -> bool:
    return abs(a - b) <= max(abs_, rel * max(abs(a), abs(b)))


E = 2.0e11
EI = E * 1.0e-4


def _base_model(*, kind: str = "BEAM", boundaries: list[Boundary3D] | None = None,
                stages: list[Stage3D] | None = None) -> ModelSpec3D:
    return ModelSpec3D(
        title="stage_export",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=2.0, y=0.0, z=0.0),
               Node3D(id=3, x=4.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=E, dens=0.0)],
        reals=[RealConst3D(id=1, A=0.01, IY=1.0e-4, IZ=1.0e-4,
                           J=2.0e-4, G=E / 2.6)],
        etypes=[ElemTypeDef3D(id=1, kind=kind, mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=1, n1=2, n2=3)],
        boundaries=list(boundaries if boundaries is not None else [
            Boundary3D(node=1, dofs=(1, 6)),
            Boundary3D(node=2, dofs=(3, 3)),
        ]),
        stages=list(stages or []),
    )


def _comprehensive_model() -> ModelSpec3D:
    """3 阶段、激活/荷载/边界启停，线性非时变可表达。"""
    return _base_model(stages=[
        Stage3D(
            id=1, activate=[1, 2],
            loads=[NodalLoad3D(node=3, dof=3, value=-1000.0)],
            elem_loads=[StageElemLoad3D(elems=[1, 2], dir="GZ",
                                        q1=-2000.0, q2=-2500.0)],
            removed_boundaries=[StageBoundary3D(node=2, dofs=(3, 3))],
        ),
        Stage3D(
            id=2,
            loads=[NodalLoad3D(node=2, dof=3, value=600.0)],
            elem_loads=[StageElemLoad3D(elems=[1], dir="GX",
                                        q1=100.0, q2=100.0)],
        ),
        Stage3D(
            id=3,
            loads=[NodalLoad3D(node=3, dof=3, value=400.0)],
            removed_boundaries=[StageBoundary3D(node=2, dofs=(3, 3))],
        ),
    ])


def _write_read(m: ModelSpec3D, tmp: Path, stem: str) -> tuple[list[str], str, mct_io.MctImport]:
    p = tmp / f"{stem}.mct"
    w = mct_io.write_mct(m, p)
    txt = p.read_text(encoding="utf-8")
    return w, txt, mct_io.read_mct_text(txt, title=stem)


def _stage_loads(s: Stage3D) -> dict[tuple[int, int], float]:
    out: dict[tuple[int, int], float] = {}
    for ld in s.loads:
        key = (int(ld.node), int(ld.dof))
        out[key] = out.get(key, 0.0) + float(ld.value)
    return {k: v for k, v in out.items() if abs(v) > 0.0}


def _stage_elemq(s: Stage3D) -> dict[tuple[int, str], tuple[float, float]]:
    out: dict[tuple[int, str], tuple[float, float]] = {}
    for el in s.elem_loads:
        for eid in el.elems:
            key = (int(eid), str(el.dir).upper())
            old = out.get(key, (0.0, 0.0))
            out[key] = (old[0] + float(el.q1), old[1] + float(el.q2))
    return {k: v for k, v in out.items() if v != (0.0, 0.0)}


def _rem_pairs(s: Stage3D) -> set[tuple[int, int]]:
    return {
        (int(b.node), d)
        for b in s.removed_boundaries
        for d in range(int(b.dofs[0]), int(b.dofs[1]) + 1)
    }


def _stage_signature(m: ModelSpec3D) -> list[dict[str, object]]:
    active: set[int] = set()
    out: list[dict[str, object]] = []
    for s in m.stages:
        active = (active | set(int(x) for x in s.activate)) - set(
            int(x) for x in s.deactivate)
        out.append({
            "active": sorted(active),
            "loads": _stage_loads(s),
            "elemq": _stage_elemq(s),
            "removed": _rem_pairs(s),
        })
    return out


def _signatures_close(a: list[dict[str, object]], b: list[dict[str, object]]) -> bool:
    if len(a) != len(b):
        return False
    for x, y in zip(a, b):
        if x["active"] != y["active"] or x["removed"] != y["removed"]:
            return False
        lx = x["loads"]; ly = y["loads"]
        if not isinstance(lx, dict) or not isinstance(ly, dict):
            return False
        if set(lx) != set(ly) or any(not near(lx[k], ly[k], 1e-10, 1e-10) for k in lx):
            return False
        ex = x["elemq"]; ey = y["elemq"]
        if not isinstance(ex, dict) or not isinstance(ey, dict):
            return False
        if set(ex) != set(ey):
            return False
        for k in ex:
            if not (near(ex[k][0], ey[k][0], 1e-10, 1e-10)
                    and near(ex[k][1], ey[k][1], 1e-10, 1e-10)):
                return False
    return True


def offline_canonical() -> None:
    print("[1] canonical 阶段字段、单阶段零污染与多阶段写出（离线）")
    m = _comprehensive_model()
    cv, _ = EF.to_canonical(m)
    st = cv.get("stages") or []
    check("to_canonical 携带 3 个 stages，保留激活/荷载/边界与不支持标志",
          len(st) == 3
          and st[0]["id"] == 1 and st[1]["id"] == 2 and st[2]["id"] == 3
          and st[0]["activate"] == [1, 2]
          and st[0]["loads"] == [{"node": 3, "dof": 3, "value": -1000.0}]
          and st[0]["elem_loads"][0]["dir"] == "GZ"
          and st[0]["removed_boundaries"] == [
              {"node": 2, "dofs": [3, 3], "value": 0.0}]
          and not any(bool(x[k]) for x in st for k in (
              "has_unloads", "has_gravity", "has_temperature",
              "has_prestress", "has_time")),
          f"n={len(st)} flags={[sorted(x) for x in st[:1]]}")

    single = _base_model(stages=[Stage3D(
        id=1, activate=[1, 2],
        loads=[NodalLoad3D(node=3, dof=3, value=-1000.0)])])
    with tempfile.TemporaryDirectory(prefix="bs_stage_exp_off_") as td:
        tmp = Path(td)
        _w, single_txt, single_back = _write_read(single, tmp, "single")
        check("单阶段模型保持旧静态导出：不写 *STAGE 且回读为单阶段",
              "*STAGE" not in single_txt and "*GROUP" not in single_txt
              and "*CONLOAD" in single_txt and single_back.ok
              and len(single_back.model.stages) == 1,
              f"stages={len(single_back.model.stages)}")

        w, txt, imp = _write_read(m, tmp, "multi")
        want_bits = ["*GROUP", "*BNDR-GROUP", "*LOAD-GROUP", "*STLDCASE",
                     "*USE-STLD", "*CONLOAD", "*BEAMLOAD", "*STAGE"]
        check("多阶段写出 *GROUP/*BNDR-GROUP/*LOAD-GROUP/*STLDCASE/*USE-STLD/*STAGE",
              all(b in txt for b in want_bits)
              and not any("未写 *STAGE" in x for x in w)
              and any("MCT *STAGE：3 个施工阶段已写出" in x for x in w),
              str([x for x in w if "STAGE" in x][-2:]))
        check("阶段按顺序写为 CS1..CS3",
              all(f"NAME=CS{i}," in txt for i in (1, 2, 3))
              and "CS4" not in txt,
              str([ln for ln in txt.splitlines() if "NAME=" in ln]))
        check("结构组/边界组/荷载组行写出 Midas 可读格式",
              "AE1, 1to3, 1to2, 0" in txt
              and "*BNDR-GROUP\nBG1, 0" in txt
              and "1, 111111, \n" in txt
              and "2, 001000, BG1" in txt
              and "S1_L, CS, BridgeStudio 施工阶段荷载组 1" in txt
              and "3, 0, 0, -1000, 0, 0, 0, S1_L" in txt
              and "1to2, BEAM, UNILOAD, GZ" in txt
              and "0, -2000, 1, -2500, 0, 0, 0, 0, S1_L" in txt,
              txt[txt.find("*GROUP"):txt.find("*LOAD-GROUP")][:260])
        check("阶段块含 AELEM/ABNDR/DBNDR/ALOAD 且回读无 errors/losses",
              "  AELEM=AE1, 0" in txt
              and "  ABNDR=BG1, DEFORMED" in txt
              and "  DBNDR=BG1" in txt
              and "  ALOAD=S1_L, FIRST" in txt
              and imp.ok and not imp.errors and not imp.losses
              and len(imp.model.stages) == 3
              and not validate_model_3d(imp.model)[0],
              f"errs={imp.errors} losses={imp.losses} stages={len(imp.model.stages)}")
        check("MCT 往返后各阶段激活/荷载/单元荷载/removed_boundaries 与原模型一致",
              _signatures_close(_stage_signature(m), _stage_signature(imp.model)),
              f"orig={_stage_signature(m)[0]} back={_stage_signature(imp.model)[0]}")

        import verify_mct_stage as V  # 复用第 104 批真实 MCT 阶段样例
        imported_cases = [
            ("N,M P+Q+自重与 DLOAD", V._stage_load_mct("N, M")),
            ("边界组 ABNDR/DBNDR", V._boundary_stage_mct()),
            ("延迟激活单元承接", V._delayed_elem_mct()),
            ("重叠荷载组仅卸 Q1", V._overlap_load_mct()),
        ]
        for idx, (label, src) in enumerate(imported_cases, start=1):
            m0 = mct_io.read_mct_text(src, title=label).model
            _w, out, back = _write_read(m0, tmp, f"imported_{idx}")
            check(f"MCT 导入阶段模型回写再读等价：{label}",
                  back.ok and not back.losses and "*STAGE" in out
                  and _signatures_close(_stage_signature(m0),
                                        _stage_signature(back.model)),
                  f"errs={back.errors} losses={back.losses[:1]}")


def offline_activation_and_edges() -> None:
    print("\n[2] 钝化、再激活回退、无荷载阶段与不支持特征回退（离线）")
    deact_m = _base_model(stages=[
        Stage3D(id=1, activate=[1, 2]),
        Stage3D(id=2, deactivate=[2]),
    ])
    with tempfile.TemporaryDirectory(prefix="bs_stage_exp_edge_") as td:
        tmp = Path(td)
        _w, dtxt, dimp = _write_read(deact_m, tmp, "deact")
        check("单调钝化：AE1/DE2 写出且回读逐阶段激活集一致",
              "AE1, 1to3, 1to2, 0" in dtxt
              and "DE2, 2to3, 2, 0" in dtxt
              and "*LOAD-GROUP" not in dtxt and "*STLDCASE" not in dtxt
              and dimp.ok and not dimp.losses
              and _signatures_close(_stage_signature(deact_m),
                                    _stage_signature(dimp.model)),
              f"errs={dimp.errors} stages={len(dimp.model.stages)}")

        # 全阶段激活的基座约束不建组；仅启停节点建 BG1
        no_rem = _base_model(stages=[
            Stage3D(id=1, activate=[1, 2], loads=[NodalLoad3D(node=3, dof=3, value=-1.0)]),
            Stage3D(id=2, loads=[NodalLoad3D(node=3, dof=3, value=-2.0)]),
        ])
        _w, ntxt, nimp = _write_read(no_rem, tmp, "norem")
        check("无边界启停：不写 *BNDR-GROUP/ABNDR，基础约束仍保留",
              "*BNDR-GROUP" not in ntxt and "ABNDR=" not in ntxt
              and "*CONSTRAINT" in ntxt and nimp.ok
              and _signatures_close(_stage_signature(no_rem), _stage_signature(nimp.model)),
              ntxt[ntxt.find("*CONSTRAINT"):ntxt.find("*LOAD-GROUP")].strip())

        # 各类不支持特征 → 不写 *STAGE，显式 warning 并保留静态汇总
        cases: list[tuple[str, ModelSpec3D, str, dict[str, object]]] = []
        react_m = _base_model(stages=[
            Stage3D(id=1, activate=[1, 2]),
            Stage3D(id=2, deactivate=[2]),
            Stage3D(id=3, activate=[2]),
        ])
        cases.append(("钝化后再激活（Midas 组重入语义不确定）", react_m,
                      "重新激活已钝化单元", {}))
        node_react_m = ModelSpec3D(
            title="node_react",
            nodes=[Node3D(id=k, x=2.0 * (k - 1), y=0.0, z=0.0)
                   for k in (1, 2, 3, 4)],
            materials=[Material3D(id=1, E=E, dens=0.0)],
            reals=[RealConst3D(id=1, A=0.01, IY=1.0e-4, IZ=1.0e-4,
                               J=2.0e-4, G=E / 2.6)],
            etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
            elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                      Element3D(id=2, etype=1, n1=2, n2=3),
                      Element3D(id=3, etype=1, n1=3, n2=4)],
            boundaries=[Boundary3D(node=1, dofs=(1, 6))],
            stages=[Stage3D(id=1, activate=[1, 2]),
                    Stage3D(id=2, deactivate=[2]),
                    Stage3D(id=3, activate=[3])],
        )
        cases.append(("节点退出后再接入", node_react_m,
                      "重新接入已退出节点", {}))
        unload_m = _base_model(stages=[
            Stage3D(id=1, activate=[1, 2], loads=[NodalLoad3D(node=3, dof=3, value=-10.0)]),
            Stage3D(id=2, unloads=[StageUnload3D(node=3, dofs=(3, 3))]),
        ])
        cases.append(("阶段卸荷", unload_m, "STAGE_UNLOAD", {}))
        grav_m = _base_model(stages=[
            Stage3D(id=1, activate=[1, 2], gravity=StageGravity3D(gz=-9.806)),
            Stage3D(id=2, self_weights=[StageSelfWeight3D(rule="RHO", value=2500.0)]),
        ])
        cases.append(("阶段重力/自重", grav_m, "阶段重力/自重", {}))
        temp_m = _base_model(stages=[
            Stage3D(id=1, activate=[1, 2], uniform_temperature=10.0),
            Stage3D(id=2, element_temperatures=[StageElemTemp3D(
                elems=[1], kind="UNIFORM", dt=5.0)]),
        ])
        cases.append(("阶段温度", temp_m, "温度", {}))
        time_m = _base_model(stages=[
            Stage3D(id=1, activate=[1, 2], creep_dphi=0.5),
            Stage3D(id=2, time=10.0),
        ])
        cases.append(("龄期/徐变", time_m, "龄期/徐变", {}))
        add_b = _base_model(boundaries=[Boundary3D(node=1, dofs=(1, 6))], stages=[
            Stage3D(id=1, activate=[1, 2]),
            Stage3D(id=2, added_boundaries=[StageBoundary3D(node=2, dofs=(3, 3))]),
        ])
        cases.append(("阶段新增支座", add_b, "阶段新增支座", {}))
        settle_m = _base_model(boundaries=[
            Boundary3D(node=1, dofs=(1, 6)),
            Boundary3D(node=2, dofs=(3, 3), value=-0.005),
        ], stages=[Stage3D(id=1, activate=[1, 2]), Stage3D(id=2)])
        cases.append(("支座强制位移", settle_m, "支座强制位移", {}))
        prest_m = _base_model(stages=[
            Stage3D(id=1, activate=[1, 2]),
            Stage3D(id=2, prestress=[Prestress3D(elems=[1], P=1000.0)]),
        ])
        cases.append(("钢束/预应力", prest_m, "钢束/预应力", {}))
        truss_m = _base_model(kind="TRUSS", stages=[
            Stage3D(id=1, activate=[1, 2], elem_loads=[
                StageElemLoad3D(elems=[1], dir="GZ", q1=-10.0, q2=-10.0)]),
            Stage3D(id=2),
        ])
        cases.append(("TRUSS 分布荷载", truss_m, "只能写 BEAM", {}))
        late_load = _base_model(stages=[
            Stage3D(id=1, activate=[1], loads=[NodalLoad3D(node=3, dof=3, value=-1.0)]),
            Stage3D(id=2, activate=[2]),
        ])
        cases.append(("未激活节点荷载", late_load, "未接入结构节点", {}))
        diff_dof = _base_model(boundaries=[
            Boundary3D(node=1, dofs=(1, 6)),
            Boundary3D(node=2, dofs=(2, 3)),
        ], stages=[
            Stage3D(id=1, activate=[1, 2]),
            Stage3D(id=2, removed_boundaries=[StageBoundary3D(node=2, dofs=(2, 2))]),
        ])
        cases.append(("同节点不同 DOF 启停", diff_dof, "阶段启停不同", {}))
        sw_m = _base_model(stages=[
            Stage3D(id=1, activate=[1, 2], loads=[NodalLoad3D(node=3, dof=3, value=-1.0)]),
            Stage3D(id=2, loads=[NodalLoad3D(node=3, dof=3, value=-2.0)]),
        ])
        cases.append(("显式 *SELFWEIGHT", sw_m, "SELFWEIGHT", {"include_selfweight": True}))

        for label, model, needle, kw in cases:
            p = tmp / f"fallback_{len(CHECKS)}.mct"
            w = mct_io.write_mct(model, p, **kw)
            text = p.read_text(encoding="utf-8")
            check(f"不支持特征回退静态：{label} → 不写 *STAGE 且 warning 说明原因",
                  "*STAGE" not in text
                  and any("未写 *STAGE" in x and needle in x for x in w),
                  str([x for x in w if "未写 *STAGE" in x][:1]))


def real_kernel() -> None:
    print("\n[3] 真实 FEM-Eigen 3D：阶段闭式解与 MCT *STAGE 往返（无内核时 SKIP）")
    try:
        from fem_eigen_3d import fem_eigen_3d_available
        from solver_3d import solve
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实 MCT 阶段导出求解（{exc}）")
        return
    if not fem_eigen_3d_available():
        print("  SKIP 真实 MCT 阶段导出求解（缺 example_3d_grillage.exe）")
        return

    L = 4.0
    u_p = -10000.0 * L ** 3 / (3.0 * EI)
    with tempfile.TemporaryDirectory(prefix="bs_stage_exp_real_") as td:
        tmp = Path(td)

        # 1) 线性叠加两阶段：阶段1 -10000、阶段2 再 -5000
        add_m = _base_model(boundaries=[Boundary3D(node=1, dofs=(1, 6))], stages=[
            Stage3D(id=1, activate=[1, 2], loads=[NodalLoad3D(node=3, dof=3, value=-10000.0)]),
            Stage3D(id=2, loads=[NodalLoad3D(node=3, dof=3, value=-5000.0)]),
        ])
        _w, _t, add_back = _write_read(add_m, tmp, "add")
        r1 = solve(add_m.model_copy(update={"stages": add_m.stages[:1]}), out_dir=tmp / "a1")
        r2 = solve(add_m, out_dir=tmp / "a2")
        b1 = solve(add_back.model.model_copy(update={"stages": add_back.model.stages[:1]}),
                   out_dir=tmp / "ab1")
        b2 = solve(add_back.solve_model(), out_dir=tmp / "ab2")
        u1 = r1.final_disp.get((3, 3), math.nan)
        u2 = r2.final_disp.get((3, 3), math.nan)
        check("两阶段线性叠加端挠度命中 -P1L³/(3EI) 与 -(P1+P2)L³/(3EI)",
              near(u1, u_p, 2e-5, 1e-8) and near(u2, 1.5 * u_p, 2e-5, 1e-8),
              f"u1={u1:.9g} u2={u2:.9g} want={u_p:.9g}")
        du = max(abs(r2.final_disp[k] - b2.final_disp.get(k, 0.0))
                 for k in r2.final_disp)
        du1 = max(abs(r1.final_disp[k] - b1.final_disp.get(k, 0.0))
                  for k in r1.final_disp)
        check("两阶段 MCT 往返：阶段1/阶段2 位移逐值一致",
              add_back.ok and du1 < 1e-10 and du < 1e-10,
              f"du1={du1:.3g} du2={du:.3g}")

        # 2) 阶段支座启停：阶段1悬臂，阶段2加墩，阶段3拆墩再加载
        bnd_m = ModelSpec3D(
            title="bnd_stage_export",
            nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
                   Node3D(id=2, x=L, y=0.0, z=0.0)],
            materials=[Material3D(id=1, E=E, dens=0.0)],
            reals=[RealConst3D(id=1, A=0.01, IY=1.0e-4, IZ=1.0e-4,
                               J=2.0e-4, G=E / 2.6)],
            etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
            elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
            boundaries=[Boundary3D(node=1, dofs=(1, 6)),
                        Boundary3D(node=2, dofs=(3, 3))],
            stages=[
                Stage3D(id=1, activate=[1],
                        loads=[NodalLoad3D(node=2, dof=3, value=-10000.0)],
                        removed_boundaries=[StageBoundary3D(node=2, dofs=(3, 3))]),
                Stage3D(id=2,
                        loads=[NodalLoad3D(node=2, dof=3, value=-10000.0)]),
                Stage3D(id=3,
                        loads=[NodalLoad3D(node=2, dof=3, value=-10000.0)],
                        removed_boundaries=[StageBoundary3D(node=2, dofs=(3, 3))]),
            ],
        )
        _w, btxt, bnd_back = _write_read(bnd_m, tmp, "bnd")
        rb1 = solve(bnd_m.model_copy(update={"stages": bnd_m.stages[:1]}), out_dir=tmp / "b1")
        rb2 = solve(bnd_m.model_copy(update={"stages": bnd_m.stages[:2]}), out_dir=tmp / "b2")
        rb3 = solve(bnd_m, out_dir=tmp / "b3")
        ub = [rb1.final_disp.get((2, 3), math.nan),
              rb2.final_disp.get((2, 3), math.nan),
              rb3.final_disp.get((2, 3), math.nan)]
        check("阶段支座启停：悬臂→加墩锁住→拆墩再加载命中 u_p,u_p,2u_p",
              near(ub[0], u_p, 2e-5, 1e-8) and near(ub[1], u_p, 2e-5, 1e-8)
              and near(ub[2], 2.0 * u_p, 2e-5, 1e-8),
              f"u={ub} want={[u_p, u_p, 2*u_p]}")
        bnd_ok = bnd_back.ok
        max_du = 0.0
        max_db = 0.0
        for k in (1, 2, 3):
            x0 = solve(bnd_m.model_copy(update={"stages": bnd_m.stages[:k]}),
                       out_dir=tmp / f"x0_{k}")
            x1 = solve(bnd_back.model.model_copy(
                update={"stages": bnd_back.model.stages[:k]}), out_dir=tmp / f"x1_{k}")
            max_du = max(max_du, max(
                abs(x0.final_disp[kk] - x1.final_disp.get(kk, 0.0))
                for kk in x0.final_disp))
            max_db = max(max_db, max(
                abs((x0.final_beam.get(kk) or {}).get(c, 0.0)
                    - (x1.final_beam.get(kk) or {}).get(c, 0.0))
                for kk in set(x0.final_beam) & set(x1.final_beam)
                for c in ("N", "Vy", "Vz", "T", "My", "Mz")))
        check("边界启停往返：三阶段前缀位移与六分量逐值一致",
              bnd_ok and max_du < 1e-10 and max_db < 1e-4,
              f"dU={max_du:.3g} dB={max_db:.3g}")

        # 3) 延迟激活 + 阶段单元分布荷载（逐阶段增量，不误放大）
        delay_m = _base_model(boundaries=[Boundary3D(node=1, dofs=(1, 6))], stages=[
            Stage3D(id=1, activate=[1],
                    elem_loads=[StageElemLoad3D(elems=[1], dir="GZ",
                                                q1=-5000.0, q2=-5000.0)]),
            Stage3D(id=2, activate=[2],
                    elem_loads=[StageElemLoad3D(elems=[2], dir="GZ",
                                                q1=-5000.0, q2=-5000.0)]),
        ])
        _w, dtxt, delay_back = _write_read(delay_m, tmp, "delay")
        rd1 = solve(delay_m.model_copy(update={"stages": delay_m.stages[:1]}), out_dir=tmp / "d1")
        rd2 = solve(delay_m, out_dir=tmp / "d2")
        bd1 = solve(delay_back.model.model_copy(update={"stages": delay_back.model.stages[:1]}),
                    out_dir=tmp / "db1")
        bd2 = solve(delay_back.solve_model(), out_dir=tmp / "db2")
        dv1 = max(abs(rd1.final_disp[k] - bd1.final_disp.get(k, 0.0))
                  for k in rd1.final_disp)
        dv2 = max(abs(rd2.final_disp[k] - bd2.final_disp.get(k, 0.0))
                  for k in rd2.final_disp)
        check("延迟激活 + StageElemLoad：往返位移一致且阶段1单元2未提前受力",
              delay_back.ok and "AE1, 1to2, 1, 0" in dtxt
              and "AE2, 2to3, 2, 0" in dtxt and dv1 < 1e-10 and dv2 < 1e-10,
              f"dv1={dv1:.3g} dv2={dv2:.3g}")

        # 3b) 单调钝化结构组（DELEM，无再激活）经 MCT 往返后与原模型一致
        deact_m = _base_model(boundaries=[Boundary3D(node=1, dofs=(1, 6))], stages=[
            Stage3D(id=1, activate=[1, 2],
                    loads=[NodalLoad3D(node=3, dof=3, value=-10000.0)]),
            Stage3D(id=2, deactivate=[2]),
        ])
        _w, detxt, deact_back = _write_read(deact_m, tmp, "deact")
        rd0 = solve(deact_m, out_dir=tmp / "de0")
        rd1 = solve(deact_back.solve_model(), out_dir=tmp / "de1")
        ddu = abs(rd0.final_disp.get((2, 3), math.nan)
                  - rd1.final_disp.get((2, 3), math.nan))
        b0 = rd0.final_beam.get((1, "i")) or {}
        b1 = rd1.final_beam.get((1, "i")) or {}
        ddb = max(abs(b0.get(c, 0.0) - b1.get(c, 0.0))
                  for c in ("N", "Vy", "Vz", "T", "My", "Mz"))
        check("单调钝化结构组 DELEM 经 MCT 往返：保留节点位移与梁端六分量一致",
              deact_back.ok and "DE2, 2to3, 2, 0" in detxt
              and _stage_signature(deact_m)[1]["active"] == [1]
              and _stage_signature(deact_back.model)[1]["active"] == [1]
              and ddu < 1e-10 and ddb < 1e-4,
              f"dU={ddu:.3g} dB={ddb:.3g} active={_stage_signature(deact_back.model)[1]['active']}")

        # 4) 综合模型（节点力+单元荷载+边界启停）最终位移/六分量一致
        comp = _comprehensive_model()
        _w, _t, comp_back = _write_read(comp, tmp, "comp")
        rc0 = solve(comp, out_dir=tmp / "c0")
        rc1 = solve(comp_back.solve_model(), out_dir=tmp / "c1")
        max_uc = max(abs(rc0.final_disp[k] - rc1.final_disp.get(k, 0.0))
                     for k in rc0.final_disp)
        max_bc = max(
            abs((rc0.final_beam.get(k) or {}).get(c, 0.0)
                - (rc1.final_beam.get(k) or {}).get(c, 0.0))
            for k in set(rc0.final_beam) & set(rc1.final_beam)
            for c in ("N", "Vy", "Vz", "T", "My", "Mz"))
        check("综合三阶段模型 MCT 往返：位移与六分量逐值一致",
              comp_back.ok and max_uc < 1e-10 and max_bc < 1e-4,
              f"dU={max_uc:.3g} dB={max_bc:.3g}")


def main() -> int:
    offline_canonical()
    offline_activation_and_edges()
    real_kernel()
    passed = sum(1 for _, ok, _ in CHECKS if ok)
    print("\n" + "=" * 74)
    print(f"  {passed}/{len(CHECKS)} 通过")
    print("=" * 74)
    if passed != len(CHECKS):
        for name, ok, detail in CHECKS:
            if not ok:
                print(f"  FAIL  {name}  {detail}")
    return 0 if passed == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
