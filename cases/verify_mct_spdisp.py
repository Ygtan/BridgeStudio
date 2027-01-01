#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 110 批：Midas MCT *SPDISP 支座强制位移导入导出守卫。

覆盖：
1. *SPDISP NODE_LIST, FLAG, Dx..Rz, GROUP 解析；FLAG 六位 1/0；
2. 与 *CONSTRAINT 合并：已约束 DOF 按值拆分、未约束 DOF 自动补支承（与 Midas 一致）；
3. N,M / N,MM 平移换算（转动保持 rad）；未启用 DOF 非零、+STAGE、+LOCALAXIS、
   +弹性支承重叠、多强制位移工况、冲突重复、坏字段均显式 losses/errors；
4. canonical Boundary3D.value ↔ MCT *CONSTRAINT + *USE-STLD/*SPDISP 往返；
   全零边界零污染、纯沉降、CLOAD/BEAMLOAD 混合、多自由度与转动；
5. 真实 FEM-Eigen 3D：悬臂端强制挠度闭式解（端/中位移、转角、剪力、弯矩）
   与 MCT 往返逐值一致。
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

from console_utf8 import setup_console  # noqa: E402

setup_console()

import mct_io  # noqa: E402
from model_spec_3d import (  # noqa: E402
    Boundary3D, Element3D, ElemLoad3D, ElemTypeDef3D, Material3D, ModelSpec3D,
    NodalLoad3D, Node3D, RealConst3D, validate_model_3d,
)

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  [{detail}]" if detail else ""))


def near(a: float, b: float, rel: float = 1e-8, abs_: float = 1e-10) -> bool:
    return abs(a - b) <= max(abs_, rel * max(abs(a), abs(b)))


def _g(v: float) -> str:
    return f"{float(v):.10g}"


def _base_lines(*, unit: str = "N, M", constraints: list[str] | None = None,
                spring: bool = False) -> list[str]:
    if unit == "N, MM":
        E, A, IY, IZ, J = 2.0e5, 1.0e5, 1.0e10, 1.0e10, 2.0e10
        x = (0.0, 5000.0, 10000.0)
    else:
        E, A, IY, IZ, J = 2.0e11, 0.1, 0.01, 0.01, 0.02
        x = (0.0, 5.0, 10.0)
    lines = [
        "*VERSION", "9.6.5", "*UNIT", unit, "*STRUCTYPE",
        "0, 0, 9.806, 0, NO, NO", "*MATERIAL",
        f"1, USER, MAT1, 0, 0, 0, 0, NO, 0, 2, {_g(E)}, 0.25, 1e-5, 0, 0",
        "*SECTION", "1, VALUE, SEC1, CC, 0, 0, 0, 0, 0, 0",
        f"{_g(A)}, {_g(A)}, {_g(A)}, {_g(J)}, {_g(IY)}, {_g(IZ)}",
        "0, 0, 0, 0, 0, 0, 0, 0, 0, 0",
        "*NODE", f"1, {_g(x[0])}, 0, 0", f"2, {_g(x[1])}, 0, 0",
        f"3, {_g(x[2])}, 0, 0",
        "*ELEMENT", "1, BEAM, 1, 1, 1, 2, 0, 0, 0",
        "2, BEAM, 1, 1, 2, 3, 0, 0, 0",
    ]
    cs = constraints if constraints is not None else ["1, 111111,"]
    if cs:
        lines.append("*CONSTRAINT")
        lines.extend(cs)
    if spring:
        lines += ["*SPRING",
                  "3, LINEAR, 0, 0, 1e8, 0, 0, 0, Default, 0, 0, 0, 0, 0"]
    return lines


def _mct(*, unit: str = "N, M", constraints: list[str] | None = None,
         spring: bool = False, tail: str = "") -> str:
    lines = _base_lines(unit=unit, constraints=constraints, spring=spring)
    if tail.strip():
        lines.extend(tail.strip().splitlines())
    lines.append("*ENDDATA")
    return "\n".join(lines) + "\n"


def _tail(spdisp: str, *, constraints: list[str] | None = None,
          pre: str = "") -> str:
    lines = [
        "*STLDCASE", "SETTLE, D, Settlement",
        "*USE-STLD, SETTLE",
    ]
    if pre.strip():
        lines.extend(pre.strip().splitlines())
    lines += ["*SPDISP", "; NODE_LIST, FLAG, Dx, Dy, Dz, Rx, Ry, Rz, GROUP",
              spdisp.strip()]
    return "\n".join(lines)


def _bounds(model) -> dict[tuple[int, int], float]:
    out: dict[tuple[int, int], float] = {}
    for b in model.boundaries:
        if b.k > 0:
            continue
        for d in range(b.dofs[0], b.dofs[1] + 1):
            out[(int(b.node), d)] = float(b.value)
    return out


def _springs(model) -> list[tuple[int, int, int, float]]:
    return [(int(b.node), b.dofs[0], b.dofs[1], float(b.k))
            for b in model.boundaries if b.k > 0]


def _no_dup_warnings(model) -> bool:
    errors, warnings = validate_model_3d(model)
    return not errors and not any("重复约束" in w for w in warnings)


def _import_offline() -> None:
    print("[1] *SPDISP 导入：合并约束、自动支承、单位与 FLAG（离线）")
    imp = mct_io.read_mct_text(_mct(
        constraints=["1, 111111,", "3, 011000,"],
        tail=_tail("3, 001000, 0, 0, -0.005, 0, 0, 0,")))
    b = _bounds(imp.model)
    check("基础约束 Uy/Uz + SPDISP Dz=-0.005 拆成 Uy=0、Uz=-0.005",
          imp.ok and not imp.errors and not imp.losses
          and b.get((1, 1)) == 0.0 and b.get((3, 2)) == 0.0
          and near(b.get((3, 3), 0.0), -0.005)
          and not any("未识别" in x for x in imp.losses),
          f"bounds={b} errs={imp.errors} losses={imp.losses}")
    check("导入 notes 记录 *SPDISP 写入 Boundary3D.value，无重复约束警告",
          any("*SPDISP" in n and "Boundary3D.value" in n for n in imp.notes)
          and _no_dup_warnings(imp.model),
          str(imp.notes)[:180])

    auto = mct_io.read_mct_text(_mct(
        tail=_tail("3, 001000, 0, 0, -0.005, 0, 0, 0,")))
    check("未在 *CONSTRAINT 出现的 SPDISP DOF 自动补支承（Midas 语义）",
          auto.ok and near(_bounds(auto.model).get((3, 3), 0.0), -0.005)
          and _no_dup_warnings(auto.model),
          str(_bounds(auto.model)))

    multi = mct_io.read_mct_text(_mct(
        constraints=["1, 111111,", "3, 011000,"],
        tail=_tail("3, 111010, 0.01, 0, -0.02, 0, 0.003, 0,")))
    bm = _bounds(multi.model)
    check("FLAG=111010 合并多个 DOF：Dx=0.01、Dz=-0.02、Ry=0.003，未启用为 0",
          multi.ok and near(bm.get((3, 1), 0.0), 0.01)
          and near(bm.get((3, 2), 0.0), 0.0)
          and near(bm.get((3, 3), 0.0), -0.02)
          and near(bm.get((3, 5), 0.0), 0.003)
          and (3, 4) not in bm and (3, 6) not in bm
          and _no_dup_warnings(multi.model),
          str({k: v for k, v in bm.items() if k[0] == 3}))

    mm = mct_io.read_mct_text(_mct(
        unit="N, MM", constraints=["1, 111111,", "3, 011000,"],
        tail=_tail("3, 101010, 10, 0, -5, 0, 0.002, 0,")))
    bmm = _bounds(mm.model)
    check("N,MM：10 mm→0.01 m、-5 mm→-0.005 m，转角 0.002 rad 不缩放",
          mm.ok and near(bmm.get((3, 1), 0.0), 0.01)
          and near(bmm.get((3, 3), 0.0), -0.005)
          and near(bmm.get((3, 5), 0.0), 0.002),
          str({k: v for k, v in bmm.items() if k[0] == 3}))

    zero = mct_io.read_mct_text(_mct(
        constraints=["1, 111111,", "3, 011000,"],
        tail=_tail("3, 000000, 0, 0, 0, 0, 0, 0,")))
    check("FLAG=000000 是无操作，不增加支承",
          zero.ok and _bounds(zero.model)
          == {(1, 1): 0.0, (1, 2): 0.0, (1, 3): 0.0,
              (1, 4): 0.0, (1, 5): 0.0, (1, 6): 0.0,
              (3, 2): 0.0, (3, 3): 0.0},
          str(_bounds(zero.model)))

    group = mct_io.read_mct_text(_mct(
        constraints=["1, 111111,", "3, 011000,"],
        tail="*STLDCASE\nSETTLE, D, s\n*USE-STLD, SETTLE\n*SPDISP\n"
             "3, 001000, 0, 0, -0.005, 0, 0, 0, G1\n"
             "2, 001000, 0, 0, -0.001, 0, 0, 0, G2"))
    bg = _bounds(group.model)
    check("同一 *USE-STLD 下不同 GROUP 是荷载组，不误判为多个强制位移工况",
          group.ok and near(bg.get((3, 3), 0.0), -0.005)
          and near(bg.get((2, 3), 0.0), -0.001)
          and not any("多个带 *SPDISP" in x for x in group.losses),
          str(group.losses))

    bad = mct_io.read_mct_text(_mct(
        constraints=["1, 111111,", "3, 011000,"],
        tail=_tail("3, 001000, 0, 0, -0.005, 0.01, 0, 0,")))
    check("FLAG 未启用 DOF 给了非零位移 → loss，不猜忽略/生效",
          bad.ok and any("FLAG 未启用" in x for x in bad.losses)
          and near(_bounds(bad.model).get((3, 3), 0.0), 0.0),
          str(bad.losses))

    print("\n[2] 冲突、多工况、阶段/局部轴/弹簧与零污染（离线）")
    cases_multi = mct_io.read_mct_text(_mct(
        constraints=["1, 111111,", "3, 011000,"],
        tail="*STLDCASE\nLC1, D, s1\nLC2, D, s2\n*USE-STLD, LC1\n"
             "*SPDISP\n3, 001000, 0, 0, -0.005, 0, 0, 0,\n"
             "*USE-STLD, LC2\n*SPDISP\n3, 001000, 0, 0, -0.010, 0, 0, 0,"))
    check("两个带 *SPDISP 的荷载工况 → 显式 loss，不合并或猜值",
          cases_multi.ok
          and any("多个带 *SPDISP 的荷载工况" in x
                  for x in cases_multi.losses)
          and near(_bounds(cases_multi.model).get((3, 3), 0.0), 0.0),
          str(cases_multi.losses))

    conf = mct_io.read_mct_text(_mct(
        constraints=["1, 111111,", "3, 011000,"],
        tail=_tail("3, 001000, 0, 0, -0.005, 0, 0, 0,\n"
                   "3, 001000, 0, 0, -0.010, 0, 0, 0,")))
    same = mct_io.read_mct_text(_mct(
        constraints=["1, 111111,", "3, 011000,"],
        tail=_tail("3, 001000, 0, 0, -0.005, 0, 0, 0,\n"
                   "3, 001000, 0, 0, -0.005, 0, 0, 0,")))
    check("同节点同 DOF 冲突位移 → errors；完全相同重复定义可合并",
          not conf.ok and any("重复定义不同强制位移" in e for e in conf.errors)
          and same.ok and near(_bounds(same.model).get((3, 3), 0.0), -0.005),
          f"conf={conf.errors[:1]} same={same.errors[:1]}")

    bad_rows = [
        ("FLAG 长度不足", "3, 00100, 0, 0, -0.005, 0, 0, 0,", "FLAG"),
        ("位移非数值", "3, 001000, 0, 0, abc, 0, 0, 0,", "非有限数值"),
        ("未知节点", "9, 001000, 0, 0, -0.005, 0, 0, 0,", "不存在的节点"),
        ("字段不足", "3, 001000, 0, 0,", "字段不足"),
    ]
    for label, row, needle in bad_rows:
        x = mct_io.read_mct_text(_mct(tail=_tail(row)))
        check(f"*SPDISP {label} → errors",
              not x.ok and any(needle in e for e in x.errors),
              str(x.errors[:1]))

    stage_txt = _mct(constraints=[], tail=(
        "*GROUP\nALL, 1to3, 1to2, 0\n*BNDR-GROUP\nFIX, 0\n"
        "*LOAD-GROUP\nP\n*STLDCASE\nP, CS, load\n"
        "*CONSTRAINT\n1, 111111, FIX\n*USE-STLD, P\n*CONLOAD\n"
        "2, 0, 0, -1000, 0, 0, 0, P\n*STAGE\n"
        "  NAME=CS1, 5, YES, YES, NO, 5\n"
        "  AELEM=ALL, 7\n"
        "  ABNDR=FIX, DEFORMED\n"
        "  ALOAD=P, FIRST\n"
        "*USE-STLD, SETTLE\n*SPDISP\n"
        "3, 001000, 0, 0, -0.005, 0, 0, 0,"))
    stage_imp = mct_io.read_mct_text(stage_txt)
    check("*STAGE + *SPDISP → 显式 loss，不把强制位移并入阶段",
          stage_imp.ok and len(stage_imp.model.stages) == 1
          and any("*STAGE" in x and "*SPDISP" in x for x in stage_imp.losses)
          and not any(b.value != 0.0 for b in stage_imp.model.boundaries),
          f"errs={stage_imp.errors} losses={stage_imp.losses}")

    local_txt = _mct(tail=_tail(
        "3, 001000, 0, 0, -0.005, 0, 0, 0,",
        pre="*LOCALAXIS\n3, 1, 0, 0, 0"))
    loc = mct_io.read_mct_text(local_txt)
    check("*LOCALAXIS + *SPDISP → loss，不按全局轴错误套用",
          loc.ok and any("*SPDISP" in x and "*LOCALAXIS" in x for x in loc.losses)
          and near(_bounds(loc.model).get((3, 3), 0.0), 0.0),
          str(loc.losses))

    spring_txt = _mct(
        constraints=["1, 111111,"], spring=True,
        tail=_tail("3, 001000, 0, 0, -0.005, 0, 0, 0,"))
    sp_imp = mct_io.read_mct_text(spring_txt)
    check("SPDISP 与 *SPRING 同 DOF 重叠 → loss，保留弹簧不硬改约束",
          sp_imp.ok and len(_springs(sp_imp.model)) == 1
          and (3, 3) not in _bounds(sp_imp.model)
          and any("弹性支承重叠" in x for x in sp_imp.losses),
          f"bounds={_bounds(sp_imp.model)} losses={sp_imp.losses}")

    plain = mct_io.read_mct_text(_mct(
        constraints=["1, 111111,", "3, 011000,"],
        tail="*STLDCASE\nDL, D, d\n*USE-STLD, DL\n*CONLOAD\n"
             "2, 0, 0, -1000, 0, 0, 0,"))
    check("无 *SPDISP 零污染：无 SPDISP loss/note，边界保持原样",
          plain.ok and not any("SPDISP" in x for x in plain.losses)
          and not any("SPDISP" in x for x in plain.notes)
          and _bounds(plain.model)
          == {(1, 1): 0.0, (1, 2): 0.0, (1, 3): 0.0,
              (1, 4): 0.0, (1, 5): 0.0, (1, 6): 0.0,
              (3, 2): 0.0, (3, 3): 0.0},
          str(plain.losses))


def _export_model(boundaries: list[Boundary3D], *,
                  loads: list[NodalLoad3D] | None = None,
                  elem_loads: list[ElemLoad3D] | None = None) -> ModelSpec3D:
    return ModelSpec3D(
        title="spdisp_export",
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=5, y=0, z=0),
               Node3D(id=3, x=10, y=0, z=0)],
        materials=[Material3D(id=1, E=2.0e11, dens=0.0)],
        reals=[RealConst3D(id=1, A=0.1, IY=0.01, IZ=0.01, J=0.02,
                           G=2.0e11 / 2.6)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=1, n1=2, n2=3)],
        boundaries=boundaries, loads=list(loads or []),
        elem_loads=list(elem_loads or []),
    )


def _write_read(model: ModelSpec3D, tmp: Path, stem: str,
                ) -> tuple[list[str], str, mct_io.MctImport, Path]:
    p = tmp / f"{stem}.mct"
    w = mct_io.write_mct(model, p)
    txt = p.read_text(encoding="utf-8")
    return w, txt, mct_io.read_mct_text(txt, title=stem), p


def _export_offline() -> None:
    print("\n[3] *SPDISP 导出、回读与边界组合（离线）")
    base_b = [
        Boundary3D(node=1, dofs=(1, 6)),
        Boundary3D(node=3, dofs=(2, 2)),
        Boundary3D(node=3, dofs=(3, 3), value=-0.005),
    ]
    m = _export_model(base_b)
    with tempfile.TemporaryDirectory(prefix="bs_spdisp_exp_") as td0:
        tmp = Path(td0)
        w, txt, imp, _ = _write_read(m, tmp, "basic")
        check("导出不再把支座沉降报成未导出：写 *CONSTRAINT 与 *SPDISP",
              "*CONSTRAINT" in txt and "*SPDISP" in txt
              and "1, 111111," in txt
              and "3, 011000, 0, 0, -0.005, 0, 0, 0, " in txt
              and not any("SPECIFIED-DISPLACEMENT" in x for x in w)
              and not any("不生成强制位移" in x for x in w)
              and any("支座强制位移写入 *SPDISP" in x for x in w),
              str([x for x in w if "位移" in x]))
        check("回读边界值一致且无重复约束警告",
              imp.ok and near(_bounds(imp.model).get((3, 3), 0.0), -0.005)
              and near(_bounds(imp.model).get((3, 2), 1.0), 0.0)
              and _no_dup_warnings(imp.model),
              f"errs={imp.errors} bounds={_bounds(imp.model)}")

        zero_b = [Boundary3D(node=1, dofs=(1, 6)),
                  Boundary3D(node=3, dofs=(2, 3))]
        _, ztxt, zimp, _ = _write_read(_export_model(zero_b), tmp, "zero")
        check("全零约束保持旧输出：只写 *CONSTRAINT，不写 *SPDISP",
              "*CONSTRAINT" in ztxt and "*SPDISP" not in ztxt
              and "3, 011000," in ztxt and zimp.ok,
              ztxt[-180:])

        only_m = _export_model([
            Boundary3D(node=1, dofs=(1, 6)),
            Boundary3D(node=3, dofs=(3, 3), value=-0.005),
        ])
        w0, t0, i0, _ = _write_read(only_m, tmp, "only")
        check("纯沉降模型（无节点力/梁载）仍声明 STLDCASE/USE-STLD 并写 *SPDISP",
              "*STLDCASE" in t0 and "*USE-STLD, DL" in t0
              and "*SPDISP" in t0 and i0.ok
              and near(_bounds(i0.model).get((3, 3), 0.0), -0.005)
              and any("D/*Boundary" in x and "边界位移" in x for x in w0),
              str([x for x in w0 if "强制位移" in x]))

        mixed_m = _export_model(
            [Boundary3D(node=1, dofs=(1, 6)),
             Boundary3D(node=3, dofs=(2, 2)),
             Boundary3D(node=3, dofs=(3, 3), value=-0.005)],
            loads=[NodalLoad3D(node=2, dof=3, value=-1000.0)])
        _, mt, mi, _ = _write_read(mixed_m, tmp, "mixed")
        check("CLOAD 与 *SPDISP 同在 DL 工况，回读同时保留荷载与边界值",
              mi.ok and "*CONLOAD" in mt and "*SPDISP" in mt
              and len(mi.model.loads) == 1
              and near(_bounds(mi.model).get((3, 3), 0.0), -0.005)
              and "2, 0, 0, -1000, 0, 0, 0," in mt,
              f"loads={len(mi.model.loads)} bounds={_bounds(mi.model)}")

        beam_m = _export_model(
            [Boundary3D(node=1, dofs=(1, 6)),
             Boundary3D(node=3, dofs=(2, 2)),
             Boundary3D(node=3, dofs=(3, 3), value=-0.005)],
            elem_loads=[ElemLoad3D(e_from=1, e_to=2, dir="GZ",
                                   q1=-2000.0, q2=-2000.0)])
        _, bt, bi, _ = _write_read(beam_m, tmp, "beam_mix")
        bstage = bi.model.stages[0] if bi.model.stages else None
        belems = list(bstage.elem_loads) if bstage is not None else []
        check("BEAMLOAD 与 *SPDISP 同在 DL 工况：*LOAD-GROUP/组名与回读均保留",
              bi.ok and "*LOAD-GROUP" in bt and "\nDL\n" in bt
              and "*BEAMLOAD" in bt and "*SPDISP" in bt
              and "3, 011000, 0, 0, -0.005, 0, 0, 0, DL" in bt
              and near(_bounds(bi.model).get((3, 3), 0.0), -0.005)
              and len(belems) == 2
              and all(el.dir == "GZ" and near(el.q1, -2000.0)
                      and near(el.q2, -2000.0) for el in belems),
              f"stage_elem_loads={len(belems)} bounds={_bounds(bi.model)}")

        rot_m = _export_model([
            Boundary3D(node=1, dofs=(1, 6)),
            Boundary3D(node=3, dofs=(5, 5), value=0.001),
        ])
        _, rt, ri, _ = _write_read(rot_m, tmp, "rot")
        check("转动 SPDISP：FLAG=000010、Ry=0.001 rad 原样往返",
              "3, 000010, 0, 0, 0, 0, 0.001, 0, " in rt
              and ri.ok and near(_bounds(ri.model).get((3, 5), 0.0), 0.001),
              str(_bounds(ri.model)))

        range_m = _export_model([
            Boundary3D(node=1, dofs=(1, 6)),
            Boundary3D(node=3, dofs=(2, 3), value=-0.005),
        ])
        _, gt, gi, _ = _write_read(range_m, tmp, "range")
        check("Boundary3D 区间 (2,3) 同值 -0.005 → *SPDISP FLAG=011000 两分量",
              "3, 011000, 0, -0.005, -0.005, 0, 0, 0, " in gt
              and gi.ok and near(_bounds(gi.model).get((3, 2), 0.0), -0.005)
              and near(_bounds(gi.model).get((3, 3), 0.0), -0.005),
              f"bounds={_bounds(gi.model)}")

        multi_m = _export_model([
            Boundary3D(node=1, dofs=(1, 6)),
            Boundary3D(node=3, dofs=(2, 2)),
            Boundary3D(node=3, dofs=(3, 3), value=-0.005),
            Boundary3D(node=3, dofs=(5, 5), value=0.001),
        ])
        _, ut, ui, _ = _write_read(multi_m, tmp, "multi")
        check("同节点不同强制位移合并为一条 SPDISP（011010）并完整回读",
              "3, 011010, 0, 0, -0.005, 0, 0.001, 0, " in ut
              and ui.ok and near(_bounds(ui.model).get((3, 5), 0.0), 0.001),
              str({k: v for k, v in _bounds(ui.model).items() if k[0] == 3}))


def _real_kernel() -> None:
    print("\n[4] 真实 FEM-Eigen 3D：SPDISP 悬臂闭式解与 MCT 往返（无内核时 SKIP）")
    try:
        from fem_eigen_3d import fem_eigen_3d_available
        from solver_3d import solve
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实 MCT SPDISP ({exc})")
        return
    if not fem_eigen_3d_available():
        print("  SKIP 真实 MCT SPDISP（缺 example_3d_grillage.exe）")
        return

    with tempfile.TemporaryDirectory(prefix="bs_spdisp_real_") as td0:
        tmp = Path(td0)
        mct_txt = _mct(
            tail=_tail("3, 001000, 0, 0, -0.005, 0, 0, 0,"))
        imp = mct_io.read_mct_text(mct_txt, title="cantilever")
        r = solve(imp.solve_model(), out_dir=tmp / "mct")
        dz_tip = r.final_disp.get((3, 3), math.nan)
        dz_mid = r.final_disp.get((2, 3), math.nan)
        ry_tip = r.final_disp.get((3, 5), math.nan)
        b1 = r.final_beam.get((1, "i")) or {}
        check("MCT 导入的悬臂端强制位移：端 -0.005、跨中 -0.0015625 m、端转角 +0.00075 rad",
              imp.ok and near(dz_tip, -0.005, 1e-8)
              and near(dz_mid, -0.0015625, 1e-6)
              and near(ry_tip, 0.00075, 1e-6),
              f"tip={dz_tip:.8g} mid={dz_mid:.8g} ry={ry_tip:.8g}")
        check("SPDISP 闭式内力：固定端 Vz=+30000 N、My=+300000 N·m",
              near(b1.get("Vz", math.nan), 30000.0, 1e-7)
              and near(b1.get("My", math.nan), 300000.0, 1e-7),
              f"Vz={b1.get('Vz')} My={b1.get('My')}")

        m = _export_model([
            Boundary3D(node=1, dofs=(1, 6)),
            Boundary3D(node=3, dofs=(3, 3), value=-0.005),
        ])
        _, _, back, _ = _write_read(m, tmp, "roundtrip")
        r0 = solve(m, out_dir=tmp / "r0")
        r1 = solve(back.solve_model(), out_dir=tmp / "r1")
        max_du = max(abs(r0.final_disp[k] - r1.final_disp.get(k, 0.0))
                     for k in r0.final_disp)
        max_db = max(
            abs((r0.final_beam.get(k) or {}).get(c, 0.0)
                - (r1.final_beam.get(k) or {}).get(c, 0.0))
            for k in set(r0.final_beam) & set(r1.final_beam)
            for c in ("N", "Vy", "Vz", "T", "My", "Mz"))
        check("真实内核原模型 vs MCT 往返：位移与梁端六分量逐值一致",
              back.ok and max_du < 1e-10 and max_db < 1e-4,
              f"dU={max_du:.3g} dB={max_db:.3g}")

        mm = _export_model(
            [Boundary3D(node=1, dofs=(1, 6)),
             Boundary3D(node=3, dofs=(3, 3), value=-0.005)],
            loads=[NodalLoad3D(node=2, dof=3, value=-1000.0)])
        _, _, mb, _ = _write_read(mm, tmp, "mixed_rt")
        m0 = solve(mm, out_dir=tmp / "m0")
        m1 = solve(mb.solve_model(), out_dir=tmp / "m1")
        max_du2 = max(abs(m0.final_disp[k] - m1.final_disp.get(k, 0.0))
                      for k in m0.final_disp)
        max_db2 = max(
            abs((m0.final_beam.get(k) or {}).get(c, 0.0)
                - (m1.final_beam.get(k) or {}).get(c, 0.0))
            for k in set(m0.final_beam) & set(m1.final_beam)
            for c in ("N", "Vy", "Vz", "T", "My", "Mz"))
        check("CLOAD + SPDISP 同工况 MCT 往返仍逐值一致",
              mb.ok and max_du2 < 1e-10 and max_db2 < 1e-4,
              f"dU={max_du2:.3g} dB={max_db2:.3g}")


def main() -> int:
    _import_offline()
    _export_offline()
    _real_kernel()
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
