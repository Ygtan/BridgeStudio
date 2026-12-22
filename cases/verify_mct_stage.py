#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 104 批：Midas MCT ``*STAGE`` 施工阶段导入守卫。

覆盖线性、非时变可表达子集：
1. ``*GROUP`` + ``AELEM/DELEM`` → ``Stage3D.activate/deactivate``；
2. ``*LOAD-GROUP`` + ``ALOAD/DLOAD`` → 增量节点力/单元分布荷载，DLOAD 反号卸荷，
   新激活单元自动承接已激活荷载组；
3. ``*SELFWEIGHT`` → ``StageElemLoad3D``（ρ·A·g·方向系数），与 *BEAMLOAD/*CONLOAD
   叠加并可精确反号卸除；
4. ``ABNDR/DBNDR`` 边界组持续启停 → 以基础约束全集 + 逐阶段 ``removed_boundaries``
   表达；
5. N,M / KN,M / N,MM 单位下 BEAMLOAD 均换算为 N/m；
6. ``*CPOSECT4CS`` / ``*STAGE-CTRL`` / ``*ANAL-CTRL`` / ABNDR=ORIGINAL /
   DELEM REDIST / STEP 等不可表达语义显式进入 losses/warnings，不静默等价；
7. 有 FEM-Eigen 3D 内核时用悬臂闭式解和阶段前缀求解验证真实主链。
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
from model_spec_3d import validate_model_3d  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  [{detail}]" if detail else ""))


def near(a: float, b: float, rel: float = 1e-8, abs_: float = 1e-10) -> bool:
    return abs(a - b) <= max(abs_, rel * max(abs(a), abs(b)))


def _stage_load_mct(unit: str = "N, M") -> str:
    """两单元 4 m 悬臂 + 三阶段：加载(P,Q,SW) → DLOAD 全卸 → 重加 P。"""
    if unit == "N, M":
        x2, x3 = "2", "4"
        E, sec_a, sec_i, sec_j = "2e11", "0.01", "1e-4", "2e-4"
        den, q, p, grav = "24515", "-5000", "-10000", "9.806"
    elif unit == "KN, M":
        x2, x3 = "2", "4"
        E, sec_a, sec_i, sec_j = "2e8", "0.01", "1e-4", "2e-4"
        den, q, p, grav = "24.515", "-5", "-10", "9.806"
    elif unit == "N, MM":
        x2, x3 = "2000", "4000"
        E, sec_a, sec_i, sec_j = "200000", "10000", "1e8", "2e8"
        den, q, p, grav = "2.4515e-5", "-5", "-10000", "9806"
    else:
        raise ValueError(unit)

    lines = [
        "*VERSION", "8.8.5", "*UNIT", unit, "*STRUCTYPE",
        f"0, 0, {grav}, 0, NO, NO",
        "*MATERIAL",
        f"1, USER, MAT1, 0, 0, 0, 0, NO, 0, 2, {E}, 0.3, 1e-5, {den}, 0",
        "*SECTION",
        "1, VALUE, SEC1, CC, 0, 0, 0, 0, 0, 0",
        f"{sec_a}, {sec_a}, {sec_a}, {sec_j}, {sec_i}, {sec_i}",
        "0, 0, 0, 0, 0, 0, 0, 0, 0, 0",
        "*NODE", "1, 0, 0, 0", f"2, {x2}, 0, 0", f"3, {x3}, 0, 0",
        "*ELEMENT",
        "1, BEAM, 1, 1, 1, 2, 0, 0, 0",
        "2, BEAM, 1, 1, 2, 3, 0, 0, 0",
        "*GROUP", "ALL, 1to3, 1to2, 0", "G1, 1 2, 1, 0", "G2, 2 3, 2, 0",
        "*BNDR-GROUP", "FIX, 0",
        "*LOAD-GROUP", "P", "Q", "SW",
        "*STLDCASE",
        "P, CS, Tip nodal", "Q, CS, Beam load", "SW, CS, Self weight",
        "*CONSTRAINT", "1, 111111, FIX",
        "*USE-STLD, P", "*CONLOAD",
        f"3, 0, 0, {p}, 0, 0, 0, P",
        "*USE-STLD, Q", "*BEAMLOAD",
        f"1to2, BEAM, UNILOAD, GZ, NO, NO, LY, , , , 0, {q}, 1, {q}, "
        "0, 0, 0, 0, Q, NO, 0, 0, NO,",
        "*USE-STLD, SW", "*SELFWEIGHT", "0, 0, -1, SW",
        "*STAGE",
        "  NAME=CS1, 10, YES, YES, NO, 5",
        "  AELEM=ALL, 7",
        "  ABNDR=FIX, DEFORMED",
        "  ALOAD=P, FIRST, Q, FIRST, SW, FIRST",
        "  NAME=CS2, 10, YES, YES, NO, 5",
        "  DLOAD=P, FIRST, Q, FIRST, SW, FIRST",
        "  NAME=CS3, 10, YES, YES, NO, 5",
        "  ALOAD=P, FIRST",
        "*ENDDATA",
    ]
    return "\n".join(lines) + "\n"


def _boundary_stage_mct(pos: str = "DEFORMED") -> str:
    """单悬臂：LOCK 边界组在阶段 2 加入、阶段 3 再次解除。"""
    lines = [
        "*VERSION", "8.8.5", "*UNIT", "N, M", "*STRUCTYPE",
        "0, 0, 9.806, 0, NO, NO", "*MATERIAL",
        "1, USER, MAT1, 0, 0, 0, 0, NO, 0, 2, 2e11, 0.3, 1e-5, 0, 0",
        "*SECTION", "1, VALUE, SEC1, CC, 0, 0, 0, 0, 0, 0",
        "0.01, 0.01, 0.01, 2e-4, 1e-4, 1e-4",
        "0, 0, 0, 0, 0, 0, 0, 0, 0, 0",
        "*NODE", "1, 0, 0, 0", "2, 4, 0, 0",
        "*ELEMENT", "1, BEAM, 1, 1, 1, 2, 0, 0, 0",
        "*GROUP", "ALL, 1to2, 1, 0",
        "*BNDR-GROUP", "LOCK, 0",
        "*LOAD-GROUP", "P1", "P2", "P3",
        "*STLDCASE", "P1, CS, L1", "P2, CS, L2", "P3, CS, L3",
        "*CONSTRAINT", "1, 111111, ", "2, 001000, LOCK",
        "*USE-STLD, P1", "*CONLOAD", "2, 0, 0, -10000, 0, 0, 0, P1",
        "*USE-STLD, P2", "*CONLOAD", "2, 0, 0, -10000, 0, 0, 0, P2",
        "*USE-STLD, P3", "*CONLOAD", "2, 0, 0, -10000, 0, 0, 0, P3",
        "*STAGE",
        "  NAME=CS1, 5, YES, YES, NO, 5",
        "  AELEM=ALL, 7",
        "  ALOAD=P1, FIRST",
        "  NAME=CS2, 5, YES, YES, NO, 5",
        f"  ABNDR=LOCK, {pos}",
        "  ALOAD=P2, FIRST",
        "  NAME=CS3, 5, YES, YES, NO, 5",
        "  DBNDR=LOCK",
        "  ALOAD=P3, FIRST",
        "*ENDDATA",
    ]
    return "\n".join(lines) + "\n"


def _delayed_elem_mct() -> str:
    """Q 组在阶段 1 激活，但单元 2 到阶段 2 才进入结构组 G2。"""
    lines = [
        "*VERSION", "8.8.5", "*UNIT", "N, M", "*STRUCTYPE",
        "0, 0, 9.806, 0, NO, NO", "*MATERIAL",
        "1, USER, MAT1, 0, 0, 0, 0, NO, 0, 2, 2e11, 0.3, 1e-5, 0, 0",
        "*SECTION", "1, VALUE, SEC1, CC, 0, 0, 0, 0, 0, 0",
        "0.01, 0.01, 0.01, 2e-4, 1e-4, 1e-4",
        "0, 0, 0, 0, 0, 0, 0, 0, 0, 0",
        "*NODE", "1, 0, 0, 0", "2, 2, 0, 0", "3, 4, 0, 0",
        "*ELEMENT",
        "1, BEAM, 1, 1, 1, 2, 0, 0, 0",
        "2, BEAM, 1, 1, 2, 3, 0, 0, 0",
        "*GROUP", "G1, 1 2, 1, 0", "G2, 2 3, 2, 0",
        "*BNDR-GROUP", "FIX, 0", "*LOAD-GROUP", "Q",
        "*STLDCASE", "Q, CS, Beam load",
        "*CONSTRAINT", "1, 111111, FIX",
        "*USE-STLD, Q", "*BEAMLOAD",
        "1to2, BEAM, UNILOAD, GZ, NO, NO, LY, , , , 0, -5000, 1, -5000, "
        "0, 0, 0, 0, Q, NO, 0, 0, NO,",
        "*STAGE",
        "  NAME=CS1, 5, YES, YES, NO, 5",
        "  AELEM=G1, 7",
        "  ABNDR=FIX, DEFORMED",
        "  ALOAD=Q, FIRST",
        "  NAME=CS2, 5, YES, YES, NO, 5",
        "  AELEM=G2, 7",
        "*ENDDATA",
    ]
    return "\n".join(lines) + "\n"


def _overlap_load_mct() -> str:
    """两个梁荷载组作用在同一单元/方向，只 DLOAD 其中一组。"""
    lines = [
        "*VERSION", "8.8.5", "*UNIT", "N, M", "*STRUCTYPE",
        "0, 0, 9.806, 0, NO, NO", "*MATERIAL",
        "1, USER, MAT1, 0, 0, 0, 0, NO, 0, 2, 2e11, 0.3, 1e-5, 0, 0",
        "*SECTION", "1, VALUE, SEC1, CC, 0, 0, 0, 0, 0, 0",
        "0.01, 0.01, 0.01, 2e-4, 1e-4, 1e-4",
        "0, 0, 0, 0, 0, 0, 0, 0, 0, 0",
        "*NODE", "1, 0, 0, 0", "2, 4, 0, 0",
        "*ELEMENT", "1, BEAM, 1, 1, 1, 2, 0, 0, 0",
        "*GROUP", "ALL, 1to2, 1, 0", "*BNDR-GROUP", "FIX, 0",
        "*LOAD-GROUP", "Q1", "Q2",
        "*STLDCASE", "Q1, CS, Beam load 1", "Q2, CS, Beam load 2",
        "*CONSTRAINT", "1, 111111, FIX",
        "*USE-STLD, Q1", "*BEAMLOAD",
        "1, BEAM, UNILOAD, GZ, NO, NO, LY, , , , 0, -5000, 1, -5000, "
        "0, 0, 0, 0, Q1, NO, 0, 0, NO,",
        "*USE-STLD, Q2", "*BEAMLOAD",
        "1, BEAM, UNILOAD, GZ, NO, NO, LY, , , , 0, -2000, 1, -2000, "
        "0, 0, 0, 0, Q2, NO, 0, 0, NO,",
        "*STAGE",
        "  NAME=CS1, 5, YES, YES, NO, 5",
        "  AELEM=ALL, 7",
        "  ABNDR=FIX, DEFORMED",
        "  ALOAD=Q1, FIRST, Q2, FIRST",
        "  NAME=CS2, 5, YES, YES, NO, 5",
        "  DLOAD=Q1, FIRST",
        "*ENDDATA",
    ]
    return "\n".join(lines) + "\n"


def _load3(stage) -> dict[tuple[int, int], float]:
    out: dict[tuple[int, int], float] = {}
    for ld in stage.loads:
        out[(ld.node, ld.dof)] = out.get((ld.node, ld.dof), 0.0) + ld.value
    return out


def _elemq(stage) -> dict[tuple[int, str], tuple[float, float]]:
    out: dict[tuple[int, str], tuple[float, float]] = {}
    for el in stage.elem_loads:
        for eid in el.elems:
            key = (eid, el.dir)
            old = out.get(key, (0.0, 0.0))
            out[key] = (old[0] + el.q1, old[1] + el.q2)
    return out


def group_offline() -> None:
    print("[1] 阶段事件、荷载组累计/反号卸荷与单位换算（离线）")
    for unit in ("N, M", "KN, M", "N, MM"):
        imp = mct_io.read_mct_text(_stage_load_mct(unit), title=f"stage_{unit}")
        m = imp.model
        errs, _warns = validate_model_3d(m)
        q_sw = -0.01 * 2500.0 * 9.806
        q_all = -5000.0 + q_sw
        l1, l2, l3 = (_load3(s) for s in m.stages)
        e1, e2, e3 = (_elemq(s) for s in m.stages)
        q1_ok = near(e1.get((1, "GZ"), (0.0, 0.0))[0], q_all, 1e-9, 1e-8)
        q2_ok = near(e2.get((1, "GZ"), (0.0, 0.0))[0], -q_all, 1e-9, 1e-8)
        check(
            f"{unit}：3 阶段激活/荷载/DLOAD 反号/重加 P 全还原且无 losses",
            imp.ok and not errs and not imp.losses and len(m.stages) == 3
            and m.stages[0].activate == [1, 2]
            and not m.stages[1].activate and not m.stages[2].activate
            and near(l1.get((3, 3), 0.0), -10000.0, 1e-12)
            and near(l2.get((3, 3), 0.0), 10000.0, 1e-12)
            and near(l3.get((3, 3), 0.0), -10000.0, 1e-12)
            and len(e1) == len(e2) == 2 and not e3 and q1_ok and q2_ok,
            f"errs={errs[:1]} losses={imp.losses[:1]} e1={e1}",
        )
        dat = m.to_dat()
        check(
            f"{unit}：.dat 写阶段单元荷载而不写顶层 GRAVITY/ELEMENT_LOAD",
            "*STAGE_ELEMENT_LOAD" in dat and "*GRAVITY" not in dat
            and "*ELEMENT_LOAD" not in dat and not m.loads
            and m.gravity == (0.0, 0.0, 0.0),
            f"stage_elem={dat.count('*STAGE_ELEMENT_LOAD')}",
        )

    # 非阶段路径的 BEAMLOAD 单位修复：N/mm → N/m 必须乘 1/len_to_m。
    plain = _stage_load_mct("N, MM").split("*STAGE", 1)[0] + "*ENDDATA\n"
    pl = mct_io.read_mct_text(plain, title="plain_mm_beamload")
    pst = pl.model.stages[0]
    pe = _elemq(pst)
    pn = _load3(pst)
    check(
        "无阶段 MCT 的 N,MM BEAMLOAD(-5 N/mm) 修正为 -5000 N/m",
        pl.ok and len(pe) == 2
        and all(near(q[0], -5000.0, 1e-12) and near(q[1], -5000.0, 1e-12)
                for q in pe.values())
        and pst.gravity is not None and near(pst.gravity.gz, -9.806, 1e-12)
        and pn == {(3, 3): -10000.0},
        f"elem={pe} gravity={pst.gravity} nodal={pn}",
    )

    print("\n[2] 延迟激活单元、边界组启停与旧荷载承接（离线）")
    di = mct_io.read_mct_text(_delayed_elem_mct())
    dm = di.model
    de1, de2 = _elemq(dm.stages[0]), _elemq(dm.stages[1])
    check(
        "Q 已激活时单元 2 后激活：阶段 1 只载单元 1，阶段 2 自动补加单元 2",
        di.ok and dm.stages[0].activate == [1]
        and dm.stages[1].activate == [2]
        and set(de1) == {(1, "GZ")} and set(de2) == {(2, "GZ")}
        and near(de1[(1, "GZ")][0], -5000.0, 1e-12)
        and near(de2[(2, "GZ")][0], -5000.0, 1e-12),
        f"de1={de1} de2={de2}",
    )

    trap_text = _stage_load_mct("N, M").replace(
        "0, -5000, 1, -5000", "0, -5000, 1, -8000", 1)
    ti = mct_io.read_mct_text(trap_text)
    te1, te2 = _elemq(ti.model.stages[0]), _elemq(ti.model.stages[1])
    q_sw = -0.01 * 2500.0 * 9.806
    check(
        "梯形 BEAMLOAD(q1=-5000,q2=-8000) 逐端保留，DLOAD 逐端反号",
        ti.ok and near(te1[(1, "GZ")][0], -5000.0 + q_sw, 1e-9)
        and near(te1[(1, "GZ")][1], -8000.0 + q_sw, 1e-9)
        and near(te2[(1, "GZ")][0], 5000.0 - q_sw, 1e-9)
        and near(te2[(1, "GZ")][1], 8000.0 - q_sw, 1e-9),
        f"e1={te1.get((1, 'GZ'))} e2={te2.get((1, 'GZ'))}",
    )

    oi = mct_io.read_mct_text(_overlap_load_mct())
    oe1, oe2 = _elemq(oi.model.stages[0]), _elemq(oi.model.stages[1])
    check(
        "重叠荷载组 Q1/Q2：仅 DLOAD Q1 只反号 -(-5000)，不误卸 Q2",
        oi.ok and near(oe1[(1, "GZ")][0], -7000.0, 1e-12)
        and near(oe2[(1, "GZ")][0], 5000.0, 1e-12),
        f"e1={oe1} e2={oe2}",
    )

    bi = mct_io.read_mct_text(_boundary_stage_mct())
    bm = bi.model
    rem = [[(b.node, b.dofs[0]) for b in s.removed_boundaries] for s in bm.stages]
    bdat = bm.to_dat()
    check(
        "ABNDR 阶段2加入 LOCK、DBNDR 阶段3解除：removed_boundaries=[(2,3),[],(2,3)]",
        bi.ok and not validate_model_3d(bm)[0] and rem == [[(2, 3)], [], [(2, 3)]]
        and bdat.count("*STAGE_UNBOUNDARY") == 1,
        f"rem={rem} errs={bi.errors[:1]}",
    )

    print("\n[3] 不可表达语义显式 losses / warnings，负例进入 errors")
    lossy = _stage_load_mct().replace(
        "*ENDDATA",
        "*CPOSECT4CS\n  SEC=1, CS1, USER, NO\n"
        "*STAGE-CTRL\n  YES, , INTERNAL, NO\n"
        "*ANAL-CTRL\n  YES, YES, 20, 0.001\n*ENDDATA",
    )
    li = mct_io.read_mct_text(lossy)
    joined = "\n".join(li.losses)
    check(
        "CPOSECT4CS / STAGE-CTRL / ANAL-CTRL 进入 losses 且不报 STAGE/未识别",
        li.ok and all(k in joined for k in ("CPOSECT4CS", "STAGE-CTRL", "ANAL-CTRL"))
        and "*STAGE：" not in joined and "未识别的段 *STAGE" not in joined,
        str(li.losses),
    )

    cave = _stage_load_mct()
    cave = cave.replace("ABNDR=FIX, DEFORMED", "ABNDR=FIX, ORIGINAL", 1)
    cave = cave.replace("ALOAD=P, FIRST, Q, FIRST, SW, FIRST",
                        "ALOAD=P, LAST, Q, 0.5, SW, FIRST\n  STEP=0.5", 1)
    cave = cave.replace("NAME=CS2, 10, YES, YES, NO, 5",
                        "NAME=CS2, 10, YES, YES, YES, 5", 1)
    ci = mct_io.read_mct_text(cave)
    check(
        "ABNDR=ORIGINAL / STEP / 阶段内增量步 / LAST 时刻均显式告警",
        ci.ok and any("ORIGINAL" in x for x in ci.losses)
        and any("STEP" in x and "增量步" in x for x in ci.losses)
        and any("LAST" in x for x in ci.warnings),
        f"losses={ci.losses} warns={ci.warnings[:2]}",
    )
    redist = mct_io.read_mct_text(
        _delayed_elem_mct().replace("AELEM=G2, 7", "DELEM=G2, 25"))
    check(
        "DELEM REDIST≠0 进入 losses，按直接钝化保留可求解 G1",
        redist.ok and any("REDIST" in x and "重分配" in x for x in redist.losses)
        and len(redist.model.stages) == 2,
        str(redist.losses),
    )

    neg_cases = [
        ("未知结构组 AELEM", _stage_load_mct().replace("AELEM=ALL, 7", "AELEM=NOPE, 7", 1),
         "未定义结构组"),
        ("未知边界组 ABNDR", _stage_load_mct().replace("ABNDR=FIX, DEFORMED", "ABNDR=NOPE, DEFORMED", 1),
         "未定义边界组"),
        ("未知荷载组 ALOAD", _stage_load_mct().replace("ALOAD=P, FIRST, Q, FIRST, SW, FIRST",
                                                   "ALOAD=NOPE, FIRST", 1), "未定义荷载组"),
        ("AELEM 负龄期", _stage_load_mct().replace("AELEM=ALL, 7", "AELEM=ALL, -1", 1),
         "不能为负"),
        ("GROUP 缺单元列", _stage_load_mct().replace("ALL, 1to3, 1to2, 0", "ALL, 1to3", 1),
         "字段不足"),
        ("BEAMLOAD 未知单元", _stage_load_mct().replace("1to2, BEAM, UNILOAD",
                                                    "99, BEAM, UNILOAD", 1),
         "不存在的结构单元 99"),
        ("末阶段无激活单元", _stage_load_mct().replace(
            "NAME=CS3, 10, YES, YES, NO, 5",
            "NAME=CS3, 10, YES, YES, NO, 5\n  DELEM=ALL, 0", 1), "末阶段没有任何激活单元"),
        ("空 *STAGE 无 NAME", _stage_load_mct().split("*STAGE", 1)[0] + "*STAGE\n*ENDDATA\n",
         "没有 NAME= 阶段定义"),
    ]
    for label, text, needle in neg_cases:
        x = mct_io.read_mct_text(text)
        check(f"负例：{label} → errors", (not x.ok) and any(needle in e for e in x.errors),
              str(x.errors[:2]))


def group_real_kernel() -> None:
    print("\n[4] 真实 FEM-Eigen 3D：阶段前缀、DLOAD 抵消与闭式解（无内核时 SKIP）")
    try:
        from fem_eigen_3d import fem_eigen_3d_available
        from solver_3d import solve
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实 MCT 阶段求解（{exc}）")
        return
    if not fem_eigen_3d_available():
        print("  SKIP 真实 MCT 阶段求解（缺 example_3d_grillage.exe）")
        return

    EI = 2e11 * 1e-4
    L = 4.0
    u_p = -10000.0 * L ** 3 / (3.0 * EI)
    q_sw = -0.01 * 2500.0 * 9.806
    q_total = -5000.0 + q_sw
    u_stage1 = u_p + q_total * L ** 4 / (8.0 * EI)

    with tempfile.TemporaryDirectory(prefix="bs_mct_stage_") as td:
        tmp = Path(td)
        m = mct_io.read_mct_text(_stage_load_mct("N, M")).model
        r1 = solve(m.model_copy(update={"stages": m.stages[:1]}),
                   out_dir=tmp / "load1")
        r2 = solve(m.model_copy(update={"stages": m.stages[:2]}),
                   out_dir=tmp / "load2")
        r3 = solve(m, out_dir=tmp / "load3")
        u1 = r1.final_disp.get((3, 3), math.nan)
        u2 = r2.final_disp.get((3, 3), math.nan)
        u3 = r3.final_disp.get((3, 3), math.nan)
        check("阶段1 P+Q+ρAg 悬臂端挠度命中闭式解",
              near(u1, u_stage1, 2e-5, 1e-8), f"u1={u1:.9g} want={u_stage1:.9g}")
        check("阶段2 DLOAD 三组同构反号卸荷后累计位移回到 0",
              abs(u2) < 1e-8, f"u2={u2:.3g}")
        check("阶段3 重新 ALOAD P：累计位移命中纯 P 的 PL³/(3EI)",
              near(u3, u_p, 2e-5, 1e-8), f"u3={u3:.9g} want={u_p:.9g}")

        m_mm = mct_io.read_mct_text(_stage_load_mct("N, MM")).model
        rmm = solve(m_mm, out_dir=tmp / "load_mm")
        umm = rmm.final_disp.get((3, 3), math.nan)
        check("N,MM 阶段模型重加 P 的最终挠度与 N,M 一致",
              near(umm, u_p, 2e-5, 1e-8), f"umm={umm:.9g} want={u_p:.9g}")

        bm = mct_io.read_mct_text(_boundary_stage_mct()).model
        b1 = solve(bm.model_copy(update={"stages": bm.stages[:1]}), out_dir=tmp / "b1")
        b2 = solve(bm.model_copy(update={"stages": bm.stages[:2]}), out_dir=tmp / "b2")
        b3 = solve(bm, out_dir=tmp / "b3")
        ub1 = b1.final_disp.get((2, 3), math.nan)
        ub2 = b2.final_disp.get((2, 3), math.nan)
        ub3 = b3.final_disp.get((2, 3), math.nan)
        check("阶段1 LOCK 未激活：悬臂端挠度为 PL³/(3EI)",
              near(ub1, u_p, 2e-5, 1e-8), f"ub1={ub1:.9g}")
        check("阶段2 ABNDR=LOCK 后新增位移被固定约束截住，累计值不变",
              near(ub2, u_p, 2e-5, 1e-8), f"ub2={ub2:.9g}")
        check("阶段3 DBNDR=LOCK 后再次加载，累计位移为 2·PL³/(3EI)",
              near(ub3, 2.0 * u_p, 2e-5, 1e-8), f"ub3={ub3:.9g}")

        dm = mct_io.read_mct_text(_delayed_elem_mct()).model
        dr = solve(dm, out_dir=tmp / "delayed")
        ud = dr.final_disp.get((3, 3), math.nan)
        # 阶段 1：单元 1（0..2 m）受 q，节点 2 挠度 q·a⁴/(8EI)；
        # 阶段 2：两单元均激活，尾段（2..4 m）受 q，按节点 2 的剪力 q·2 与
        # 弯矩 q·2²/2 求 a=2 处挠度/转角并刚体延伸 2 m。
        a, tail = 2.0, 2.0
        q = -5000.0
        q_force, m_a = q * tail, q * tail ** 2 / 2.0
        u1_tip = q * a ** 4 / (8.0 * EI)
        u2_at_a = q_force * a ** 3 / (3.0 * EI) + m_a * a ** 2 / (2.0 * EI)
        rot_a = q_force * a ** 2 / (2.0 * EI) + m_a * a / EI
        u_delay = u1_tip + u2_at_a + rot_a * tail
        check("Q 组先激活、单元 2 后激活：端挠度命中逐阶段增量闭式解",
              near(ud, u_delay, 2e-5, 1e-8), f"ud={ud:.9g} want={u_delay:.9g}")

        om = mct_io.read_mct_text(_overlap_load_mct()).model
        orr = solve(om, out_dir=tmp / "overlap")
        uo = orr.final_disp.get((2, 3), math.nan)
        u_overlap = -2000.0 * L ** 4 / (8.0 * EI)
        check("重叠 Q1/Q2 仅卸 Q1：成桥端挠度命中剩余 q=-2000 N/m 闭式解",
              near(uo, u_overlap, 2e-5, 1e-8), f"uo={uo:.9g} want={u_overlap:.9g}")


def main() -> int:
    group_offline()
    group_real_kernel()
    passed = sum(1 for _, ok, _ in CHECKS if ok)
    print("\n" + "=" * 74)
    print(f"  {passed}/{len(CHECKS)} 通过")
    print("=" * 74)
    return 0 if passed == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
