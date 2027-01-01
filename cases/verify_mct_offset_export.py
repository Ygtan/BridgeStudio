#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 113 批：Midas MCT ``*OFFSET`` 梁端刚域/节点偏心导出回写守卫。

覆盖：
1. MCT 导入保留 ``Element3D.source`` / CE ``source`` 仅内存元数据，不写 ``.dat``/JSON；
2. ``to_canonical()`` 复原 ``beam_offsets``（GLOBAL / ELEMENT / LOCAL、单双端、组名）；
3. ``write_mct`` 校验后还原原始节点/梁端点并写 ``*OFFSET``，支持 N,M 与 KN,MM、
   重复往返及与 ``*FRAME-RLS`` 共存；
4. 零偏移零污染；去标记、改坐标/端点/CE、删 CE、外部引用冲突及非法 canonical
   均拒绝回写并告警；
5. 真实 FEM-Eigen 3D：偏移刚域悬臂闭式解与 MCT 往返逐值一致。
"""
from __future__ import annotations

import copy
import math
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
    sys.path.insert(0, str(ROOT / "scripts" / "verify"))  # verify_* 已迁入 scripts/verify（2026-12-28）
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from console_utf8 import setup_console  # noqa: E402

setup_console()

import export_formats as EF  # noqa: E402
import mct_io  # noqa: E402
import verify_mct_offset as O  # noqa: E402
from model_spec_3d import (  # noqa: E402
    ConstraintEquation3D, ConstraintEquationTerm3D, Element3D,
)

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  [{detail}]" if detail else ""))


def near(a: float, b: float, rel: float = 1e-8, abs_: float = 1e-10) -> bool:
    return abs(a - b) <= max(abs_, rel * max(abs(a), abs(b)))


def _terms(ce) -> dict[tuple[int, int], float]:
    out: dict[tuple[int, int], float] = {}
    for t in ce.terms:
        node = int(t.node) if hasattr(t, "node") else int(t[0])
        dof = int(t.dof) if hasattr(t, "node") else int(t[1])
        coef = float(t.coef) if hasattr(t, "node") else float(t[2])
        out[(node, dof)] = out.get((node, dof), 0.0) + coef
    return out


def _ce_matches(a, b, tol: float = 1e-9) -> bool:
    if abs(float(a.constant) - float(b.constant)) > tol:
        return False
    ta, tb = _terms(a), _terms(b)
    if set(ta) != set(tb):
        return False
    return all(abs(ta[k] - tb[k]) <= max(tol, tol * max(abs(ta[k]), abs(tb[k])))
               for k in ta)


def _ce_sets_equal(ca, cb, tol: float = 1e-9) -> bool:
    if len(ca) != len(cb):
        return False
    used = [False] * len(cb)
    for a in ca:
        for i, b in enumerate(cb):
            if not used[i] and _ce_matches(a, b, tol):
                used[i] = True
                break
        else:
            return False
    return True


def _write_read(model, tmp: Path, stem: str):
    p = tmp / f"{stem}.mct"
    w = mct_io.write_mct(model, p)
    txt = p.read_text(encoding="utf-8")
    return w, txt, mct_io.read_mct_text(txt, title=stem)


def _beam(model):
    return next(e for e in model.elements if e.id == 1)


def _canonical_offsets(model):
    return EF.to_canonical(model)[0].get("beam_offsets")


def offline_canonical() -> None:
    print("[1] 来源元数据与 beam_offsets canonical（离线）")
    imp = mct_io.read_mct_text(O._offset_mct(), title="off_e")
    m = imp.model
    beam = _beam(m)
    cv, warns = EF.to_canonical(m)
    want_e = [{
        "elem": 1, "type": "ELEMENT", "group": "GRP",
        "orig_n1": 1, "orig_n2": 2, "offset_n1": 3, "offset_n2": None,
        "vi": [2.0, 0.0, 0.0], "vj": [0.0, 0.0, 0.0],
        "di": 2.0, "dj": 0.0,
    }]
    check("ELEMENT 偏移：canonical beam_offsets 复原原始/偏移节点/向量/标量/组名",
          imp.ok and (beam.n1, beam.n2) == (3, 2) and len(m.ces) == 6
          and cv.get("beam_offsets") == want_e
          and not any("无法映射为 Midas *RIGIDLINK" in x for x in warns),
          f"offsets={cv.get('beam_offsets')} warns={warns}")
    check("偏移来源只驻内存：不写 .dat/JSON，CE 仍写 .dat",
          "mct_offset" not in m.model_dump_json()
          and "mct_offset" not in m.to_dat()
          and m.to_dat().count("*CE") == 7
          and beam.source is not None
          and all(ce.source and ce.source.get("kind") == "mct_offset"
                  for ce in m.ces),
          f"dat_ce={m.to_dat().count('*CE')}")
    m_copy = m.model_copy(update={"title": "copy"})
    check("model_copy 后 offset 来源仍保留",
          _canonical_offsets(m_copy) == want_e,
          str(_canonical_offsets(m_copy)))

    ig = mct_io.read_mct_text(O._offset_mct(
        offset_lines="1, GLOBAL, 2, 0, 0, 0, 0, 0, GRP"))
    want_g = [{
        "elem": 1, "type": "GLOBAL", "group": "GRP",
        "orig_n1": 1, "orig_n2": 2, "offset_n1": 3, "offset_n2": None,
        "vi": [2.0, 0.0, 0.0], "vj": [0.0, 0.0, 0.0],
        "di": None, "dj": None,
    }]
    check("GLOBAL 偏移：保留类型/向量/组名，di/dj 为 None",
          ig.ok and _canonical_offsets(ig.model) == want_g,
          str(_canonical_offsets(ig.model)))

    ib = mct_io.read_mct_text(O._offset_mct(
        offset_lines="1, ELEMENT, 1, 2, GRP"))
    bb = _beam(ib.model)
    want_b = [{
        "elem": 1, "type": "ELEMENT", "group": "GRP",
        "orig_n1": 1, "orig_n2": 2, "offset_n1": 3, "offset_n2": 4,
        "vi": [1.0, 0.0, 0.0], "vj": [-2.0, 0.0, 0.0],
        "di": 1.0, "dj": 2.0,
    }]
    check("双端偏移 1/2：12 条 CE、新端点 (3,4) 与 beam_offsets 双端记录",
          ib.ok and (bb.n1, bb.n2) == (3, 4) and len(ib.model.ces) == 12
          and _canonical_offsets(ib.model) == want_b,
          f"beam=({bb.n1},{bb.n2}) ces={len(ib.model.ces)}")

    il = mct_io.read_mct_text(O._offset_mct(
        offset_lines="1, LOCAL, 2, 0, GRP"))
    check("LOCAL 等价写法保留类型并生成同一偏移节点",
          il.ok and _beam(il.model).n1 == 3
          and _canonical_offsets(il.model)[0]["type"] == "LOCAL"
          and _canonical_offsets(il.model)[0]["di"] == 2.0,
          str(_canonical_offsets(il.model)))

    imm = mct_io.read_mct_text(O._offset_mct(
        mm=True, offset_lines="1, ELEMENT, 2000, 0, GRP"))
    check("KN,MM 的 RGDi=2000 换算为 2 m，canonical 只存米制",
          imm.ok and _canonical_offsets(imm.model) == want_e,
          str(_canonical_offsets(imm.model)))


def offline_export_roundtrip() -> None:
    print("\n[2] *OFFSET 回写、原始几何还原与重复往返（离线）")
    with tempfile.TemporaryDirectory(prefix="bs_off_exp_") as td:
        tmp = Path(td)
        m = mct_io.read_mct_text(O._offset_mct()).model
        w, txt, back = _write_read(m, tmp, "elem")
        lines = txt.splitlines()
        check("ELEMENT 导出还原原始节点/梁端点并写 *OFFSET",
              "*OFFSET" in lines and "1, ELEMENT, 2, 0, GRP" in lines
              and "1, BEAM, 1, 1, 1, 2, 0, 0, 0" in lines
              and "2, 10, 0, 0" in lines and "3, 2, 0, 0" not in lines
              and any("MCT *OFFSET：1 个梁端刚域" in x for x in w),
              str([ln for ln in lines if "OFFSET" in ln or ln.startswith("1, BEAM")]))
        check("ELEMENT 导出回读：节点/CE/端点/beam_offsets 与原模型等价",
              back.ok and not back.errors and not back.losses
              and len(back.model.nodes) == 3 and len(back.model.ces) == 6
              and (_beam(back.model).n1, _beam(back.model).n2) == (3, 2)
              and _canonical_offsets(back.model) == _canonical_offsets(m)
              and _ce_sets_equal(m.ces, back.model.ces),
              f"errs={back.errors} losses={back.losses}")
        _w2, txt2, back2 = _write_read(back.model, tmp, "elem_again")
        check("同一模型再次导出回读保持 *OFFSET 与偏移节点稳定（幂等）",
              "1, ELEMENT, 2, 0, GRP" in txt2.splitlines()
              and back2.ok and _canonical_offsets(back2.model)
              == _canonical_offsets(m),
              str([ln for ln in txt2.splitlines() if "OFFSET" in ln]))

        mg = mct_io.read_mct_text(O._offset_mct(
            offset_lines="1, GLOBAL, 2, 0, 0, 0, 0, 0, GRP")).model
        _w, gtxt, gback = _write_read(mg, tmp, "global")
        check("GLOBAL 导出写六分量与组名，回读 beam_offsets/CE 一致",
              "1, GLOBAL, 2, 0, 0, 0, 0, 0, GRP" in gtxt.splitlines()
              and gback.ok
              and _canonical_offsets(gback.model) == _canonical_offsets(mg)
              and _ce_sets_equal(mg.ces, gback.model.ces),
              str([ln for ln in gtxt.splitlines() if ln.startswith("1, GLOBAL")]))

        mb = mct_io.read_mct_text(O._offset_mct(
            offset_lines="1, ELEMENT, 1, 2, GRP")).model
        _w, btxt, bback = _write_read(mb, tmp, "both")
        check("双端偏移导出写 1, ELEMENT, 1, 2, GRP，回读 12 条 CE 与双端端点",
              "1, ELEMENT, 1, 2, GRP" in btxt.splitlines()
              and "3, 1, 0, 0" not in btxt.splitlines()
              and "4, 8, 0, 0" not in btxt.splitlines()
              and bback.ok and len(bback.model.ces) == 12
              and (_beam(bback.model).n1, _beam(bback.model).n2) == (3, 4)
              and _canonical_offsets(bback.model) == _canonical_offsets(mb),
              f"errs={bback.errors} ces={len(bback.model.ces)}")

        mm = mct_io.read_mct_text(O._offset_mct(
            mm=True, offset_lines="1, ELEMENT, 2000, 0, GRP")).model
        _w, mmtxt, mmback = _write_read(mm, tmp, "mm")
        check("KN,MM 导出为 N,M 的 2 m 偏移并回读一致",
              "1, ELEMENT, 2, 0, GRP" in mmtxt.splitlines()
              and mmback.ok
              and _canonical_offsets(mmback.model) == _canonical_offsets(mm),
              str([ln for ln in mmtxt.splitlines() if ln.startswith("1, ELEMENT")]))

        rel = "1, 000000, 0, 0, 0, 0, 0, 0\n   000010, 0, 0, 0, 0, 0, 0,"
        mr = mct_io.read_mct_text(O._offset_mct(release_lines=rel)).model
        _w, rtxt, rback = _write_read(mr, tmp, "rel")
        check("*OFFSET 与 *FRAME-RLS 共存：导出两段均写出，回读释放与刚域均保留",
              "*OFFSET" in rtxt.splitlines() and "*FRAME-RLS" in rtxt.splitlines()
              and rback.ok and len(rback.model.releases) == 1
              and _canonical_offsets(rback.model) == _canonical_offsets(mr),
              f"rels={len(rback.model.releases)} errors={rback.errors}")

        for label, mz in (
            ("无 *OFFSET", mct_io.read_mct_text(O._offset_mct(include_offset=False)).solve_model()),
            ("零偏移", mct_io.read_mct_text(O._offset_mct(
                offset_lines="1, ELEMENT, 0, 0, GRP")).solve_model()),
        ):
            cvz, wz = EF.to_canonical(mz)
            _w, ztxt, _b = _write_read(mz, tmp, f"zero_{len(CHECKS)}")
            check(f"{label} 零污染：beam_offsets=[]、不写 *OFFSET、无 OFFSET/CE 告警",
                  cvz.get("beam_offsets") == [] and "*OFFSET" not in ztxt
                  and not any("OFFSET" in x or "约束方程" in x for x in wz),
                  str(wz)[:140])


def offline_guards_and_stale() -> None:
    print("\n[3] 不误判、陈旧元数据、外部引用冲突与非法 canonical（离线）")
    base = mct_io.read_mct_text(O._offset_mct()).model
    with tempfile.TemporaryDirectory(prefix="bs_off_guard_") as td:
        tmp = Path(td)

        untag = base.model_copy(deep=True)
        for e in untag.elements:
            if e.source is not None:
                e.source = None
        for ce in untag.ces:
            ce.source = None
        ucv, uw = EF.to_canonical(untag)
        _w, utxt, _b = _write_read(untag, tmp, "untag")
        check("去掉来源标记：不猜 *OFFSET，保留未映射 CE 告警且不写 *OFFSET",
              ucv.get("beam_offsets") == [] and "*OFFSET" not in utxt
              and any("无法映射为 Midas *RIGIDLINK" in x for x in uw),
              str([x for x in uw if "CE" in x])[:160])

        # 改原始节点坐标，偏移节点未同步 → 坐标不一致
        m1 = base.model_copy(deep=True)
        next(n for n in m1.nodes if n.id == 1).x += 0.5
        c1, w1 = EF.to_canonical(m1)
        _w, t1, _b = _write_read(m1, tmp, "stale_orig")
        check("改原始节点坐标后拒绝回写 *OFFSET 并告警坐标不一致",
              c1.get("beam_offsets") == [] and "*OFFSET" not in t1
              and any("坐标不一致" in x for x in w1),
              str([x for x in w1 if "OFFSET" in x])[:160])

        # 改偏移节点坐标
        m2 = base.model_copy(deep=True)
        next(n for n in m2.nodes if n.id == 3).x += 0.5
        c2, w2 = EF.to_canonical(m2)
        _w, t2, _b = _write_read(m2, tmp, "stale_slave")
        check("改偏移节点坐标后拒绝回写 *OFFSET",
              c2.get("beam_offsets") == [] and "*OFFSET" not in t2
              and any("坐标不一致" in x for x in w2),
              str([x for x in w2 if "OFFSET" in x])[:160])

        # 改 CE 系数
        m3 = base.model_copy(deep=True)
        m3.ces[0].terms[0].coef += 0.1
        c3, w3 = EF.to_canonical(m3)
        _w, t3, _b = _write_read(m3, tmp, "stale_ce")
        check("改刚域 CE 系数后拒绝回写 *OFFSET 并告警 CE 不一致",
              c3.get("beam_offsets") == [] and "*OFFSET" not in t3
              and any("*CE 与当前偏移/节点坐标不一致" in x for x in w3),
              str([x for x in w3 if "OFFSET" in x])[:160])

        # 删一条 CE
        m4 = base.model_copy(deep=True)
        m4.ces = m4.ces[:-1]
        c4, w4 = EF.to_canonical(m4)
        _w, t4, _b = _write_read(m4, tmp, "stale_drop")
        check("删除部分刚域 CE 后拒绝回写 *OFFSET",
              c4.get("beam_offsets") == [] and "*OFFSET" not in t4
              and any("*CE 与当前偏移/节点坐标不一致" in x for x in w4),
              str([x for x in w4 if "OFFSET" in x])[:160])

        # 改梁端点
        m5 = base.model_copy(deep=True)
        _beam(m5).n1 = 1
        c5, w5 = EF.to_canonical(m5)
        _w, t5, _b = _write_read(m5, tmp, "stale_end")
        check("改单元端点后拒绝回写 *OFFSET 并告警端点不一致",
              c5.get("beam_offsets") == [] and "*OFFSET" not in t5
              and any("当前端点已被改动" in x for x in w5),
              str([x for x in w5 if "OFFSET" in x])[:160])

        # 篡改元数据标量 di，与向量不一致
        m6 = base.model_copy(deep=True)
        _beam(m6).source["di"] = 5.0
        c6, w6 = EF.to_canonical(m6)
        check("元数据 di 与偏移向量不一致时拒绝回写 *OFFSET",
              c6.get("beam_offsets") == []
              and any("标量/向量偏移不一致" in x for x in w6),
              str([x for x in w6 if "OFFSET" in x])[:160])

        # 新增单元引用偏移节点
        m7 = base.model_copy(deep=True)
        m7.elements.append(Element3D(id=99, etype=1, n1=3, n2=2))
        c7, w7 = EF.to_canonical(m7)
        _w, t7, _b = _write_read(m7, tmp, "stale_ref_elem")
        check("偏移节点被其他单元引用时拒绝回写 *OFFSET",
              c7.get("beam_offsets") == [] and "*OFFSET" not in t7
              and any("仍被其他单元/荷载/边界/CE 引用" in x for x in w7),
              str([x for x in w7 if "OFFSET" in x])[:160])

        # 新增节点荷载引用偏移节点
        m8 = base.model_copy(deep=True)
        m8.loads.append(type(base.loads[0])(node=3, dof=3, value=-1.0))
        c8, w8 = EF.to_canonical(m8)
        _w, t8, _b = _write_read(m8, tmp, "stale_ref_load")
        check("偏移节点被节点荷载引用时拒绝回写 *OFFSET",
              c8.get("beam_offsets") == [] and "*OFFSET" not in t8
              and any("仍被其他单元/荷载/边界/CE 引用" in x for x in w8),
              str([x for x in w8 if "OFFSET" in x])[:160])

        # 新增普通 CE 引用偏移节点
        m9 = base.model_copy(deep=True)
        m9.ces.append(ConstraintEquation3D(
            id=999, constant=0.0,
            terms=[ConstraintEquationTerm3D(node=3, dof=1, coef=1.0),
                   ConstraintEquationTerm3D(node=1, dof=1, coef=-1.0)]))
        c9, w9 = EF.to_canonical(m9)
        _w, t9, _b = _write_read(m9, tmp, "stale_ref_ce")
        check("偏移节点被其他 CE 引用时拒绝回写 *OFFSET",
              c9.get("beam_offsets") == [] and "*OFFSET" not in t9
              and any("仍被其他单元/荷载/边界/CE 引用" in x for x in w9),
              str([x for x in w9 if "OFFSET" in x])[:160])

        # 直接 canonical 的非法条目不写畸形 *OFFSET
        cv, _ = EF.to_canonical(base)
        bad = copy.deepcopy(cv)
        bad["beam_offsets"] = [
            {"elem": 99, "type": "ELEMENT", "group": "",
             "orig_n1": 1, "orig_n2": 2, "offset_n1": 3, "offset_n2": None,
             "vi": [2.0, 0.0, 0.0], "vj": [0.0, 0.0, 0.0],
             "di": 2.0, "dj": 0.0},
            {"elem": 1, "type": "FOO", "group": "",
             "orig_n1": 1, "orig_n2": 2, "offset_n1": 3, "offset_n2": None,
             "vi": [2.0, 0.0, 0.0], "vj": [0.0, 0.0, 0.0],
             "di": 2.0, "dj": 0.0},
            {"elem": 1, "type": "ELEMENT", "group": "",
             "orig_n1": 2, "orig_n2": 2, "offset_n1": 3, "offset_n2": None,
             "vi": [2.0, 0.0, 0.0], "vj": [0.0, 0.0, 0.0],
             "di": 2.0, "dj": 0.0},
        ]
        p_bad = tmp / "bad.mct"
        w_bad = mct_io.write_mct_from_canonical(bad, p_bad)
        t_bad = p_bad.read_text(encoding="utf-8")
        check("canonical 非法 beam_offsets（未知单元/坏类型/原始端点重合）逐条拒写",
              "*OFFSET" not in t_bad
              and sum(1 for x in w_bad if "*OFFSET 条目" in x) == 3,
              str([x for x in w_bad if "*OFFSET" in x])[:220])


def offline_export_all() -> None:
    print("\n[4] export_all：MCT 还原写 *OFFSET，ANSYS/Abaqus 明示边界（离线）")
    m = mct_io.read_mct_text(O._offset_mct()).model
    with tempfile.TemporaryDirectory(prefix="bs_off_all_") as td:
        out = EF.export_all(m, td, stem="offset")
        ans = Path(out["paths"]["ansys"]).read_text(encoding="utf-8")
        abq = Path(out["paths"]["abaqus"]).read_text(encoding="utf-8")
        mct = Path(out["paths"]["midas"]).read_text(encoding="utf-8")
        check("export_all：MCT 写还原后的 *OFFSET，warnings 明示 ANSYS/Abaqus 不生成",
              "*OFFSET" in mct and "1, ELEMENT, 2, 0, GRP" in mct
              and any("Midas *OFFSET 梁端刚域已还原" in x for x in out["warnings"]),
              str([x for x in out["warnings"] if "OFFSET" in x]))
        check("ANSYS/Abaqus 文件内写 *OFFSET 未导出警告注释",
              "*OFFSET beam offset(s) not exported to APDL" in ans
              and "*OFFSET beam offset(s) not exported to Abaqus" in abq
              and all(ln.lstrip().startswith("!")
                      for ln in ans.splitlines() if "*OFFSET" in ln)
              and all(ln.lstrip().startswith("**")
                      for ln in abq.splitlines() if "*OFFSET" in ln),
              f"ans={'OFFSET' in ans} abq={'OFFSET' in abq}")


def real_kernel() -> None:
    print("\n[5] 真实 FEM-Eigen 3D：偏移刚域闭式解与 *OFFSET 往返（无内核时 SKIP）")
    try:
        from fem_eigen_3d import fem_eigen_3d_available
        from solver_3d import solve
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实 *OFFSET 往返（{exc}）")
        return
    if not fem_eigen_3d_available():
        print("  SKIP 真实 *OFFSET 往返（缺 example_3d_grillage.exe）")
        return

    want = -1000.0 * 8.0 ** 3 / (3.0 * 2.0e11 * 1.0e-4)
    with tempfile.TemporaryDirectory(prefix="bs_off_real_") as td:
        tmp = Path(td)
        me = mct_io.read_mct_text(O._offset_mct(), title="off_e_real")
        mg = mct_io.read_mct_text(O._offset_mct(
            offset_lines="1, GLOBAL, 2, 0, 0, 0, 0, 0, GRP"))
        _w, _t, be = _write_read(me.model, tmp, "elem_rt")
        _w, _t, bg = _write_read(mg.model, tmp, "glob_rt")
        re0 = solve(me.solve_model(), out_dir=tmp / "e0")
        re1 = solve(be.solve_model(), out_dir=tmp / "e1")
        rg0 = solve(mg.solve_model(), out_dir=tmp / "g0")
        rg1 = solve(bg.solve_model(), out_dir=tmp / "g1")

        def _maxdiff(a, b):
            du = max(abs(a.final_disp[k] - b.final_disp.get(k, 0.0))
                     for k in a.final_disp)
            db = max(abs((a.final_beam.get(k) or {}).get(c, 0.0)
                         - (b.final_beam.get(k) or {}).get(c, 0.0))
                     for k in set(a.final_beam) & set(b.final_beam)
                     for c in ("N", "Vy", "Vz", "T", "My", "Mz"))
            return du, db

        du_e, db_e = _maxdiff(re0, re1)
        du_g, db_g = _maxdiff(rg0, rg1)
        check("真实 FEM 3D ELEMENT/GLOBAL 偏移 MCT 往返：位移与六分量差 0",
              be.ok and bg.ok and du_e < 1e-10 and db_e < 1e-4
              and du_g < 1e-10 and db_g < 1e-4,
              f"elem dU={du_e:.3g} dB={db_e:.3g}; glob dU={du_g:.3g} dB={db_g:.3g}")
        ue = re1.final_disp.get((2, 3), math.nan)
        ug = rg1.final_disp.get((2, 3), math.nan)
        my_i = re1.final_beam.get((1, "i"), {}).get("My", math.nan)
        my_j = re1.final_beam.get((1, "j"), {}).get("My", math.nan)
        check("往返模型偏移悬臂挠度命中 -P(L-2)³/(3EI)，固定端 My=8000、自由端≈0",
              near(ue, want, 2e-5, 1e-8) and near(ug, want, 2e-5, 1e-8)
              and near(my_i, 8000.0, 2e-5, 1.0) and abs(my_j) < 1e-3,
              f"ue={ue:.8g} ug={ug:.8g} want={want:.8g} My={my_i:.6g}/{my_j:.3e}")

        mb_imp = mct_io.read_mct_text(O._offset_mct(
            offset_lines="1, ELEMENT, 1, 2, GRP"))
        mb = mb_imp.model
        _w, _t, bb = _write_read(mb, tmp, "both_rt")
        rb0 = solve(mb_imp.solve_model(), out_dir=tmp / "b0")
        rb1 = solve(bb.solve_model(), out_dir=tmp / "b1")
        du_b, db_b = _maxdiff(rb0, rb1)
        check("真实 FEM 3D 双端偏移 MCT 往返：位移与六分量差 0",
              bb.ok and du_b < 1e-10 and db_b < 1e-4,
              f"dU={du_b:.3g} dB={db_b:.3g}")

        imm_imp = mct_io.read_mct_text(O._offset_mct(
            mm=True, offset_lines="1, ELEMENT, 2000, 0, GRP"))
        imm = imm_imp.model
        _w, _t, ib = _write_read(imm, tmp, "mm_rt")
        ri0 = solve(imm_imp.solve_model(), out_dir=tmp / "m0")
        ri1 = solve(ib.solve_model(), out_dir=tmp / "m1")
        du_m, db_m = _maxdiff(ri0, ri1)
        u_mm = ri1.final_disp.get((2, 3), math.nan)
        check("KN,MM 偏移导出 N,M 回读求解：闭式解与往返均一致",
              ib.ok and near(u_mm, want, 2e-5, 1e-8)
              and du_m < 1e-10 and db_m < 1e-4,
              f"u={u_mm:.8g} want={want:.8g} dU={du_m:.3g} dB={db_m:.3g}")


def main() -> int:
    offline_canonical()
    offline_export_roundtrip()
    offline_guards_and_stale()
    offline_export_all()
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
