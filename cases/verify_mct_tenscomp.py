#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 115 批：Midas MCT `*ELASTICLINK TENS/COMP` 单向连接闭环守卫。

覆盖：21 字段导入与单位换算、仅内存来源元数据、`*STAGE`/非法行显式拒绝、
MCT 无损回写、ANSYS/Abaqus 边界告警，以及真实 FEM 3D 活动集闭式解
（TENS 拉/压与 COMP 压/拉、打开/闭合迭代、MCT 往返后重新求解）。
"""

from __future__ import annotations

import json
import math
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from console_utf8 import setup_console  # noqa: E402

setup_console()

import export_formats  # noqa: E402
import mct_io  # noqa: E402
from midas_tenscomp import normalize_tenscomp_meta  # noqa: E402
from model_spec_3d import validate_model_3d  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  [{detail}]" if detail else ""))


def _tc_mct(*, kind: str = "TENS", load: float = 3000.0,
            stiffness: float = 1.0e5, mm: bool = False,
            link_line: str | None = None,
            include_link: bool = True) -> str:
    if mm:
        unit = "KN, MM"
        E, A, J, I = 0.01, 1000.0, 1.0e12, 1.0e12
        x, length = 0.0, 1000.0
        qval, kval = load / 1000.0, stiffness / 1.0e6
    else:
        unit = "N, M"
        E, A, J, I = 1.0e7, 0.001, 1.0e-6, 1.0e-6
        x, length = 0.0, 1.0
        qval, kval = load, stiffness
    default = (
        f"201, 2, 1, {kind}, 0, NO, NO, NO, NO, NO, NO, "
        f"0, 0, {kval!r}, 0, 0, 0, NO, 0, 0, TC")
    lines = [
        "*VERSION", "8.8.5", "*UNIT", unit, "*STRUCTYPE",
        "0, 0, 9.806, 0, NO, NO", "*MATERIAL",
        f"1, USER, MAT1, 0, 0, 0, 0, NO, 0, 2, {E!r}, 0.3, 1e-5, 0, 0",
        "*SECTION", "1, VALUE, SEC1, CC, 0, 0, 0, 0, 0, 0",
        f"{A!r}, {A!r}, {A!r}, {J!r}, {I!r}, {I!r}",
        "0, 0, 0, 0, 0, 0, 0, 0, 0, 0",
        "*NODE", f"1, {x!r}, 0, 0", f"2, {x!r}, 0, {length!r}",
        "*ELEMENT", "1, BEAM, 1, 1, 1, 2, 0, 0, 0",
        "*CONSTRAINT", "1, 111111,", "2, 110111,",
    ]
    if include_link:
        lines += ["*ELASTICLINK", default if link_line is None else link_line]
    lines += [
        "*STLDCASE", "DL, D, load", "*USE-STLD, DL",
        "*CONLOAD", f"2, 0, 0, {qval!r}, 0, 0, 0,", "*ENDDATA",
    ]
    return "\n".join(lines) + "\n"


def _close(a: float, b: float, rel: float = 1e-6) -> bool:
    return math.isclose(float(a), float(b), rel_tol=rel, abs_tol=1e-9)


def offline_group() -> None:
    print("[1] MCT TENS/COMP 21 字段导入、单位换算与仅内存边界")
    imp = mct_io.read_mct_text(_tc_mct())
    tc = imp.model.mct_tenscomp_links
    errs, _ = validate_model_3d(imp.model)
    check("TENS 21 字段导入成功且无 errors/losses",
          imp.ok and not imp.losses and not errs,
          f"errors={imp.errors[:1]} losses={imp.losses[:1]}")
    check("元数据保留 iLINK/节点/kind/dof/刚度/组名",
          len(tc) == 1 and tc[0]["row"] == 1 and tc[0]["link_id"] == 201
          and tc[0]["node_i"] == 2 and tc[0]["node_j"] == 1
          and tc[0]["link"] == "TENS" and tc[0]["dof"] == 3
          and tc[0]["stiffness"] == [0.0, 0.0, 1.0e5, 0.0, 0.0, 0.0]
          and tc[0]["group"] == "TC", str(tc[:1]))
    check("不生成伪线性 SPRING/CE（不静默当 GEN）",
          len(imp.model.elements) == 1 and not imp.model.ces)
    check("summary 暴露 tenscomp_links=1",
          imp.summary().get("tenscomp_links") == 1)
    try:
        imp.model.to_dat()
        refused = False
    except ValueError as exc:
        refused = "TENS/COMP" in str(exc) and "活动集" in str(exc)
    check("直接 to_dat() 显式拒绝（防止导出静默丢单向性）", refused)
    dump = imp.model.model_dump(mode="json")
    check("元数据不进 JSON/model_dump",
          "mct_tenscomp_links" not in dump and "mct_tenscomp" not in json.dumps(dump))

    imp_mm = mct_io.read_mct_text(_tc_mct(mm=True))
    mm_tc = imp_mm.model.mct_tenscomp_links[0]
    check("KN,MM 刚度换算为 SI（0.1 kN/mm → 100000 N/m）",
          imp_mm.ok and mm_tc["dof"] == 3
          and _close(mm_tc["stiffness"][2], 1.0e5),
          str(mm_tc["stiffness"]))
    imp_comp = mct_io.read_mct_text(_tc_mct(kind="COMP"))
    check("COMP 类型原样保留",
          imp_comp.ok and imp_comp.model.mct_tenscomp_links[0]["link"] == "COMP")

    gen_line = ("200, 2, 1, GEN, 0, NO, NO, NO, NO, NO, NO, "
                "0, 0, 5e4, 0, 0, 0, NO, 0, 0, BG")
    tc_line = ("201, 2, 1, TENS, 0, NO, NO, NO, NO, NO, NO, "
               "0, 0, 1e5, 0, 0, 0, NO, 0, 0, TC")
    mixed = mct_io.read_mct_text(
        _tc_mct(link_line=gen_line).replace(
            "*ELASTICLINK\n" + gen_line,
            "*ELASTICLINK\n" + gen_line + "\n" + tc_line))
    mcanon, _ = export_formats.to_canonical(mixed.model)
    mrows = mcanon.get("mct_elastic_links") or []
    check("GEN 线性弹簧与 TENS/COMP 元数据可混合保留且行序不变",
          mixed.ok and len(mixed.model.elements) == 2
          and len(mixed.model.mct_tenscomp_links) == 1
          and [(r["row"], r["link"]) for r in mrows]
              == [(1, "GEN"), (2, "TENS")],
          str([(r["row"], r["link"]) for r in mrows]))

    bad_lines = [
        ("多自由度", "201, 2, 1, TENS, 0, NO, NO, NO, NO, NO, NO, "
                     "0, 0, 1e5, 0, 1e5, 0, NO, 0, 0, TC"),
        ("R_SD 刚性", "201, 2, 1, TENS, 0, YES, NO, NO, NO, NO, NO, "
                       "0, 0, 1e5, 0, 0, 0, NO, 0, 0, TC"),
        ("bSHEAR=YES", "201, 2, 1, TENS, 0, NO, NO, NO, NO, NO, NO, "
                        "0, 0, 1e5, 0, 0, 0, YES, 0, 0, TC"),
        ("非零 ANGLE", "201, 2, 1, TENS, 30, NO, NO, NO, NO, NO, NO, "
                        "0, 0, 1e5, 0, 0, 0, NO, 0, 0, TC"),
        ("负刚度", "201, 2, 1, TENS, 0, NO, NO, NO, NO, NO, NO, "
                     "0, 0, -1e5, 0, 0, 0, NO, 0, 0, TC"),
        ("旧短格式缺刚度", "201, 2, 1, TENS, 0, 1e5, NO, 0, 0, TC"),
    ]
    bad_ok = True
    for label, line in bad_lines:
        x = mct_io.read_mct_text(_tc_mct(link_line=line))
        bad_ok = bad_ok and (not x.ok) and any(
            "ELASTICLINK" in e for e in x.errors)
    check("多自由度/R_SD/bSHEAR/ANGLE/负刚度/短格式均拒绝", bad_ok)

    # 与施工阶段组合显式拒绝（用内部解析入口避免构造完整阶段组夹具）。
    from model_spec_3d import Node3D
    line = ("201, 2, 1, TENS, 0, NO, NO, NO, NO, NO, NO, "
            "0, 0, 1e5, 0, 0, 0, NO, 0, 0, TC")
    sec = mct_io._Sec("ELASTICLINK", "", [line], 1)
    _tr, tc_stage, _notes, errs_stage = mct_io._parse_elasticlinks(
        [sec], [Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=0, y=0, z=1)],
        [], [], 1.0, 1.0, has_stage=True)
    check("TENS/COMP 与 *STAGE 组合显式拒绝",
          not tc_stage and any("*STAGE" in e for e in errs_stage),
          str(errs_stage[:1]))

    bad_meta = dict(tc[0], stiffness=[0.0, 0.0, 1e5, 0.0, 1e5, 0.0])
    bad_model = imp.model.model_copy(update={"mct_tenscomp_links": [bad_meta]})
    errs_bad, _ = validate_model_3d(bad_model)
    check("模型校验拦截篡改为多自由度的元数据",
          any("单向连接" in e for e in errs_bad), str(errs_bad[:1]))
    try:
        normalize_tenscomp_meta(dict(tc[0], dry=0.5))
        dry_bad = False
    except ValueError:
        dry_bad = True
    check("非零 DRy/DRz 元数据拒绝", dry_bad)


def export_group() -> None:
    print("\n[2] MCT TENS/COMP 导出回写、canonical 校验与 ANSYS/Abaqus 边界")
    imp = mct_io.read_mct_text(_tc_mct())
    canonical, warns = export_formats.to_canonical(imp.model)
    rows = canonical.get("mct_elastic_links") or []
    check("canonical mct_elastic_links 保留 TENS 行",
          len(rows) == 1 and rows[0]["link"] == "TENS"
          and rows[0]["link_id"] == 201 and rows[0]["group"] == "TC"
          and rows[0]["stiffness"] == [0.0, 0.0, 1.0e5, 0.0, 0.0, 0.0],
          str(rows[:1]))
    check("无实体 SPRING 被误汇总进 untagged",
          not canonical.get("elastic_links_untagged")
          and not canonical.get("elastic_links"))

    with tempfile.TemporaryDirectory(prefix="bs_mct_tc_export_") as td:
        root = Path(td)
        p = root / "tc.mct"
        w = mct_io.write_mct_from_canonical(canonical, p)
        text = p.read_text(encoding="utf-8")
        target = ("201, 2, 1, TENS, 0, NO, NO, NO, NO, NO, NO, "
                  "0, 0, 100000, 0, 0, 0, NO, 0, 0, TC")
        check("MCT 精确回写原 iLINK/节点/TENS/6 位 R_SD/刚度/DR/组名",
              target in text)
        check("导出告警明确写出 TENS/COMP 与 ANSYS/Abaqus 边界",
              any("TENS/COMP" in x and "ANSYS/Abaqus" in x for x in w),
              str(w[-1:]))
        imp2 = mct_io.read_mct_file(p)
        check("导出→回读元数据等价",
              imp2.ok and imp2.model.mct_tenscomp_links == imp.model.mct_tenscomp_links)

        imp_mm = mct_io.read_mct_text(_tc_mct(mm=True))
        canon_mm, _ = export_formats.to_canonical(imp_mm.model)
        p_mm = root / "tc_mm.mct"
        mct_io.write_mct_from_canonical(canon_mm, p_mm)
        text_mm = p_mm.read_text(encoding="utf-8")
        check("KN,MM 导入后按 N,M 精确回写 100000 N/m",
              "0, 0, 100000, 0, 0, 0" in text_mm)

        # 非法 canonical 行拒绝写出，不生成半条 TENS 行。
        bad = json.loads(json.dumps(canonical))
        bad["mct_elastic_links"][0]["stiffness"] = [0, 0, 1e5, 0, 1e5, 0]
        p_bad = root / "bad.mct"
        w_bad = mct_io.write_mct_from_canonical(bad, p_bad)
        check("非法 canonical TENS（多自由度）拒绝写出并告警",
              "TENS" not in p_bad.read_text(encoding="utf-8")
              and any("TENS" in x and "未导出" in x for x in w_bad),
              str(w_bad[:1]))

        exp = export_formats.export_all(imp.model, str(root), stem="all")
        ans = Path(exp["paths"]["ansys"]).read_text(encoding="utf-8")
        inp = Path(exp["paths"]["abaqus"]).read_text(encoding="utf-8")
        mct = Path(exp["paths"]["midas"]).read_text(encoding="utf-8")
        check("export_all：ANSYS/Abaqus 写入未导出告警",
              "TENS/COMP" in ans and "TENS/COMP" in inp)
        check("export_all：MCT 仍写出 TENS 行且 warnings 含边界",
              "TENS" in mct and any("TENS/COMP" in x for x in exp["warnings"]))

    imp0 = mct_io.read_mct_text(_tc_mct(include_link=False))
    c0, _ = export_formats.to_canonical(imp0.model)
    check("无 TENS/COMP 模型零污染（无伪 ELNK/TENS）",
          not c0.get("mct_elastic_links") and not c0.get("elastic_links"))


def live_group() -> None:
    print("\n[3] 真实 FEM-Eigen 3D：TENS/COMP 活动集求解与 MCT 往返")
    try:
        from fem_eigen_3d import fem_eigen_3d_available
        from solver_3d import solve
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 缺少求解链模块：{exc}")
        return
    if not fem_eigen_3d_available():
        print("  SKIP 未找到 example_3d_grillage.exe")
        return
    k0, k1, p = 1.0e4, 1.0e5, 3000.0
    u_on, u_off = p / (k0 + k1), p / k0
    with tempfile.TemporaryDirectory(prefix="bs_mct_tc_live_") as td:
        root = Path(td)

        def run(kind: str, load: float, name: str, model=None):
            m = model if model is not None else mct_io.read_mct_text(
                _tc_mct(kind=kind, load=load)).solve_model()
            return solve(m, kind="grillage3d", out_dir=root / name,
                         dat_name=f"{name}.dat")

        r_t = run("TENS", +p, "tens_on")
        check("TENS 受拉激活：u=P/(k0+k1) 且最终 dat 含 SK=1e5",
              _close(r_t.final_disp[(2, 3)], u_on)
              and r_t.iterations == 1 and len(r_t.meta["tenscomp_active_elements"]) == 1
              and "SK=100000" in r_t.dat_text and bool(r_t.final_beam),
              f"u={r_t.final_disp.get((2, 3)):.9g}, it={r_t.iterations}, "
              f"active={r_t.meta.get('tenscomp_active_elements')}")
        check("活动集审计/诊断写入 SolveResult",
              r_t.stats.get("tenscomp_links") == 1
              and r_t.stats.get("tenscomp_active") == 1
              and len(r_t.meta.get("tenscomp_history") or []) == 1
              and "活动集" in r_t.diagnostics[-1])

        r_tc = run("TENS", -p, "tens_off")
        check("TENS 受压脱开：u=-P/k0，迭代 2 轮且最终 dat 不含 SK=1e5",
              _close(r_tc.final_disp[(2, 3)], -u_off)
              and r_tc.iterations == 2
              and r_tc.meta["tenscomp_active_elements"] == []
              and "SK=100000" not in r_tc.dat_text,
              f"u={r_tc.final_disp.get((2, 3)):.9g}, it={r_tc.iterations}")

        r_c = run("COMP", -p, "comp_on")
        check("COMP 受压激活：u=-P/(k0+k1)",
              _close(r_c.final_disp[(2, 3)], -u_on)
              and r_c.iterations == 1
              and len(r_c.meta["tenscomp_active_elements"]) == 1,
              f"u={r_c.final_disp.get((2, 3)):.9g}")
        r_ct = run("COMP", +p, "comp_off")
        check("COMP 受拉脱开：u=+P/k0",
              _close(r_ct.final_disp[(2, 3)], u_off)
              and r_ct.iterations == 2
              and r_ct.meta["tenscomp_active_elements"] == [],
              f"u={r_ct.final_disp.get((2, 3)):.9g}")

        gen_line = ("200, 2, 1, GEN, 0, NO, NO, NO, NO, NO, NO, "
                    "0, 0, 5e4, 0, 0, 0, NO, 0, 0, BG")
        tc_line = ("201, 2, 1, TENS, 0, NO, NO, NO, NO, NO, NO, "
                   "0, 0, 1e5, 0, 0, 0, NO, 0, 0, TC")
        mix_text = _tc_mct(load=+p, link_line=gen_line).replace(
            "*ELASTICLINK\n" + gen_line,
            "*ELASTICLINK\n" + gen_line + "\n" + tc_line)
        r_mix_on = solve(mct_io.read_mct_text(mix_text).solve_model(),
                         kind="grillage3d", out_dir=root / "mix_on",
                         dat_name="mix.dat")
        mix_text_off = _tc_mct(load=-p, link_line=gen_line).replace(
            "*ELASTICLINK\n" + gen_line,
            "*ELASTICLINK\n" + gen_line + "\n" + tc_line)
        r_mix_off = solve(mct_io.read_mct_text(mix_text_off).solve_model(),
                          kind="grillage3d", out_dir=root / "mix_off",
                          dat_name="mix.dat")
        check("GEN 背景弹簧 + TENS：受拉并联、受压 TENS 脱开",
              _close(r_mix_on.final_disp[(2, 3)], p / (k0 + 5e4 + k1))
              and _close(r_mix_off.final_disp[(2, 3)], -p / (k0 + 5e4))
              and r_mix_on.iterations == 1 and r_mix_off.iterations == 2,
              f"on={r_mix_on.final_disp.get((2, 3)):.9g}, "
              f"off={r_mix_off.final_disp.get((2, 3)):.9g}")

        # MCT 往返后重新活动集求解，数值与原地求解一致。
        imp = mct_io.read_mct_text(_tc_mct(load=+p))
        canon, _ = export_formats.to_canonical(imp.model)
        out_mct = root / "roundtrip.mct"
        mct_io.write_mct_from_canonical(canon, out_mct)
        imp_rt = mct_io.read_mct_file(out_mct)
        r_rt = run("TENS", +p, "roundtrip", model=imp_rt.solve_model())
        check("MCT 导出→回读后活动集闭式解一致",
              imp_rt.ok
              and _close(r_rt.final_disp[(2, 3)], r_t.final_disp[(2, 3)], 1e-9)
              and _close(r_rt.final_disp[(2, 3)], u_on, 1e-6),
              f"u={r_rt.final_disp.get((2, 3)):.9g} vs {r_t.final_disp.get((2, 3)):.9g}")

        # 多阶段模型显式拒绝（不能把单向连接静默带进多阶段）。
        base = mct_io.read_mct_text(_tc_mct(load=+p)).model
        st1 = base.stages[0]
        st2 = st1.model_copy(update={"id": 2})
        multi = base.model_copy(update={"stages": [st1, st2]})
        try:
            solve(multi, kind="grillage3d", out_dir=root / "multi",
                  dat_name="multi.dat")
            multi_rejected = False
        except ValueError as exc:
            multi_rejected = "多施工阶段" in str(exc)
        check("多阶段 TENS/COMP 活动集显式拒绝", multi_rejected)


def main() -> int:
    print("=" * 78)
    print("Midas MCT *ELASTICLINK TENS/COMP 单向连接回归")
    print("=" * 78)
    offline_group()
    export_group()
    live_group()
    passed = sum(1 for _, ok, _ in CHECKS if ok)
    print("\n" + "=" * 78)
    print(f"  {passed}/{len(CHECKS)} 通过")
    print("=" * 78)
    return 0 if passed == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
