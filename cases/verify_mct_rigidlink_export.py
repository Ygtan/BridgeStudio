#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 112 批：Midas MCT ``*RIGIDLINK`` 主从刚体约束导出回写守卫。

覆盖：
1. MCT 导入在 CE 上保留 Python-only 来源元数据，不写 ``.dat``/不进 JSON；
2. ``to_canonical()`` 校验当前 CE 与节点坐标后输出 ``rigid_links``；
3. ``write_mct`` / ``export_all`` 回写 ``*RIGIDLINK``（含 DOF 规范化、多个从节点、
   多行分组、N/M 与 KN/MM 单位、重复往返）；
4. 无刚接零污染；``*OFFSET`` / ``*ELASTICLINK RIGID`` / 一般 CE 不被误判成
   ``*RIGIDLINK``；改坐标、改 CE、删 CE 或元数据不一致时拒绝回写并告警；
5. 真实 FEM-Eigen 3D 悬臂+末端刚臂闭式解与 MCT 往返逐值一致。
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
import verify_mct_elasticlink as E  # noqa: E402
import verify_mct_offset as O  # noqa: E402
import verify_mct_rigidlink as V  # noqa: E402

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


def _multi_rigid_mct() -> str:
    """平面/仅平动/仅转动三行刚接，含 3to4 从节点列表与组名。"""
    lines = [
        "*VERSION", "8.8.5", "*UNIT", "N, M", "*STRUCTYPE",
        "0, 0, 9.806, 0, NO, NO", "*MATERIAL",
        "1, USER, MAT1, 0, 0, 0, 0, NO, 0, 2, 2e11, 0.3, 1e-5, 0, 0",
        "*SECTION", "1, VALUE, SEC1, CC, 0, 0, 0, 0, 0, 0",
        "0.01, 0.01, 0.01, 2e-4, 1e-4, 1e-4",
        "0, 0, 0, 0, 0, 0, 0, 0, 0, 0",
        "*NODE",
        "1, 0, 0, 0", "2, 10, 0, 0", "3, 10, 1, 0",
        "4, 10, 1, 1", "5, 11, 0, 0", "6, 12, 0, 2",
        "*ELEMENT", "1, BEAM, 1, 1, 1, 2, 0, 0, 0",
        "*CONSTRAINT", "1, 111111,",
        "*RIGIDLINK",
        "2, 110001, 3to4, G1",
        "2, 1000, 5, G2",
        "1, 000100, 6, G3",
        "*STLDCASE", "DL, D, multi", "*USE-STLD, DL",
        "*CONLOAD", "2, 0, 0, -1000, 0, 0, 0,", "*ENDDATA",
    ]
    return "\n".join(lines) + "\n"


def offline_canonical_and_export() -> None:
    print("[1] 来源元数据、canonical 与 *RIGIDLINK 回写（离线）")
    imp = mct_io.read_mct_text(V._rigid_mct(), title="rigid_full")
    m = imp.model
    cv, warns = EF.to_canonical(m)
    want = [{"master": 2, "dof": "111111", "slaves": [3], "group": ""}]
    check("全 3D 刚接：canonical rigid_links 复原主从/DOF/空组名，无未导出 CE 警告",
          imp.ok and len(m.ces) == 6 and cv.get("rigid_links") == want
          and not any("约束方程" in w or "RIGIDLINK" in w for w in warns),
          f"links={cv.get('rigid_links')} warns={warns}")
    check("来源元数据只驻内存：不写 .dat、不进 model_dump_json",
          "mct_rigidlink" not in m.model_dump_json()
          and "mct_rigidlink" not in m.to_dat()
          and "source" not in m.model_dump_json()
          and m.to_dat().count("*CE") == 7,
          f"dat_ce={m.to_dat().count('*CE')}")
    m_copy = m.model_copy(update={"title": "copy"})
    cv_copy, _ = EF.to_canonical(m_copy)
    check("model_copy 后来源元数据仍保留，可继续回写",
          cv_copy.get("rigid_links") == want,
          str(cv_copy.get("rigid_links")))

    multi = mct_io.read_mct_text(_multi_rigid_mct(), title="multi")
    mcv, _ = EF.to_canonical(multi.model)
    want_multi = [
        {"master": 2, "dof": "110001", "slaves": [3, 4], "group": "G1"},
        {"master": 2, "dof": "001000", "slaves": [5], "group": "G2"},
        {"master": 1, "dof": "000100", "slaves": [6], "group": "G3"},
    ]
    check("多行刚接：3to4 多从节点、1000→001000 规范化与组名/gid 次序保留",
          multi.ok and mcv.get("rigid_links") == want_multi,
          str(mcv.get("rigid_links")))

    with tempfile.TemporaryDirectory(prefix="bs_rl_exp_") as td:
        tmp = Path(td)
        w, txt, back = _write_read(m, tmp, "full")
        check("write_mct 写 *RIGIDLINK，write_midas_file(canonical) 同源可写",
              "*RIGIDLINK" in txt and "2, 111111, 3, " in txt
              and not any("RIGIDLINK 条目" in x for x in w),
              str([ln for ln in txt.splitlines() if "RIGID" in ln or ln.startswith("2, 111")]))
        p2 = tmp / "full_canon.mct"
        EF.write_midas_file(cv, str(p2))
        t2 = p2.read_text(encoding="utf-8")
        check("write_midas_file(canonical) 同样写 *RIGIDLINK",
              "*RIGIDLINK" in t2 and "2, 111111, 3, " in t2)
        check("全 3D 导出回读：无 errors/losses，CE 项集合与 rigid_links 一致",
              back.ok and not back.errors and not back.losses
              and len(back.model.ces) == 6
              and _ce_sets_equal(m.ces, back.model.ces)
              and EF.to_canonical(back.model)[0].get("rigid_links") == want,
              f"errs={back.errors} losses={back.losses}")

        _w, mtxt, mback = _write_read(multi.model, tmp, "multi")
        want_lines = [
            "2, 110001, 3to4, G1",
            "2, 001000, 5, G2",
            "1, 000100, 6, G3",
        ]
        check("多行 *RIGIDLINK 文本按原次序/组名/规范化 DOF/3to4 写出",
              all(ln in mtxt.splitlines() for ln in want_lines)
              and mtxt.splitlines().index(want_lines[0])
              < mtxt.splitlines().index(want_lines[1])
              < mtxt.splitlines().index(want_lines[2]),
              str([ln for ln in mtxt.splitlines() if ln.count(",") >= 3
                   and ln[0].isdigit() and ln.split(",")[2].strip().startswith("3")]))
        check("多行导出回读：rigid_links 与 CE 项集合完整保留",
              mback.ok and EF.to_canonical(mback.model)[0].get("rigid_links") == want_multi
              and _ce_sets_equal(multi.model.ces, mback.model.ces),
              f"links={EF.to_canonical(mback.model)[0].get('rigid_links')}")

        imp_mm = mct_io.read_mct_text(V._rigid_mct(mm=True), title="rigid_mm")
        _w, mmtxt, mmback = _write_read(imp_mm.model, tmp, "mm_out")
        check("KN,MM 刚接：导入→导出 N,M→回读后 1 m 力臂/rigid_links/CE 一致",
              imp_mm.ok and mmback.ok and "*RIGIDLINK" in mmtxt
              and EF.to_canonical(mmback.model)[0].get("rigid_links") == want
              and _ce_sets_equal(imp_mm.model.ces, mmback.model.ces),
              f"errs={mmback.errors} losses={mmback.losses}")

        no_rl = mct_io.read_mct_text(V._rigid_mct(with_rigid=False))
        ncv, nw = EF.to_canonical(no_rl.model)
        _w, ntxt, _b = _write_read(no_rl.model, tmp, "no_rl")
        check("无刚接模型零污染：rigid_links=[]、不写 *RIGIDLINK、无 CE 告警",
              ncv.get("rigid_links") == [] and "*RIGIDLINK" not in ntxt
              and not any("约束方程" in x for x in nw),
              str(nw)[:120])


def offline_isolation_and_stale() -> None:
    print("\n[2] 不误判刚域/一般 CE、陈旧元数据与非法 canonical（离线）")
    imp = mct_io.read_mct_text(V._rigid_mct())
    m = imp.model
    with tempfile.TemporaryDirectory(prefix="bs_rl_iso_") as td:
        tmp = Path(td)

        # 去掉来源标记 → 任意 CE 不能被猜成 *RIGIDLINK
        untag = m.model_copy(deep=True)
        for ce in untag.ces:
            ce.source = None
        ucv, uw = EF.to_canonical(untag)
        _w, utxt, _b = _write_read(untag, tmp, "untag")
        check("去掉来源标记的 6 条 CE：不猜 *RIGIDLINK，显式保留未导出 CE 告警",
              ucv.get("rigid_links") == [] and len(untag.ces) == 6
              and "*RIGIDLINK" not in utxt
              and any("无法映射为 Midas *RIGIDLINK" in x for x in uw),
              str([x for x in uw if "CE" in x])[:160])

        # *OFFSET 导入的刚域 CE 不能被误判为 *RIGIDLINK，应由 *OFFSET 自己回写
        off = mct_io.read_mct_text(O._offset_mct())
        ocv, ow = EF.to_canonical(off.model)
        _w, otxt, _b = _write_read(off.model, tmp, "offset")
        check("*OFFSET 刚域 CE 不误判为 *RIGIDLINK，按 *OFFSET 独立回写",
              off.ok and len(off.model.ces) > 0
              and ocv.get("rigid_links") == [] and "*RIGIDLINK" not in otxt
              and bool(ocv.get("beam_offsets")) and "*OFFSET" in otxt
              and any("Midas *OFFSET 梁端刚域" in x for x in ow),
              f"ces={len(off.model.ces)} links={ocv.get('rigid_links')} offsets={len(ocv.get('beam_offsets') or [])}")

        # *ELASTICLINK RIGID 导入的等自由度 CE 也不能被误判，应由 ELNK 自己回写
        el = mct_io.read_mct_text(E._rigid_beam_mct())
        ecv, ew = EF.to_canonical(el.model)
        _w, etxt, _b = _write_read(el.model, tmp, "elnk_rigid")
        check("*ELASTICLINK RIGID 不误判为 *RIGIDLINK，按 *ELASTICLINK RIGID 独立回写",
              el.ok and len(el.model.ces) > 0
              and ecv.get("rigid_links") == [] and "*RIGIDLINK" not in etxt
              and bool(ecv.get("mct_elastic_links"))
              and "*ELASTICLINK" in etxt and "RIGID, 0," in etxt
              and any("含刚性自由度的 Midas *ELASTICLINK" in x for x in ew),
              f"ces={len(el.model.ces)} links={ecv.get('rigid_links')} elnk={len(ecv.get('mct_elastic_links') or [])}")

        # 修改 CE 系数 → 元数据与当前方程不一致，拒绝回写
        m_coef = mct_io.read_mct_text(V._rigid_mct()).model
        m_coef.ces[0].terms[0].coef += 0.1
        ccv, cw = EF.to_canonical(m_coef)
        _w, ctxt, _b = _write_read(m_coef, tmp, "stale_coef")
        check("CE 系数被修改后拒绝回写 *RIGIDLINK 并告警不一致",
              ccv.get("rigid_links") == [] and "*RIGIDLINK" not in ctxt
              and any("不一致" in x for x in cw),
              str([x for x in cw if "不一致" in x])[:160])

        # 修改节点坐标 → 力臂变化，拒绝回写旧定义
        m_node = mct_io.read_mct_text(V._rigid_mct()).model
        next(n for n in m_node.nodes if n.id == 3).x += 0.5
        ncv, nw = EF.to_canonical(m_node)
        _w, ntxt, _b = _write_read(m_node, tmp, "stale_node")
        check("节点坐标改变后拒绝回写 *RIGIDLINK 并告警不一致",
              ncv.get("rigid_links") == [] and "*RIGIDLINK" not in ntxt
              and any("不一致" in x for x in nw),
              str([x for x in nw if "不一致" in x])[:160])

        # 删除其中一条 CE → 行内方程数量不符，拒绝回写
        m_drop = mct_io.read_mct_text(V._rigid_mct()).model
        m_drop.ces = m_drop.ces[:-1]
        dcv, dw = EF.to_canonical(m_drop)
        _w, dtxt, _b = _write_read(m_drop, tmp, "stale_drop")
        check("删除部分刚接 CE 后拒绝回写 *RIGIDLINK 并告警数量不一致",
              dcv.get("rigid_links") == [] and "*RIGIDLINK" not in dtxt
              and any("应有 6 条" in x and "当前 5 条" in x for x in dw),
              str([x for x in dw if "应有" in x])[:160])

        # 直接 canonical 的非法 rigid_links 条目：逐条告警，不写畸形 *RIGIDLINK
        cv, _ = EF.to_canonical(m)
        bad_cv = copy.deepcopy(cv)
        bad_cv["rigid_links"] = [
            {"master": 2, "dof": "111111", "slaves": [2], "group": ""},
            {"master": 2, "dof": "120001", "slaves": [3], "group": ""},
            {"master": 99, "dof": "111111", "slaves": [3], "group": ""},
        ]
        p_bad = tmp / "bad_canonical.mct"
        w_bad = mct_io.write_mct_from_canonical(bad_cv, p_bad)
        t_bad = p_bad.read_text(encoding="utf-8")
        check("canonical 非法 rigid_links（主从相同/坏 DOF/未知节点）均告警且不写出",
              "*RIGIDLINK" not in t_bad
              and sum(1 for x in w_bad if "*RIGIDLINK 条目" in x) == 3,
              str([x for x in w_bad if "*RIGIDLINK" in x])[:220])


def offline_export_all() -> None:
    print("\n[3] export_all：MCT 写 *RIGIDLINK，ANSYS/Abaqus 明示边界（离线）")
    imp = mct_io.read_mct_text(V._rigid_mct())
    with tempfile.TemporaryDirectory(prefix="bs_rl_all_") as td:
        out = EF.export_all(imp.model, td, stem="rigid")
        ans = Path(out["paths"]["ansys"]).read_text(encoding="utf-8")
        abq = Path(out["paths"]["abaqus"]).read_text(encoding="utf-8")
        mct = Path(out["paths"]["midas"]).read_text(encoding="utf-8")
        check("export_all：MCT 写 *RIGIDLINK，warnings 明示 ANSYS/Abaqus 不生成刚接",
              "*RIGIDLINK" in mct
              and any("*RIGIDLINK 主从刚体连接已写入 MCT" in x for x in out["warnings"]),
              str([x for x in out["warnings"] if "RIGIDLINK" in x]))
        check("ANSYS/Abaqus 文件内写 *RIGIDLINK 未导出警告注释",
              "*RIGIDLINK rigid link(s) not exported to APDL" in ans
              and "*RIGIDLINK rigid link(s) not exported to Abaqus" in abq
              and all(ln.lstrip().startswith("!")
                      for ln in ans.splitlines() if "*RIGIDLINK" in ln)
              and all(ln.lstrip().startswith("**")
                      for ln in abq.splitlines() if "*RIGIDLINK" in ln),
              f"ans={'RIGIDLINK' in ans} abq={'RIGIDLINK' in abq}")


def real_kernel() -> None:
    print("\n[4] 真实 FEM-Eigen 3D：悬臂+刚臂闭式解与 *RIGIDLINK 往返（无内核时 SKIP）")
    try:
        from fem_eigen_3d import fem_eigen_3d_available
        from solver_3d import solve
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实 *RIGIDLINK 往返（{exc}）")
        return
    if not fem_eigen_3d_available():
        print("  SKIP 真实 *RIGIDLINK 往返（缺 example_3d_grillage.exe）")
        return

    E_mod, I, L, H, P = 2.0e11, 1.0e-4, 10.0, 1.0, -1000.0
    M = -H * P
    u_exact = P * L ** 3 / (3.0 * E_mod * I) - M * L ** 2 / (2.0 * E_mod * I)
    r_exact = -P * L ** 2 / (2.0 * E_mod * I) + M * L / (E_mod * I)
    with tempfile.TemporaryDirectory(prefix="bs_rl_real_") as td:
        tmp = Path(td)
        imp = mct_io.read_mct_text(V._rigid_mct(), title="rigid_real")
        _w, _t, back = _write_read(imp.model, tmp, "roundtrip")
        r0 = solve(imp.solve_model(), out_dir=tmp / "r0")
        r1 = solve(back.solve_model(), out_dir=tmp / "r1")
        du = max(abs(r0.final_disp[k] - r1.final_disp.get(k, 0.0))
                 for k in r0.final_disp)
        db = max(abs((r0.final_beam.get(k) or {}).get(c, 0.0)
                     - (r1.final_beam.get(k) or {}).get(c, 0.0))
                 for k in set(r0.final_beam) & set(r1.final_beam)
                 for c in ("N", "Vy", "Vz", "T", "My", "Mz"))
        check("真实 FEM 3D 原模型 vs *RIGIDLINK 往返：位移与六分量逐值一致",
              back.ok and du < 1e-10 and db < 1e-4,
              f"dU={du:.3g} dB={db:.3g}")
        d = r1.final_disp
        u2, ry2 = d.get((2, 3), math.nan), d.get((2, 5), math.nan)
        master = [d.get((2, k), math.nan) for k in range(1, 7)]
        slave = [d.get((3, k), math.nan) for k in range(1, 7)]
        rigid_ok = (
            all(math.isfinite(v) for v in master + slave)
            and near(slave[0], master[0], 2e-4, 1e-8)
            and near(slave[1], master[1] + master[5] * H, 2e-4, 1e-8)
            and near(slave[2], master[2] - master[4] * H, 2e-4, 1e-8)
            and all(near(slave[k], master[k], 2e-4, 1e-9) for k in range(3, 6))
        )
        check("往返模型主节点命中刚臂闭式解，从节点满足 u_s=u_m+θ×r、θ_s=θ_m",
              near(u2, u_exact, 2e-4, 1e-8) and near(ry2, r_exact, 2e-4, 1e-9)
              and rigid_ok,
              f"u={u2:.6g}/{u_exact:.6g} ry={ry2:.6g}/{r_exact:.6g}")

        imm = mct_io.read_mct_text(V._rigid_mct(mm=True), title="rigid_mm_real")
        _w, _t, mm_back = _write_read(imm.model, tmp, "mm_roundtrip")
        rm0 = solve(imm.solve_model(), out_dir=tmp / "rm0")
        rm1 = solve(mm_back.solve_model(), out_dir=tmp / "rm1")
        u_mm = rm1.final_disp.get((2, 3), math.nan)
        r_mm = rm1.final_disp.get((2, 5), math.nan)
        du_mm = abs(u_mm - rm0.final_disp.get((2, 3), math.nan))
        check("KN,MM 刚接导出 N,M 回读求解：位移/转角命中同一闭式解且与原点一致",
              mm_back.ok and near(u_mm, u_exact, 2e-4, 1e-8)
              and near(r_mm, r_exact, 2e-4, 1e-9) and du_mm < 1e-10,
              f"u={u_mm:.6g} ry={r_mm:.6g} du={du_mm:.3g}")


def main() -> int:
    offline_canonical_and_export()
    offline_isolation_and_stale()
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
