#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 107 批：MCT 温度荷载 `*SYSTEMPER` / `*ELTEMPER` / `*THERGRAD` 导入导出守卫。

覆盖：
1. `*SYSTEMPER` 最终温度 − STRUCTYPE 初始温度 → 均匀温差；
2. `*ELTEMPER` 逐单元最终温度 → 逐单元 UNIFORM 温差；
3. `*THERGRAD` BEAM 局部 z 向梯度（bUSEHZ=NO/YES）→ GRADIENT + 单元 H 覆盖；
4. 静态荷载 + 温度混合的 MCT：导入为单阶段原生 Stage3D 温度增量；
5. MCT 导出写材料 THERMAL、独立 TEMP 工况、`*SYSTEMPER`/`*ELTEMPER`/`*THERGRAD`，
   并避免 `SYSTEMPER+ELTEMPER` 覆盖语义歧义；
6. 多温度工况、`SYSTEMPER+ELTEMPER` 混用、`*NDTEMPER`/`*BSTEMPER`、板/TY 梯度、
   截面高度不明、`*STAGE`+温度均显式 losses；
7. 真实 FEM-Eigen 3D 固定梁闭式解：均匀轴力 −EAαΔT、梯度端矩 −EIαΔT/H。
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

import export_formats as EF  # noqa: E402
import mct_io  # noqa: E402
from model_spec_3d import ElementTemp3D, validate_model_3d  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []
E, A, IY, J, ALPHA, H = 2.0e11, 0.01, 1.0e-4, 2.0e-4, 1.2e-5, 1.0


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  [{detail}]" if detail else ""))


def near(a: float, b: float, rel: float = 1e-10, abs_: float = 1e-12) -> bool:
    return abs(a - b) <= max(abs_, rel * max(abs(a), abs(b)))


def _temp_mct(*, struct_temp: float = 0.0, section_h: bool = True,
              body: str = "") -> str:
    fib = "0, 0, 0.5, 0.5, 0, 0, 9, 9, 0, 0" if section_h else "0, 0, 0, 0, 9, 9, 9, 9, 0, 0"
    lines = [
        "*VERSION", "8.8.5", "*UNIT", "N, M", "*STRUCTYPE",
        f"0, 0, 9.806, {struct_temp:g}, NO, NO", "*MATERIAL",
        f"1, USER, MAT1, 0, 0, 0, 0, NO, 0, 2, {E:.6g}, 0.3, {ALPHA:.6g}, 0, 0",
        "*SECTION", "1, VALUE, SEC1, CC, 0, 0, 0, 0, 0, 0",
        f"{A:.6g}, {A:.6g}, {A:.6g}, {J:.6g}, {IY:.6g}, {IY:.6g}",
        fib, "0, 0, 0, 0, 0, 0, 0, 0, 0, 0",
        "*NODE", "1, 0, 0, 0", "2, 5, 0, 0", "3, 10, 0, 0",
        "*ELEMENT",
        "1, BEAM, 1, 1, 1, 2, 0, 0, 0",
        "2, BEAM, 1, 1, 2, 3, 0, 0, 0",
        "*CONSTRAINT", "1, 111111,", "3, 111111,",
        "*STLDCASE", "TEMP, T, temperature", "*USE-STLD, TEMP",
        body, "*ENDDATA",
    ]
    return "\n".join(lines) + "\n"


def _temps(model) -> list[tuple[int, str, float]]:
    out = []
    for t in model.element_temperatures:
        for part in str(t.elements).replace(",", " ").split():
            if "-" in part:
                a, b = (int(x) for x in part.split("-", 1))
                ids = range(a, b + 1)
            else:
                ids = [int(part)]
            for eid in ids:
                out.append((eid, t.kind.upper(), float(t.dT)))
    return sorted(out)


def group_offline() -> None:
    print("[1] *SYSTEMPER / *ELTEMPER / *THERGRAD 导入与字段口径（离线）")
    iu = mct_io.read_mct_text(_temp_mct(body="*SYSTEMPER, 20, TEMP"))
    check("*SYSTEMPER 20 → uniform_temperature=20，材料 THERMAL→Real.ALPHA",
          iu.ok and not iu.losses and iu.model.uniform_temperature == 20.0
          and near(iu.model.reals[0].ALPHA, ALPHA)
          and not iu.model.element_temperatures and not iu.model.stages,
          f"errs={iu.errors} losses={iu.losses}")
    ii = mct_io.read_mct_text(_temp_mct(
        struct_temp=10.0, body="*SYSTEMPER, 30, TEMP"))
    check("初始温度 10℃ + SYSTEMPER 30℃ → 温差 20℃ 且 notes 说明",
          ii.ok and ii.model.uniform_temperature == 20.0
          and any("初始温度" in x for x in ii.notes),
          f"T={ii.model.uniform_temperature} notes={ii.notes}")

    ie = mct_io.read_mct_text(_temp_mct(
        struct_temp=5.0, body="*ELTEMPER\n1, 25, TEMP\n2, 35, TEMP"))
    check("*ELTEMPER 最终 25/35℃、初始 5℃ → 逐单元 UNIFORM 20/30℃",
          ie.ok and ie.model.uniform_temperature is None
          and _temps(ie.model) == [(1, "UNIFORM", 20.0), (2, "UNIFORM", 30.0)],
          str(_temps(ie.model)))

    for use_hz, sec_h, label in (("NO", True, "bUSEHZ=NO,HZ=1"),
                                 ("YES", True, "bUSEHZ=YES,截面H=1")):
        hz = 1.0 if use_hz == "NO" else 0.0
        ig = mct_io.read_mct_text(_temp_mct(
            section_h=sec_h,
            body=f"*THERGRAD\n1to2, 1, 20, {use_hz}, {hz:g}, 0, NO, 0, TEMP"))
        check(f"*THERGRAD {label} → 2 条 GRADIENT 20℃ + Element.h=1m",
              ig.ok and not ig.losses
              and _temps(ig.model) == [(1, "GRADIENT", 20.0), (2, "GRADIENT", 20.0)]
              and all(near(e.h, 1.0) for e in ig.model.elements),
              f"losses={ig.losses} h={[e.h for e in ig.model.elements]}")

    im = mct_io.read_mct_text(_temp_mct(
        body="*SYSTEMPER, 20, TEMP\n*THERGRAD\n1to2, 1, 20, NO, 1, 0, NO, 0, TEMP"))
    check("SYSTEMPER + THERGRAD 可共存（均温 + 线性梯度）",
          im.ok and im.model.uniform_temperature == 20.0
          and len(_temps(im.model)) == 2 and not im.losses,
          f"losses={im.losses} temps={_temps(im.model)}")

    print("\n[2] MCT 导出：材料 THERMAL、独立 TEMP 工况与 SYSTEMPER/ELTEMPER 消歧")
    with tempfile.TemporaryDirectory(prefix="bs_mct_temp_") as td:
        tmp = Path(td)
        p = tmp / "system.mct"
        w = mct_io.write_mct(iu.model, p)
        t = p.read_text(encoding="utf-8")
        check("均匀温度导出 TEMP 型工况、THERMAL=1.2e-5 与 *SYSTEMPER",
              "TEMP, T," in t and "*USE-STLD, TEMP" in t
              and "*SYSTEMPER, 20, TEMP" in t
              and "1.2e-05" in t and "*ELTEMPER" not in t
              and "*THERGRAD" not in t,
              str(w))
        cv, _ = EF.to_canonical(iu.model)
        p2 = tmp / "canon.mct"
        EF.write_midas_file(cv, str(p2))
        check("canonical 保留 uniform_temperature / material.thermal_expansion",
              cv["loads"]["uniform_temperature"] == 20.0
              and near(cv["materials"][0]["thermal_expansion"], ALPHA)
              and "*SYSTEMPER, 20, TEMP" in p2.read_text(encoding="utf-8"))

        pg = tmp / "grad.mct"
        mct_io.write_mct(ig.model, pg)
        gt = pg.read_text(encoding="utf-8")
        check("梯度导出 *THERGRAD（NO, HZ=1）且写 2 单元",
              "*THERGRAD" in gt
              and "1, 1, 20, NO, 1, 0, NO, 0, TEMP" in gt
              and "2, 1, 20, NO, 1, 0, NO, 0, TEMP" in gt,
              "\n".join(ln for ln in gt.splitlines() if "THERGRAD" in ln or ", 1, 20," in ln))

        # 全局均温 + 单元覆盖：导出为全单元 *ELTEMPER，避免 SYSTEMPER/ELTEMPER 混合。
        mix = iu.model.model_copy(update={
            "element_temperatures": [ElementTemp3D(
                elements="1", kind="UNIFORM", dT=5.0)]})
        pm = tmp / "mixed_uniform.mct"
        mct_io.write_mct(mix, pm)
        mt = pm.read_text(encoding="utf-8")
        imix = mct_io.read_mct_text(mt)
        check("全局 20 + 单元 1 加 5 → 导出 ELTEMPER 1=25/2=20，不写 SYSTEMPER",
              imix.ok and "*SYSTEMPER" not in mt
              and "*ELTEMPER" in mt and "1, 25, TEMP" in mt
              and "2, 20, TEMP" in mt
              and _temps(imix.model) == [(1, "UNIFORM", 25.0), (2, "UNIFORM", 20.0)],
              f"temps={_temps(imix.model)} errs={imix.errors}")

        # 静态节点力 + 温度：导入为单阶段原生温度；导出拆回 D + T 两工况。
        st = _temp_mct(body="")
        st = st.replace("*STLDCASE", "*STLDCASE\nDL, D, load\n*USE-STLD, DL\n*CONLOAD\n2, 0, 0, -1000, 0, 0, 0,\n*USE-STLD, TEMP")
        st = st.replace("*ENDDATA", "*SYSTEMPER, 20, TEMP\n*ENDDATA")
        ist = mct_io.read_mct_text(st)
        pst = tmp / "static_temp.mct"
        mct_io.write_mct(ist.model, pst)
        stt = pst.read_text(encoding="utf-8")
        check("静态 CONLOAD + SYSTEMPER：导入单阶段温度，导出分 D/T 两工况",
              ist.ok and len(ist.model.stages) == 1
              and ist.model.stages[0].uniform_temperature == 20.0
              and "DL, D," in stt and "TEMP, T," in stt
              and "*CONLOAD" in stt and "*SYSTEMPER, 20, TEMP" in stt,
              f"errs={ist.errors} losses={ist.losses}")

    print("\n[3] 不支持/冲突语义显式 losses，无温度零污染")
    multi = _temp_mct(body="").replace(
        "*ENDDATA",
        "*SYSTEMPER, 20, TEMP\n*USE-STLD, TEMP2\n"
        "*SYSTEMPER, 30, TEMP2\n*ENDDATA")
    imu = mct_io.read_mct_text(multi)
    check("多个温度荷载工况显式 losses 且不错误合并",
          imu.ok and imu.model.uniform_temperature is None
          and any("多个温度荷载工况" in x for x in imu.losses),
          str(imu.losses))
    imix2 = mct_io.read_mct_text(_temp_mct(
        body="*SYSTEMPER, 20, TEMP\n*ELTEMPER\n1, 25, TEMP"))
    check("SYSTEMPER+ELTEMPER 混用显式 losses（不猜覆盖/叠加）",
          imix2.ok and imix2.model.uniform_temperature is None
          and not imix2.model.element_temperatures
          and any("混用 *SYSTEMPER 与 *ELTEMPER" in x for x in imix2.losses),
          str(imix2.losses))
    il = mct_io.read_mct_text(_temp_mct(
        body="*NDTEMPER\n1, 20, TEMP\n*BSTEMPER\n1, TOP, 2, TEMP"))
    check("*NDTEMPER/*BSTEMPER 进入已登记 losses 而非未识别",
          il.ok and any("NDTEMPER" in x for x in il.losses)
          and any("BSTEMPER" in x for x in il.losses)
          and not any("未识别" in x for x in il.losses),
          str(il.losses))
    bad_grads = [
        ("板 iETYP=2", "1to2, 2, 20, NO, 1, 0, NO, 0, TEMP", "iETYP=2"),
        ("TY 非零", "1to2, 1, 20, NO, 1, 10, NO, 0, TEMP", "TY=10"),
    ]
    for label, line, needle in bad_grads:
        x = mct_io.read_mct_text(_temp_mct(body=f"*THERGRAD\n{line}"))
        check(f"THERGRAD {label} 显式 loss",
              x.ok and any(needle in z for z in x.losses)
              and not x.model.element_temperatures, str(x.losses))
    ih = mct_io.read_mct_text(_temp_mct(
        section_h=False, body="*THERGRAD\n1to2, 1, 20, YES, 0, 0, NO, 0, TEMP"))
    check("THERGRAD bUSEHZ=YES 但截面高度未知 → loss，不猜 H",
          ih.ok and any("高度无法" in z for z in ih.losses)
          and not ih.model.element_temperatures, str(ih.losses))

    stage_txt = _temp_mct(body="")
    stage_txt = stage_txt.replace(
        "*CONSTRAINT\n1, 111111,\n3, 111111,",
        "*GROUP\nALL, 1to3, 1to2, 0\n*BNDR-GROUP\nFIX, 0\n*LOAD-GROUP\nTEMP\n"
        "*CONSTRAINT\n1, 111111, FIX\n3, 111111, FIX")
    stage_txt = stage_txt.replace(
        "*ENDDATA",
        "*STAGE\n NAME=CS1, 1, YES, YES, NO, 5\n AELEM=ALL, 7\n"
        " ABNDR=FIX, DEFORMED\n ALOAD=TEMP, FIRST\n*SYSTEMPER, 20, TEMP\n*ENDDATA")
    isg = mct_io.read_mct_text(stage_txt)
    check("MCT 同时含 *STAGE 与温度：明确 loss，不把温度并进全阶段",
          any("同时含 *STAGE 与温度荷载" in z for z in isg.losses),
          f"errs={isg.errors} losses={isg.losses}")

    with tempfile.TemporaryDirectory(prefix="bs_mct_temp_zero_") as td0:
        i0 = mct_io.read_mct_text(_temp_mct(body=""))
        p0 = Path(td0) / "no_temp.mct"
        mct_io.write_mct(i0.model, p0)
        t0 = p0.read_text(encoding="utf-8")
        check("无温度段零污染：模型为空、MCT 不写温度段/TEMP 工况",
              i0.ok and i0.model.uniform_temperature is None
              and not i0.model.element_temperatures
              and not any(k in t0 for k in ("*SYSTEMPER", "*ELTEMPER", "*THERGRAD", "TEMP, T,")))


def group_real_kernel() -> None:
    print("\n[4] 真实 FEM-Eigen 3D：固定梁均匀轴力/梯度弯矩闭式解（无内核时 SKIP）")
    try:
        from fem_eigen_3d import fem_eigen_3d_available
        from solver_3d import solve
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实 MCT 温度（{exc}）")
        return
    if not fem_eigen_3d_available():
        print("  SKIP 真实 MCT 温度（缺 example_3d_grillage.exe）")
        return

    want_n = -E * A * ALPHA * 20.0
    want_m = -E * IY * ALPHA * 20.0 / H
    with tempfile.TemporaryDirectory(prefix="bs_mct_temp_real_") as td:
        tmp = Path(td)
        cases = [
            ("uniform", _temp_mct(body="*SYSTEMPER, 20, TEMP"), want_n, None),
            ("gradient", _temp_mct(
                body="*THERGRAD\n1to2, 1, 20, NO, 1, 0, NO, 0, TEMP"), None, want_m),
            ("combined", _temp_mct(
                body="*SYSTEMPER, 20, TEMP\n"
                     "*THERGRAD\n1to2, 1, 20, NO, 1, 0, NO, 0, TEMP"), want_n, want_m),
        ]
        for label, txt, n_want, m_want in cases:
            m0 = mct_io.read_mct_text(txt).model
            p = tmp / f"{label}.mct"
            mct_io.write_mct(m0, p)
            m1 = mct_io.read_mct_text(p.read_text(encoding="utf-8")).model
            r0 = solve(m0, out_dir=tmp / f"o_{label}")
            r1 = solve(m1, out_dir=tmp / f"r_{label}")
            n0, n1 = (r.final_beam.get((1, "i"), {}).get("N", math.nan)
                      for r in (r0, r1))
            my0, my1 = (r.final_beam.get((1, "i"), {}).get("My", math.nan)
                        for r in (r0, r1))
            ok = (n_want is None or (near(n0, n_want, 1e-8) and near(n1, n_want, 1e-8)))
            ok = ok and (m_want is None or (near(my0, m_want, 1e-8)
                                            and near(my1, m_want, 1e-8)))
            ok = ok and near(n0, n1, 1e-9, 1e-6) and near(my0, my1, 1e-9, 1e-6)
            check(f"{label}：原模型/往返耦合闭式解 N={n_want} / My={m_want}",
                  ok, f"N0={n0:.8g} N1={n1:.8g} My0={my0:.8g} My1={my1:.8g}")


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
