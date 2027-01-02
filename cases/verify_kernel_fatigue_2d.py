#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""2D 施工阶段循环退化（opt-in，*STAGE FATIGUE=1 + *FATIGUE2D）守卫。

钉死：
  1. 契约：BridgeSpec.fatigue_2d 只在显式给出时才在 .dat 写出 *FATIGUE2D，
     FATIGUE=1 只落在目标阶段的 *STAGE 行；默认零污染（不写段、不多字节）。
  2. 校验：缺数据段 / 无事阶段 / 多阶段 / 曲线非法 / 折点不全或自洽性 /
     截止限越界 / 空谱档 / 不存在的单元 / Δσ≤0 / n≤0 / 单元未激活，全部中文
     拒绝，且与内核 readModel2D / solveModel2DStages 的拒绝口径一致。
  3. 解析器：fatigue_kernel_2d 解析 [FATIGUE2D] 段，good case 出行出表，
     坏段（无段 / ERROR / 段头 / SCHEMA / BASIS / 行格式 / 越界 / E_eff
     不自洽 / NROW 不符 / 重复行）一律拒绝、不给半表、不补零。
  4. 真跑（有 example_stage.exe 时）：D=0.5 时成桥态位移恰为基准 ×2；
     跨阶段保持折减；res.kernel_fatigue 与表可达；无疲劳模型不写明细；
     backward_stages 与 fatigue_2d 互斥；运行清单登记 kernel_fatigue。
无内核 exe 时第 4 组明确 SKIP，离线契约照常 PASS。
"""

from __future__ import annotations

import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from bridgestudio.spec.bridge_spec import (BoundaryDef, BridgeSpec,  # noqa: E402
                                           ElemDef, ElemKind, ElemTypeDef,
                                           Fatigue2DSpec, FatigueBin2D,
                                           MaterialDef, NodeDef, Stage2D,
                                           StageLoadDef)
import fatigue_kernel_2d as FK  # noqa: E402
import fatigue_sn as FSN  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def skip(name: str, why: str) -> None:
    CHECKS.append((name, True, f"SKIP {why}"))
    print(f"  SKIP  {name}  {why}")


def _spec(*, fatigue: bool = True, bins: list[FatigueBin2D] | None = None,
          curve: Fatigue2DSpec | None = None,
          stage2_fatigue: bool = False) -> BridgeSpec:
    f2 = curve if curve is not None else Fatigue2DSpec(
        sigma_c=120e6, m=3.0, n_c=2e6,
        bins=(bins if bins is not None else [
            FatigueBin2D(elem=1, dsig=120e6, n=1e6),
            FatigueBin2D(elem=2, dsig=120e6, n=1e6)]))
    return BridgeSpec(
        title="kernel_fatigue_2d_probe",
        nodes=[NodeDef(id=1, x=0.0, y=0.0), NodeDef(id=2, x=5.0, y=0.0),
               NodeDef(id=3, x=10.0, y=0.0)],
        elements=[ElemDef(id=1, type_id=1, n1=1, n2=2),
                  ElemDef(id=2, type_id=1, n1=2, n2=3)],
        elem_types=[ElemTypeDef(id=1, kind=ElemKind.BEAM, mat=1, A=0.18,
                                I=0.0054, WT=0.09, WB=0.09)],
        materials=[MaterialDef(id=1, E=3.0e10, dens=0.0)],
        boundaries=[BoundaryDef(node=1, dofs="1-2"),
                    BoundaryDef(node=3, dofs="2")],
        stages=[Stage2D(id=1, activate=[1, 2], time=100.0, fatigue=fatigue,
                        loads=[StageLoadDef(node=2, dof=2, value=-1000.0)]),
                Stage2D(id=2, time=200.0, fatigue=stage2_fatigue)],
        fatigue_2d=f2,
    )


def _errs(spec: BridgeSpec) -> str:
    return " | ".join(spec.validate_model())


GOOD_TXT = """[FATIGUE2D]
SCHEMA=bridgestudio.fatigue_kernel_2d BASIS=2d_stage NROW=2
NOTE=唯象刚度折减
STAGE1 E1 DAMAGE_STAGE=0.5 DAMAGE_TOTAL=0.5 E_BASE=30000000000 E_EFF=15000000000
STAGE1 E2 DAMAGE_STAGE=0.25 DAMAGE_TOTAL=0.25 E_BASE=30000000000 E_EFF=22500000000
"""


def contract_checks() -> None:
    print("\n[1] 契约与默认零污染")
    base = _spec()
    dat = base.to_dat()
    check("启用时 .dat 写出 *FATIGUE2D 段与 S-N 参数 + 谱档行",
          "*FATIGUE2D" in dat
          and dat.count("SNC=1.2e+08 M=3 NC=2e+06") == 1
          and dat.count("ELEM=1 DSIG=1.2e+08 N=1e+06") == 1
          and dat.count("ELEM=2 DSIG=1.2e+08 N=1e+06") == 1)
    _fat_lines = [ln for ln in dat.splitlines()
                  if "FATIGUE=1" in ln and not ln.lstrip().startswith("!")]
    check("FATIGUE=1 只落在目标阶段的 *STAGE 行",
          len(_fat_lines) == 1
          and _fat_lines[0] == "1 ACTIVE=1-2 TIME=100 FATIGUE=1"
          and "2 TIME=200" in dat)
    plain = _spec()
    plain.fatigue_2d = None
    for st in plain.stages:
        st.fatigue = False
    dat_plain = plain.to_dat()
    check("默认（无 fatigue_2d / 无 FATIGUE=1）不写段、不多写开关",
          "*FATIGUE2D" not in dat_plain and "FATIGUE=" not in dat_plain)
    base_line = base.fatigue_2d.to_dat()[0]
    check("单段曲线（无折点/截止限）不多写 DSD/ND/M2/DSL 键",
          "DSD=" not in base_line and "ND=" not in base_line
          and "M2=" not in base_line and "DSL=" not in base_line,
          base_line)
    c2 = Fatigue2DSpec(sigma_c=120e6, m=3.0, n_c=2e6,
                       sigma_d=60e6, n_d=2e6 * 2.0 ** 3.0, m2=5.0,
                       sigma_l=30e6, bins=[FatigueBin2D(elem=1, dsig=80e6,
                                                        n=1e5)])
    line = c2.to_dat()[0]
    check("折点/截止限键名与内核一致（DSD/ND/M2/DSL）",
          line.startswith("SNC=1.2e+08 M=3 NC=2e+06 DSD=6e+07")
          and "ND=1.6e+07 M2=5 DSL=3e+07" in line,
          line)


def validation_checks() -> None:
    print("\n[2] 输入校验（中文拒绝，与内核同口径）")
    s = _spec()
    check("合法模型校验通过", s.validate_model() == [], _errs(s))

    s1 = _spec()
    s1.fatigue_2d = None
    check("阶段 FATIGUE=1 缺 *FATIGUE2D 被拒",
          "缺 fatigue_2d" in _errs(s1), _errs(s1))

    s2 = _spec(fatigue=False)
    check("有 fatigue_2d 但无 FATIGUE=1 阶段被拒",
          "生效路径" in _errs(s2), _errs(s2))

    s3 = _spec(stage2_fatigue=True)
    check("两个阶段同时 FATIGUE=1 被拒",
          "只能有一个阶段" in _errs(s3), _errs(s3))

    s4 = _spec()
    s4.fatigue_2d.sigma_c = 0.0
    check("SNC≤0 被拒", "sigma_c>0" in _errs(s4), _errs(s4))

    s5 = _spec()
    s5.fatigue_2d.m = 0.0
    check("M≤0 被拒", "m>0" in _errs(s5), _errs(s5))

    s6 = _spec()
    s6.fatigue_2d.sigma_d = 60e6
    check("折点只给 DSD 不给 ND/M2 被拒",
          "必须同时给出" in _errs(s6), _errs(s6))

    s7 = _spec(curve=Fatigue2DSpec(
        sigma_c=120e6, m=3.0, n_c=2e6, sigma_d=150e6,
        n_d=2e6, m2=5.0, bins=[FatigueBin2D(elem=1, dsig=1e8, n=1e5)]))
    check("DSD>SNC 被拒", "sigma_d 需满足" in _errs(s7), _errs(s7))

    s8 = _spec(curve=Fatigue2DSpec(
        sigma_c=120e6, m=3.0, n_c=2e6, sigma_d=60e6,
        n_d=123.0, m2=5.0, bins=[FatigueBin2D(elem=1, dsig=1e8, n=1e5)]))
    check("ND 与 NC·(SNC/DSD)^M 不自洽被拒",
          "不自洽" in _errs(s8), _errs(s8))

    s9 = _spec(curve=Fatigue2DSpec(
        sigma_c=120e6, m=3.0, n_c=2e6, sigma_l=130e6,
        bins=[FatigueBin2D(elem=1, dsig=1e8, n=1e5)]))
    check("DSL>SNC 被拒", "sigma_l 需满足" in _errs(s9), _errs(s9))

    s10 = _spec(curve=Fatigue2DSpec(sigma_c=120e6, m=3.0, n_c=2e6, bins=[]))
    check("空应力谱档被拒", "没有任何应力谱档" in _errs(s10), _errs(s10))

    s11 = _spec(bins=[FatigueBin2D(elem=9, dsig=1e8, n=1e5)])
    check("引用不存在的单元被拒", "不存在的单元 9" in _errs(s11), _errs(s11))

    s12 = _spec(bins=[FatigueBin2D(elem=1, dsig=0.0, n=1e5)])
    check("DSIG≤0 被拒", "dsig" in _errs(s12), _errs(s12))

    s13 = _spec(bins=[FatigueBin2D(elem=1, dsig=1e8, n=0.0)])
    check("N≤0 被拒", "循环次数" in _errs(s13), _errs(s13))

    s14 = _spec()
    s14.stages[0].activate = [1]
    check("谱档单元在 FATIGUE=1 阶段未激活被拒",
          "未激活" in _errs(s14), _errs(s14))

    # 与 Python 侧 S-N 曲线同源口径抽锚：同一组参数算出的 N 一致
    sn = FSN.SNCurve(delta_sigma_C_MPa=120.0, m=3.0,
                     source="verify_kernel_fatigue_2d")
    n_at_120 = sn.cycles_to_failure(120.0)
    check("与 fatigue_sn.SNCurve 同源锚点（Δσ=Δσ_C → N=N_C）",
          abs(n_at_120 - 2e6) < 1e-6, f"N={n_at_120:.6g}")


def parser_checks() -> None:
    print("\n[3] [FATIGUE2D] 段解析与表格")
    d = FK.parse_stage_fatigue_txt(GOOD_TXT)
    check("good case 解析出 2 行且状态 ok",
          d["status"] == "ok" and d["nrow"] == 2 and len(d["rows"]) == 2,
          d["status"])
    r0 = d["rows"][0]
    check("行字段对齐（stage/elem/D/E_base/E_eff）",
          r0["stage"] == 1 and r0["elem"] == 1
          and abs(r0["damage_stage"] - 0.5) < 1e-12
          and abs(r0["damage_total"] - 0.5) < 1e-12
          and abs(r0["e_base"] - 3e10) < 1e-3
          and abs(r0["e_eff"] - 1.5e10) < 1e-3)
    t = FK.table(d)
    check("表格可达且含唯象折减边界说明",
          t is not None and len(t["rows"]) == 2
          and "唯象" in t["note"] and "不构成规范疲劳验算合格判定" in t["note"]
          and t["headers"][-1] == "剩余刚度系数"
          and t["rows"][0][-1] == "0.5")
    check("非 ok 不出表", FK.table({"status": "not_requested"}) is None)
    check("status_text 对 ok / not_requested 给出中文",
          "唯象刚度折减" in FK.status_text(d)
          and "未请求" in FK.status_text({"status": "not_requested"}))

    err_case = FK.parse_stage_fatigue_txt(
        "[FATIGUE2D]\nERROR=no_stage_fatigue\nNOTE=忽略\n")
    check("ERROR=no_stage_fatigue 如实映射、不摆零值行",
          err_case["status"] == "no_stage_fatigue"
          and err_case["rows"] == [] and FK.table(err_case) is None)

    bad = {
        "无段": ("[OTHER]\nX=1\n", "no_section"),
        "段头缺": ("[FATIGUE2D]\nSTAGE1 E1 DAMAGE_STAGE=0.5 "
                 "DAMAGE_TOTAL=0.5 E_BASE=3e10 E_EFF=1.5e10\n", "bad_header"),
        "SCHEMA 错": (GOOD_TXT.replace("bridgestudio.fatigue_kernel_2d",
                                       "other.schema"), "bad_schema"),
        "BASIS 错": (GOOD_TXT.replace("BASIS=2d_stage", "BASIS=3d_stage"),
                   "bad_basis"),
        "行格式坏": (GOOD_TXT.replace("STAGE1 E1", "STAGE1 X1"), "bad_row"),
        "缺字段": (GOOD_TXT.replace(" E_EFF=15000000000", ""), "bad_row"),
        "D≥1": (GOOD_TXT.replace("E_BASE=30000000000 E_EFF=15000000000",
                                 "E_BASE=30000000000 E_EFF=0"), "bad_value"),
        "E_eff 不自洽": (GOOD_TXT.replace("E_EFF=15000000000",
                                        "E_EFF=14000000000"),
                     "inconsistent_modulus"),
        "NROW 不符": (GOOD_TXT.replace("NROW=2", "NROW=3"),
                    "row_count_mismatch"),
        "重复行": (GOOD_TXT + "STAGE1 E1 DAMAGE_STAGE=0.5 DAMAGE_TOTAL=0.5 "
                 "E_BASE=30000000000 E_EFF=15000000000\n", "duplicate_row"),
    }
    for label, (txt, want) in bad.items():
        got = FK.parse_stage_fatigue_txt(txt)
        check(f"坏段拒绝：{label}", got["status"] == want
              and got["rows"] == [] and FK.table(got) is None,
              f"got={got['status']}")


def live_checks() -> None:
    print("\n[4] 真跑 example_stage.exe（有内核时）")
    from bridgestudio.solve import solve_2d as S2
    if not S2.stage_solver_available():
        skip("2D 阶段真跑组", "未检出 example_stage.exe")
        return
    with tempfile.TemporaryDirectory(prefix="bs_kf_") as td:
        td = Path(td)
        base_dir = td / "base"
        res_base = S2.solve_2d(_plain_spec(), base_dir, dat_name="kf_base.dat")
        check("基准（无疲劳）kernel_fatigue=not_requested",
              res_base.kernel_fatigue.get("status") == "not_requested"
              and not (base_dir / "kf_base.stage.fatigue.txt").is_file()
              and "FATIGUE=" not in res_base.dat_text)
        fat_dir = td / "fat"
        res = S2.solve_2d(_spec(), fat_dir, dat_name="kf.dat")
        kf = res.kernel_fatigue
        check("真跑：kernel_fatigue ok 且 2 行 D=0.5",
              kf.get("status") == "ok" and len(kf.get("rows") or []) == 2
              and all(abs(r["damage_stage"] - 0.5) < 1e-12
                      and abs(r["damage_total"] - 0.5) < 1e-12
                      for r in kf["rows"]),
              str(kf.get("status")))
        check("真跑：明细文件写出且 E_eff=1.5e10",
              (fat_dir / "kf.stage.fatigue.txt").is_file()
              and all(abs(r["e_eff"] - 1.5e10) < 1e-3
                      for r in kf["rows"]))
        tab = res.kernel_fatigue_tables().get("fatigue_kernel_2d_table")
        check("真跑：res.kernel_fatigue_tables() 出表 2 行",
              tab is not None and len(tab["rows"]) == 2)
        d_base = res_base.final_disp[(2, 2)]
        d_fat = res.final_disp[(2, 2)]
        check("真跑：D=0.5 全单元折减 → 成桥态位移恰为基准 ×2",
              d_base < 0.0 and abs(d_fat / d_base - 2.0) < 1e-9,
              f"{d_base:.6e} → {d_fat:.6e}")
        check("真跑：诊断追加中文说明",
              any("循环退化" in s or "唯象" in s for s in res.diagnostics))
        # 跨阶段保持：阶段 2 无 FATIGUE=1，但累计损伤仍折减
        check("真跑：累计损伤跨阶段保持（阶段 2 仍折减）",
              abs(res.final_disp[(2, 2)] / d_base - 2.0) < 1e-9
              and res.stats.get("stages_solved") == 2)
        # 运行清单登记
        manifest_path = fat_dir / "run_manifest.json"
        txt = (manifest_path.read_text(encoding="utf-8")
               if manifest_path.is_file() else "")
        check("运行清单登记 kernel_fatigue=true",
              '"kernel_fatigue": true' in txt, "manifest")
        # 倒拆互斥
        try:
            S2.solve_2d(_spec(), td / "bw", backward_stages=True)
            check("backward_stages 与 fatigue_2d 互斥", False)
        except ValueError as exc:
            check("backward_stages 与 fatigue_2d 互斥",
                  "互斥" in str(exc) and "倒拆" in str(exc))


def _plain_spec() -> BridgeSpec:
    s = _spec()
    s.fatigue_2d = None
    for st in s.stages:
        st.fatigue = False
    return s


def main() -> int:
    contract_checks()
    validation_checks()
    parser_checks()
    live_checks()
    n_pass = sum(ok for _, ok, _ in CHECKS)
    print(f"\n汇总: {n_pass}/{len(CHECKS)} PASS")
    return 0 if n_pass == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
