#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CB3D32 B3 Timoshenko 只读归档守卫：不真跑、不刷新冻结基线。"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CASE = ROOT / "cases" / "CB3D32_timoshenko"
B1 = ROOT / "cases" / "run_all.py"
REC = ROOT / "cases" / "recompute.py"
IDX = ROOT / "cases" / "INDEX.md"
MERGE = ROOT / "cases" / "merge_calcbook.py"
CI = ROOT / ".github" / "workflows" / "guards.yml"
FE_ROOT = ROOT.parent / "FEM-Eigen"

checks: list[bool] = []


def check(ok: bool, name: str) -> None:
    checks.append(bool(ok))
    print(("ok   " if ok else "FAIL ") + f"[{name}]")


def txt(name: str) -> str:
    p = CASE / name
    if not p.exists():
        check(False, f"归档 {name}")
        return ""
    check(True, f"归档 {name}")
    return p.read_text(encoding="utf-8", errors="replace")


def main() -> int:
    print("[1] CB3D32 归档完整性")
    dat = txt("cb3d32_timoshenko.dat")
    eb_dat = txt("cb3d32_timoshenko_eb.dat")
    inp = txt("cb3d32_timoshenko.inp")
    rep = txt("cb3d32_timoshenko.report.txt")
    sh = txt("cb3d32_timoshenko.shear3d.txt")
    sh_eb = txt("cb3d32_timoshenko_eb.shear3d.txt")
    ansys_out = txt("cb3d32_timoshenko_ansys.out")
    disp = txt("cb3d32_timoshenko_ansys_disp.csv")
    cmp_rep = txt("compare_report.txt")
    manifest = txt("manifest.txt")
    log = txt("run_log.txt")

    print("\n[2] SHEAR3D opt-in 与默认零污染")
    check("*SHEAR3D" in dat and "ENABLE=1" in dat, "opt-in 开关写入主 .dat")
    check("KY=0.8333333333" in dat and "KZ=0.8333333333" in dat,
          "KY/KZ 剪切修正系数同源")
    check("*SHEAR3D" not in eb_dat, "EB 基线不带开关")
    check("ERROR=shear3d_disabled" in sh_eb, "EB 基线显式 disabled")
    check("NELEM=20" in sh and "PHIY=103.68" in sh, "剪切明细 20 单元/PHIY 锚点")
    check("[SHEAR3D]" in sh, "独立明细段在场")

    print("\n[3] 闭式 + ANSYS BEAM188 逐值对拍")
    check("总判定: PASS" in cmp_rep, "总判定 PASS")
    check("48 项逐值对拍" in cmp_rep, "逐值项数 48")
    check("errors=0 warnings=0" in cmp_rep, "ANSYS 0 error / 0 warning")
    check("Timoshenko 端挠度 vs 闭式" in cmp_rep, "独立闭式锚点在报告")
    check("Timoshenko 端挠度 vs BEAM188" in cmp_rep, "BEAM188 对拍行在报告")
    check("1.7527572e-05" in cmp_rep, "端挠度闭式数值锚点")
    check(len([ln for ln in disp.splitlines() if ln.strip()]) >= 21,
          "ANSYS 21 节点位移 CSV")
    check("SECTYPE,1,BEAM,RECT" in inp and "SECCONTROL" in inp,
          "BEAM188 RECT + 显式剪切修正")
    check("NUMBER OF ERROR   MESSAGES ENCOUNTERED=       0" in ansys_out or
          re.search(r"NUMBER OF ERROR\s+MESSAGES ENCOUNTERED=\s*0", ansys_out)
          is not None, "ANSYS 原始日志 0 error")

    print("\n[4] 口径边界与登记")
    check("档位: A" in manifest, "档位 A（闭式 + 商业软件）")
    check("能力矩阵" in cmp_rep and "不升" in cmp_rep, "声明 P 不升 Y")
    check("B3" in cmp_rep, "报告标记 B3")
    check("CB3D32" in B1.read_text(encoding="utf-8"), "run_all 已登记")
    check("CB3D32" in REC.read_text(encoding="utf-8"), "recompute 已登记")
    check("CB3D32" in IDX.read_text(encoding="utf-8"), "INDEX 已登记")
    check('"CB3D32": "A"' in MERGE.read_text(encoding="utf-8"),
          "merge_calcbook 档位 A")
    check("verify_timoshenko_3d.py" in CI.read_text(encoding="utf-8"),
          "CI 守卫已登记")
    guard = (ROOT / "scripts" / "verify" / "verify_completion_stability_3d.py").read_text(
        encoding="utf-8", errors="replace")
    check("48 个 CTest" in guard, "完成稳定性守卫同步 48 项 CTest")

    fe_cml = (FE_ROOT / "CMakeLists.txt").read_text(
        encoding="utf-8", errors="replace")
    fe_h = "".join((FE_ROOT / "include" / "fem" / n).read_text(
        encoding="utf-8", errors="replace")
        for n in ("fem_3d.hpp", "fem_3d_model.hpp", "fem_3d_solve.hpp",
                  "fem_3d_modal.hpp", "fem_3d_stages.hpp",
                  "fem_3d_live.hpp", "fem_3d_input.hpp"))  # 拆分后聚合读
    fe_nl = "".join((FE_ROOT / "include" / "fem" / n).read_text(
        encoding="utf-8", errors="replace")
        for n in ("fem_3d_nl.hpp", "fem_3d_nl_cr.hpp", "fem_3d_nl_solve.hpp",
                  "fem_3d_nl_sensitivity.hpp", "fem_3d_nl_bridge.hpp",
                  "fem_3d_nl_decon.hpp"))  # 拆分后聚合读
    check("timoshenko_3d_benchmark" in fe_cml, "FEM 第 47 项 CTest 已注册")
    check("bool shear3d = false" in fe_h, "FEM 默认关闭")
    check("validateShear3DModel" in fe_h and "validateShear3DModel" in fe_nl,
          "线性/共转链同源校验")
    ms = (ROOT / "model_spec_3d.py").read_text(
        encoding="utf-8", errors="replace")
    if ms.startswith('"""兼容 shim：'):
        # B3c：根目录 shim → bridgestudio/spec/ 实现文件
        _target = ms.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        ms = (ROOT / _target).read_text(encoding="utf-8", errors="replace")
    check("shear3d: bool = False" in ms and "ASY: float" in ms,
          "ModelSpec3D 字段在位")
    ab3 = (ROOT / "ansys_bridge_3d.py").read_text(
        encoding="utf-8", errors="replace")
    check("shz_area" in ab3 and "section_form" in ab3,
          "ANSYS 导出 SHEARZ/SHEARY + RECT 选项在位")

    ok = all(checks)
    print("\n" + "=" * 72)
    print(f"verify_timoshenko_3d: {sum(checks)}/{len(checks)} "
          f"{'PASS' if ok else 'FAIL'}")
    print("=" * 72)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
