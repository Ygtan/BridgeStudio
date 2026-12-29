#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""输入守卫、求解诊断与校核状态语义守卫（离线源码锚点 + 有内核时真跑反例）。

钉死本轮审核收口的三类正确性修复：
  1. 2D 重复节点/重复单元/非有限坐标、2D *DO 展开上限、3D *DO 语法错误
     一律非零退出，不再静默覆盖坐标或叠加刚度；
  2. 三维结果摘要写出实际求解后端、回退原因与相对残差，
     Factorization3D 回代后与一次求解同级检查残差；
  3. Check 的 info（含 ok=False 的"没做"）不再被主链计作"通过"，
     旧组合表明确标注"分量包络上界"，3D 线性含 CABLE 写明"按可压桁架计算"。

无 Windows exe 时真跑反例 SKIP，源码与解析层检查仍全跑，适配云端 CI。
"""

from __future__ import annotations

import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from console_utf8 import setup_console  # noqa: E402

setup_console()

import fem_eigen_3d as F  # noqa: E402
from result_3d import Check  # noqa: E402

FE_ROOT = ROOT.parent / "FEM-Eigen"
CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def source_guards() -> None:
    print("\n[1] FEM-Eigen 源码守卫")
    f2 = (FE_ROOT / "src" / "fem_2d.cpp").read_text(encoding="utf-8")
    h2 = (FE_ROOT / "include" / "fem" / "fem_2d.hpp").read_text(encoding="utf-8")
    h3 = "".join((FE_ROOT / "include" / "fem" / n).read_text(encoding="utf-8")
                 for n in ("fem_3d.hpp", "fem_3d_model.hpp", "fem_3d_solve.hpp",
                           "fem_3d_modal.hpp", "fem_3d_stages.hpp",
                           "fem_3d_live.hpp", "fem_3d_input.hpp"))  # 2026-12-28 拆分后聚合读
    g3 = (FE_ROOT / "examples" / "example_3d_grillage.cpp").read_text(encoding="utf-8")
    check("2D *NODE 拒绝重复节点编号", "*NODE 重复节点编号" in f2)
    check("2D *NODE 拒绝非有限坐标", "*NODE 节点 " in f2 and "含非有限坐标" in f2)
    check("2D *EN/*ELEMENT 拒绝重复单元编号",
          "*EN 重复单元编号" in f2 and "*ELEMENT 重复单元编号" in f2)
    check("2D *DO 有展开次数上限", "MAX_DO_ITERATIONS" in h2
          and "展开次数超过上限" in h2)
    for needle in ("*DO 语法应为", "多余的 *ENDDO", "*DO 缺少匹配的 *ENDDO",
                   "*DO 循环体只支持 *EN", "展开次数超过上限"):
        check(f"3D *DO 守卫：{needle}", needle in h3)
    check("Factorization3D 回代走残差守卫",
          "linearResidual3D(K_, b, x)" in h3
          and "solveRelativeResidual3D(K, F, U)" in h3
          and "if (enforceResidual_)" in h3)
    check("求解诊断记录后端/回退/残差", "lastSolveDiagnostics3D" in h3
          and "recordSolveDiagnostics3D" in h3)
    check("3D 结果摘要写出 solver info", "solver info" in g3
          and "backend=" in g3 and "fallback=" in g3 and "residual=" in g3)
    t2 = (FE_ROOT / "tests" / "test_input_guard_2d.cpp").read_text(encoding="utf-8")
    t3 = (FE_ROOT / "tests" / "test_input_guard_3d.cpp").read_text(encoding="utf-8")
    cm = (FE_ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
    check("2D/3D 故障注入测试均注册", "test_input_guard_2d.cpp" in cm
          and "input_identity_and_macro_guard_2d" in cm
          and "重复节点编号 2" in t2 and "*DO 超过展开上限" in t3)


def parse_and_status_guards() -> None:
    print("\n[2] 结果解析与校核状态语义")
    with tempfile.TemporaryDirectory(prefix="bs_input_guard_") as td:
        p = Path(td) / "solver_info_summary.txt"
        p.write_text(
            "solver info\n"
            "backend=SparseLU fallback=1 residual=2.5e-12 solves=7\n"
            "fallback_reason=SimplicialLDLT 分解失败，回退 SparseLU\n"
            "stage displacement envelope\n"
            "N1 dof1 min=0 max=0\n",
            encoding="utf-8", newline="\n")
        got = F.parse_summary(p)
        si = got.get("solver_info") or {}
        check("solver info 段解析后端/回退/残差/次数",
              si.get("backend") == "SparseLU"
              and si.get("fallback") == 1
              and abs(float(si.get("residual", 0)) - 2.5e-12) < 1e-18
              and si.get("solves") == 7
              and "SimplicialLDLT" in str(si.get("fallback_reason", "")),
              str(si))
        check("solver info 不污染位移段", got.get("disp") == {(1, 1): (0.0, 0.0)})

    info_not_done = Check("施工阶段预应力结果", False,
                          "模型声明了预应力但没有结果段", level="info")
    check("info 且 ok=False 的 status 是 info 而非 pass",
          info_not_done.status == "info" and info_not_done.passed is True)
    for name in ("run_nl.py", "verify_app.py", "solver_3d.py"):
        pth = (ROOT / "scripts" / "verify" / name) if name.startswith("verify_") else (ROOT / name)
        src = pth.read_text(encoding="utf-8")
        check(f"{name} 不再用 not c.passed 计失败", "not c.passed" not in src)
    check("run_nl.py 按 status 分档且排除 info",
          'c.status == "fail"' in (ROOT / "run_nl.py").read_text(encoding="utf-8")
          and 'c.status == "info"' in (ROOT / "run_nl.py").read_text(encoding="utf-8"))

    app = (ROOT / "app.py").read_text(encoding="utf-8")
    combo = (ROOT / "combination.py").read_text(encoding="utf-8")
    s3 = (ROOT / "solver_3d.py").read_text(encoding="utf-8")
    if s3.startswith('"""兼容 shim：'):
        # B3c：根目录 shim → bridgestudio/solve/ 实现文件
        _target = s3.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        s3 = (ROOT / _target).read_text(encoding="utf-8")
    check("主界面与组合层明确标注分量包络上界",
          "分量包络上界" in app and "分量包络上界" in combo
          and "不是并发设计状态" in combo)
    check("3D 线性 CABLE 写明按可压桁架计算", "按可压桁架计算" in s3)
    check("3D 诊断写出实际后端与残差",
          "求解器实际后端" in s3 and "solver_backend" in s3)


def real_exe_guards() -> None:
    print("\n[3] 真实exe故障注入（无内核时 SKIP）")
    exe2 = F.FEM_EIGEN_DIR / "build" / "example_mixed.exe" if F.FEM_EIGEN_DIR else None
    exe3 = F._find_exe() if F.fem_eigen_3d_available() else None
    if not (exe2 and exe2.is_file() and exe3 and exe3.is_file()):
        print("  SKIP  未检出 FEM-Eigen exe（源码/解析层检查已全跑）")
        return

    base2d = """*NODE
1 0 0
2 2 0
*ET
1 BEAM
*MP
1 E=200e9
*R
1 A=0.01 I=1e-8 WT=1e-5 WB=1e-5 H=0.1
*TYPE,1
*MAT,1
*REAL,1
*EN,1,1,2
*BOUNDARY
1 1-3 0.0
*CLOAD
2 2 -1000
*END
"""
    bad_node = base2d.replace("2 2 0\n", "2 2 0\n2 4 0\n")
    bad_elem = base2d.replace("*EN,1,1,2\n", "*EN,1,1,2\n*EN,1,1,2\n")
    bad_do = base2d.replace("*EN,1,1,2\n",
                            "*DO I 1 1000001\n*EN,I,1,2\n*ENDDO\n")

    def run_exe(exe: Path, dat: str, tag: str) -> tuple[int, str, str]:
        with tempfile.TemporaryDirectory(prefix="bs_inj_") as td:
            p = Path(td) / f"{tag}.dat"
            p.write_text(dat, encoding="utf-8", newline="\n")
            proc = subprocess.run([str(exe), str(p)], cwd=td,
                                  capture_output=True, text=True,
                                  encoding="utf-8", errors="replace", timeout=60)
            return proc.returncode, proc.stdout, proc.stderr

    for tag, dat, needle in (("dup_node", bad_node, "重复节点编号 2"),
                             ("dup_elem", bad_elem, "重复单元编号 1"),
                             ("do_limit", bad_do, "展开次数超过上限")):
        rc, out, err = run_exe(exe2, dat, tag)
        check(f"2D {tag} 非零退出且给出中文诊断",
              rc != 0 and needle in (out + err), f"rc={rc}")

    bad_do3 = """*NODE
1 0 0 0
2 1 0 0
*DO BAD
*ENDDO
*END
"""
    rc, out, err = run_exe(exe3, bad_do3, "bad_do3")
    check("3D *DO 语法错误非零退出且给出诊断",
          rc != 0 and "*DO 语法应为" in (out + err), f"rc={rc}")

    good3 = """*NODE
1 0 0 0
2 1 0 0
*ET
1 BEAM
*MP
1 E=200e9
*R
1 A=0.01 IY=1e-8 IZ=1e-8 J=1e-8 G=80e9
*TYPE,1
*MAT,1
*REAL,1
*EN,1,1,2
*BOUNDARY
1 1-6 0.0
*CLOAD
2 3 -1000
*END
"""
    with tempfile.TemporaryDirectory(prefix="bs_inj_ok_") as td:
        p = Path(td) / "ok3.dat"
        p.write_text(good3, encoding="utf-8", newline="\n")
        proc = subprocess.run([str(exe3), str(p)], cwd=td,
                              capture_output=True, text=True,
                              encoding="utf-8", errors="replace", timeout=60)
        summary = p.with_name("ok3_summary.txt")
        txt = summary.read_text(encoding="utf-8", errors="replace") if summary.is_file() else ""
        check("3D 正常求解在结果摘要写出 solver info",
              proc.returncode == 0 and "solver info" in txt
              and "backend=" in txt and "residual=" in txt,
              f"rc={proc.returncode}")


def main() -> int:
    source_guards()
    parse_and_status_guards()
    real_exe_guards()
    n_pass = sum(ok for _, ok, _ in CHECKS)
    print(f"\n汇总: {n_pass}/{len(CHECKS)} PASS")
    return 0 if n_pass == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
