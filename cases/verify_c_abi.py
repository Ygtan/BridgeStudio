#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""B-5 C ABI 稳定共享库守卫（v1.1：3D 线性 + 3D 几何非线性）。

钉死：
  1. ``fem_eigen_c.h`` 的 ABI 版本、返回码与 7 个导出符号和 Python 客户端一致；
  2. DLL 可加载、版本协商通过，线性求解产出结构化诊断 JSON 与兼容摘要；
  3. 线性与 exe ``example_3d_grillage.exe`` 同模型位移/内力包络逐值对拍；
  4. 非线性求解产出 ``.nlstage.txt``、Newton/收敛诊断，与
     ``example_3d_stage_nl.exe`` 逐字节一致，且经 ``fem_eigen_stage_nl``
     接入真实求解链（C ABI 优先、禁用时回退 exe）；
  5. 空路径、缺失输入的错误码与 last_error 稳定，异常不越过 C ABI 边界；
  6. 无 DLL 的 CI 环境离线契约照常 PASS，实机部分明确 SKIP。
"""

from __future__ import annotations

import ctypes
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import fem_eigen_3d as F3D  # noqa: E402
import fem_eigen_cabi as CABI  # noqa: E402
import fem_eigen_stage_nl as FNL  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def minimal_model():
    from model_spec_3d import (Boundary3D, ElemTypeDef3D, Element3D,
                               Material3D, ModelSpec3D, Node3D, RealConst3D)
    return ModelSpec3D(
        title="c_abi_probe",
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=5, y=0, z=0),
               Node3D(id=3, x=10, y=0, z=0)],
        materials=[Material3D(id=1, E=2.06e11, dens=2500.0)],
        reals=[RealConst3D(id=1, A=0.18, IY=0.4, IZ=0.6, J=0.3, G=7.9e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=1, n1=2, n2=3)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
    )


def stage_nl_model():
    """带两阶段节点荷载的 3D 梁模型（供 C ABI 与 exe 逐字节对拍）。"""
    from model_spec_3d import (Boundary3D, ElemTypeDef3D, Element3D,
                               Material3D, ModelSpec3D, NodalLoad3D,
                               Node3D, RealConst3D, Stage3D)
    return ModelSpec3D(
        title="cabi_nl_probe",
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=2.5, y=0, z=0),
               Node3D(id=3, x=5, y=0, z=0)],
        materials=[Material3D(id=1, E=2.06e11, dens=0)],
        reals=[RealConst3D(id=1, A=0.18, IY=0.4, IZ=0.6, J=0.3, G=7.9e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=1, n1=2, n2=3)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
        stages=[Stage3D(id=1, activate=[1],
                        loads=[NodalLoad3D(node=2, dof=2, value=-1000.0)]),
                Stage3D(id=2, activate=[2],
                        loads=[NodalLoad3D(node=3, dof=2, value=-2000.0)])],
    )


STAGE_FATIGUE_DAT = """# cabi 2d stage + fatigue probe
*TITLE
cabi_2d_stage
*NODE
1 0.0 0.0
2 5.0 0.0
3 10.0 0.0
*ET
1 BEAM
*MP
1 E=3.0e10
*R
1 A=0.18 I=0.0054 WT=0.09 WB=0.09
*TYPE,1
*MAT,1
*REAL,1
*EN,1,1,2
*EN,2,2,3
*BOUNDARY
1 1 0.0
1 2 0.0
3 2 0.0
*STAGE
1 ACTIVE=1-2 TIME=100 FATIGUE=1
2 TIME=200
*STAGE_LOAD
1 NODE=2 DOF=2 VALUE=-1000.0
*FATIGUE2D
SNC=120e6 M=3.0 NC=2e6
ELEM=1 DSIG=120e6 N=1e6
ELEM=2 DSIG=120e6 N=1e6
*END
"""

STAGE_PLAIN_DAT = (STAGE_FATIGUE_DAT.replace(" FATIGUE=1", "")
                   .split("*FATIGUE2D")[0] + "*END\n")


def max_rel_diff(a: dict, b: dict) -> float:
    keys = set(a) & set(b)
    if not keys:
        return float("inf")
    worst = 0.0
    for k in keys:
        va, vb = a[k], b[k]
        if isinstance(va, dict) and isinstance(vb, dict):
            worst = max(worst, max_rel_diff(va, vb))
        else:
            try:
                x, y = float(va), float(vb)
            except (TypeError, ValueError):
                continue
            worst = max(worst, abs(x - y) / max(1.0, abs(y)))
    return worst


def static_guards() -> None:
    print("\n[1] 头文件 / CMake / Python 客户端静态契约")
    fem_root = ROOT.parent / "FEM-Eigen"
    header = fem_root / "include/fem/fem_eigen_c.h"
    cmake = fem_root / "CMakeLists.txt"
    impl = fem_root / "src/fem_eigen_c.cpp"
    nl_out = fem_root / "include/fem/nlstage_output_3d.hpp"
    check("头文件、实现、共享写出头与 CMake 目标就位",
          header.is_file() and impl.is_file() and nl_out.is_file()
          and cmake.is_file()
          and "add_library(fem_eigen_c SHARED" in cmake.read_text(encoding="utf-8")
          and "c_abi_surface" in cmake.read_text(encoding="utf-8")
          and "c_abi_nonlinear" in cmake.read_text(encoding="utf-8")
          and "nlstage_output_3d.hpp" in (
              fem_root / "examples/example_3d_stage_nl.cpp").read_text(encoding="utf-8"))
    h = header.read_text(encoding="utf-8") if header.is_file() else ""
    all_symbols = ("abi_version", "version_string", "last_error",
                   "solve_3d", "solve_3d_nonlinear", "solve_2d",
                   "solve_2d_stage", "free_string")
    check("ABI 版本与全部导出符号在头中声明",
          f"#define FEM_EIGEN_C_ABI_VERSION {CABI.ABI_VERSION}" in h
          and f'#define FEM_EIGEN_C_VERSION_STRING "{CABI.VERSION_STRING}"' in h
          and all(f" fem_eigen_c_{suffix}(" in h for suffix in all_symbols)
          and tuple(CABI.REQUIRED_SYMBOLS) == tuple(
              f"fem_eigen_c_{s}" for s in all_symbols))
    expected_codes = {"OK": 0, **{name: code for code, name in CABI.RETURN_CODES.items()
                                  if code != 0}}
    check("稳定返回码约定一致",
          all(f"#define FEM_EIGEN_C_ERR_{name} {code}" in h
              or f"#define FEM_EIGEN_C_ERR_{name} ({code})" in h
              for name, code in expected_codes.items() if name != "OK"))
    check("C++ 异常全部在边界内捕获",
          "catch (const std::exception& e)" in impl.read_text(encoding="utf-8")
          and "catch (...)" in impl.read_text(encoding="utf-8"))


def live_guards() -> None:
    print("\n[2] ctypes 实机调用与 exe 对拍")
    dll = CABI.default_dll()
    if dll is None or not CABI.cabi_available(dll):
        print("  SKIP  未检出 fem_eigen_c.dll（离线契约已全跑；"
              "构建后设置 FEM_EIGEN_CABI_DLL 可启用实机与对拍）")
        return
    client = CABI.FemEigenCAbi(dll)
    check("ABI 版本协商通过", client.abi_version() == CABI.ABI_VERSION
          and client.version_string() == CABI.VERSION_STRING)
    with tempfile.TemporaryDirectory(prefix="bs_cabi_") as td:
        td = Path(td)
        dat = td / "cabi.dat"
        dat.write_text(minimal_model().to_dat(compact=False), encoding="utf-8")
        summary = td / "cabi_summary.txt"
        r = client.solve_3d(dat, summary)
        diag = r["diagnostics"]
        check("进程内求解返回结构化诊断 JSON",
              r["returncode"] == 0 and diag.get("abi_version") == CABI.ABI_VERSION
              and diag.get("backend") and diag.get("dofs", 0) > 0
              and diag.get("stages", 0) >= 1
              and diag.get("nodes") == 3 and diag.get("elements") == 2,
              f"backend={diag.get('backend')} dofs={diag.get('dofs')}")
        parsed = F3D.parse_summary(summary)
        check("摘要可被既有 parse_summary 消费",
              bool(parsed.get("disp")) and bool(parsed.get("beam"))
              and bool(parsed.get("final_beam")) and bool(parsed.get("final_disp")),
              f"disp={len(parsed.get('disp', {}))} beam={len(parsed.get('beam', {}))}")

        if F3D.fem_eigen_3d_available():
            exe = F3D._find_exe()
            exe_dat = td / "exe.dat"
            exe_dat.write_text(dat.read_text(encoding="utf-8"), encoding="utf-8")
            p = subprocess.run([str(exe), str(exe_dat)], cwd=str(td),
                               capture_output=True, text=True, timeout=120)
            exe_summary = td / "exe_summary.txt"
            check("example_3d_grillage.exe 同模型求解成功",
                  p.returncode == 0 and exe_summary.is_file(), p.stderr.strip()[:120])
            if exe_summary.is_file():
                ref = F3D.parse_summary(exe_summary)
                ddisp = max_rel_diff(parsed["disp"], ref["disp"])
                dbeam = max_rel_diff(parsed["beam"], ref["beam"])
                check("C ABI 与 exe 位移/梁内力包络逐值对拍",
                      ddisp <= 1e-9 and dbeam <= 1e-9,
                      f"disp={ddisp:.3e} beam={dbeam:.3e}")
        else:
            print("  SKIP  未检出 example_3d_grillage.exe，跳过 exe 对拍")

        print("\n[3] 3D 几何非线性：进程内求解、逐字节对拍与求解链接入")
        nl_model = stage_nl_model()
        nl_dat = td / "cabi_nl.dat"
        nl_dat.write_text(nl_model.to_dat(compact=False), encoding="utf-8")
        nl_result = td / "cabi_nl.nlstage.txt"
        rnl = client.solve_3d_nonlinear(nl_dat, nl_result)
        ndiag = rnl["diagnostics"]
        check("非线性求解返回结构化诊断且全阶段收敛",
              rnl["returncode"] == 0
              and ndiag.get("kind") == "nonlinear_stages"
              and ndiag.get("converged") is True
              and ndiag.get("stages") == 2
              and ndiag.get("failed_stages") == 0
              and ndiag.get("load_steps") == 4 and ndiag.get("max_iter") == 25
              and ndiag.get("total_iterations", 0) > 0
              and ndiag.get("nodes") == 3 and ndiag.get("elements") == 2,
              f"stages={ndiag.get('stages')} iter={ndiag.get('total_iterations')}")
        nl_parsed = FNL.parse_nlstage(rnl["result_text"])
        check("结果可被 parse_nlstage 消费且全量平衡",
              len(nl_parsed) == 2
              and all(row.get("converged") for row in nl_parsed)
              and bool(nl_parsed[0].get("newton", {}).get("steps")),
              f"stages={len(nl_parsed)}")
        if FNL.stage_nl_available():
            exe_nl = FNL.find_stage_nl_exe()
            exe_dat = td / "exe_nl.dat"
            exe_dat.write_text(nl_dat.read_text(encoding="utf-8"), encoding="utf-8")
            p = subprocess.run([str(exe_nl), str(exe_dat)], cwd=str(td),
                               capture_output=True, text=True, timeout=120)
            exe_nl_result = td / "exe_nl.dat.nlstage.txt"
            check("example_3d_stage_nl.exe 同模型求解成功",
                  p.returncode == 0 and exe_nl_result.is_file(),
                  p.stderr.strip()[:120])
            if exe_nl_result.is_file():
                check("C ABI 与 stage_nl.exe 的 .nlstage.txt 逐字节一致",
                      nl_result.read_bytes() == exe_nl_result.read_bytes())

            # 真实求解链接入：默认优先 C ABI，显式禁用回退 exe
            out_cabi = td / "run_cabi"
            out_exe = td / "run_exe"
            raw_cabi = FNL.run_stage_nl(nl_model, out_cabi, "nl.dat")
            check("stage_nl.run 默认走 C ABI 并带诊断",
                  "C ABI" in raw_cabi["solver"]
                  and raw_cabi.get("cabi_diagnostics", {}).get("converged") is True)
            res_cabi = FNL.solve_staged_result(nl_model, out_cabi, "nl.dat")
            check("SolveResult 保留 stage_nl 语义并披露 C ABI 后端",
                  "stage_nl" in res_cabi.solver
                  and "C ABI" in res_cabi.solver
                  and res_cabi.meta.get("solver_source") == "c_abi"
                  and "fem_eigen_c.dll" in res_cabi.meta.get("solver_backend", ""))
            old_disable = os.environ.get("FEM_EIGEN_CABI_DISABLE")
            try:
                os.environ["FEM_EIGEN_CABI_DISABLE"] = "1"
                raw_exe = FNL.run_stage_nl(nl_model, out_exe, "nl.dat")
            finally:
                if old_disable is None:
                    os.environ.pop("FEM_EIGEN_CABI_DISABLE", None)
                else:
                    os.environ["FEM_EIGEN_CABI_DISABLE"] = old_disable
            check("禁用 C ABI 时回退 exe 且结果行一致",
                  raw_exe["solver"] == "example_3d_stage_nl.exe"
                  and not raw_exe.get("cabi_diagnostics")
                  and raw_exe["rows"] == raw_cabi["rows"])
        else:
            print("  SKIP  未检出 example_3d_stage_nl.exe，跳过逐字节对拍与回退分支")

        print("\n[4] 错误码与 last_error 稳定性")
        try:
            client.solve_3d(td / "missing.dat", td / "m.txt")
            check("缺失输入抛出异常", False)
        except CABI.CAbiError as exc:
            check("缺失输入返回稳定错误码与原生错误",
                  exc.code == 1 and bool(exc.native_error),
                  f"code={exc.code} err={exc.native_error[:60]}")
        lib = client._lib
        out = ctypes.c_void_p()
        rc = lib.fem_eigen_c_solve_3d(None, b"x", ctypes.byref(out))
        check("NULL 参数返回 1 且置空输出指针",
              rc == 1 and not out.value and bool(client.last_error()))
        rc = lib.fem_eigen_c_solve_3d(b"no_such_c_abi.dat", b"x", None)
        check("不存在 .dat 返回 2", rc == 2 and bool(client.last_error()))
        out = ctypes.c_void_p()
        rc = lib.fem_eigen_c_solve_3d_nonlinear(None, None, ctypes.byref(out))
        check("非线性 NULL dat_path 返回 1 且置空输出指针",
              rc == 1 and not out.value and bool(client.last_error()))
        rc = lib.fem_eigen_c_solve_3d_nonlinear(b"a.dat", b"", None)
        check("非线性空 result_path 返回 1", rc == 1 and bool(client.last_error()))
        rc = lib.fem_eigen_c_solve_3d_nonlinear(b"no_such_c_abi.dat", None, None)
        check("非线性不存在 .dat 返回 2", rc == 2 and bool(client.last_error()))
        try:
            client.solve_3d_nonlinear(td / "missing.dat")
            check("非线性缺失输入抛出异常", False)
        except CABI.CAbiError as exc:
            check("非线性缺失输入返回稳定错误码与原生错误",
                  exc.code == 1 and bool(exc.native_error))

        # ---- v1.2：solve_2d 与 example_mixed.exe 逐字节对拍 ----
        mixed_exe = ROOT.parent / "FEM-Eigen" / "build" / "example_mixed.exe"
        if not mixed_exe.is_file():
            mixed_exe = None
        if mixed_exe is None:
            print("  SKIP  未检出 example_mixed.exe，跳过 2D 逐字节对拍")
        else:
            dat2d = td / "cabi2d.dat"
            dat2d.write_text(
                "# cabi 2d probe\n"
                "*NODE\n1 0.0 0.0\n2 4.0 0.0\n3 4.0 3.0\n"
                "*ET\n1 BEAM\n2 TRUSS\n"
                "*MP\n1 E=2.06e11\n2 E=2.06e11\n"
                "*R\n1 A=0.01 I=2e-5 WT=2e-5 WB=2e-5\n2 A=0.005\n"
                "*TYPE,1\n*MAT,1\n*REAL,1\n*TYPE,2\n*MAT,2\n*REAL,2\n"
                "*EN,1,1,2,1\n*EN,2,2,3,2\n*EN,3,1,3,2\n"
                "*LOAD\n3 3 -100000.0\n"
                "*BOUNDARY\n1 1-3 0.0\n*END\n", encoding="utf-8")
            exe_res = td / "cabi2d.result"    # <stem>.result，与 exe 命名规则一致
            r_exe = subprocess.run([str(mixed_exe), str(dat2d)], cwd=td,
                                   capture_output=True, text=True, timeout=120)
            check("exe 主链路产出 2D .result",
                  r_exe.returncode == 0 and exe_res.is_file(),
                  f"rc={r_exe.returncode}")
            r2 = client.solve_2d(dat2d, td / "cabi.result")
            d2 = r2["diagnostics"]
            check("solve_2d 诊断 JSON 结构化（kind/solver/dofs）",
                  r2["returncode"] == 0 and d2.get("kind") == "2d_linear"
                  and d2.get("solver") == "SimplicialLDLT"
                  and d2.get("dofs") == 9
                  and d2.get("version") == CABI.VERSION_STRING,
                  str({k: d2.get(k) for k in ("kind", "dofs", "version")}))
            check("2D .result 与 exe 逐字节一致",
                  exe_res.read_bytes() == (td / "cabi.result").read_bytes(),
                  f"{exe_res.stat().st_size}B")
            try:
                client.solve_2d(td / "missing2d.dat")
                check("2D 缺失输入抛出异常", False)
            except CABI.CAbiError as exc:
                check("2D 缺失输入返回稳定错误码与原生错误",
                      exc.code == 1 and bool(exc.native_error))


        # ---- v1.3：solve_2d_stage 与 example_stage.exe 逐字节对拍 ----
        stage_exe = ROOT.parent / "FEM-Eigen" / "build" / "example_stage.exe"
        if not stage_exe.is_file():
            stage_exe = None
        if stage_exe is None:
            print("  SKIP  未检出 example_stage.exe，跳过 2D 阶段逐字节对拍")
        else:
            fat_dat = td / "cabi_stage_fat.dat"
            fat_dat.write_text(STAGE_FATIGUE_DAT, encoding="utf-8",
                               newline="\n")
            r_exe = subprocess.run(
                [str(stage_exe), str(fat_dat), "--fatigue-detail"], cwd=td,
                capture_output=True, text=True, timeout=120)
            exe_stages = td / "cabi_stage_fat_stages.txt"
            exe_fatigue = td / "cabi_stage_fat.stage.fatigue.txt"
            check("example_stage.exe 写出阶段结果与疲劳明细",
                  r_exe.returncode == 0 and exe_stages.is_file()
                  and exe_fatigue.is_file(),
                  f"rc={r_exe.returncode}")
            exe_stages_bytes = (exe_stages.read_bytes()
                                if exe_stages.is_file() else b"")
            exe_fatigue_bytes = (exe_fatigue.read_bytes()
                                 if exe_fatigue.is_file() else b"")
            r_st = client.solve_2d_stage(fat_dat)
            d_st = r_st["diagnostics"]
            check("solve_2d_stage 诊断 JSON 结构化（kind/solver/stages/fatigue）",
                  r_st["returncode"] == 0 and d_st.get("kind") == "2d_stage"
                  and d_st.get("solver") == "SimplicialLDLT"
                  and d_st.get("stages") == 2 and d_st.get("nodes") == 3
                  and d_st.get("elements") == 2
                  and d_st.get("fatigue_stages") == 1
                  and d_st.get("fatigue_rows") == 2
                  and abs(float(d_st.get("fatigue_max_damage", 0.0)) - 0.5)
                  < 1e-12
                  and d_st.get("version") == CABI.VERSION_STRING,
                  str({k: d_st.get(k) for k in
                       ("kind", "stages", "fatigue_stages", "fatigue_rows")}))
            check("solve_2d_stage：_stages.txt 与 exe 逐字节一致",
                  Path(r_st["stages_path"]).read_bytes() == exe_stages_bytes,
                  f"{len(exe_stages_bytes)}B")
            check("solve_2d_stage：疲劳明细与 exe --fatigue-detail 逐字节一致",
                  r_st["fatigue_path"] is not None
                  and Path(r_st["fatigue_path"]).read_bytes()
                  == exe_fatigue_bytes
                  and "DAMAGE_STAGE=0.5" in (r_st["fatigue_text"] or "")
                  and "E_EFF=15000000000" in r_st["fatigue_text"],
                  f"{len(exe_fatigue_bytes)}B")
            alt_s = td / "alt_stage" / "s.txt"
            alt_f = td / "alt_stage" / "f.txt"
            r_alt = client.solve_2d_stage(fat_dat, alt_s, alt_f)
            check("solve_2d_stage 显式路径写出且内容与 exe 一致",
                  r_alt["returncode"] == 0 and alt_s.is_file()
                  and alt_f.is_file()
                  and alt_s.read_bytes() == exe_stages_bytes
                  and alt_f.read_bytes() == exe_fatigue_bytes)

            plain_dat = td / "cabi_stage_plain.dat"
            plain_dat.write_text(STAGE_PLAIN_DAT, encoding="utf-8",
                                 newline="\n")
            r_exe_plain = subprocess.run([str(stage_exe), str(plain_dat)],
                                         cwd=td, capture_output=True,
                                         text=True, timeout=120)
            exe_plain_stages = td / "cabi_stage_plain_stages.txt"
            exe_plain_bytes = (exe_plain_stages.read_bytes()
                               if exe_plain_stages.is_file() else b"")
            r_plain = client.solve_2d_stage(plain_dat)
            check("无疲劳模型：rc=0、默认不写明细、阶段结果与 exe 一致",
                  r_plain["returncode"] == 0
                  and r_exe_plain.returncode == 0
                  and r_plain["fatigue_path"] is None
                  and r_plain["diagnostics"].get("fatigue_stages") == 0
                  and r_plain["diagnostics"].get("fatigue_path") is None
                  and Path(r_plain["stages_path"]).read_bytes()
                  == exe_plain_bytes)
            explicit = td / "explicit_fatigue.txt"
            r_exp = client.solve_2d_stage(plain_dat, None, explicit)
            check("无疲劳模型 + 显式 fatigue_path → ERROR 段且无零值行",
                  r_exp["returncode"] == 0 and explicit.is_file()
                  and "ERROR=no_stage_fatigue" in explicit.read_text("utf-8")
                  and "DAMAGE_STAGE=" not in explicit.read_text("utf-8"))
            try:
                client.solve_2d_stage(td / "missing_stage.dat")
                check("2D 阶段缺失输入抛出异常", False)
            except CABI.CAbiError as exc:
                check("2D 阶段缺失输入返回稳定错误码与原生错误",
                      exc.code == 1 and bool(exc.native_error))
            lib = client._lib
            out_st = ctypes.c_void_p()
            rc_st = lib.fem_eigen_c_solve_2d_stage(None, None, None,
                                                   ctypes.byref(out_st))
            check("2D 阶段 NULL dat_path 返回 1 且置空输出指针",
                  rc_st == 1 and not out_st.value
                  and bool(client.last_error()))
            rc_st2 = lib.fem_eigen_c_solve_2d_stage(
                str(fat_dat).encode(), b"", None, None)
            check("2D 阶段空 stages_path 返回 1",
                  rc_st2 == 1 and bool(client.last_error()))
            rc_st3 = lib.fem_eigen_c_solve_2d_stage(
                str(fat_dat).encode(), None, b"", None)
            check("2D 阶段空 fatigue_path 返回 1",
                  rc_st3 == 1 and bool(client.last_error()))


def main() -> int:
    static_guards()
    live_guards()
    n_pass = sum(ok for _, ok, _ in CHECKS)
    print(f"\n汇总: {n_pass}/{len(CHECKS)} PASS")
    return 0 if n_pass == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
