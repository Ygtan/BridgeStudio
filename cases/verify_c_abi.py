#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""B-5 C ABI 稳定共享库守卫（静态契约 + ctypes 实机 + exe 对拍）。

钉死：
  1. ``fem_eigen_c.h`` 的 ABI 版本、返回码与 5 个导出符号和 Python 客户端一致；
  2. DLL 可加载、版本协商通过，进程内求解产出结构化诊断 JSON 与兼容摘要；
  3. 与 ``example_3d_grillage.exe`` 在同一份 .dat 上位移/内力包络逐值对拍；
  4. 空路径、缺失输入的错误码与 last_error 稳定，异常不越过 C ABI 边界；
  5. 无 DLL 的 CI 环境离线契约照常 PASS，实机部分明确 SKIP。
"""

from __future__ import annotations

import ctypes
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import fem_eigen_3d as F3D  # noqa: E402
import fem_eigen_cabi as CABI  # noqa: E402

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
    check("头文件、实现与 CMake 目标就位",
          header.is_file() and impl.is_file() and cmake.is_file()
          and "add_library(fem_eigen_c SHARED" in cmake.read_text(encoding="utf-8")
          and "c_abi_surface" in cmake.read_text(encoding="utf-8"))
    h = header.read_text(encoding="utf-8") if header.is_file() else ""
    check("ABI 版本与全部导出符号在头中声明",
          f"#define FEM_EIGEN_C_ABI_VERSION {CABI.ABI_VERSION}" in h
          and all(f" fem_eigen_c_{suffix}(" in h
                  for suffix in ("abi_version", "version_string", "last_error",
                                 "solve_3d", "free_string"))
          and tuple(CABI.REQUIRED_SYMBOLS) == tuple(
              f"fem_eigen_c_{s}" for s in
              ("abi_version", "version_string", "last_error", "solve_3d", "free_string")))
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

        print("\n[3] 错误码与 last_error 稳定性")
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


def main() -> int:
    static_guards()
    live_guards()
    n_pass = sum(ok for _, ok, _ in CHECKS)
    print(f"\n汇总: {n_pass}/{len(CHECKS)} PASS")
    return 0 if n_pass == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
