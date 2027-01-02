#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""B-5 FEM-Eigen 稳定 C ABI 的 Python ctypes 客户端（v1.3）。

不依赖子进程、不解析命令行输出：
  - ``fem_eigen_c_solve_3d`` 进程内求解 3D 线性阶段，写出兼容
    ``<stem>_summary.txt`` 核心段的摘要；
  - ``fem_eigen_c_solve_3d_nonlinear`` 进程内求解 3D 几何非线性施工阶段，
    写出与 ``example_3d_stage_nl.exe`` 逐字节一致的 ``.nlstage.txt``；
  - ``fem_eigen_c_solve_2d``（v1.2 增补）进程内求解 2D 线性模型，写出与
    ``example_mixed.exe`` 逐字节一致的 ``.result``（SimplicialLDLT）；
  - ``fem_eigen_c_solve_2d_stage``（v1.3 增补）进程内求解 2D 施工阶段模型，
    写出与 ``example_stage.exe`` 逐字节一致的 ``<stem>_stages.txt`` 与
    可选的疲劳退化明细 ``<stem>.stage.fatigue.txt``（``*STAGE FATIGUE=1``）。

两者均返回结构化诊断 JSON，错误码与 ``include/fem/fem_eigen_c.h`` 逐项对应；
C++ 异常不会越过 ABI 边界，一律转为 ``FEM_EIGEN_C_ERR_EXCEPTION (-1)`` 与 last_error。
"""

from __future__ import annotations

import ctypes
import json
import os
from pathlib import Path
from typing import Any

ABI_VERSION = 1
VERSION_STRING = "1.3.0"
REQUIRED_SYMBOLS = (
    "fem_eigen_c_abi_version",
    "fem_eigen_c_version_string",
    "fem_eigen_c_last_error",
    "fem_eigen_c_solve_3d",
    "fem_eigen_c_solve_3d_nonlinear",
    "fem_eigen_c_solve_2d",
    "fem_eigen_c_solve_2d_stage",
    "fem_eigen_c_free_string",
)
RETURN_CODES = {
    0: "OK",
    1: "ARGUMENT",
    2: "INPUT",
    3: "SOLVE",
    4: "OUTPUT",
    -1: "EXCEPTION",
}


class CAbiError(RuntimeError):
    """ABI 加载、版本协商或调用失败。"""

    def __init__(self, message: str, *, code: int | None = None,
                 native_error: str = "",
                 diagnostics: dict[str, Any] | None = None) -> None:
        super().__init__(message)
        self.code = code
        self.native_error = native_error
        self.diagnostics = diagnostics or {}


def default_dll() -> Path | None:
    """按环境变量 → FEM-Eigen 构建目录 → 独立包求解器目录查找共享库。"""
    env = os.environ.get("FEM_EIGEN_CABI_DLL", "").strip()
    candidates: list[Path] = []
    if env:
        p = Path(env).expanduser()
        # 显式指定时不静默回退到其他 DLL：便于精确控制加载哪一份 ABI。
        return p if p.is_file() else None
    root = Path(__file__).resolve().parent
    fem_dir = os.environ.get("FEM_EIGEN_DIR", "").strip()
    if fem_dir:
        candidates.append(Path(fem_dir).expanduser() / "build" / "fem_eigen_c.dll")
    candidates.append(root.parent / "FEM-Eigen" / "build" / "fem_eigen_c.dll")
    candidates.append(root.parent / "BridgeStudio-App" / "solver" / "build"
                      / "fem_eigen_c.dll")
    candidates.append(root / "solver" / "build" / "fem_eigen_c.dll")
    for p in candidates:
        if p.is_file():
            return p
    return None


class FemEigenCAbi:
    """加载并绑定一份 C ABI 共享库。"""

    def __init__(self, dll_path: str | Path | None = None) -> None:
        self.path = Path(dll_path).expanduser().resolve() if dll_path else default_dll()
        if self.path is None or not self.path.is_file():
            raise CAbiError("未找到 fem_eigen_c 共享库（可设 FEM_EIGEN_CABI_DLL）")
        try:
            lib = ctypes.CDLL(str(self.path))
        except OSError as exc:
            raise CAbiError(f"加载 C ABI 共享库失败：{exc}") from exc
        for name in REQUIRED_SYMBOLS:
            if not hasattr(lib, name):
                raise CAbiError(f"C ABI 共享库缺少导出符号：{name}")
        self._lib = lib
        lib.fem_eigen_c_abi_version.argtypes = []
        lib.fem_eigen_c_abi_version.restype = ctypes.c_int
        lib.fem_eigen_c_version_string.argtypes = []
        lib.fem_eigen_c_version_string.restype = ctypes.c_char_p
        lib.fem_eigen_c_last_error.argtypes = []
        lib.fem_eigen_c_last_error.restype = ctypes.c_char_p
        lib.fem_eigen_c_solve_3d.argtypes = [
            ctypes.c_char_p, ctypes.c_char_p, ctypes.POINTER(ctypes.c_void_p)]
        lib.fem_eigen_c_solve_3d.restype = ctypes.c_int
        lib.fem_eigen_c_solve_2d.argtypes = [
            ctypes.c_char_p, ctypes.c_char_p, ctypes.POINTER(ctypes.c_void_p)]
        lib.fem_eigen_c_solve_2d.restype = ctypes.c_int
        lib.fem_eigen_c_solve_2d_stage.argtypes = [
            ctypes.c_char_p, ctypes.c_char_p, ctypes.c_char_p,
            ctypes.POINTER(ctypes.c_void_p)]
        lib.fem_eigen_c_solve_2d_stage.restype = ctypes.c_int
        lib.fem_eigen_c_solve_3d_nonlinear.argtypes = [
            ctypes.c_char_p, ctypes.c_char_p, ctypes.POINTER(ctypes.c_void_p)]
        lib.fem_eigen_c_solve_3d_nonlinear.restype = ctypes.c_int
        lib.fem_eigen_c_free_string.argtypes = [ctypes.c_void_p]
        lib.fem_eigen_c_free_string.restype = None
        ver = self.abi_version()
        if ver != ABI_VERSION:
            raise CAbiError(f"C ABI 版本不匹配：需要 {ABI_VERSION}，实际 {ver}")

    def abi_version(self) -> int:
        return int(self._lib.fem_eigen_c_abi_version())

    def version_string(self) -> str:
        raw = self._lib.fem_eigen_c_version_string()
        return raw.decode("utf-8", errors="replace") if raw else ""

    def last_error(self) -> str:
        raw = self._lib.fem_eigen_c_last_error()
        return raw.decode("utf-8", errors="replace") if raw else ""

    def solve_3d(self, dat_path: str | Path, summary_path: str | Path) -> dict[str, Any]:
        dat = Path(dat_path).expanduser().resolve()
        summary = Path(summary_path).expanduser().resolve()
        if not dat.is_file():
            msg = f"输入 .dat 不存在：{dat}"
            raise CAbiError(msg, code=1, native_error=msg)
        summary.parent.mkdir(parents=True, exist_ok=True)
        out = ctypes.c_void_p()
        rc = int(self._lib.fem_eigen_c_solve_3d(
            os.fsencode(str(dat)), os.fsencode(str(summary)), ctypes.byref(out)))
        diag: dict[str, Any] = {}
        if out.value:
            try:
                raw = ctypes.string_at(out.value)
                diag = json.loads(raw.decode("utf-8"))
            except (UnicodeError, json.JSONDecodeError) as exc:
                raise CAbiError(f"诊断 JSON 解析失败：{exc}", code=rc) from exc
            finally:
                self._lib.fem_eigen_c_free_string(out)
        if rc != 0:
            raise CAbiError(
                f"C ABI 求解失败（{RETURN_CODES.get(rc, str(rc))}）："
                f"{self.last_error() or '无错误详情'}",
                code=rc, native_error=self.last_error())
        if not summary.is_file():
            raise CAbiError(f"C ABI 未写出摘要：{summary}", code=4)
        return {
            "returncode": rc,
            "dll": str(self.path),
            "abi_version": self.abi_version,
            "version": self.version_string(),
            "diagnostics": diag,
            "summary_path": str(summary),
            "summary_text": summary.read_text(encoding="utf-8", errors="replace"),
        }

    def solve_2d(self, dat_path: str | Path,
                 result_path: str | Path | None = None) -> dict[str, Any]:
        """进程内 2D 线性求解（v1.2 增补，与 example_mixed.exe 逐字节一致）。

        ``result_path`` 为 None 时写 ``<dat_path>.result``。默认
        SimplicialLDLT，非线性 Newton 链路不在本导出范围（与 exe 主口径
        相同的线性解）。
        """
        dat = Path(dat_path).expanduser().resolve()
        if not dat.is_file():
            msg = f"输入 .dat 不存在：{dat}"
            raise CAbiError(msg, code=1, native_error=msg)
        out = (Path(result_path).expanduser().resolve() if result_path is not None
               else Path(str(dat) + ".result"))
        out.parent.mkdir(parents=True, exist_ok=True)
        out.unlink(missing_ok=True)       # 防读到上一次残留
        raw_out = ctypes.c_void_p()
        rc = int(self._lib.fem_eigen_c_solve_2d(
            os.fsencode(str(dat)), os.fsencode(str(out)), ctypes.byref(raw_out)))
        diag: dict[str, Any] = {}
        if raw_out.value:
            try:
                diag = json.loads(ctypes.string_at(raw_out.value).decode("utf-8"))
            except (UnicodeError, json.JSONDecodeError) as exc:
                raise CAbiError(f"2D 诊断 JSON 解析失败：{exc}", code=rc) from exc
            finally:
                self._lib.fem_eigen_c_free_string(raw_out)
        if rc != 0:
            raise CAbiError(
                f"C ABI 2D 求解失败（{RETURN_CODES.get(rc, str(rc))}）："
                f"{self.last_error() or '无错误详情'}",
                code=rc, native_error=self.last_error(), diagnostics=diag)
        if not out.is_file():
            raise CAbiError(f"C ABI 未写出 .result：{out}", code=4)
        return {
            "returncode": rc,
            "dll": str(self.path),
            "abi_version": self.abi_version,
            "version": self.version_string(),
            "diagnostics": diag,
            "result_path": str(out),
            "result_text": out.read_text(encoding="utf-8", errors="replace"),
        }

    def solve_2d_stage(
        self, dat_path: str | Path,
        stages_path: str | Path | None = None,
        fatigue_path: str | Path | None = None,
    ) -> dict[str, Any]:
        """进程内 2D 施工阶段求解（v1.3 增补，与 example_stage.exe 逐字节一致）。

        ``stages_path`` 为 None 时写 ``<stem>_stages.txt``；``fatigue_path``
        为 None 时由内核决定：模型含 ``*STAGE FATIGUE=1`` 才写
        ``<stem>.stage.fatigue.txt``，否则跳过（不摆零值行）。显式给出
        ``fatigue_path`` 时总是写出（无疲劳阶段则写 ``ERROR=no_stage_fatigue``）。
        非线性分析类型不在本导出范围，与 v1.2 的 2D 线性导出同口径。
        """
        dat = Path(dat_path).expanduser().resolve()
        if not dat.is_file():
            msg = f"输入 .dat 不存在：{dat}"
            raise CAbiError(msg, code=1, native_error=msg)
        stages = (Path(stages_path).expanduser().resolve()
                  if stages_path is not None
                  else Path(str(dat.parent / (dat.stem + "_stages.txt"))))
        stages.parent.mkdir(parents=True, exist_ok=True)
        stages.unlink(missing_ok=True)   # 防读到上一次残留
        fatigue: Path | None = None
        if fatigue_path is not None:
            fatigue = Path(fatigue_path).expanduser().resolve()
            fatigue.parent.mkdir(parents=True, exist_ok=True)
            fatigue.unlink(missing_ok=True)
        raw_out = ctypes.c_void_p()
        rc = int(self._lib.fem_eigen_c_solve_2d_stage(
            os.fsencode(str(dat)), os.fsencode(str(stages)),
            os.fsencode(str(fatigue)) if fatigue is not None else None,
            ctypes.byref(raw_out)))
        diag: dict[str, Any] = {}
        if raw_out.value:
            try:
                diag = json.loads(ctypes.string_at(raw_out.value).decode("utf-8"))
            except (UnicodeError, json.JSONDecodeError) as exc:
                raise CAbiError(f"2D 阶段诊断 JSON 解析失败：{exc}",
                                code=rc) from exc
            finally:
                self._lib.fem_eigen_c_free_string(raw_out)
        if rc != 0:
            raise CAbiError(
                f"C ABI 2D 阶段求解失败（{RETURN_CODES.get(rc, str(rc))}）："
                f"{self.last_error() or '无错误详情'}",
                code=rc, native_error=self.last_error(), diagnostics=diag)
        if not stages.is_file():
            raise CAbiError(f"C ABI 未写出阶段结果：{stages}", code=4)
        written_fatigue = diag.get("fatigue_path")
        fatigue_file = Path(written_fatigue) if written_fatigue else None
        if fatigue is not None and not fatigue.is_file():
            raise CAbiError(f"C ABI 未写出疲劳明细：{fatigue}", code=4)
        return {
            "returncode": rc,
            "dll": str(self.path),
            "abi_version": self.abi_version,
            "version": self.version_string(),
            "diagnostics": diag,
            "stages_path": str(stages),
            "stages_text": stages.read_text(encoding="utf-8", errors="replace"),
            "fatigue_path": str(fatigue_file) if fatigue_file else None,
            "fatigue_text": (fatigue_file.read_text(encoding="utf-8",
                                                     errors="replace")
                             if fatigue_file and fatigue_file.is_file() else None),
            "fatigue_written": bool(fatigue_file and fatigue_file.is_file()),
        }

    def solve_3d_nonlinear(
        self, dat_path: str | Path, result_path: str | Path | None = None
    ) -> dict[str, Any]:
        """进程内 3D 几何非线性施工阶段求解（与 example_3d_stage_nl 逐字节一致）。

        ``result_path`` 为 None 时写 ``<dat_path>.nlstage.txt``。
        存在未收敛阶段时仍会写出结果与诊断，但抛出 ``CAbiError(code=3)``，
        原始诊断挂在 ``exc.diagnostics`` 上供调用方审查。
        """
        dat = Path(dat_path).expanduser().resolve()
        if not dat.is_file():
            msg = f"输入 .dat 不存在：{dat}"
            raise CAbiError(msg, code=1, native_error=msg)
        out = (Path(result_path).expanduser().resolve() if result_path is not None
               else Path(str(dat) + ".nlstage.txt"))
        out.parent.mkdir(parents=True, exist_ok=True)
        out.unlink(missing_ok=True)       # 防读到上一次残留
        raw_out = ctypes.c_void_p()
        rc = int(self._lib.fem_eigen_c_solve_3d_nonlinear(
            os.fsencode(str(dat)), os.fsencode(str(out)), ctypes.byref(raw_out)))
        diag: dict[str, Any] = {}
        if raw_out.value:
            try:
                diag = json.loads(ctypes.string_at(raw_out.value).decode("utf-8"))
            except (UnicodeError, json.JSONDecodeError) as exc:
                raise CAbiError(f"非线性诊断 JSON 解析失败：{exc}",
                                code=rc, diagnostics=diag) from exc
            finally:
                self._lib.fem_eigen_c_free_string(raw_out)
        native = self.last_error()
        if rc != 0:
            raise CAbiError(
                f"C ABI 非线性求解失败（{RETURN_CODES.get(rc, str(rc))}）："
                f"{native or '无错误详情'}",
                code=rc, native_error=native, diagnostics=diag)
        if not out.is_file():
            raise CAbiError(f"C ABI 未写出 .nlstage.txt：{out}", code=4)
        return {
            "returncode": rc,
            "dll": str(self.path),
            "abi_version": self.abi_version,
            "version": self.version_string(),
            "diagnostics": diag,
            "result_path": str(out),
            "result_text": out.read_text(encoding="utf-8", errors="replace"),
        }


def cabi_available(dll_path: str | Path | None = None) -> bool:
    """共享库可加载且 ABI 主版本匹配才返回 True；不抛异常。"""
    try:
        FemEigenCAbi(dll_path)
        return True
    except (CAbiError, OSError, ValueError):
        return False


def solve_3d(dat_path: str | Path, summary_path: str | Path, *,
             dll_path: str | Path | None = None) -> dict[str, Any]:
    return FemEigenCAbi(dll_path).solve_3d(dat_path, summary_path)


def solve_2d(dat_path: str | Path, result_path: str | Path | None = None, *,
             dll_path: str | Path | None = None) -> dict[str, Any]:
    return FemEigenCAbi(dll_path).solve_2d(dat_path, result_path)


def solve_2d_stage(dat_path: str | Path,
                   stages_path: str | Path | None = None,
                   fatigue_path: str | Path | None = None, *,
                   dll_path: str | Path | None = None) -> dict[str, Any]:
    return FemEigenCAbi(dll_path).solve_2d_stage(dat_path, stages_path,
                                                 fatigue_path)


def solve_3d_nonlinear(dat_path: str | Path,
                       result_path: str | Path | None = None, *,
                       dll_path: str | Path | None = None) -> dict[str, Any]:
    return FemEigenCAbi(dll_path).solve_3d_nonlinear(dat_path, result_path)
