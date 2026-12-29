#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""3D CLI 异常处理守卫：错误模型必须快速返回可读诊断，不能 abort/挂起。

背景：`example_3d_grillage.cpp::main()` 原先没有 try/catch。任何模型校验或
求解异常都会升级为 Windows `abort()`，子进程挂起直到上层超时，界面上表现为
“求解失败/程序异常”。本守卫同时锁定 FEM 源码的 main 捕获、BridgeStudio 的
旧产物清理与可读错误映射，以及真实可执行文件的快速失败行为。
"""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from console_utf8 import setup_console  # noqa: E402

setup_console()

import fem_eigen_3d as F  # noqa: E402
from bridgestudio.solve import solver_3d as S  # noqa: E402
import artifact_lineage as A  # noqa: E402
from artifact_lineage import verify_run_manifest  # noqa: E402

FE_ROOT = ROOT.parent / "FEM-Eigen"
CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


class _StubModel:
    etypes: list = []
    elements: list = []

    def __init__(self, dat: str) -> None:
        self._dat = dat

    def to_dat(self) -> str:
        return self._dat


BAD_DAT = """*NODE
1 0 0 0
2 10 0 0
*ET
1 BEAM
*MP
1 E=3e10
*R
1 A=0.1 IY=1e-3 IZ=1e-3 J=1e-3 G=1e10
*TYPE,1
*MAT,1
*REAL,1
*EN,1,99,2
*BOUNDARY
1 1-6
*ENDDATA
"""


def source_guard() -> None:
    print("\n[1] FEM-Eigen 源码：main 不再让异常逃逸到 abort")
    cpp = FE_ROOT / "examples" / "example_3d_grillage.cpp"
    if not cpp.is_file():
        print("  SKIP  未检出 FEM-Eigen 源码")
        return
    text = cpp.read_text(encoding="utf-8")
    main_pos = text.find("int main(")
    tail = text[main_pos:] if main_pos >= 0 else ""
    check("存在 main 入口", main_pos >= 0)
    check("main 设置 UTF-8 控制台", "setupConsoleUTF8();" in tail)
    check("main 捕获 std::exception", "catch (const std::exception& e)" in tail)
    check("受控错误返回码为 1", "return 1;" in tail and "return runGrillage(" in tail)
    check("摘要文件打开失败显式抛错", "if (!out) throw std::runtime_error" in text)
    check("仍有兜底 catch(...)", "catch (...)" in tail)


def offline_process_guard() -> None:
    print("\n[2] BridgeStudio：旧产物清理、超时、启动失败与崩溃码映射")
    with tempfile.TemporaryDirectory(prefix="bs_3d_cli_guard_") as td:
        root = Path(td)
        fake_exe = root / "example_3d_grillage.exe"
        fake_exe.write_bytes(b"MZ")
        old_find, old_run = F._find_exe, F.subprocess.run
        try:
            F._find_exe = lambda: fake_exe
            summary = root / "probe_summary.txt"
            summary.write_text("stale-from-previous-run\n", encoding="utf-8")
            seen: dict[str, bool] = {}

            def fake_fail(cmd, **kw):
                seen["stale_gone"] = not summary.exists()
                return SimpleNamespace(returncode=1, stdout="out-marker",
                                       stderr="错误: bad model")

            F.subprocess.run = fake_fail
            msg = ""
            try:
                F.solve_3d(_StubModel("*ENDDATA\n"), root, "probe.dat", timeout=1)
            except RuntimeError as exc:
                msg = str(exc)
            check("旧 summary 在启动前即删除", seen.get("stale_gone") is True)
            check("非零退出携带 code/stdout/stderr",
                  "code=1" in msg and "out-marker" in msg and "错误: bad model" in msg,
                  msg.splitlines()[0] if msg else "未抛异常")
            check("失败后不留下旧 summary", not summary.exists())

            def fake_timeout(cmd, **kw):
                raise subprocess.TimeoutExpired(cmd, kw.get("timeout", 1),
                                                output=b"partial-out",
                                                stderr=b"partial-err")

            F.subprocess.run = fake_timeout
            msg = ""
            try:
                F.solve_3d(_StubModel("*ENDDATA\n"), root, "probe.dat", timeout=7)
            except RuntimeError as exc:
                msg = str(exc)
            check("超时转换为可读错误并保留局部输出",
                  "超时" in msg and "7 s" in msg and "partial-out" in msg
                  and "partial-err" in msg, msg.splitlines()[0] if msg else "未抛异常")

            def fake_oserror(cmd, **kw):
                raise OSError("winerror 2")

            F.subprocess.run = fake_oserror
            msg = ""
            try:
                F.solve_3d(_StubModel("*ENDDATA\n"), root, "probe.dat", timeout=1)
            except RuntimeError as exc:
                msg = str(exc)
            check("无法启动转换为可读错误",
                  "无法启动" in msg and "winerror 2" in msg,
                  msg.splitlines()[0] if msg else "未抛异常")

            F.subprocess.run = lambda cmd, **kw: SimpleNamespace(
                returncode=0xC0000409, stdout="", stderr="")
            msg = ""
            try:
                F.solve_3d(_StubModel("*ENDDATA\n"), root, "probe.dat", timeout=1)
            except RuntimeError as exc:
                msg = str(exc)
            check("Windows 异常终止码给出重编译/依赖提示",
                  "code=3221226505" in msg and "异常终止" in msg
                  and "example_3d_grillage.exe" in msg,
                  msg.splitlines()[0] if msg else "未抛异常")
        finally:
            F._find_exe, F.subprocess.run = old_find, old_run


def failed_manifest_guard() -> None:
    print("\n[3] solver_3d：失败运行也写可追溯清单")
    with tempfile.TemporaryDirectory(prefix="bs_3d_fail_manifest_") as td:
        root = Path(td)
        fake_exe = root / "fake_solver.exe"
        fake_exe.write_bytes(b"MZ")

        def boom(model, out, dat_name):
            raise RuntimeError("FEM-Eigen 3D 求解失败 (code=1):\n错误: bad")

        spec = S.SolverSpec(
            key="grillage3d", exe_name="example_3d_grillage.exe",
            available=lambda: True, find=lambda: fake_exe, run=boom,
            adapt=lambda model, raw, res: None, build_hint="fake",
        )
        old_require = S.require
        try:
            S.require = lambda k: spec
            msg = ""
            job = root / "job"
            try:
                S.solve(_StubModel("*ENDDATA\n"), kind="grillage3d",
                        out_dir=job, dat_name="bad.dat")
            except RuntimeError as exc:
                msg = str(exc)
            mp = job / "run_manifest.json"
            data = json.loads(mp.read_text(encoding="utf-8")) if mp.is_file() else {}
            ok_verify, errors, _ = verify_run_manifest(mp) if mp.is_file() else (False, ["缺清单"], {})
            check("原异常原样抛出", msg.startswith("FEM-Eigen 3D 求解失败") and "错误: bad" in msg)
            check("失败清单 status=failed 且记录阶段/错误",
                  data.get("status") == "failed"
                  and data.get("failure_stage") == "solver_run"
                  and data.get("error_type") == "RuntimeError"
                  and "错误: bad" in data.get("error", ""),
                  data.get("failure_stage", "—"))
            check("失败清单通过统一清单校验", ok_verify and not errors, str(errors[:1]))
        finally:
            S.require = old_require


def atomic_write_guard() -> None:
    print("\n[4] 原子写盘：权限拒绝立即失败，不进入 mkstemp 万次重试")
    with tempfile.TemporaryDirectory(prefix="bs_atomic_fail_") as td:
        root = Path(td)
        seen: list[str] = []
        old_open = A.os.open

        def deny(path, flags, mode=0o777):
            seen.append(str(path))
            raise PermissionError(13, "denied", str(path))

        err: Exception | None = None
        try:
            A.os.open = deny
            try:
                A.atomic_write_text(root / "denied.json", "{}")
            except PermissionError as exc:
                err = exc
        finally:
            A.os.open = old_open
        check("权限拒绝只尝试一次且不遗留文件",
              isinstance(err, PermissionError) and len(seen) == 1
              and not any(root.iterdir()),
              f"attempts={len(seen)}, files={len(list(root.iterdir()))}")


def live_exe_guard() -> None:
    print("\n[5] 真实 example_3d_grillage.exe：错误输入秒级受控返回")
    if not F.fem_eigen_3d_available():
        print("  SKIP  未找到 example_3d_grillage.exe")
        return
    exe = F._find_exe()
    with tempfile.TemporaryDirectory(prefix="bs_3d_live_cli_") as td:
        root = Path(td)
        t0 = time.monotonic()
        try:
            p = subprocess.run(
                [str(exe), str(root / "missing.dat")], capture_output=True,
                text=True, encoding="utf-8", errors="replace", timeout=5)
            elapsed = time.monotonic() - t0
            check("缺失输入快速返回退出码 1", p.returncode == 1 and elapsed < 5.0,
                  f"code={p.returncode}, {elapsed:.2f}s")
            check("stderr 是可读中文诊断",
                  "无法打开三维输入文件" in p.stderr, p.stderr.strip()[:80])
        except subprocess.TimeoutExpired:
            check("缺失输入快速返回退出码 1", False, "5 s 内未结束（异常被 abort）")

        t0 = time.monotonic()
        msg = ""
        try:
            F.solve_3d(_StubModel(BAD_DAT), root / "bad_job", "bad.dat", timeout=5)
        except RuntimeError as exc:
            msg = str(exc)
        elapsed = time.monotonic() - t0
        check("坏节点模型快速受控失败",
              "code=1" in msg and "错误:" in msg and elapsed < 5.0,
              f"{elapsed:.2f}s / {msg.splitlines()[0] if msg else '未抛异常'}")
        check("坏节点诊断指向具体输入问题",
              "不存在的节点" in msg or "无法解析" in msg,
              msg.splitlines()[-1][:80] if msg else "—")


def main() -> int:
    print("=" * 78)
    print("3D CLI 异常处理回归守卫")
    print("=" * 78)
    source_guard()
    offline_process_guard()
    failed_manifest_guard()
    atomic_write_guard()
    live_exe_guard()
    passed = sum(1 for _, ok, _ in CHECKS if ok)
    print("\n" + "=" * 78)
    print(f"  {passed}/{len(CHECKS)} 通过")
    print("=" * 78)
    return 0 if passed == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
