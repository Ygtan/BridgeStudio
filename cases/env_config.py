#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""跨机环境解析：让 cases/ 下的算例脚本不再写死 ANSYS / MSYS2 / Python 路径。

优先级（高 -> 低）::

    cases/config.local.json   （本地、gitignore，换机后各写各的）
    环境变量                  ANSYS_EXE / FEM_EIGEN_DIR / MSYS_BIN / MSYS_USR / PYTHON_EXE
    AWP_ROOT180 / ANSYS180_DIR（ANSYS 安装器自己设的）
    默认探测                  相对路径 + 常见安装位置

只提供路径与 PATH 注入，不启动任何进程、不改任何算例文件。
命令行自检::

    python cases/env_config.py --diagnose
    python cases/env_config.py --json
"""
from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
CONFIG_FILE = HERE / "config.local.json"
EXAMPLE_FILE = HERE / "config.local.example.json"

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")


def _first_existing(candidates, *, want_file: bool = True) -> tuple[Path | None, str]:
    for value, source in candidates:
        if not value:
            continue
        p = Path(value)
        if not p.is_absolute():
            p = (ROOT / p).resolve()
        if (p.is_file() if want_file else p.is_dir()):
            return p, source
    return None, "未找到"


def _ansys_candidates(local: dict):
    out = [
        (local.get("ansys_exe"), "config.local.json"),
        (os.environ.get("ANSYS_EXE"), "env:ANSYS_EXE"),
    ]
    for root_var in ("AWP_ROOT180", "ANSYS180_DIR"):
        root = os.environ.get(root_var)
        if root:
            out.append((Path(root) / "ANSYS" / "bin" / "winx64" / "ANSYS180.exe",
                        "env:" + root_var))
    # 常见 ANSYS 版本（新到旧），不依赖环境变量
    base = Path(r"C:\Program Files\ANSYS Inc")
    if base.is_dir():
        for ver in sorted((p for p in base.glob("v*") if p.is_dir()),
                          key=lambda p: p.name, reverse=True):
            exe = ver / "ANSYS" / "bin" / "winx64" / "ANSYS180.exe"
            if not exe.exists():
                exe = ver / "ANSYS" / "bin" / "winx64" / "ANSYS.exe"
            out.append((exe, "探测:" + ver.name))
    out.append((local.get("ansys_root"), "config.local.json:ansys_root"))
    return out


def _dir_candidates(local_key: str, env_key: str, defaults: list[str]):
    out = [
        (os.environ.get(env_key), "env:" + env_key),
    ]
    out.extend((d, "默认探测") for d in defaults)
    # local 配置优先级最高，插到最前；这里用可变列表避免闭包陷阱
    local_val = _LOCAL.get(local_key)
    if local_val:
        out.insert(0, (local_val, "config.local.json"))
    return out


# 模块级当前配置（由 load() 设置，供 _dir_candidates 读取；单进程内只加载一次）
_LOCAL: dict = {}


class EnvConfig:
    def __init__(self, ansys_exe: Path | None, fem_eigen_dir: Path,
                 msys_bin: Path | None, msys_usr: Path | None,
                 python_exe: Path, sources: dict[str, str], raw: dict):
        self.ansys_exe = ansys_exe
        self.fem_eigen_dir = fem_eigen_dir
        self.msys_bin = msys_bin
        self.msys_usr = msys_usr
        self.python_exe = python_exe
        self.sources = sources
        self.raw = raw

    def fem_exe(self, name: str) -> Path:
        return self.fem_eigen_dir / "build" / name

    def env(self) -> dict:
        """返回带 MSYS2 bin 前置的 PATH 副本；不修改 os.environ。"""
        e = os.environ.copy()
        parts = [str(p) for p in (self.msys_bin, self.msys_usr) if p]
        if parts:
            e["PATH"] = ";".join(parts + [e.get("PATH", "")])
        return e

    def diagnose(self) -> str:
        rows = [
            ("ANSYS 可执行文件", self.ansys_exe, "文件", self.sources["ansys_exe"]),
            ("FEM-Eigen 目录", self.fem_eigen_dir, "目录", self.sources["fem_eigen_dir"]),
            ("MSYS2 mingw64/bin", self.msys_bin, "目录", self.sources["msys_bin"]),
            ("MSYS2 usr/bin", self.msys_usr, "目录", self.sources["msys_usr"]),
            ("Python 解释器", self.python_exe, "文件", self.sources["python_exe"]),
        ]
        lines = ["=" * 92, "跨机环境诊断（优先级: config.local.json > 环境变量 > 探测）", "=" * 92]
        all_ok = True
        for label, path, kind, source in rows:
            ok = (path is not None) and (path.is_file() if kind == "文件" else path.is_dir())
            all_ok &= bool(ok)
            lines.append("  {:<22s} {:<8s} {:<62s}  [{}]".format(
                label, "OK" if ok else "缺失", str(path or "—")[:62], source))
        lines.append("-" * 92)
        lines.append("  config.local.json: " + (str(CONFIG_FILE) if CONFIG_FILE.exists()
                                                 else "不存在（用配置模板生成：config.local.example.json）"))
        lines.append("  结论: " + ("全部就绪" if all_ok else
                                "有缺失项；check 只读归档仍可跑，run 需先补齐"))
        lines.append("=" * 92)
        return "\n".join(lines)

    def to_dict(self) -> dict:
        return dict(
            ansys_exe=str(self.ansys_exe) if self.ansys_exe else None,
            fem_eigen_dir=str(self.fem_eigen_dir),
            msys_bin=str(self.msys_bin) if self.msys_bin else None,
            msys_usr=str(self.msys_usr) if self.msys_usr else None,
            python_exe=str(self.python_exe),
            sources=self.sources,
        )


def load() -> EnvConfig:
    global _LOCAL
    _LOCAL = {}
    if CONFIG_FILE.exists():
        try:
            _LOCAL = json.loads(CONFIG_FILE.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            print("[env_config] config.local.json 解析失败，忽略: {}".format(exc),
                  file=sys.stderr)
            _LOCAL = {}

    ansys, src_ansys = _first_existing(_ansys_candidates(_LOCAL), want_file=True)

    fem, src_fem = _first_existing(
        _dir_candidates("fem_eigen_dir", "FEM_EIGEN_DIR",
                        [str(ROOT.parent / "FEM-Eigen"), r"D:\AI-work\FEM-Eigen"]),
        want_file=False)
    if fem is None:
        fem = ROOT.parent / "FEM-Eigen"      # 保留路径，诊断会报缺失
        src_fem = "默认（目录不存在）"

    msys_bin, src_msys = _first_existing(
        _dir_candidates("msys_bin", "MSYS_BIN",
                        [r"C:\msys64\mingw64\bin", r"C:\msys64\ucrt64\bin"]),
        want_file=False)
    msys_usr, src_usr = _first_existing(
        _dir_candidates("msys_usr", "MSYS_USR", [r"C:\msys64\usr\bin"]),
        want_file=False)

    py_val = (_LOCAL.get("python_exe") or os.environ.get("PYTHON_EXE")
              or sys.executable)
    py = Path(py_val)
    src_py = ("config.local.json" if _LOCAL.get("python_exe") else
              "env:PYTHON_EXE" if os.environ.get("PYTHON_EXE") else "sys.executable")

    return EnvConfig(ansys, fem, msys_bin, msys_usr, py,
                     dict(ansys_exe=src_ansys, fem_eigen_dir=src_fem,
                          msys_bin=src_msys, msys_usr=src_usr,
                          python_exe=src_py),
                     _LOCAL)


ENV = load()
ANSYS_EXE = ENV.ansys_exe
FEM_EIGEN = ENV.fem_eigen_dir
MSYS_BIN = ENV.msys_bin
MSYS_USR = ENV.msys_usr
PYTHON_EXE = ENV.python_exe


def main() -> int:
    ap = argparse.ArgumentParser(description="跨机环境诊断")
    ap.add_argument("--diagnose", action="store_true", help="打印路径与来源（默认）")
    ap.add_argument("--json", action="store_true", help="机器可读输出")
    args = ap.parse_args()
    if args.json:
        print(json.dumps(ENV.to_dict(), ensure_ascii=False, indent=2))
    else:
        print(ENV.diagnose())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
