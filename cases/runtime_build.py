#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""依赖锁定与独立包 runtime 裁剪/构建工具（仅标准库）。

三种模式：

  * ``--check``（默认，守卫口径）：核对 ``requirements.txt`` 的下界、
    ``requirements.lock.txt`` 的精确锁版本、``cases/runtime_manifest.json``
    快照，以及本地 ``BridgeStudio-App/runtime`` 的实际安装是否与清单一致。
  * ``--write-manifest <site-packages>``：从某个 site-packages 目录生成
    ``cases/runtime_manifest.json``（兼容手工裁剪后缺失 dist-info 的
    ``python-docx``，从 ``docx/__init__.py`` 读版本）。
  * ``--prune-build <venv-site-packages> --target <runtime-site-packages>``：
    从全新虚拟环境按直接依赖的 ``METADATA Requires-Dist`` 计算传递闭包，
    仅复制闭包内的 dist-info 与顶层包目录到目标 runtime，并刷新清单。
    用于替代手工裁剪，避免漏依赖或带入无关包。

所有写操作都要求显式参数；``--check`` 只读。
"""

from __future__ import annotations

import argparse
import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
REQUIREMENTS = ROOT / "requirements.txt"
LOCK = ROOT / "requirements.lock.txt"
MANIFEST = ROOT / "cases" / "runtime_manifest.json"
APP_DIR = ROOT.parent / "BridgeStudio-App"
RUNTIME_DIR = APP_DIR / "runtime"
RUNTIME_SITE = RUNTIME_DIR / "Lib" / "site-packages"
CI_WORKFLOW = ROOT / ".github" / "workflows" / "guards.yml"

MANIFEST_SCHEMA = "bridgestudio-runtime-manifest"
MANIFEST_VERSION = 1
REQ_RE = re.compile(
    r"^\s*([A-Za-z0-9][A-Za-z0-9._-]*)\s*"
    r"(==|>=|~=|<=|>|<)?\s*([0-9][A-Za-z0-9._+*-]*)?")
VER_RE = re.compile(r'__version__\s*=\s*["\']([^"\']+)["\']')


def canon(name: str) -> str:
    return re.sub(r"[-_.]+", "-", name.strip()).lower()


def parse_requirements(path: Path) -> dict[str, tuple[str, str]]:
    """返回 {canonical_name: (op, version)}；忽略注释与空行。"""
    out: dict[str, tuple[str, str]] = {}
    for raw in path.read_text(encoding="utf-8").splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        m = REQ_RE.match(line)
        if not m:
            raise ValueError(f"无法解析依赖行：{raw!r}")
        name, op, ver = m.group(1), m.group(2) or "", m.group(3) or ""
        out[canon(name)] = (op, ver)
    return out


def parse_dist_metadata(text: str) -> tuple[str, str, list[str]]:
    name = version = ""
    requires: list[str] = []
    for line in text.splitlines():
        if line.startswith("Name:"):
            name = line.split(":", 1)[1].strip()
        elif line.startswith("Version:"):
            version = line.split(":", 1)[1].strip()
        elif line.startswith("Requires-Dist:"):
            req = line.split(":", 1)[1].strip()
            if "extra ==" not in req and ";" not in req.split(" and ")[0]:
                requires.append(req)
            elif "extra ==" not in req:
                # 保留带环境标记的依赖名称（闭包宁多勿漏）
                requires.append(req.split(";", 1)[0])
    return name, version, requires


def dist_top_levels(dist_info: Path) -> list[str]:
    """从 RECORD 反推 dist-info 对应的顶层包/模块目录。"""
    rec = dist_info / "RECORD"
    if not rec.is_file():
        return []
    tops: set[str] = set()
    for line in rec.read_text(encoding="utf-8", errors="replace").splitlines():
        rel = line.split(",", 1)[0].strip()
        if not rel or rel.startswith("..") or "/.dist-info/" in rel:
            continue
        head = rel.split("/", 1)[0]
        if head and head != "__pycache__":
            tops.add(head)
    return sorted(tops)


def scan_installed(site: Path) -> dict[str, dict]:
    """扫描 site-packages，返回 {canonical_name: 元数据}。"""
    if not site.is_dir():
        return {}
    found: dict[str, dict] = {}
    for entry in sorted(site.iterdir()):
        if not entry.is_dir() or not entry.name.endswith(".dist-info"):
            continue
        meta = entry / "METADATA"
        if not meta.is_file():
            continue
        name, version, requires = parse_dist_metadata(
            meta.read_text(encoding="utf-8", errors="replace"))
        if not name or not version:
            continue
        found[canon(name)] = {
            "name": canon(name), "version": version,
            "requires": requires, "dist_info": entry.name,
            "top_levels": dist_top_levels(entry),
        }
    # 手工裁剪的 runtime 中 python-docx 可能没有 dist-info，从 docx/__init__.py 补。
    if "python-docx" not in found and (site / "docx" / "__init__.py").is_file():
        text = (site / "docx" / "__init__.py").read_text(encoding="utf-8",
                                                         errors="replace")
        m = VER_RE.search(text)
        if m:
            found["python-docx"] = {
                "name": "python-docx", "version": m.group(1),
                "requires": [], "dist_info": "", "top_levels": ["docx"],
            }
    return found


def dependency_closure(installed: dict[str, dict], roots: list[str]) -> set[str]:
    """按 Requires-Dist 从直接依赖扩展传递闭包。"""
    want = {canon(r) for r in roots}
    queue = list(want)
    while queue:
        cur = queue.pop()
        for req in installed.get(cur, {}).get("requires", []):
            m = REQ_RE.match(req)
            if not m:
                continue
            dep = canon(m.group(1))
            if dep not in want and dep in installed:
                want.add(dep)
                queue.append(dep)
    return want


def build_manifest(site: Path, *, python_version: str = "") -> dict:
    installed = scan_installed(site)
    direct = parse_requirements(REQUIREMENTS)
    if not python_version:
        py = RUNTIME_DIR / "python.exe"
        if py.is_file():
            try:
                out = subprocess.check_output([str(py), "--version"],
                                              text=True, stderr=subprocess.STDOUT)
                python_version = out.strip().split()[-1]
            except (OSError, subprocess.CalledProcessError):
                pass
    return {
        "schema": MANIFEST_SCHEMA,
        "schema_version": MANIFEST_VERSION,
        "python": python_version,
        "source": "BridgeStudio-App/runtime/Lib/site-packages",
        "direct": {k: installed[k]["version"] for k in sorted(direct)
                   if k in installed},
        "packages": {k: v["version"] for k, v in sorted(installed.items())},
    }


def write_manifest(site: Path, out: Path = MANIFEST) -> dict:
    data = build_manifest(site)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n",
                   encoding="utf-8")
    return data


def prune_build(src_site: Path, target_site: Path, *, out: Path = MANIFEST) -> dict:
    """按传递闭包把全新 venv 的依赖裁剪复制到目标 runtime site-packages。"""
    installed = scan_installed(src_site)
    direct = list(parse_requirements(REQUIREMENTS))
    missing = [d for d in direct if d not in installed]
    if missing:
        raise RuntimeError(f"源虚拟环境缺少直接依赖：{', '.join(missing)}")
    closure = dependency_closure(installed, direct)
    target_site.mkdir(parents=True, exist_ok=True)
    for name in sorted(closure):
        info = installed[name]
        if info["dist_info"]:
            src = src_site / info["dist_info"]
            dst = target_site / info["dist_info"]
            if dst.exists():
                shutil.rmtree(dst)
            shutil.copytree(src, dst)
        for top in info["top_levels"]:
            s, d = src_site / top, target_site / top
            if s.is_dir():
                if d.exists():
                    shutil.rmtree(d)
                shutil.copytree(s, d)
            elif s.is_file():
                shutil.copy2(s, d)
    data = build_manifest(target_site)
    out.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n",
                   encoding="utf-8")
    return data


def check_all() -> list[tuple[str, bool, str]]:
    """只读核对；返回 (名称, 是否通过, 明细) 列表。"""
    rows: list[tuple[str, bool, str]] = []

    def add(name: str, ok: bool, detail: str = "") -> None:
        rows.append((name, bool(ok), detail))

    req = parse_requirements(REQUIREMENTS)
    lock = parse_requirements(LOCK)
    man = json.loads(MANIFEST.read_text(encoding="utf-8"))
    add("清单 Schema 与版本", man.get("schema") == MANIFEST_SCHEMA
        and man.get("schema_version") == MANIFEST_VERSION)
    add("requirements.lock.txt 逐项精确锁定且不缺项",
        set(lock) == set(req)
        and all(op == "==" and ver for op, ver in lock.values()),
        f"{len(lock)}/{len(req)}")
    add("锁定版本满足 requirements.txt 下界",
        all(lock[k][1].split(".")[0] >= req[k][1].split(".")[0]
            for k in req if req[k][0] in (">=", "==")))
    direct = man.get("direct") or {}
    packages = man.get("packages") or {}
    add("runtime_manifest 直接依赖与锁版本逐一一致",
        set(direct) == set(lock)
        and all(direct[k] == lock[k][1] for k in lock), f"{len(direct)} 项")
    add("runtime_manifest 包集合覆盖直接依赖且版本一致",
        set(packages) >= set(direct)
        and all(packages[k] == direct[k] for k in direct),
        f"{len(packages)} 包")

    ci = CI_WORKFLOW.read_text(encoding="utf-8")
    ci_pins = re.findall(r'"([A-Za-z0-9_.-]+)==([^"]+)"', ci)
    ci_direct = [(n, v) for n, v in ci_pins if canon(n) in lock]
    ci_dev = [(n, v) for n, v in ci_pins if canon(n) not in lock]
    add("CI 安装项均来自锁版本或受控开发工具",
        bool(ci_direct)
        and all(lock[canon(n)][1] == v for n, v in ci_direct)
        and all(canon(n) == "ruff" for n, _ in ci_dev),
        f"直接依赖 {len(ci_direct)} 项 / 开发工具 {len(ci_dev)} 项")

    if RUNTIME_SITE.is_dir():
        installed = scan_installed(RUNTIME_SITE)
        drift = {k: (packages.get(k), v["version"]) for k, v in installed.items()
                 if k in packages and packages[k] != v["version"]}
        miss = sorted(k for k in packages if k not in installed)
        add("独立包 runtime 实际版本与清单一致（无漂移/缺包）",
            not drift and not miss, f"drift={drift} miss={miss[:5]}")
        py = RUNTIME_DIR / "python.exe"
        if py.is_file():
            try:
                out = subprocess.check_output(
                    [str(py), "-c",
                     "import anastruct,streamlit,matplotlib,pydantic,numpy,"
                     "plotly,pandas,requests,docx,pypdf;print('OK')"],
                    text=True, stderr=subprocess.STDOUT, timeout=60)
                ok = "OK" in out
            except (OSError, subprocess.CalledProcessError, subprocess.TimeoutExpired) as exc:
                ok, out = False, str(exc)
            add("独立包内嵌 Python 可导入全部 10 个直接依赖", ok, out.strip()[:120])
    else:
        add("本地独立包 runtime 存在性（云端无发货包时跳过）", True, "SKIP")
    return rows


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--check", action="store_true", help="只读核对（默认）")
    ap.add_argument("--write-manifest", metavar="SITE_PACKAGES",
                    help="从指定 site-packages 生成 runtime_manifest.json")
    ap.add_argument("--prune-build", metavar="VENV_SITE_PACKAGES",
                    help="从全新虚拟环境按依赖闭包裁剪构建 runtime")
    ap.add_argument("--target", metavar="RUNTIME_SITE_PACKAGES",
                    default=str(RUNTIME_SITE), help="--prune-build 的目标目录")
    ap.add_argument("--out", default=str(MANIFEST), help="清单输出路径")
    args = ap.parse_args()

    if args.write_manifest:
        data = write_manifest(Path(args.write_manifest), Path(args.out))
        print(f"已生成清单 {args.out}：{len(data['packages'])} 包 / "
              f"{len(data['direct'])} 直接依赖")
        return 0
    if args.prune_build:
        data = prune_build(Path(args.prune_build), Path(args.target),
                           out=Path(args.out))
        print(f"已裁剪构建 {args.target}：{len(data['packages'])} 包 / "
              f"{len(data['direct'])} 直接依赖")
        return 0

    rows = check_all()
    for name, ok, detail in rows:
        print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))
    bad = [r for r in rows if not r[1]]
    print(f"\n汇总: {len(rows) - len(bad)}/{len(rows)} PASS")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
