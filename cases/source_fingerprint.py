#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""源码指纹与基线陈旧检测。

解决的问题：``run_all.py check`` 只校验归档（报告判定 + 产物数量 + 字节指纹），
若内核或导出层在归档生成后被改动，check 仍报全绿 —— 归档是历史快照，
证明不了当前源码能复现它。本模块把「影响结果的源码」纳入 sha256 指纹，
与 baseline 比对，输出 FRESH / STALE / NO_BASELINE。

口径（务必如实）：
  * baseline 只锚定「建立时刻」的源码。首次建立时无法回溯证明更早生成的
    归档与当时源码一致（归档 11-13~15，内核 11-19 又有提交）；它的价值
    在于**此后**任何源码变动都能被发现，触发复算。
  * STALE 不等于归档错误，只表示「归档可能不代表当前源码」，需 recompute。
  * 本模块纯 Python 标准库，CI 可跑；不启动求解器、不改任何归档文件。

用法::

    python cases/source_fingerprint.py --freeze     # 建立/更新 baseline
    python cases/source_fingerprint.py --compare    # 比对当前源码 vs baseline
    python cases/source_fingerprint.py --json
"""
from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
import sys
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
FEM_ROOT = ROOT.parent / "FEM-Eigen"
BASELINE = HERE / ".regression" / "source_baseline.json"

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

# 纳入指纹的源码范围（保守全面，不假装知道哪些文件影响数值）。
# 分三组报告，STALE 时列出具体变更文件供人工判断，而不是一概判错。
SOURCE_GROUPS = {
    # FEM-Eigen 内核源码（2026-12-28 起分层：include/fem 头文件、src 库源、
    # apps 求解器主程序、tests 断言测试、examples 示例、probes 探针/基准）
    "fem_kernel": ("include/fem/*.hpp", "include/fem/*.h",
                   "src/*.cpp", "apps/*.cpp",
                   "tests/*.cpp", "tests/*.hpp",
                   "examples/*.cpp", "probes/*.cpp"),
    # BridgeStudio 根目录全部 Python（建模/导出/求解包装/组合/报告）
    "studio_py": ("*.py",),
    # cases 下的驱动与守卫脚本（生成逻辑变化会改变归档）
    "cases_driver": ("run*.py", "verify*.py", "analytic_anchors.py",
                     "emit_combo_section.py", "env_config.py", "merge_calcbook.py",
                     "recompute.py"),
}


def _sha256(path: Path) -> str:
    """源码统一按 LF 字节取哈希，消除 Windows CRLF / Linux LF 平台差异。

    ``.gitattributes`` 会把源码在 Linux 检出为 LF，而 Windows 工作区中经
    编辑器保存的文件可能暂时仍是 CRLF；二者内容相同，不应让跨平台 CI 将
    同一提交判成 STALE。仅正常化物理换行，不改空白、编码或文件内容。
    """
    data = path.read_bytes()
    data = data.replace(b"\r\n", b"\n").replace(b"\r", b"\n")
    return hashlib.sha256(data).hexdigest()


def _git_head(repo: Path) -> str | None:
    try:
        r = subprocess.run(["git", "-C", str(repo), "rev-parse", "--short", "HEAD"],
                           capture_output=True, text=True, timeout=10)
        return r.stdout.strip() if r.returncode == 0 else None
    except (OSError, subprocess.SubprocessError):
        return None


def collect() -> dict[str, str]:
    """返回 {逻辑名: sha256}，逻辑名带分组前缀，避免同名冲突。"""
    out: dict[str, str] = {}

    fem = FEM_ROOT
    if fem.is_dir():
        seen: set[str] = set()
        for pat in SOURCE_GROUPS["fem_kernel"]:
            for p in fem.glob(pat):
                if p.is_file() and p.name not in seen:
                    seen.add(p.name)
                    out["fem_kernel/" + p.name] = _sha256(p)

    for p in sorted(ROOT.glob("*.py")):
        if p.is_file():
            out["studio_py/" + p.name] = _sha256(p)

    # scripts/verify/ 下的守卫脚本（2026-12-28 自根目录迁入，键名保持不变）
    sv = ROOT / "scripts" / "verify"
    if sv.is_dir():
        for p in sorted(sv.glob("*.py")):
            if p.is_file():
                out["studio_py/" + p.name] = _sha256(p)

    # bridgestudio/interop/ 互操作层（2026-12-28 B3b 自根目录迁入，键名保持不变）
    it = ROOT / "bridgestudio" / "interop"
    if it.is_dir():
        for p in sorted(it.glob("*.py")):
            if p.is_file() and p.name != "__init__.py":
                out["studio_py/" + p.name] = _sha256(p)

    # bridgestudio/spec/ 模型规格层（2026-12-28 B3c 自根目录迁入，键名保持不变）
    sp = ROOT / "bridgestudio" / "spec"
    if sp.is_dir():
        for p in sorted(sp.glob("*.py")):
            if p.is_file() and p.name != "__init__.py":
                out["studio_py/" + p.name] = _sha256(p)

    # bridgestudio/solve/ 求解层（2026-12-28 B3c-2 自根目录迁入，键名保持不变）
    sl = ROOT / "bridgestudio" / "solve"
    if sl.is_dir():
        for p in sorted(sl.glob("*.py")):
            if p.is_file() and p.name != "__init__.py":
                out["studio_py/" + p.name] = _sha256(p)

    # bridgestudio/{result,report,ui}/（2026-12-28 B3c-3 自根目录迁入，键名保持不变）
    for _pkg in ("result", "report", "ui"):
        _d = ROOT / "bridgestudio" / _pkg
        if _d.is_dir():
            for p in sorted(_d.glob("*.py")):
                if p.is_file() and p.name != "__init__.py":
                    out["studio_py/" + p.name] = _sha256(p)

    for pat in SOURCE_GROUPS["cases_driver"]:
        for p in sorted(HERE.glob(pat)):
            if p.is_file():
                out["cases_driver/" + p.name] = _sha256(p)
    return out


def aggregate(files: dict[str, str]) -> str:
    h = hashlib.sha256()
    for name in sorted(files):
        h.update(name.encode("utf-8"))
        h.update(b"\0")
        h.update(files[name].encode("ascii"))
        h.update(b"\n")
    return h.hexdigest()


def freeze() -> int:
    files = collect()
    BASELINE.parent.mkdir(parents=True, exist_ok=True)
    data = {
        "created_at": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "fem_head": _git_head(FEM_ROOT),
        "studio_head": _git_head(ROOT),
        "n_files": len(files),
        "aggregate": aggregate(files),
        "files": files,
        "note": ("baseline 只锚定建立时刻的源码；不回溯证明更早归档与当时源码一致。"
                 "源码变动后 check --check-source 报 STALE，需 recompute 复算。"),
    }
    BASELINE.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n",
                        encoding="utf-8")
    print("已建立源码指纹 baseline: {} 个文件 -> {}".format(len(files), BASELINE))
    print("  FEM HEAD={}  Studio HEAD={}".format(data["fem_head"], data["studio_head"]))
    print("  aggregate={}".format(data["aggregate"][:16]))
    return 0


def load_baseline() -> dict | None:
    if not BASELINE.exists():
        return None
    try:
        return json.loads(BASELINE.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def compare() -> dict:
    base = load_baseline()
    if base is None:
        return dict(status="NO_BASELINE", changed=[], added=[], removed=[],
                    n_now=len(collect()), baseline=None, now_aggregate=None)
    old: dict[str, str] = base.get("files", {})
    now = collect()
    changed = sorted(k for k in old.keys() & now.keys() if old[k] != now[k])
    added = sorted(now.keys() - old.keys())
    removed = sorted(old.keys() - now.keys())
    status = "FRESH" if not (changed or added or removed) else "STALE"
    return dict(status=status, changed=changed, added=added, removed=removed,
                n_now=len(now), baseline=base,
                now_aggregate=aggregate(now),
                fem_head_now=_git_head(FEM_ROOT),
                studio_head_now=_git_head(ROOT))


def format_report(r: dict) -> str:
    lines = ["=" * 92, "源码指纹 vs 归档 baseline", "=" * 92]
    if r["status"] == "NO_BASELINE":
        lines += ["  状态: NO_BASELINE —— 尚未建立 baseline，无法判断陈旧。",
                  "  当前纳入源码 {} 个文件；先运行 --freeze 建立锚点。".format(r["n_now"]),
                  "  注意: 首次建立只锚定当前，不回溯证明历史归档一致性。"]
    else:
        b = r["baseline"]
        lines.append("  状态: {}  (baseline {} -> 当前 {})".format(
            r["status"], b.get("created_at", "?"),
            "FEM " + str(r.get("fem_head_now")) + " / Studio " + str(r.get("studio_head_now"))))
        lines.append("  baseline: FEM {} / Studio {} / {} 文件".format(
            b.get("fem_head"), b.get("studio_head"), b.get("n_files")))
        lines.append("  aggregate: {} -> {}".format(
            str(b.get("aggregate", ""))[:16], str(r["now_aggregate"])[:16]))
        if r["changed"]:
            lines.append("  变更 ({}):".format(len(r["changed"])))
            lines += ["    ~ " + k for k in r["changed"][:40]]
            if len(r["changed"]) > 40:
                lines.append("    ... 另 {} 个".format(len(r["changed"]) - 40))
        if r["added"]:
            lines.append("  新增 ({}): {}".format(len(r["added"]), ", ".join(r["added"][:20])))
        if r["removed"]:
            lines.append("  删除 ({}): {}".format(len(r["removed"]), ", ".join(r["removed"][:20])))
        if r["status"] == "STALE":
            lines.append("  提示: 源码已变，归档可能不代表当前内核；跑 recompute 复算后再决定 freeze。")
    lines.append("=" * 92)
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser(description="源码指纹与基线陈旧检测")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--freeze", action="store_true", help="建立/更新 baseline")
    g.add_argument("--compare", action="store_true", help="比对当前源码 vs baseline")
    g.add_argument("--json", action="store_true", help="机器可读比对结果")
    args = ap.parse_args()
    if args.freeze:
        return freeze()
    r = compare()
    if args.json:
        out = dict(status=r["status"], changed=r["changed"], added=r["added"],
                   removed=r["removed"], n_now=r["n_now"])
        print(json.dumps(out, ensure_ascii=False, indent=2))
    else:
        print(format_report(r))
    return 0  # STALE 是信息性状态，不在此判失败；CI 用 --require-fresh-source 决定


if __name__ == "__main__":
    raise SystemExit(main())
