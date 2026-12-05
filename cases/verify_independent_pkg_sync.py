"""独立包同步脚本守卫：临时目录闭环 + 实机只读校验（无 App 则 SKIP）。

不修改真实独立包；所有备份/覆盖/负例都在 tempfile 里做。证明四件事：
  1. 依赖发现能从种子递归找到闭包，且同步范围只取「核心 + 缺失依赖」；
  2. 同步前备份的是**将被覆盖的原文件**，逐字节复核通过；
  3. check 是只读的，篡改副本会被判 FAIL，再同步可恢复；
  4. 同步不碰 BridgeStudio 源文件，dry-run 不落盘。
"""

from __future__ import annotations

import shutil
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))

from sync_independent_pkg import (  # noqa: E402
    SEEDS, check, discover_required, discover_targets, sha256, sync,
)

PASS: list[tuple[str, bool, str]] = []


def check_it(name: str, ok: bool, detail: str = "") -> None:
    PASS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name:<40} {detail}")


def write(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")


def group_discovery(src: Path, app: Path) -> None:
    print("\n[1] 依赖发现与同步范围")
    write(src / "a.py", "import b\n")
    write(src / "b.py", "VALUE = 2\n")
    write(src / "c.py", "VALUE = 3\n")          # 未被引用，不应进闭包
    write(src / "third.py", "import numpy as np\n")  # 第三方，不应进闭包

    closure = discover_required(src, ("a.py",))
    check_it("递归发现闭包含种子与项目内依赖",
             "a.py" in closure and "b.py" in closure,
             ", ".join(closure))
    check_it("未引用模块不进闭包", "c.py" not in closure)
    check_it("第三方 import 不进闭包", "third.py" not in closure)

    write(app / "a.py", "VALUE = 0\n")          # 核心存在但旧
    targets = discover_targets(src, app, ("a.py",))
    check_it("同步范围 = 核心 + 缺失依赖",
             set(targets) == {"a.py", "b.py"}, ", ".join(targets))


def group_sync(src: Path, app: Path, backup_root: Path) -> None:
    print("\n[2] 备份 / 同步 / 逐字节复核")
    src_a = src / "a.py"
    before_src = sha256(src_a)
    before_app = sha256(app / "a.py")

    ok, missing, mismatch = check(src, app, ["a.py", "b.py"])
    check_it("同步前校验判 FAIL", not ok and "b.py" in missing
             and "a.py" in mismatch, f"missing={missing}, diff={mismatch}")

    result = sync(src, app, ["a.py", "b.py"], backup_root=backup_root)
    check_it("待同步清单为两份文件", set(result["todo"]) == {"a.py", "b.py"})
    check_it("逐字节复核全通过",
             not result["failed"] and len(result["verified"]) == 2,
             f"verified={result['verified']}")
    check_it("备份目录含将被覆盖的原文件",
             (Path(result["backup_dir"]) / "a.py").is_file()
             and sha256(Path(result["backup_dir"]) / "a.py") == before_app,
             result["backup_dir"])

    ok, missing, mismatch = check(src, app, ["a.py", "b.py"])
    check_it("同步后校验全通过", ok and not missing and not mismatch)
    check_it("同步未修改源文件", sha256(src_a) == before_src)
    check_it("依赖已落到独立包", (app / "b.py").read_text(encoding="utf-8")
             == "VALUE = 2\n")


def group_negative(src: Path, app: Path, backup_root: Path) -> None:
    print("\n[3] 负例：篡改 / dry-run / 只读")
    write(app / "a.py", "VALUE = 999\n")        # 篡改副本
    ok, _, mismatch = check(src, app, ["a.py", "b.py"])
    check_it("篡改副本被判不一致", not ok and "a.py" in mismatch)

    before = sha256(app / "a.py")
    dry = sync(src, app, ["a.py", "b.py"], backup_root=backup_root, dry_run=True)
    check_it("dry-run 列出待同步但不落盘",
             set(dry["todo"]) == {"a.py"}
             and dry["backup_dir"] is None
             and sha256(app / "a.py") == before)

    fixed = sync(src, app, ["a.py", "b.py"], backup_root=backup_root)
    check_it("再同步可恢复且再次备份",
             not fixed["failed"] and check(src, app, ["a.py", "b.py"])[0]
             and (Path(fixed["backup_dir"]) / "a.py").is_file())


def group_live() -> None:
    print("\n[4] 实机独立包只读校验")
    script = ROOT / "cases" / "sync_independent_pkg.py"
    check_it("同步脚本存在", script.is_file(), str(script))
    app = ROOT.parent / "BridgeStudio-App" / "app"
    if not app.is_dir():
        print("  SKIP  独立包目录不存在（不判 FAIL）")
        return
    ok, missing, mismatch = check(ROOT, app)
    check_it("实机同步范围逐字节一致", ok,
             f"missing={missing}, diff={mismatch}")


def main() -> int:
    print("=" * 70)
    print("  独立包同步脚本守卫 — 临时目录闭环 / 实机只读校验")
    print("=" * 70)
    with tempfile.TemporaryDirectory(prefix="bs_sync_guard_") as tmp:
        base = Path(tmp)
        src, app, backup = base / "src", base / "app", base / "backup"
        src.mkdir()
        app.mkdir()
        group_discovery(src, app)
        group_sync(src, app, backup)
        group_negative(src, app, backup)
    group_live()
    n = len(PASS)
    bad = [p for p in PASS if not p[1]]
    print("=" * 70)
    print(f"  {n - len(bad)}/{n} 通过" + (f"  FAIL={len(bad)}" if bad else ""))
    print("=" * 70)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
