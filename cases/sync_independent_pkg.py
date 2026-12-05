"""BridgeStudio-App 独立包一键同步（随仓库走，换电脑后复用）。

背景
----
`BridgeStudio-App` 是发布用独立包，位于 BridgeStudio 仓库**外**的兄弟目录，
不受 git 管理。核心 .py 由 `verify_apdl_import.py` / `verify_saddle_ce.py`
守卫逐字节比对；源码升级后若不手动同步，守卫会 FAIL。本脚本把同步动作
固化下来：递归发现依赖闭包 → 时间戳备份 → 逐文件复制 → 哈希复核。

依赖发现而非硬编码清单：从三个守卫检查的核心文件出发，递归扫描项目内
import，得到完整闭包。这样源码新增依赖后无需改脚本；换电脑后源目录结构
保持兄弟关系即可一键同步。

用法
----
    python cases/sync_independent_pkg.py              # 同步（默认）
    python cases/sync_independent_pkg.py --check      # 只校验，不改文件
    python cases/sync_independent_pkg.py --dry-run    # 预览将同步哪些文件
    python cases/sync_independent_pkg.py --app-dir D:/other/BridgeStudio-App/app

独立包路径优先级：--app-dir > 环境变量 BRIDGESTUDIO_APP_DIR > 默认兄弟目录。
备份落在独立包同级 `.sync_backup/<时间戳>/`，只备份将被覆盖的文件。
零污染：不改 BridgeStudio 源文件，不碰 App 目录的其他文件，不写 .dat。
"""

from __future__ import annotations

import argparse
import ast
import hashlib
import os
import shutil
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
#: 守卫要求逐字节一致的核心文件，也是依赖发现的种子。
SEEDS = ("ui_3d.py", "model_doc.py", "model_spec_3d.py")


def default_app_dir() -> Path:
    """独立包 app 目录：命令行 > 环境变量 > 仓库旁的兄弟目录。"""
    env = os.environ.get("BRIDGESTUDIO_APP_DIR", "").strip()
    if env:
        return Path(env).expanduser()
    return ROOT.parent / "BridgeStudio-App" / "app"


def discover_required(src: Path, seeds: tuple[str, ...] = SEEDS) -> list[str]:
    """从 seeds 递归发现项目内 import 闭包（纯发现，不筛选）。

    只解析顶层 import / from-import 的模块名，且目标文件必须存在于 src；
    第三方库（numpy/streamlit 等）自然被忽略。函数内与 TYPE_CHECKING 下
    的 import 也会计入——闭包偏大是安全的。
    """
    seen: set[str] = set()
    found: set[str] = set()

    def scan(path: Path) -> None:
        if path.stem in seen or not path.is_file():
            return
        seen.add(path.stem)
        try:
            tree = ast.parse(path.read_text(encoding="utf-8"))
        except (SyntaxError, UnicodeDecodeError, OSError):
            return
        for node in ast.walk(tree):
            mods: list[str] = []
            if isinstance(node, ast.Import):
                mods = [a.name.split(".")[0] for a in node.names]
            elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
                mods = [node.module.split(".")[0]]
            for mod in mods:
                target = src / f"{mod}.py"
                if target.is_file():
                    found.add(target.name)
                    scan(target)

    for seed in seeds:
        scan(src / seed)
    found.update(s for s in seeds if (src / s).is_file())
    return sorted(found)


def discover_targets(src: Path, app: Path,
                     seeds: tuple[str, ...] = SEEDS) -> list[str]:
    """同步/校验范围 = 守卫核心文件 + 独立包缺失的闭包依赖。

    独立包是筛选过的发布子集（源 221 个 .py，独立包 75 个），闭包里存在
    但版本较旧的非核心模块属于独立包自维护范围，既不覆盖也不校验——守卫
    只要求三个核心文件逐字节一致。换电脑后若 App 副本缺依赖，这里会自动
    把它们纳入同步清单。
    """
    closure = discover_required(src, seeds)
    targets = {s for s in seeds if (src / s).is_file()}
    targets.update(f for f in closure if not (app / f).is_file())
    return sorted(targets)


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def inspect(src: Path, app: Path, files: list[str]) -> dict:
    """分类：一致 / 需同步（缺失或不同） / 源缺失（跳过）。"""
    same, todo, no_source = [], [], []
    for name in files:
        s, d = src / name, app / name
        if not s.is_file():
            no_source.append(name)
        elif d.is_file() and s.read_bytes() == d.read_bytes():
            same.append(name)
        else:
            todo.append(name)
    return {"same": same, "todo": todo, "no_source": no_source}


def check(src: Path, app: Path, files: list[str] | None = None) -> tuple[bool, list[str], list[str]]:
    """只读校验：(是否全一致, 缺失文件, 不一致文件)。"""
    files = files if files is not None else discover_targets(src, app)
    missing = [f for f in files
               if (src / f).is_file() and not (app / f).is_file()]
    mismatch = [f for f in files
                if (src / f).is_file() and (app / f).is_file()
                and (src / f).read_bytes() != (app / f).read_bytes()]
    return not missing and not mismatch, missing, mismatch


def sync(src: Path, app: Path, files: list[str] | None = None,
         backup_root: Path | None = None, dry_run: bool = False) -> dict:
    """备份将被覆盖的文件，然后逐字节同步并复核。"""
    files = files if files is not None else discover_targets(src, app)
    state = inspect(src, app, files)
    result: dict = {
        "files": files,
        "same": state["same"],
        "todo": state["todo"],
        "no_source": state["no_source"],
        "backup_dir": None,
        "verified": [],
        "failed": [],
    }
    if dry_run or not state["todo"]:
        return result

    stamp = time.strftime("%Y%m%d_%H%M%S") + f"_{time.time_ns() % 1_000_000:06d}"
    backup = (backup_root if backup_root is not None else app.parent / ".sync_backup") / stamp
    backup.mkdir(parents=True, exist_ok=True)
    result["backup_dir"] = str(backup)

    for name in state["todo"]:
        dst = app / name
        if dst.is_file():
            shutil.copy2(dst, backup / name)
    for name in state["todo"]:
        shutil.copy2(src / name, app / name)

    for name in files:
        s, d = src / name, app / name
        if not s.is_file():
            continue
        if d.is_file() and s.read_bytes() == d.read_bytes():
            result["verified"].append(name)
        else:
            result["failed"].append(name)
    return result


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="BridgeStudio-App 独立包同步")
    ap.add_argument("--check", action="store_true", help="只校验，不修改文件")
    ap.add_argument("--dry-run", action="store_true", help="预览将同步哪些文件")
    ap.add_argument("--app-dir", type=Path, default=None,
                    help="独立包 app 目录（覆盖环境变量与默认路径）")
    ap.add_argument("--backup-dir", type=Path, default=None,
                    help="备份根目录（默认独立包同级 .sync_backup）")
    args = ap.parse_args(argv)

    src = ROOT
    app = args.app_dir if args.app_dir is not None else default_app_dir()
    if not src.is_dir():
        print(f"FAIL  源目录不存在：{src}")
        return 2

    files = discover_targets(src, app)
    print(f"源目录：{src}")
    print(f"独立包：{app}")
    print(f"同步范围：{len(files)} 个文件（核心 {len(SEEDS)} + 缺失依赖 "
          f"{len(files) - len(SEEDS)}）")

    if not app.is_dir():
        if args.check:
            print("SKIP  独立包目录不存在，校验跳过（不判 FAIL）")
            return 0
        print(f"FAIL  独立包目录不存在，无法同步：{app}")
        return 2

    if args.check:
        ok, missing, mismatch = check(src, app, files)
        for name in missing:
            print(f"  MISS  缺失：{name}")
        for name in mismatch:
            print(f"  DIFF  不一致：{name}  src={sha256(src / name)[:12]}"
                  f"  app={sha256(app / name)[:12]}")
        print(f"{'PASS' if ok else 'FAIL'}  独立包校验："
              f"{len(files) - len(missing) - len(mismatch)}/{len(files)} 一致")
        return 0 if ok else 1

    result = sync(src, app, files, backup_root=args.backup_dir, dry_run=args.dry_run)
    prefix = "预览" if args.dry_run else "同步"
    print(f"{prefix}清单：{len(result['todo'])} 个待同步，"
          f"{len(result['same'])} 个已一致，"
          f"{len(result['no_source'])} 个源缺失跳过")
    for name in result["todo"]:
        print(f"  -> {name}")
    if args.dry_run:
        return 0
    if result["backup_dir"]:
        print(f"备份：{result['backup_dir']}（{len(result['todo'])} 个原文件）")
    if result["failed"]:
        for name in result["failed"]:
            print(f"  FAIL  复核未通过：{name}")
        return 1
    print(f"PASS  逐字节复核：{len(result['verified'])}/{len(files)} 一致")
    return 0


if __name__ == "__main__":
    sys.exit(main())
