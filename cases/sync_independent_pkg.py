"""BridgeStudio-App 独立包一键同步（随仓库走，换电脑后复用）。

背景
----
`BridgeStudio-App` 是发布用独立包，位于 BridgeStudio 仓库**外**的兄弟目录，
不受 git 管理。它由三块拼成：

    BridgeStudio-App/
    ├── app/            # 前端 .py（发布子集，按实际发货面量发现）
    ├── solver/build/   # FEM-Eigen 求解器 exe + PE 导入闭包 DLL
    └── runtime/        # 内嵌 python（含 pydantic / streamlit）

源码升级后不同步，发布包会静默停在旧版本：前端算术口径与主仓不同、求解器
还是几周前的构建。本脚本把同步动作固化下来：递归发现依赖闭包 → 确定发货
范围 → 时间戳备份 → 逐文件复制 → 哈希复核。

两种作用域
----------
* ``full``（默认）：**发货子集全量** + 发布决策显式新增 + 闭包中独立包缺失的依赖，
  外加求解器 exe。语义是「独立包发出去的每个文件都必须与源逐字节一致」；守卫
  ``verify_independent_pkg_sync.py`` 按同一口径检查，源码一动就会红。
* ``core``：只同步守卫点名要求的核心文件（``SEEDS``）+ 缺失依赖，不动其余
  模块。仅用于临时试探，正常发布不用它。

求解器范围同样靠发现而非硬编码：扫描发货 .py 里的 ``*.exe`` 字符串面量，
取 FEM-Eigen 构建目录里真实存在的那些；再纯 Python 解析 PE 导入表，递归
收集非 Windows 系统 DLL，形成与 exe 同批备份、复制、逐字节校验的闭包。
独立包已带但源不再引用的 exe/DLL 保留（只同步、不删文件，避免替发布包
做删除决定）。

为什么不是「只同步核心」
------------------------
曾用「核心 + 缺失依赖」作默认口径（3+8=11 文件），实际漏掉了 19 个发货模块：
前端 ``solver_3d``/``result_3d``/``report_3d``/``dual_plane_3d`` 与主仓差几周，
独立包算出来的数和主仓不是一回事，而守卫只看三个核心文件、照样报绿。发布包
的正确性判据是「整包子集 == 源」，不是「几个文件相等」。

用法
----
    python cases/sync_independent_pkg.py                  # 同步（默认全口径）
    python cases/sync_independent_pkg.py --check          # 只校验，不改文件
    python cases/sync_independent_pkg.py --dry-run        # 预览将同步哪些文件
    python cases/sync_independent_pkg.py --scope core     # 只同步核心文件
    python cases/sync_independent_pkg.py --no-solver      # 不碰求解器
    python cases/sync_independent_pkg.py --dll-search-dir C:/msys64/mingw64/bin
    python cases/sync_independent_pkg.py --app-dir D:/other/BridgeStudio-App/app

独立包路径优先级：``--app-dir`` > 环境变量 ``BRIDGESTUDIO_APP_DIR`` > 默认
兄弟目录；求解器构建目录优先级：``--solver-build`` > 环境变量
``FEM_EIGEN_DIR`` > ``../FEM-Eigen/build``。备份落在独立包同级
``.sync_backup/<时间戳>/``（前端）与 ``…/solver-build/``（求解器），只备份
将被覆盖的文件。
零污染：不改 BridgeStudio 源文件，不碰 App 目录的其他文件，不写 .dat。
"""

from __future__ import annotations

import argparse
import ast
import hashlib
import os
import re
import shutil
import struct
import sys
import time
from pathlib import Path
from typing import Callable, Sequence

ROOT = Path(__file__).resolve().parent.parent
#: 守卫点名要求逐字节一致的核心文件（``verify_apdl_import.py`` 查 apdl_io/ui_3d，
#: ``verify_saddle_ce.py`` 查 suspension_3d/model_doc/model_spec_3d），也是依赖
#: 发现的种子。守卫查谁，这里就得同步谁——否则守卫会红而默认同步不管。
SEEDS = ("ui_3d.py", "model_doc.py", "model_spec_3d.py",
         "suspension_3d.py", "apdl_io.py")
SCOPES = ("full", "core")
#: 独立包内求解器子目录（相对 App 根）。
SOLVER_PARTS = ("solver", "build")
#: 独立包导入自检跳过的界面/启动脚本（守卫 `IMPORT_CODE` 与说明口径共用）。
IMPORT_SKIP = frozenset({"app", "ui_workbench", "ui_discrete", "set_key", "run_app"})
#: 发布决策：主仓 opt-in 高级验算与分析模块（功能性代码，需随独立包发货）。
#: 这些模块不走前端 import 闭包，也不属于回归守卫种子，由发布决策显式纳入
#: ``full`` 发货面；其依赖闭包（如 midas_cable_tuning_closure.py）由
#: ``discover_required`` 自动补齐，不在此重复列举。
PUBLISH_EXTRA = (
    "ai_change_plan.py",
    "fem_eigen_cabi.py",
    "psc_stage_timeline.py",
    "psc_secondary_3d.py",
    "psc_section_stiffness_3d.py",
    "psc_bond_slip_3d.py",
    "surface_concurrent_combo_3d.py",
    "cable_concurrent_combo_3d.py",
    "cable_l0_anchor.py",
    "cable_l0_attribution.py",
    "cable_self_weight.py",
    "cable_stage_audit.py",
    "coop_completion_3d.py",
    "curvature_from_profile.py",
    "g08_nonlinear.py",
    "inerter_modes.py",
    "moment_combo.py",
    "principal_stress_envelope.py",
    "settlement_combo.py",
)


def default_app_dir() -> Path:
    """独立包 app 目录：命令行 > 环境变量 > 仓库旁的兄弟目录。"""
    env = os.environ.get("BRIDGESTUDIO_APP_DIR", "").strip()
    if env:
        return Path(env).expanduser()
    return ROOT.parent / "BridgeStudio-App" / "app"


def default_solver_dir() -> Path:
    """FEM-Eigen 构建目录（求解器 exe 的来源）。"""
    env = os.environ.get("FEM_EIGEN_DIR", "").strip()
    if env:
        p = Path(env).expanduser()
        return p if p.name.lower() == "build" else p / "build"
    return ROOT.parent / "FEM-Eigen" / "build"


def shim_impl_path(src: Path, name: str) -> Path:
    """根目录 shim 的实现路径（B3b interop / B3c spec 迁移模块）。

    互操作层 20 个模块已迁入 ``bridgestudio/interop/``、spec 层 6 个模块
    已迁入 ``bridgestudio/spec/``、solve 层 7 个模块已迁入
    ``bridgestudio/solve/``、result/report/ui 层 11 个模块已迁入
    ``bridgestudio/{result,report,ui}/``（2026-12-28），根目录只留薄 shim；
    独立包保持扁平布局，同步时以**实现文件**为源、扁平文件名为目标，
    使 App 内 ``import mct_io`` 等顶级名导入继续工作。非 shim 返回原路径。
    """
    p = src / name
    if not p.is_file():
        return p
    try:
        head = p.read_text(encoding="utf-8")[:400]
    except (UnicodeDecodeError, OSError):
        return p
    for pkg in ("interop", "spec", "solve", "result", "report", "ui"):
        impl = src / "bridgestudio" / pkg / name
        if impl.is_file() and f"bridgestudio.{pkg}." + p.stem in head:
            return impl
    return p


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
                cand = src / f"{mod}.py"
                target = shim_impl_path(src, f"{mod}.py") if cand.is_file() else cand
                if target.is_file():
                    found.add(target.name)
                    scan(target)

    for seed in seeds:
        scan(src / seed)
    found.update(s for s in seeds if (src / s).is_file())
    return sorted(found)


def discover_shipped(src: Path, app: Path) -> list[str]:
    """独立包当前发货的 .py（App 目录里已有、且源里还存在的那部分）。

    独立包是筛选过的发布子集（数量随发货决策增长，不写死在代码里）。新增模块
    不会因为源里有了就自动进发布面——那属于发布决策，由 ``PUBLISH_EXTRA``
    显式登记，不由同步脚本代劳。
    """
    return sorted(p.name for p in app.glob("*.py")
                  if p.is_file() and (src / p.name).is_file())


#: 独立包根目录的说明文件（其中声明的 .py / .exe / DLL 数量由本脚本维护）。
README_NAME = "使用说明.txt"
_PY_COUNT_RE = re.compile(r"(BridgeStudio 核心程序（)(\d+)( 个 \.py）)")
_EXE_COUNT_RE = re.compile(
    r"(FEM-Eigen 求解器（)(\d+)( 个 \.exe \+ )(?:(\d+) 个)?运行 DLL(）)")
_VERIFIED_RE = re.compile(r"(^- )(\d+)( 个核心模块全部导入成功；)", re.MULTILINE)


def readme_declared_counts(
        path: Path) -> tuple[int | None, int | None, int | None, int | None]:
    """读取说明中的 (前端 .py 数, 求解器 .exe 数, 运行 DLL 数, 导入自检数)。

    任一字段缺失返回 None，不猜测、不静默补默认值。兼容旧说明中尚未写
    DLL 数量的 ``+ 运行 DLL`` 模板；刷新时会自动补成明确数字。
    """
    if not path.is_file():
        return (None, None, None, None)
    text = path.read_bytes().decode("utf-8")
    out: list[int | None] = []
    for pat in (_PY_COUNT_RE, _EXE_COUNT_RE, _VERIFIED_RE):
        m = pat.search(text)
        if pat is _EXE_COUNT_RE:
            out.append(int(m.group(2)) if m else None)
            out.append(int(m.group(4)) if m and m.group(4) else None)
        else:
            out.append(int(m.group(2)) if m else None)
    return (out[0], out[1], out[2], out[3])


def refresh_readme(path: Path, n_py: int, n_exe: int, n_dll: int,
                   n_import: int) -> bool:
    """把 `使用说明.txt` 的四类面量刷新为实际发货值。

    只替换数字本身，其余文字逐位不变；返回是否有改动。四处模式不全时抛
    ValueError，避免把说明改写坏。``n_import`` 是导入自检覆盖的模块数；
    ``n_dll`` 是 solver/build 下随包分发、用于 exe 启动的 DLL 总数。
    （不含界面/启动脚本），与 ``n_py`` 语义不同，不可混用。
    """
    if not path.is_file():
        return False
    text = path.read_bytes().decode("utf-8")
    updated = text
    for pat, value in ((_PY_COUNT_RE, n_py), (_VERIFIED_RE, n_import)):
        if not pat.search(updated):
            raise ValueError(f"{path.name} 缺少文件数声明：{pat.pattern}")
        updated = pat.sub(lambda m, v=int(value): f"{m.group(1)}{v}{m.group(3)}",
                          updated, count=1)
    if not _EXE_COUNT_RE.search(updated):
        raise ValueError(f"{path.name} 缺少文件数声明：{_EXE_COUNT_RE.pattern}")
    updated = _EXE_COUNT_RE.sub(
        lambda m: f"{m.group(1)}{int(n_exe)}{m.group(3)}{int(n_dll)} 个运行 DLL{m.group(5)}",
        updated, count=1)
    if updated == text:
        return False
    path.write_bytes(updated.encode("utf-8"))
    return True


def check_readme(path: Path, n_py: int, n_exe: int, n_dll: int,
                 n_import: int) -> tuple[bool, str]:
    """校验说明文件数与实际发货面量一致，返回 (ok, 描述)。"""
    declared = readme_declared_counts(path)
    want = (n_py, n_exe, n_dll, n_import)
    ok = declared == want
    return ok, f"声明={declared}，实际={want}"


def discover_orphans(src: Path, app: Path) -> list[str]:
    """App 有、源已无的 .py（改名/删除后的残留）。只报不删。"""
    return sorted(p.name for p in app.glob("*.py")
                  if p.is_file() and not (src / p.name).is_file())


def discover_targets(src: Path, app: Path, seeds: tuple[str, ...] = SEEDS,
                     scope: str = "full") -> list[str]:
    """同步/校验范围。

    * ``full``：发货子集全量 + 发布决策显式新增（``PUBLISH_EXTRA``）+ 闭包中
      独立包缺失的依赖；
    * ``core``：seeds + 闭包中独立包缺失的依赖。

    两种口径都包含「缺失依赖」——闭包里独立包没有的模块一旦被发货模块
    导入，运行到那条分支就是 ``ModuleNotFoundError``，属于必须补的洞。
    """
    if scope not in SCOPES:
        raise ValueError(f"未知作用域：{scope}（可选 {', '.join(SCOPES)}）")
    targets: set[str] = set()
    if scope == "full":
        targets.update(discover_shipped(src, app))
        targets.update(f for f in PUBLISH_EXTRA if (src / f).is_file())
    targets.update(s for s in seeds if (src / s).is_file())
    closure_seeds = (*seeds, *PUBLISH_EXTRA) if scope == "full" else seeds
    targets.update(f for f in discover_required(src, closure_seeds)
                   if not (app / f).is_file())
    return sorted(targets)


def _exe_literals(path: Path) -> set[str]:
    """模块里出现过的 ``*.exe`` 字符串面量（只看裸文件名，不含路径分隔符）。"""
    try:
        tree = ast.parse(path.read_text(encoding="utf-8"))
    except (SyntaxError, UnicodeDecodeError, OSError):
        return set()
    out: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Constant) and isinstance(node.value, str):
            v = node.value
            if v.lower().endswith(".exe") and "/" not in v and "\\" not in v:
                out.add(v)
    return out


def discover_solver_targets(src: Path, app: Path, solver_build: Path) -> list[str]:
    """求解器同步范围 = 发货模块引用到的 exe ∪ 独立包已带的 exe。

    前半靠发现：前端调哪个求解器就同步哪个，不维护第二份清单；后半是
    「已发货的也保持新」——旧构建留在包里同样是版本漂移。
    """
    names: set[str] = set()
    for name in discover_shipped(src, app):
        names |= _exe_literals(src / name)
    names = {n for n in names if (solver_build / n).is_file()}
    app_solver = app.parent.joinpath(*SOLVER_PARTS)
    if app_solver.is_dir():
        names |= {p.name for p in app_solver.glob("*.exe") if p.is_file()}
    return sorted(names)


def _pe_import_dlls(path: Path) -> list[str]:
    """读取 Windows PE 标准导入表，返回直接依赖的 DLL 文件名。

    不依赖 ``objdump`` 或 ``pefile``：便携包在普通 Windows 机器上也能校验
    自己的依赖闭包。仅解析 PE32/PE32+ 的 Import Directory；解析失败显式抛
    ``ValueError``，不能把损坏 exe 当成“无依赖”。
    """
    data = path.read_bytes()
    if len(data) < 0x40 or data[:2] != b"MZ":
        raise ValueError(f"不是有效 PE 文件：{path}")
    pe = struct.unpack_from("<I", data, 0x3C)[0]
    if pe + 24 > len(data) or data[pe:pe + 4] != b"PE\0\0":
        raise ValueError(f"缺少 PE 签名：{path}")
    _machine, nsec, _ts, _sym, _nsym, opt_size, _chars = struct.unpack_from(
        "<HHIIIHH", data, pe + 4)
    opt = pe + 24
    if opt + opt_size > len(data) or opt_size < 2:
        raise ValueError(f"PE 可选头越界：{path}")
    magic = struct.unpack_from("<H", data, opt)[0]
    if magic == 0x20B:
        dd = opt + 112
    elif magic == 0x10B:
        dd = opt + 96
    else:
        raise ValueError(f"未知 PE 魔数 0x{magic:x}：{path}")
    if dd + 16 > opt + opt_size:
        raise ValueError(f"PE 数据目录越界：{path}")
    imp_rva, _imp_size = struct.unpack_from("<II", data, dd + 8)
    if imp_rva == 0:
        return []

    sections: list[tuple[int, int, int]] = []
    sec = opt + opt_size
    for i in range(nsec):
        off = sec + i * 40
        if off + 40 > len(data):
            raise ValueError(f"PE 节表越界：{path}")
        vsize, vaddr, raw_size, raw_off = struct.unpack_from("<IIII", data, off + 8)
        sections.append((vaddr, max(vsize, raw_size), raw_off))

    def rva_to_off(rva: int) -> int | None:
        for vaddr, size, raw_off in sections:
            if vaddr <= rva < vaddr + size:
                pos = raw_off + (rva - vaddr)
                return pos if pos < len(data) else None
        return None

    imp_off = rva_to_off(imp_rva)
    if imp_off is None:
        raise ValueError(f"PE 导入目录不在任何节内：{path}")
    out: list[str] = []
    for _ in range(65536):
        if imp_off + 20 > len(data):
            raise ValueError(f"PE 导入描述符越界：{path}")
        orig, ts, fwd, name_rva, first = struct.unpack_from("<IIIII", data, imp_off)
        if not any((orig, ts, fwd, name_rva, first)):
            break
        name_off = rva_to_off(name_rva)
        if name_off is None:
            raise ValueError(f"PE DLL 名称 RVA 无效：{path}")
        end = data.find(b"\0", name_off)
        if end < 0:
            raise ValueError(f"PE DLL 名称未终止：{path}")
        name = data[name_off:end].decode("ascii", errors="strict")
        if name and name not in out:
            out.append(name)
        imp_off += 20
    else:
        raise ValueError(f"PE 导入描述符数量异常：{path}")
    return out


def _is_windows_system_path(path: Path) -> bool:
    """判断 DLL 是否来自 Windows 自带目录；系统库不随应用复制。"""
    windir = os.environ.get("WINDIR") or os.environ.get("SystemRoot")
    if not windir:
        return False
    try:
        path.resolve().relative_to(Path(windir).resolve())
        return True
    except (OSError, ValueError):
        return False


def _dll_search_dirs(solver_build: Path,
                     extra: Sequence[Path] = ()) -> list[Path]:
    """DLL 查找目录：显式参数 > FEM_DLL_DIRS > 构建编译器 bin > PATH。"""
    raw: list[Path] = [Path(x).expanduser() for x in extra]
    raw.extend(Path(x).expanduser() for x in
               os.environ.get("FEM_DLL_DIRS", "").split(os.pathsep) if x)
    cache = solver_build / "CMakeCache.txt"
    if cache.is_file():
        try:
            for line in cache.read_text(encoding="utf-8", errors="ignore").splitlines():
                if line.startswith("CMAKE_CXX_COMPILER:"):
                    compiler = line.split("=", 1)[1].strip()
                    if compiler:
                        raw.append(Path(compiler).parent)
                    break
        except OSError:
            pass
    raw.extend(Path(x) for x in os.environ.get("PATH", "").split(os.pathsep) if x)
    out: list[Path] = []
    seen: set[str] = set()
    for root in raw:
        if root.is_file():
            root = root.parent
        if not root.is_dir():
            continue
        key = os.path.normcase(str(root.resolve()))
        if key not in seen:
            seen.add(key)
            out.append(root)
    return out


def discover_runtime_dll_closure(
        executables: Sequence[Path], search_dirs: Sequence[Path], *,
        fallback_dirs: Sequence[Path] = (),
        imports_of: Callable[[Path], list[str]] | None = None,
) -> tuple[list[tuple[str, Path]], list[str]]:
    """递归遍历 PE 导入表，返回 (随包 DLL 源文件, 未解析依赖名)。

    查找优先级为当前 exe/DLL 所在目录、显式目录与 PATH，最后才是已经打包
    的 fallback 目录。因此开发机可发现工具链 DLL 更新，目标机只做 ``--check``
    时即使没有 MSYS2 也能凭包内闭包完成校验。Windows 目录内的系统 DLL 不
    复制、不递归。
    """
    read_imports = imports_of or _pe_import_dlls
    found: dict[str, Path] = {}
    missing: set[str] = set()
    queue: list[tuple[Path, Path]] = [(p, p.parent) for p in executables]
    visited_exe: set[str] = set()
    while queue:
        current, near_dir = queue.pop(0)
        key = os.path.normcase(str(current.resolve()))
        if key in visited_exe:
            continue
        visited_exe.add(key)
        for dep in read_imports(current):
            # Windows API-set 契约由操作系统解析，不能把开发机缓存里的副本打包。
            if dep.lower().startswith(("api-ms-win-", "ext-ms-win-")):
                continue
            resolved: Path | None = None
            for root in (near_dir, *search_dirs, *fallback_dirs):
                cand = root / dep
                if cand.is_file():
                    resolved = cand
                    break
                if root.is_dir():
                    low = dep.lower()
                    hit = next((p for p in root.iterdir()
                                if p.is_file() and p.name.lower() == low), None)
                    if hit is not None:
                        resolved = hit
                        break
            if resolved is None:
                missing.add(dep)
                continue
            if _is_windows_system_path(resolved):
                continue
            lname = dep.lower()
            if lname in found:
                continue
            found[lname] = resolved
            queue.append((resolved, resolved.parent))
    pairs = [(p.name, p) for _k, p in sorted(found.items())]
    return pairs, sorted(missing, key=str.lower)


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def build_plan(src: Path, app: Path, *, scope: str = "full",
               solver_build: Path | None = None,
               app_solver: Path | None = None,
               with_solver: bool = True,
               dll_search_dirs: Sequence[Path] = (),
               _imports_of: Callable[[Path], list[str]] | None = None) -> dict:
    """把同步范围整理为前端、exe、运行 DLL 三条通道 + 孤儿文件。"""
    pys = discover_targets(src, app, scope=scope)
    plan: dict = {
        "py": [(n, shim_impl_path(src, n), app / n) for n in pys],
        "exe": [],
        "dll": [],
        "dll_missing": [],
        "orphans": discover_orphans(src, app),
        "scope": scope,
        "solver_build": None,
    }
    if with_solver and solver_build is not None:
        dst_dir = app_solver if app_solver is not None else app.parent.joinpath(*SOLVER_PARTS)
        plan["solver_build"] = str(solver_build)
        plan["exe"] = [(n, solver_build / n, dst_dir / n)
                       for n in discover_solver_targets(src, app, solver_build)]
        exes = [src_path for _n, src_path, _d in plan["exe"] if src_path.is_file()]
        roots = _dll_search_dirs(solver_build, dll_search_dirs)
        # B-5 C ABI 共享库由 Python ctypes 加载（无 exe 导入它），
        # 作为发布决策显式纳入 DLL 闭包根，随包分发并校验其依赖。
        c_abi = solver_build / "fem_eigen_c.dll"
        pe_roots = [*exes, *([c_abi] if c_abi.is_file() else [])]
        dll_sources, missing = discover_runtime_dll_closure(
            pe_roots, roots, fallback_dirs=(dst_dir,), imports_of=_imports_of)
        if (c_abi.is_file()
                and c_abi.name.lower() not in {n.lower() for n, _p in dll_sources}):
            dll_sources.append((c_abi.name, c_abi))
        # 已打包但当前 exe 不再引用的 DLL 不自动删除；保留在包里不比强删安全。
        names = {n.lower() for n, _p in dll_sources}
        if dst_dir.is_dir():
            for p in dst_dir.glob("*.dll"):
                if p.is_file() and p.name.lower() not in names:
                    dll_sources.append((p.name, p))
                    names.add(p.name.lower())
        plan["dll"] = [(n, source, dst_dir / n) for n, source in sorted(
            dll_sources, key=lambda item: item[0].lower())]
        plan["dll_missing"] = missing
    return plan


def _triage(pairs: list[tuple[str, Path, Path]]) -> dict:
    same, todo, no_source = [], [], []
    for name, s, d in pairs:
        if not s.is_file():
            no_source.append(name)
        elif d.is_file() and s.read_bytes() == d.read_bytes():
            same.append(name)
        else:
            todo.append(name)
    return {"same": same, "todo": todo, "no_source": no_source}


def check_plan(plan: dict) -> tuple[bool, dict]:
    """只读校验：按通道给出缺失 / 不一致 / 源缺失。"""
    res = {}
    for key in ("py", "exe", "dll"):
        if key not in plan:
            res[key] = {"n": 0, "same": [], "no_source": [],
                        "missing": [], "mismatch": []}
            continue
        state = _triage(plan[key])
        pairs = plan[key]
        res[key] = {
            "n": len(pairs),
            "same": state["same"],
            "no_source": state["no_source"],
            "missing": [n for n, s, d in pairs if s.is_file() and not d.is_file()],
            "mismatch": [n for n, s, d in pairs
                         if s.is_file() and d.is_file()
                         and s.read_bytes() != d.read_bytes()],
        }
    ok = (not any(res[k]["missing"] or res[k]["mismatch"] for k in res)
          and not plan.get("dll_missing"))
    res["dll_missing"] = list(plan.get("dll_missing") or [])
    return ok, res


def check(src: Path, app: Path, files: list[str] | None = None
          ) -> tuple[bool, list[str], list[str]]:
    """只读校验前端通道：(是否全一致, 缺失文件, 不一致文件)。"""
    files = files if files is not None else discover_targets(src, app)
    ok, res = check_plan({"py": [(f, shim_impl_path(src, f), app / f) for f in files],
                          "exe": [], "dll": [], "dll_missing": [], "orphans": []})
    return ok, res["py"]["missing"], res["py"]["mismatch"]


def sync_plan(plan: dict, backup_root: Path | None = None,
              dry_run: bool = False, app: Path | None = None) -> dict:
    """备份将被覆盖的文件，然后逐字节同步并复核。"""
    app = app if app is not None else (plan["py"][0][2].parent if plan["py"] else Path("."))
    result: dict = {"py": {}, "exe": {}, "dll": {},
                    "backup_dir": None, "scope": plan.get("scope")}
    for key in ("py", "exe", "dll"):
        state = _triage(plan[key])
        result[key] = {k: state[k] for k in ("same", "todo", "no_source")}
        result[key]["verified"] = []
        result[key]["failed"] = []
    todo_any = (result["py"]["todo"] or result["exe"]["todo"]
                or result["dll"]["todo"])
    if dry_run or not todo_any:
        return result

    stamp = time.strftime("%Y%m%d_%H%M%S") + f"_{time.time_ns() % 1_000_000:06d}"
    backup = (backup_root if backup_root is not None else app.parent / ".sync_backup") / stamp
    backup.mkdir(parents=True, exist_ok=True)
    result["backup_dir"] = str(backup)

    for key, sub in (("py", backup), ("exe", backup / "solver-build"),
                     ("dll", backup / "solver-build")):
        for name, _s, dst in plan[key]:
            if name in result[key]["todo"] and dst.is_file():
                sub.mkdir(parents=True, exist_ok=True)
                shutil.copy2(dst, sub / name)
    for key in ("py", "exe", "dll"):
        for name, src_path, dst in plan[key]:
            if name in result[key]["todo"]:
                dst.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(src_path, dst)

    for key in ("py", "exe", "dll"):
        for name, src_path, dst in plan[key]:
            if not src_path.is_file():
                continue
            if dst.is_file() and src_path.read_bytes() == dst.read_bytes():
                result[key]["verified"].append(name)
            else:
                result[key]["failed"].append(name)
    return result


def sync(src: Path, app: Path, files: list[str] | None = None,
         backup_root: Path | None = None, dry_run: bool = False) -> dict:
    """前端通道同步（兼容旧接口）：返回含 todo/same/verified/failed 的 dict。"""
    files = files if files is not None else discover_targets(src, app)
    res = sync_plan({"py": [(f, src / f, app / f) for f in files],
                     "exe": [], "dll": [], "dll_missing": [], "orphans": []},
                    backup_root=backup_root, dry_run=dry_run, app=app)
    out = dict(res["py"])
    out["files"] = files
    out["backup_dir"] = res["backup_dir"]
    return out


def _report_check(res: dict, plan: dict) -> None:
    for key, label in (("py", "前端"), ("exe", "求解器"), ("dll", "运行 DLL")):
        r = res[key]
        for name in r["missing"]:
            print(f"  MISS  {label}缺失：{name}")
        for name in r["mismatch"]:
            pairs = {n: (s, d) for n, s, d in plan[key]}
            s, d = pairs[name]
            print(f"  DIFF  {label}不一致：{name}  src={sha256(s)[:12]}"
                  f"  app={sha256(d)[:12]}")
    for name in res.get("dll_missing") or []:
        print(f"  MISS  运行 DLL 依赖未解析：{name}")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="BridgeStudio-App 独立包同步")
    ap.add_argument("--check", action="store_true", help="只校验，不修改文件")
    ap.add_argument("--dry-run", action="store_true", help="预览将同步哪些文件")
    ap.add_argument("--scope", choices=SCOPES, default="full",
                    help="同步作用域：full=发货子集+发布决策新增（默认），core=核心文件")
    ap.add_argument("--no-solver", action="store_true", help="不同步求解器 exe")
    ap.add_argument("--app-dir", type=Path, default=None,
                    help="独立包 app 目录（覆盖环境变量与默认路径）")
    ap.add_argument("--solver-build", type=Path, default=None,
                    help="FEM-Eigen 构建目录（求解器 exe 来源）")
    ap.add_argument("--dll-search-dir", action="append", type=Path, default=[],
                    help="额外 DLL 查找目录（可重复；默认再查 FEM_DLL_DIRS 与 PATH）")
    ap.add_argument("--backup-dir", type=Path, default=None,
                    help="备份根目录（默认独立包同级 .sync_backup）")
    args = ap.parse_args(argv)

    src = ROOT
    app = args.app_dir if args.app_dir is not None else default_app_dir()
    solver_build = args.solver_build if args.solver_build is not None else default_solver_dir()
    if not src.is_dir():
        print(f"FAIL  源目录不存在：{src}")
        return 2

    plan = build_plan(src, app, scope=args.scope, solver_build=solver_build,
                      with_solver=not args.no_solver,
                      dll_search_dirs=args.dll_search_dir)
    n_shipped = len(discover_shipped(src, app)) if app.is_dir() else 0
    print(f"源目录：{src}")
    print(f"独立包：{app}")
    print(f"作用域：{args.scope}（发货子集 {n_shipped} 个 .py）"
          if args.scope == "full" else f"作用域：{args.scope}")
    print(f"同步范围：前端 {len(plan['py'])} 个"
          + (f"，求解器 {len(plan['exe'])} 个，运行 DLL {len(plan['dll'])} 个"
             f"（源 {solver_build}）"
             if plan["exe"] else "，求解器不参与"))
    if plan["orphans"]:
        print(f"  注意  独立包有 {len(plan['orphans'])} 个源里已不存在的 .py"
              f"（不自动删除）：{', '.join(plan['orphans'])}")

    if not app.is_dir():
        if args.check:
            print("SKIP  独立包目录不存在，校验跳过（不判 FAIL）")
            return 0
        print(f"FAIL  独立包目录不存在，无法同步：{app}")
        return 2
    if plan["exe"] and not solver_build.is_dir():
        print(f"FAIL  求解器构建目录不存在：{solver_build}（用 --no-solver 跳过）")
        return 2
    if plan.get("dll_missing"):
        print("FAIL  求解器运行 DLL 闭包不完整，未执行同步："
              + ", ".join(plan["dll_missing"]))
        print("      请用 --dll-search-dir 或 FEM_DLL_DIRS 指明工具链 bin 目录")
        return 2

    py_live = list(app.glob("*.py"))
    n_py_live = len(py_live)
    n_import_live = sum(1 for p in py_live if p.stem not in IMPORT_SKIP)
    solver_live = app.parent / Path(*SOLVER_PARTS)
    n_exe_live = len(list(solver_live.glob("*.exe"))) if solver_live.is_dir() else 0
    n_dll_live = len(list(solver_live.glob("*.dll"))) if solver_live.is_dir() else 0
    readme = app.parent / README_NAME

    if args.check:
        ok, res = check_plan(plan)
        _report_check(res, plan)
        r_ok, r_detail = check_readme(
            readme, n_py_live, n_exe_live, n_dll_live, n_import_live)
        if not r_ok:
            print(f"  FAIL  使用说明文件数口径：{r_detail}")
            ok = False
        n_all = res["py"]["n"] + res["exe"]["n"] + res["dll"]["n"]
        n_bad = (sum(len(res[k]["missing"]) + len(res[k]["mismatch"])
                     for k in ("py", "exe", "dll"))
                 + len(res.get("dll_missing") or []))
        print(f"{'PASS' if ok else 'FAIL'}  独立包校验："
              f"{n_all - n_bad}/{n_all} 一致"
              f"（前端 {res['py']['n'] - len(res['py']['missing']) - len(res['py']['mismatch'])}"
              f"/{res['py']['n']}"
              + (f"，求解器 {res['exe']['n'] - len(res['exe']['missing']) - len(res['exe']['mismatch'])}"
                 f"/{res['exe']['n']}" if res["exe"]["n"] else "")
              + (f"，DLL {res['dll']['n'] - len(res['dll']['missing']) - len(res['dll']['mismatch'])}"
                 f"/{res['dll']['n']}" if res["dll"]["n"] else "") + "）")
        return 0 if ok else 1

    result = sync_plan(plan, backup_root=args.backup_dir, dry_run=args.dry_run, app=app)
    prefix = "预览" if args.dry_run else "同步"
    for key, label in (("py", "前端"), ("exe", "求解器"), ("dll", "运行 DLL")):
        r = result[key]
        print(f"{prefix}清单[{label}]：{len(r['todo'])} 个待同步，"
              f"{len(r['same'])} 个已一致，{len(r['no_source'])} 个源缺失跳过")
        for name in r["todo"]:
            print(f"  -> {name}")
    if args.dry_run:
        return 0
    if result["backup_dir"]:
        print(f"备份：{result['backup_dir']}（原文件，前端在前、求解器在 solver-build/）")
    failed = (result["py"]["failed"] + result["exe"]["failed"]
              + result["dll"]["failed"])
    if failed:
        for name in failed:
            print(f"  FAIL  复核未通过：{name}")
        return 1
    n_py = len(result["py"]["verified"])
    n_exe = len(result["exe"]["verified"])
    n_dll = len(result["dll"]["verified"])
    print(f"PASS  逐字节复核：前端 {n_py}/{len(plan['py'])}"
          + (f"，求解器 {n_exe}/{len(plan['exe'])}" if plan["exe"] else "")
          + (f"，运行 DLL {n_dll}/{len(plan['dll'])}" if plan["dll"] else "")
          + " 逐字节一致")
    # 同步可能新增发货模块，必须在同步后重新统计实际发货面量，
    # 否则说明口径会把新模块少算一次并在随后的 --check 中漂移。
    py_live = list(app.glob("*.py"))
    n_py_live = len(py_live)
    n_import_live = sum(1 for p in py_live if p.stem not in IMPORT_SKIP)
    solver_live = app.parent / Path(*SOLVER_PARTS)
    n_exe_live = len(list(solver_live.glob("*.exe"))) if solver_live.is_dir() else 0
    n_dll_live = len(list(solver_live.glob("*.dll"))) if solver_live.is_dir() else 0
    changed = refresh_readme(
        readme, n_py_live, n_exe_live, n_dll_live, n_import_live)
    print(f"{'PASS  刷新' if changed else 'PASS  核对'}使用说明文件数口径："
          f"{n_py_live} 个 .py，{n_exe_live} 个 .exe，"
          f"{n_dll_live} 个运行 DLL，{n_import_live} 个导入模块")
    return 0


if __name__ == "__main__":
    sys.exit(main())
