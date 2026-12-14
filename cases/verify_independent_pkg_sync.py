"""独立包同步脚本守卫：临时目录闭环 + 实机只读校验（无 App 则 SKIP）。

不修改真实独立包；所有备份/覆盖/负例都在 tempfile 里做。证明七件事：

  1. 依赖发现能从种子递归找到闭包；``full`` 口径 = 发货子集 + 缺失依赖，
     ``core`` 口径 = 种子 + 缺失依赖（两者在「App 有未被引用的发货模块」时
     必须不同，否则 full 就等于白设）；
  2. 求解器范围靠 ``*.exe`` 面量发现，源里没构建的不进清单；已发货的 exe
     也纳入（旧构建同样算漂移）；
  3. 同步前备份的是**将被覆盖的原文件**，逐字节复核通过，前端与求解器备
     份分目录；
  4. check 是只读的，篡改副本会被判 FAIL，再同步可恢复；dry-run 不落盘；
  5. 实机：**整包发货子集**逐字节一致（不只是核心几个文件）+ 求解器计划
     一致——2026-12-14 之前的默认口径只查 11 个文件，19 个发货模块静默停在
     12-03 的版本，前端算术与主仓不同而守卫照绿；
  6. 实机：内嵌 runtime 能把全部发货模块导入，且各族 ``.dat`` 与主仓**逐字
     节同哈希**（证明 pydantic/解释器差异没有改变输出）；
  7. 实机：用独立包自带求解器跑三族端到端，指标与主仓完全一致（证明包能算，
     不只是能导入）。
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))

from sync_independent_pkg import (  # noqa: E402
    SEEDS, build_plan, check, check_plan, discover_required, discover_solver_targets,
    discover_targets, sha256, sync, sync_plan,
)

PASS: list[tuple[str, bool, str]] = []


def check_it(name: str, ok: bool, detail: str = "") -> None:
    PASS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name:<44} {detail}")


def skip(name: str, why: str) -> None:
    print(f"  SKIP  {name:<44} {why}")


def write(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8", newline="\n")


def group_discovery(src: Path, app: Path) -> None:
    print("\n[1] 依赖发现与作用域")
    write(src / "a.py", "import b\n")
    write(src / "b.py", "VALUE = 2\n")
    write(src / "c.py", "VALUE = 3\n")          # 未被引用，不应进闭包
    write(src / "d.py", "VALUE = 4\n")          # 独立包有、但没人引用
    write(src / "third.py", "import numpy as np\n")  # 第三方，不应进闭包

    closure = discover_required(src, ("a.py",))
    check_it("递归发现闭包含种子与项目内依赖",
             "a.py" in closure and "b.py" in closure,
             ", ".join(closure))
    check_it("未引用模块不进闭包", "c.py" not in closure)
    check_it("第三方 import 不进闭包", "third.py" not in closure)

    write(app / "a.py", "VALUE = 0\n")          # 核心存在但旧
    write(app / "d.py", "VALUE = 0\n")          # 已发货、没被引用
    core = discover_targets(src, app, ("a.py",), scope="core")
    full = discover_targets(src, app, ("a.py",))
    check_it("core 口径 = 种子 + 缺失依赖", set(core) == {"a.py", "b.py"},
             ", ".join(core))
    check_it("full 口径 = 发货子集 + 缺失依赖",
             set(full) == {"a.py", "b.py", "d.py"}, ", ".join(full))
    check_it("口径非法时报错",
             _raises(lambda: discover_targets(src, app, ("a.py",), scope="bogus")))


def group_solver() -> None:
    print("\n[2] 求解器范围发现（面量 → 构建目录）")
    with tempfile.TemporaryDirectory(prefix="bs_sync_solver_") as tmp:
        base = Path(tmp)
        src, app = base / "src", base / "approot" / "app"
        sb = base / "build"
        for d in (src, app, sb):
            d.mkdir(parents=True)
        write(src / "m.py", 'EXE = "x.exe"\nNOTBUILT = "y.exe"\n')
        write(app / "m.py", 'EXE = "x.exe"\n')
        (sb / "x.exe").write_bytes(b"new build")
        app_solver = app.parent / "solver" / "build"
        app_solver.mkdir(parents=True)
        (app_solver / "x.exe").write_bytes(b"old build")
        (app_solver / "z.exe").write_bytes(b"legacy only")

        names = discover_solver_targets(src, app, sb)
        check_it("只取源里真有构建的 exe", "y.exe" not in names, ", ".join(names))
        check_it("发货面量 + 已发货 exe 合并",
                 set(names) == {"x.exe", "z.exe"}, ", ".join(names))

        plan = build_plan(src, app, solver_build=sb, app_solver=app_solver)
        ok, res = check_plan(plan)
        check_it("求解器漂移被判不一致",
                 not ok and res["exe"]["mismatch"] == ["x.exe"],
                 f"mismatch={res['exe']['mismatch']}")
        check_it("源里没构建的已发货 exe 只报源缺失",
                 res["exe"]["no_source"] == ["z.exe"] and res["exe"]["missing"] == [],
                 f"no_source={res['exe']['no_source']}")
        out = sync_plan(plan, backup_root=base / "bak", app=app)
        check_it("求解器同步逐字节复核通过",
                 not out["exe"]["failed"] and out["exe"]["verified"] == ["x.exe"],
                 f"verified={out['exe']['verified']}")
        check_it("求解器旧构建备份到 solver-build/",
                 (Path(out["backup_dir"]) / "solver-build" / "x.exe").read_bytes()
                 == b"old build", str(out["backup_dir"]))


def group_sync(src: Path, app: Path, backup_root: Path) -> None:
    print("\n[3] 备份 / 同步 / 逐字节复核")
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
    print("\n[4] 负例：篡改 / dry-run / 只读")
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


# ---------------------------------------------------------------------------
# 实机（只读；无独立包/运行时/求解器时 SKIP，不判 FAIL）
# ---------------------------------------------------------------------------

def live_app() -> Path:
    return ROOT.parent / "BridgeStudio-App" / "app"


def _runtime_python(app: Path) -> Path | None:
    p = app.parent / "runtime" / "python.exe"
    return p if p.is_file() else None


def _env(app: Path) -> dict:
    env = os.environ.copy()
    rt = app.parent / "runtime"
    env["PYTHONPATH"] = os.pathsep.join(
        [str(rt / "Lib" / "site-packages"), str(rt / "Lib"), str(app)])
    env["MPLBACKEND"] = "Agg"
    env["FEM_EIGEN_DIR"] = str(app.parent / "solver")
    env["PYTHONIOENCODING"] = "utf-8"
    return env


def _run(python: Path, cwd: Path, code: str, env: dict,
         timeout: int = 600) -> tuple[int, str]:
    r = subprocess.run([str(python), "-c", code], cwd=str(cwd), env=env,
                       capture_output=True, text=True, encoding="utf-8",
                       errors="replace", timeout=timeout)
    return r.returncode, (r.stdout or "") + (r.stderr or "")


def group_live_parity(src: Path, app: Path) -> None:
    print("\n[5] 实机：整包发货子集 + 求解器计划（只读）")
    # 求解器来源写死为仓库旁的 FEM-Eigen/build：这条判据问的是「包里发的
    # exe 是不是这一版内核的构建」，跟着 FEM_EIGEN_DIR 走会被环境变量带偏。
    solver_build = ROOT.parent / "FEM-Eigen" / "build"
    plan = build_plan(src, app, solver_build=solver_build)
    n_py = len(plan["py"])
    if plan["orphans"]:
        check_it("独立包无源里已不存在的 .py", False, ", ".join(plan["orphans"]))
    else:
        check_it("独立包无源里已不存在的 .py", True)
    ok, res = check_plan(plan)
    check_it(f"发货子集 {n_py} 个 .py 逐字节一致", ok,
             "" if ok else
             f"missing={len(res['py']['missing'])}, diff={len(res['py']['mismatch'])}"
             f" 首个: {(res['py']['missing'] + res['py']['mismatch'])[:1]}")
    if plan["exe"]:
        check_it(f"求解器 {len(plan['exe'])} 个 exe 逐字节一致",
                 not res["exe"]["missing"] and not res["exe"]["mismatch"],
                 "" if not (res["exe"]["missing"] or res["exe"]["mismatch"]) else
                 f"missing={res['exe']['missing']}, diff={res['exe']['mismatch']}")
    else:
        skip("求解器逐字节一致", "未找到 FEM-Eigen/build")

    for name in SEEDS:
        d = app / name
        ok1 = d.is_file() and (src / name).read_bytes() == d.read_bytes()
        check_it(f"核心 {name} 逐字节一致", ok1, "" if ok1 else "缺失/不同")


DAT_CODE = r"""
import hashlib, json
from model_doc import ModelDoc
out = {}
for kind in ("cable_stayed", "suspension", "arch", "beam"):
    for dim in ("3d", "2d"):
        try:
            out[f"{kind}/{dim}"] = hashlib.sha256(
                ModelDoc(kind, {}, dimension=dim).to_dat().encode()).hexdigest()[:16]
        except Exception as exc:                      # 不支持该格就记下来
            out[f"{kind}/{dim}"] = type(exc).__name__
print("JSON " + json.dumps(out, sort_keys=True))
"""

IMPORT_CODE = r"""
import importlib, json, pathlib
skip = {"app", "ui_workbench", "ui_discrete", "set_key", "run_app"}
names = sorted(p.stem for p in pathlib.Path("app").glob("*.py") if p.stem not in skip)
bad = []
for m in names:
    try:
        importlib.import_module(m)
    except Exception as exc:
        bad.append(m + ":" + type(exc).__name__)
print("JSON " + json.dumps({"n": len(names), "bad": bad}))
"""

E2E_CODE = r"""
import hashlib, json, tempfile
from model_doc import ModelDoc
from solver_3d import capabilities, solve
out = {"caps": sorted(k for k, v in capabilities().items() if v)}
for kind in ("cable_stayed", "suspension", "arch_3d"):
    doc = ModelDoc(kind, {}, dimension="3d")
    with tempfile.TemporaryDirectory() as td:
        res = solve(doc.model, out_dir=td)
    out[kind] = {"dat": hashlib.sha256(res.dat_text.encode()).hexdigest()[:16],
                 "solver": res.solver,
                 "metrics": [[m.label, m.value, m.unit] for m in res.metrics()]}
print("JSON " + json.dumps(out, sort_keys=True, ensure_ascii=False))
"""

UI_CODE = r"""
import json
from streamlit.testing.v1 import AppTest
from model_doc import ModelDoc


def labels(at):
    return ([s.label for s in at.selectbox] + [r.label for r in at.radio]
            + [c.label for c in at.checkbox] + [n.label for n in at.number_input]
            + [t.label for t in at.text_input])


def probe(kind=None, params=None):
    at = AppTest.from_file("app/app.py", default_timeout=300)
    if kind is not None:
        at.session_state["doc"] = ModelDoc(kind, params or {}, dimension="3d")
    at.run()
    return at


out = {}
at = probe()
out["default"] = {"exc": [str(e.value)[:160] for e in at.exception],
                  "title": [t.value for t in at.title],
                  "n_selectbox": len(at.selectbox)}
cases = {"cable_single": ("cable_stayed", {}),
         "cable_dual": ("cable_stayed", {"cable_planes": 2}),
         "arch_dual": ("arch", {"cable_planes": 2})}
for tag, (kind, params) in cases.items():
    at = probe(kind, params)
    out[tag] = {"exc": [str(e.value)[:160] for e in at.exception],
                "labels": labels(at)}
print("JSON " + json.dumps(out, ensure_ascii=False))
"""


def group_live_ui(src: Path, app: Path) -> None:
    print("\n[8] 实机：界面脚本可渲染（AppTest，独立包 runtime）")
    py = _runtime_python(app)
    if py is None:
        skip("界面渲染", "未找到 runtime/python.exe")
        return
    data = _json_of(_run(py, app.parent, UI_CODE, _env(app))[1])
    if data is None:
        check_it("界面脚本可渲染", False, "AppTest 未返回结果")
        return
    d = data["default"]
    check_it("默认示例界面 0 异常且有标题",
             not d["exc"] and d["title"], f"exc={d['exc']}, title={d['title']}")
    check_it("默认示例下拉框 ≥3 个（框架确实渲染）", d["n_selectbox"] >= 3,
             f"n_selectbox={d['n_selectbox']}")

    single = data["cable_single"]
    hidden = [w for w in ("塔柱横梁道数", "塔柱横梁计自重")
              if any(w in x for x in single["labels"])]
    check_it("单索面时双索面控件整行隐藏", not single["exc"] and not hidden,
             f"exc={single['exc']}, 不该出现={hidden}")

    cb = data["cable_dual"]
    need = ["索面", "塔柱横梁道数", "塔柱横梁计自重", "横梁宽 (m)", "桥面板厚 (m)"]
    lack = [w for w in need if not any(w in x for x in cb["labels"])]
    check_it("斜拉桥双索面面板暴露横梁/桥面板控件", not cb["exc"] and not lack,
             f"exc={cb['exc']}, 缺={lack}")

    ar = data["arch_dual"]
    lack2 = [w for w in ("拱肋横撑", "横撑形式", "拱肋横撑宽 (m)")
             if not any(w in x for x in ar["labels"])]
    check_it("拱桥双索面面板暴露拱肋横撑控件", not ar["exc"] and not lack2,
             f"exc={ar['exc']}, 缺={lack2}")


def _json_of(text: str) -> dict | None:
    for line in reversed(text.splitlines()):
        if line.startswith("JSON "):
            try:
                return json.loads(line[5:])
            except ValueError:
                return None
    return None


def group_live_runtime(src: Path, app: Path) -> None:
    print("\n[6] 实机：内嵌 runtime 导入 + .dat 同哈希")
    py = _runtime_python(app)
    if py is None:
        skip("内嵌 runtime 导入", "未找到 runtime/python.exe")
        skip(".dat 与主仓同哈希", "未找到 runtime/python.exe")
        return
    code, out = _run(py, app.parent, IMPORT_CODE, _env(app))
    data = _json_of(out)
    check_it("内嵌 runtime 可导入全部发货模块",
             code == 0 and data is not None and not data["bad"],
             f"{data['n']} 个模块，失败={data['bad'][:3]}" if data else out[-200:])

    app_js = _json_of(_run(py, app.parent, DAT_CODE, _env(app))[1])
    src_env = os.environ.copy()
    src_env["PYTHONPATH"] = str(ROOT)
    src_env["MPLBACKEND"] = "Agg"
    src_js = _json_of(_run(Path(sys.executable), ROOT, DAT_CODE, src_env)[1])
    if app_js is None or src_js is None:
        check_it(".dat 与主仓同哈希", False, "两侧取样失败")
        return
    diff = sorted(k for k in set(app_js) | set(src_js) if app_js.get(k) != src_js.get(k))
    check_it(f"各族 .dat 与主仓同哈希（{len(src_js)} 格）", not diff,
             f"不一致={diff}" if diff else "cable/悬索/拱/梁 × 2D/3D")


def group_live_e2e(src: Path, app: Path) -> None:
    print("\n[7] 实机：端到端求解（独立包自带求解器）")
    py = _runtime_python(app)
    if py is None or not (app.parent / "solver" / "build").is_dir():
        skip("端到端求解与主仓一致", "runtime 或 solver 缺失")
        return
    app_js = _json_of(_run(py, app.parent, E2E_CODE, _env(app))[1])
    src_env = os.environ.copy()
    src_env["PYTHONPATH"] = str(ROOT)
    src_env["MPLBACKEND"] = "Agg"
    src_env["FEM_EIGEN_DIR"] = str(ROOT.parent / "FEM-Eigen")
    src_js = _json_of(_run(Path(sys.executable), ROOT, E2E_CODE, src_env)[1])
    if app_js is None or src_js is None:
        check_it("端到端求解与主仓一致", False, "两侧求解失败")
        return
    check_it("独立包内核能力集与主仓相同", app_js["caps"] == src_js["caps"],
             ", ".join(app_js["caps"]))
    bad = sorted(k for k in src_js if k != "caps" and app_js.get(k) != src_js[k])
    detail = "指标与 .dat 全部相同" if not bad else f"不一致={bad}"
    check_it("三族端到端指标与主仓一致", not bad, detail)


def _raises(fn) -> bool:
    try:
        fn()
    except Exception:
        return True
    return False


def main() -> int:
    print("=" * 74)
    print("  独立包同步脚本守卫 — 临时目录闭环 / 实机整包校验")
    print("=" * 74)
    with tempfile.TemporaryDirectory(prefix="bs_sync_guard_") as tmp:
        base = Path(tmp)
        src, app, backup = base / "src", base / "app", base / "backup"
        src.mkdir()
        app.mkdir()
        group_discovery(src, app)
        group_solver()
        group_sync(src, app, backup)
        group_negative(src, app, backup)

    live = live_app()
    if not live.is_dir():
        print("\n[5]-[8] 实机校验")
        skip("整包发货子集一致", "独立包目录不存在")
    else:
        group_live_parity(ROOT, live)
        group_live_runtime(ROOT, live)
        group_live_e2e(ROOT, live)
        group_live_ui(ROOT, live)

    n = len(PASS)
    bad = [p for p in PASS if not p[1]]
    print("=" * 74)
    print(f"  {n - len(bad)}/{n} 通过" + (f"  FAIL={len(bad)}" if bad else ""))
    print("=" * 74)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
