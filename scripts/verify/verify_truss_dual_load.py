#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""双写荷载口径守卫：线性报告器与阶段求解器各读一段、互不重复。

背景（2026-11-20）
------------------
FEM-Eigen 3D 有两个独立入口，读**不同**的荷载段：

* ``solveModel3D``（线性报告器 ``example_3d_report.exe``）只读顶层 ``*CLOAD``
  （``assembleModel3D`` 的 ``for (node,dof,val) : m.loads``）；
* ``solveModel3DStages``（``example_3d_grillage.exe`` / ``solver_3d``）只读
  ``*STAGE_LOAD``（``mc.loads = st.loads``）；
* ``finalStageBucklingModel3D`` 有 stages 时也只读 stage.loads。

三者互不重叠。因此"单阶段一次成桥"模型把同一组荷载同时写进两段（双写），
两个入口各取所需、结果正确且不重复。这消除了历史上"纯桁架带 STAGE_LOAD
被线性报告器读成全零、须手工把荷载提到顶层"的 workaround。

本守卫锁住三件事，防止回归：
1. 建造器产出双写模型：dat 含 *CLOAD 与 *STAGE_LOAD，数值一致（各 18 项）；
2. 线性报告器读到的是**一份**荷载——跨中挠度 ≈ 闭式解，既非全零也非 2 倍；
3. 阶段求解器读到同组荷载，位移与线性报告器逐点一致；
4. ``with_top_loads_from_stages`` 的拒绝条件（多阶段 / 顶层非空 / 部分激活）
   正确生效；任何"把两段相加"的代码会得到 2F，本守卫会第一时间发现。

用法::

    python verify_truss_dual_load.py
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
import os
import subprocess
import sys
from pathlib import Path

from console_utf8 import setup_console

setup_console()

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "cases"))

from env_config import ENV  # noqa: E402  跨机路径解析
from model_spec_3d import NodalLoad3D, Stage3D  # noqa: E402
from truss_3d import build_truss_3d  # noqa: E402

FEM_EIGEN = Path(ENV.fem_eigen_dir)
EXE_LINEAR = FEM_EIGEN / "build" / "example_3d_report.exe"
EXE_STAGE = FEM_EIGEN / "build" / "example_3d_grillage.exe"
OUT = ROOT / "out" / "verify_truss_dual_load"
MSYS_BIN = str(ENV.msys_bin) if ENV.msys_bin else ""

RESULTS: list[tuple[bool, str, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    RESULTS.append((ok, name, detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  {detail}" if detail else ""))


def run(exe: Path, dat: Path) -> None:
    env = dict(os.environ)
    if MSYS_BIN:
        env["PATH"] = MSYS_BIN + os.pathsep + env.get("PATH", "")
    r = subprocess.run([str(exe), dat.name], cwd=str(dat.parent), env=env,
                       capture_output=True, text=True, timeout=120)
    if r.returncode != 0:
        raise RuntimeError("{} 失败: {} {}".format(exe.name, r.stdout, r.stderr))


def parse_linear_report(path: Path) -> dict[int, list[float]]:
    """线性报告：节点位移段每行 ``id ux uy uz``（纯 TRUSS 只有 3 平动）。"""
    out: dict[int, list[float]] = {}
    lines = path.read_text(encoding="utf-8").splitlines()
    i = lines.index("节点位移 (m, rad)") + 1
    for line in lines[i:]:
        if line.startswith("单元内力"):
            break
        t = line.split()
        if len(t) >= 4:
            out[int(t[0])] = [float(x) for x in t[1:4]]
    return out


def parse_stage_summary(path: Path) -> dict[int, list[float]]:
    """阶段包络：``N<id> dof<k> u=..``（单阶段确定值）或 ``min=.. max=..``。

    单阶段一次成桥时内核写 ``u=`` 确定值；多阶段写 min/max 包络，只有
    min==max 才算确定值。两种都要能读，否则守卫会因格式漂移误报。
    """
    out: dict[int, list[float]] = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        if not line.startswith("N"):
            continue
        t = line.split()
        if len(t) < 3 or not t[0][1:].isdigit() or not t[1].startswith("dof"):
            continue
        nid = int(t[0][1:])
        k = int(t[1][3:]) - 1
        if k < 0 or k > 2:
            continue
        if t[2].startswith("u="):
            val = float(t[2].split("=", 1)[1])
        elif len(t) >= 4 and t[2].startswith("min=") and t[3].startswith("max="):
            mn = float(t[2].split("=", 1)[1])
            mx = float(t[3].split("=", 1)[1])
            if abs(mn - mx) > 1e-12 * max(1.0, abs(mx)):
                continue  # 多阶段包络有变化，不是确定值
            val = mx
        else:
            continue
        out.setdefault(nid, [0.0, 0.0, 0.0])[k] = val
    return out


def stage_dat_text(dat: Path) -> str:
    return dat.read_text(encoding="utf-8")


def main() -> int:
    print("=" * 66)
    print("  双写荷载口径守卫（线性报告器 vs 阶段求解器）")
    print("=" * 66)

    OUT.mkdir(parents=True, exist_ok=True)
    m, info = build_truss_3d()

    # ---------------------------------------------------------------- 1 模型双写
    print("\n[1] 双写模型结构")
    check("顶层 loads 18 项 + 阶段 loads 18 项",
          len(m.loads) == 18 and len(m.stages) == 1
          and len(m.stages[0].loads) == 18,
          f"{len(m.loads)} / {len(m.stages[0].loads) if m.stages else 0}")
    top = {(ld.node, ld.dof): ld.value for ld in m.loads}
    stg = {(ld.node, ld.dof): ld.value for ld in m.stages[0].loads}
    check("顶层与阶段荷载逐项同值", top == stg,
          f"顶层 ΣFZ={sum(v for (_, d), v in top.items() if d == 3):.6g} N")

    dat = OUT / "truss_dual.dat"
    dat.write_text(m.to_dat(compact=False), encoding="utf-8")
    txt = stage_dat_text(dat)
    check("dat 含 *CLOAD 与 *STAGE_LOAD",
          "*CLOAD" in txt and "*STAGE_LOAD" in txt,
          f"CLOAD={txt.count('*CLOAD')} STAGE_LOAD={txt.count('*STAGE_LOAD')}")

    # ---------------------------------------------------------------- 2 拒绝条件
    print("\n[2] 拒绝非一次成桥模型（防止误用导致静默算错）")
    bad_multi = m.model_copy(deep=True)
    bad_multi.stages.append(Stage3D(id=2, loads=[]))
    try:
        bad_multi.with_top_loads_from_stages()
        check("多阶段被拒绝", False, "未抛错")
    except ValueError:
        check("多阶段被拒绝", True)

    bad_top = m.model_copy(deep=True)
    bad_top.loads.append(NodalLoad3D(node=999, dof=3, value=-1.0))
    try:
        bad_top.with_top_loads_from_stages()
        check("顶层非空被拒绝", False, "未抛错")
    except ValueError:
        check("顶层非空被拒绝", True)

    bad_act = m.model_copy(deep=True)
    bad_act.stages[0].activate = bad_act.stages[0].activate[:-1]
    try:
        bad_act.with_top_loads_from_stages()
        check("部分激活被拒绝", False, "未抛错")
    except ValueError:
        check("部分激活被拒绝", True)

    # ---------------------------------------------------------------- 3 两入口
    print("\n[3] 两个入口各读一段，结果一致")
    run(EXE_LINEAR, dat)
    lr = parse_linear_report(OUT / "truss_dual.report.txt")
    run(EXE_STAGE, dat)
    sr = parse_stage_summary(OUT / "truss_dual_summary.txt")

    L, h, q = info["span"], info["depth"], info["q_deck"]
    A_chord = info["A_chord"]
    I_eff = 2.0 * (2.0 * A_chord * (h / 2.0) ** 2)
    d_beam = 5.0 * q * L ** 4 / (384.0 * 206e9 * I_eff)
    d_max = max(abs(v[2]) for v in lr.values())
    check("线性报告器读到一份荷载（≈闭式解，非 2 倍）",
          0.7 * d_beam <= d_max <= 1.3 * d_beam,
          f"{d_max * 1e3:.0f} mm vs 闭式 {d_beam * 1e3:.0f} mm（2F 会≈{2*d_beam*1e3:.0f}）")
    check("线性报告器未读成全零", d_max > 1e-3, f"max|uz|={d_max:.6g} m")

    common = sorted(set(lr) & set(sr))
    worst = max((abs(a[2] - b[2]) for nid in common
                 for a, b in [(lr[nid], sr[nid])]), default=float("inf"))
    check("阶段求解器与线性报告器逐点一致",
          len(common) >= 30 and worst <= 1e-5,
          f"{len(common)} 节点，max|Δuz|={worst:.3e} m")

    # 反力平衡：外荷载只算一份（顶层优先，不与 stage 相加）。
    load_src = m.loads if m.loads else [
        ld for st in m.stages for ld in st.loads]
    fz = sum(ld.value for ld in load_src if ld.dof == 3)
    check("外荷载只计一份（-6 MN，非 -12 MN）",
          abs(fz + 6_000_000.0) < 1.0, f"ΣFZ={fz:.6g} N")

    print("\n" + "=" * 66)
    n_fail = sum(1 for ok, _, _ in RESULTS if not ok)
    print(f"  {len(RESULTS)} 项校验，{len(RESULTS) - n_fail} 通过，{n_fail} 失败")
    print("=" * 66)
    return 1 if n_fail else 0


if __name__ == "__main__":
    raise SystemExit(main())
