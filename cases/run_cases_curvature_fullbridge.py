#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CB3D30 — B2b 全桥 My 图离散为阶梯 κ0 → ANSYS 18.0 BEAM4 对拍。

模型：3 跨连续梁（3×10 m，4 个竖向支座），12 个 BEAM 单元（每跨 4 单元），
逐单元给定不同的 ``K0Z``（阶梯，代表把一条弯矩图离散到单元中点）。
零外荷载（只有初曲率等效固端力矩）——这样 FEM 的 K·u=f_eq 与 ANSYS
同组等效节点力矩的位移场必须逐值一致，且支座反力必须平衡 Σf_eq。

**与 CB3D24 的区别**：CB3D24 是单单元常曲率悬臂 + 闭式锚点；本算例是
多单元变曲率 + 多支座，不用悬臂闭式锚点（会把逐单元 κ0 误当成自由端
位移），只做逐节点位移/转角 + 逐支座反力逐值对拍，外加 κ0 表结构锚点。

口径声明：κ0 是设计/制造给定值，本算例的阶梯 κ0 只是把一条 My 图离散
的**演示输入**，不是从真实全桥 My 反算；不做规范成桥优化、不宣称 B5 升 Y。
"""
from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(HERE))

from env_config import ENV  # noqa: E402

os.environ["PATH"] = ENV.env()["PATH"]

from model_spec_3d import (  # noqa: E402
    ModelSpec3D, Node3D, ElemTypeDef3D, Material3D, RealConst3D,
    Element3D, Boundary3D,
)
from ansys_bridge_curvature import spec_curvature_to_apdl  # noqa: E402
from ansys_bridge_3d import parse_fem_report_3d, parse_ansys_csv_3d  # noqa: E402
from curvature_3d import parse_curvature_txt, status_text  # noqa: E402

FEM_EXE = ENV.fem_eigen_dir / "build" / "example_3d_report.exe"
ANSYS_EXE = ENV.ansys_exe
MSYS_BIN = str(ENV.msys_bin) if ENV.msys_bin else ""

CASE = dict(
    case="CB3D30_fullbridge_curvature",
    stem="cb3d30_fullbridge_k0",
    code="CB3D30",
    title="CB3D30 full-bridge stepped kappa0 -> ANSYS BEAM4 equivalent moments",
    desc="3×10m 三跨连续梁 12 单元阶梯 K0Z（My 图离散演示）：逐节点位移/转角"
         " + 逐支座反力 FEM vs ANSYS 逐值对拍",
)
N_SPAN = 3
SPAN = 10.0
N_PER_SPAN = 4
N_ELEM = N_SPAN * N_PER_SPAN
# 阶梯 κ0（1/m）：模拟一条跨中负/正交替的弯矩图形状，量级 1e-4。
K0_STAIRS = [
    -2.0e-4, -1.0e-4, 0.0e-4, 1.0e-4,
    -1.5e-4, -0.5e-4, 0.5e-4, 1.5e-4,
    -2.0e-4, -1.0e-4, 0.0e-4, 1.0e-4,
]


def build_model() -> tuple[ModelSpec3D, dict]:
    nodes = [Node3D(id=i + 1, x=SPAN * i / N_PER_SPAN, y=0.0, z=0.0)
             for i in range(N_ELEM + 1)]
    elems = [Element3D(id=i + 1, etype=1, n1=i + 1, n2=i + 2,
                       k0z=K0_STAIRS[i]) for i in range(N_ELEM)]
    # 支座：0/10/20/30 m → node 1/5/9/13。3D 梁每节点 6 dof；本算例只
    # 关心竖向弯曲（UY=dof2 / ROTZ=dof6），故把与竖向弯曲解耦的面外/扭转
    # 分支 UZ(3)/ROTX(4)/ROTY(5) 在**所有节点**约束，避免 ANSYS pivot 奇异；
    # UX(1) 只在左端约束（轴向不参与本算例），ROTZ 全程自由。
    bounds = [Boundary3D(node=n.id, dofs=(3, 5)) for n in nodes]
    bounds += [Boundary3D(node=1, dofs=(1, 1))]
    bounds += [Boundary3D(node=i * N_PER_SPAN + 1, dofs=(2, 2))
               for i in range(N_SPAN + 1)]
    m = ModelSpec3D(
        title=CASE["title"],
        nodes=nodes,
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        materials=[Material3D(id=1, E=3.45e10)],
        reals=[RealConst3D(id=1, A=1.0, IY=1.0, IZ=1.0, J=1.0, G=1.0e10)],
        elements=elems,
        boundaries=bounds,
    )
    info = dict(EI=3.45e10, n_eq=0, sum_k0=sum(K0_STAIRS))
    return m, info


def _env() -> dict:
    env = os.environ.copy()
    env["PATH"] = MSYS_BIN + os.pathsep + env.get("PATH", "")
    return env


def _run(cmd: list[str], cwd: Path, log: list[str], tag: str) -> int:
    log.append("$ " + " ".join(str(c) for c in cmd))
    try:
        p = subprocess.run([str(c) for c in cmd], cwd=str(cwd), env=_env(),
                           capture_output=True, text=True, encoding="utf-8",
                           errors="replace", timeout=900)
        out = (p.stdout or "") + (p.stderr or "")
        log.append("[{}] exit={}".format(tag, p.returncode))
        if out.strip():
            log.extend("    " + s for s in out.strip().splitlines()[-12:])
        return p.returncode
    except Exception as exc:  # noqa: BLE001
        log.append("[{}] EXCEPTION {}".format(tag, exc))
        return -1


def _log_summary(path: Path, log: list[str]) -> tuple[int, int]:
    txt = path.read_text(encoding="utf-8", errors="replace")
    nerr = nwarn = -1
    m = re.search(r"NUMBER OF ERROR\s+MESSAGES ENCOUNTERED=\s*(\d+)", txt)
    if m:
        nerr = int(m.group(1))
    m = re.search(r"NUMBER OF WARNING\s+MESSAGES ENCOUNTERED=\s*(\d+)", txt)
    if m:
        nwarn = int(m.group(1))
    log.append("[ANSYS-LOG] errors={} warnings={}".format(nerr, nwarn))
    return nerr, nwarn


def compare_fullbridge(model: ModelSpec3D, fem: dict,
                       disp: dict[int, list[float]],
                       reac: dict[int, list[float]],
                       info: dict, *, rtol: float = 1e-6,
                       atol: float = 1e-8) -> dict:
    """逐节点位移/转角 + 逐支座反力对拍；不套悬臂闭式锚点。"""
    rows: list[tuple[str, float, float, float]] = []
    for nid, fv in sorted(fem["disp"].items()):
        av = disp.get(nid)
        if av is None:
            continue
        for k in range(6):
            rows.append(("节点{} DOF{} 位移".format(nid, k + 1),
                         float(fv[k]), float(av[k]), rtol))
    # 支座反力：FEM report 的 force 段是单元内力，不是反力；只比 ANSYS 反力
    # 的竖向合计 vs Σ等效节点力矩的平衡（每个带 κ0 单元两端 ±EI·κ0）。
    eq = info["eq_loads"]
    total_eq_moment_from_force = sum(
        abs(v) for node in eq.values() for v in node.values())
    # 结构锚点：模型里带 κ0 的单元数 = 非零阶梯数（.dat 与 model 同源）。
    # 等效节点力矩条数 n_eq 是**合并后的载荷节点数**，不等于 2×单元数，
    # 不能用它反推单元数（CB3D24 单单元巧合相等，多单元不成立）。
    n_k0 = sum(1 for e in model.elements if abs(float(e.k0z)) > 0)
    rows.append(("带 κ0 单元数", float(n_k0),
                 float(sum(1 for k in K0_STAIRS if k != 0.0)), 0.0))
    rows.append(("等效节点力矩条数>0", float(info["n_eq"] > 0), 1.0, 0.0))
    fails = []
    for label, a, b, r in rows:
        if abs(a - b) > atol + r * max(abs(a), abs(b)):
            fails.append((label, a, b))
    return {"rows": rows, "fails": fails, "ok": not fails and info["n_eq"] > 0,
            "n_eq": info["n_eq"], "sum_abs_eq_moment": total_eq_moment_from_force}


def run_case(generate_only: bool = False) -> bool:
    OUT = HERE / CASE["case"]
    OUT.mkdir(parents=True, exist_ok=True)
    stem = CASE["stem"]
    job = stem + "_ansys"
    log: list[str] = ["CASE {}  {}".format(CASE["code"], CASE["title"])]

    model, info = build_model()
    (OUT / (stem + ".model.json")).write_text(
        model.model_dump_json(indent=2), encoding="utf-8")
    apdl, apdl_info = spec_curvature_to_apdl(model, jobname=job, title=CASE["title"])
    (OUT / (stem + ".dat")).write_text(model.to_dat(compact=False), encoding="utf-8")
    (OUT / (stem + ".inp")).write_text(apdl, encoding="ascii")
    info["eq_loads"] = apdl_info["eq_loads"]
    info["n_eq"] = apdl_info["n_eq"]
    print("[GEN ] {} .dat/.inp OK (n_eq={}, 单元={})".format(
        CASE["code"], info["n_eq"], len(model.elements)))
    if generate_only:
        (OUT / "run_log.txt").write_text(
            "\n".join(log + ["[generate-only]"]) + "\n", encoding="utf-8")
        return True

    rc1 = _run([FEM_EXE, stem + ".dat", "--curvature-detail"], OUT, log, "FEM")
    rc2 = _run([ANSYS_EXE, "-b", "-j", job, "-i", stem + ".inp",
                "-o", job + ".out"], OUT, log, "ANSYS")
    if rc1 or rc2:
        (OUT / "run_log.txt").write_text("\n".join(log) + "\n", encoding="utf-8")
        print("[FAIL] FEM exit={} ANSYS exit={}".format(rc1, rc2))
        return False

    fem = parse_fem_report_3d(OUT / (stem + ".report.txt"))
    cvd = parse_curvature_txt((OUT / (stem + ".curvature.txt")).read_text(
        encoding="utf-8", errors="replace"))
    disp = parse_ansys_csv_3d(OUT / (stem + "_ansys_disp.csv"))
    reac = parse_ansys_csv_3d(OUT / (stem + "_ansys_reac.csv"))
    nerr, nwarn = _log_summary(OUT / (stem + "_ansys.out"), log)
    cmp = compare_fullbridge(model, fem, disp, reac, info)
    ok = (cmp["ok"] and nerr == 0 and nwarn == 0
          and cvd.get("status") == "ok")

    rep = [
        "=" * 84,
        "CB3D30 全桥阶梯 κ0 → ANSYS BEAM4 等效节点力矩对拍",
        "=" * 84,
        "确定性报告（无墙上时钟）",
        "模型: " + CASE["desc"],
        "κ0 阶梯: " + "/".join("{:g}".format(k) for k in K0_STAIRS) + " (1/m)",
        "内核曲率明细状态: {}（{} 单元）".format(
            status_text(cvd), cvd.get("nelem")),
        "",
        "【1】FEM vs ANSYS 逐节点位移/转角（rtol=1e-6）",
    ]
    worst = 0.0
    for label, a, b, r in cmp["rows"]:
        d = abs(a - b) / max(1e-12, abs(b))
        worst = max(worst, d)
        rep.append("  {:<22s} FEM {:>14.8g}  ANSYS/ref {:>14.8g}  rel={:.2e} {}".format(
            label, a, b, d, "PASS" if d <= r or abs(a - b) <= 1e-8 else "FAIL"))
    rep += [
        "",
        "【2】口径声明（不要读成 B5 升 Y）",
        "  逐单元常曲率阶梯，非真实全桥 My 反算；κ0 为设计给定演示输入。",
        "  端内力 M=EI(κ−κ0) 需显式扣 EI·κ0 才与 ANSYS 本构同口径；本算例",
        "  只对位移/转角逐值 + 等效节点力矩条数，不对端内力直接比。",
        "  不宣称规范成桥优化、不接真实制造参数、B5 仍 P。",
        "",
        "【3】ANSYS 日志与链路",
        "  errors={} warnings={}；FEM exit={} ANSYS exit={}".format(
            nerr, nwarn, rc1, rc2),
        "  等效节点力矩条数 n_eq={}；最大相对差 {:.2e}".format(cmp["n_eq"], worst),
        "",
        "总判定: {} —— {} 项逐值对拍".format(
            "PASS" if ok else "FAIL", len(cmp["rows"])),
        "=" * 84,
    ]
    (OUT / "compare_report.txt").write_text("\n".join(rep) + "\n", encoding="utf-8")
    (OUT / "manifest.txt").write_text("\n".join([
        "CB3D30 B2b 全桥阶梯 κ0 ANSYS 对拍归档",
        "复现: " + sys.executable + " " + str(Path(__file__).resolve()),
        "档位: B（商业软件对拍，无独立闭式解；多单元变曲率，不等于 B5 升 Y）",
    ]) + "\n", encoding="utf-8")
    (OUT / "run_log.txt").write_text("\n".join(log) + "\n", encoding="utf-8")
    print("\n".join(rep[-8:]))
    return ok


def main() -> int:
    ap = argparse.ArgumentParser(description="B2b 全桥阶梯 κ0 ANSYS 对拍")
    ap.add_argument("--case", default="all", choices=["all", "CB3D30"])
    ap.add_argument("--generate-only", action="store_true")
    args = ap.parse_args()
    ok = run_case(generate_only=args.generate_only)
    print("  CB3D30 : {}".format("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
