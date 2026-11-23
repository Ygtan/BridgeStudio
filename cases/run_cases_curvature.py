#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CB3D24 — B5 成桥态无应力曲率（κ0）-> ANSYS 18.0 BEAM4 等效节点力矩对拍。

模型：10 m 悬臂梁（水平沿 X）一根 BEAM，K0Z=0.001 1/m，零外荷载。
FEM-Eigen `example_3d_report.exe --curvature-detail` 解 K·u=f_eq：
自由端 UY=κ0·L²/2=0.05 m、ROTZ=κ0·L=0.01 rad、端内力 M=EI(κ−κ0)=0。
ANSYS BEAM4 无初曲率输入，施加同一组等效节点力矩 MZ(i)=−EIz·κ0z、
MZ(j)=+EIz·κ0z 后应复现同一位移场；内力对拍按 M_ansys−EI·κ0 修正
（本算例常曲率自由弯曲下两者均为 0）。

每个算例产出（与 CB3D18 同套归档结构）：
    <stem>.dat / <stem>.model.json      FEM 前处理（含 K0Z=）+ 模型快照
    <stem>.curvature.txt                内核 --curvature-detail 明细
    <stem>.report.txt                   C++ 内核结果
    <stem>.inp                          ANSYS BEAM4 APDL（含等效力矩）
    <stem>_ansys_disp/_reac/_elem.csv   ANSYS 位移/反力/单元端内力
    <stem>_ansys.out                    ANSYS 作业日志
    compare_report.txt / manifest.txt / run_log.txt

用法：
    C:\\Users\\user\\anaconda3\\python.exe cases/run_cases_curvature.py
    ... --generate-only
    ... --case CB3D24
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
from ansys_bridge_curvature import (  # noqa: E402
    spec_curvature_to_apdl, compare_curvature,
)
from ansys_bridge_3d import parse_fem_report_3d, parse_ansys_csv_3d  # noqa: E402
from curvature_3d import parse_curvature_txt, status_text  # noqa: E402

FEM_EXE = ENV.fem_eigen_dir / "build" / "example_3d_report.exe"
ANSYS_EXE = ENV.ansys_exe
MSYS_BIN = str(ENV.msys_bin) if ENV.msys_bin else ""

CASE = dict(
    case="CB3D24_unstressed_curvature",
    stem="cb3d24_curvature",
    code="CB3D24",
    title="CB3D24 unstressed curvature kappa0 -> ANSYS BEAM4 equivalent moments",
    desc="10m 悬臂梁 + K0Z=0.001 1/m 无外荷载：FEM 初曲率固端力矩 vs "
         "ANSYS 等效节点力矩，位移/反力逐值对拍，端内力按 EI·κ0 修正",
)


def build_model() -> tuple[ModelSpec3D, dict]:
    """10 m 悬臂 + K0Z（与 FEM benchmark uc01 同源几何/材料/截面）。"""
    m = ModelSpec3D(
        title=CASE["title"],
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=10.0, y=0.0, z=0.0)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        materials=[Material3D(id=1, E=3.45e10)],
        reals=[RealConst3D(id=1, A=1.0, IY=1.0, IZ=1.0, J=1.0, G=1.0e10)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2, k0z=0.001)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
    )
    info = dict(k0z=0.001, L=10.0, EI=3.45e10 * 1.0,
                uy_ref=0.001 * 10.0 ** 2 / 2.0, rot_ref=0.001 * 10.0)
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
    print("[GEN ] {} .dat/.inp/model.json OK (n_eq={})".format(
        CASE["code"], apdl_info["n_eq"]))
    if generate_only:
        (OUT / "run_log.txt").write_text(
            "\n".join(log + ["[generate-only]"]) + "\n", encoding="utf-8")
        return True

    # FEM：报告 + 曲率明细
    rc1 = _run([FEM_EXE, stem + ".dat", "--curvature-detail"], OUT, log, "FEM")
    # ANSYS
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
    cmp = compare_curvature(model, fem, disp, reac, apdl_info)

    ok = (cmp["ok"] and nerr == 0 and nwarn == 0
          and cvd.get("status") == "ok")
    rep = [
        "=" * 84,
        "CB3D24 成桥态无应力曲率 κ0 -> ANSYS BEAM4 等效节点力矩对拍",
        "=" * 84,
        "确定性报告（无墙上时钟）",
        "模型: " + CASE["desc"],
        "FEM 输入: *EN,1,1,2 K0Z=0.001（与 FEM benchmark uc01 同源）",
        "ANSYS 输入: F,1,MZ,-{} / F,2,MZ,+{}（EIz·κ0，节点累加）".format(
            "{:.6g}".format(info["EI"] * info["k0z"]),
            "{:.6g}".format(info["EI"] * info["k0z"])),
        "内核曲率明细状态: {}（{} 单元）".format(
            status_text(cvd), cvd.get("nelem")),
        "",
        "【1】FEM vs ANSYS 位移/转角逐值对拍（rtol=1e-6）",
    ]
    for label, a, b, r in cmp["rows"]:
        d = abs(a - b) / max(1e-12, abs(b))
        rep.append("  {:<24s} FEM {:>14.8g}  ANSYS/ref {:>14.8g}  rel={:.2e} {}".format(
            label, a, b, d, "PASS" if d <= r else "FAIL"))
    rep += [
        "",
        "【2】口径声明（不要读成 B5 升 Y）",
        "  FEM 端内力 M=EI(κ−κ0)；ANSYS 只有本构 M=EI·κ。本算例常曲率自由",
        "  弯曲下两者均为 0（自平衡）；非恒定 κ0 场景需显式减 EI·κ0 再比。",
        "  κ0 为设计/制造给定，程序不反算、不接真实制造参数、不做全桥 My 对拍；",
        "  本条只补「FEM 自洽初曲率」与商业软件的一条位移/反力对拍链，B5 仍 P。",
        "",
        "【3】ANSYS 日志与链路",
        "  errors={} warnings={}；FEM exit={} ANSYS exit={}".format(
            nerr, nwarn, rc1, rc2),
        "  等效节点力矩条数 n_eq={}".format(cmp["n_eq"]),
        "",
        "总判定: {} —— {} 项逐值对拍 + 2 项解析锚点 + 曲率明细状态".format(
            "PASS" if ok else "FAIL", len(cmp["rows"]) - 2),
        "=" * 84,
    ]
    (OUT / "compare_report.txt").write_text("\n".join(rep) + "\n", encoding="utf-8")
    (OUT / "manifest.txt").write_text("\n".join([
        "CB3D24 B5 无应力曲率 ANSYS 对拍归档",
        "复现: " + sys.executable + " " + str(Path(__file__).resolve()),
        "档位: A（独立解析锚点 + ANSYS 商业软件；仅单元级，不等于 B5 升 Y）",
    ]) + "\n", encoding="utf-8")
    (OUT / "run_log.txt").write_text("\n".join(log) + "\n", encoding="utf-8")
    print("\n".join(rep[-8:]))
    return ok


def main() -> int:
    ap = argparse.ArgumentParser(description="B5 无应力曲率 ANSYS 对拍")
    ap.add_argument("--case", default="all", choices=["all", "CB3D24"])
    ap.add_argument("--generate-only", action="store_true")
    args = ap.parse_args()
    ok = run_case(generate_only=args.generate_only)
    print("  CB3D24 : {}".format("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
