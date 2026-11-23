#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CB3D26：共转列式无应力曲率 κ0 的 ANSYS 18.0 NLGEOM 交叉核对。

口径（必须如实读）：
* FEM 侧跑 FEM-Eigen 第 45 项基准的 ``ccr04_small_k0.dat``（κ0=0.001、
  L=10 m，单共转梁单元），取 probe 的节点 6 DOF；
* ANSYS 侧用 BEAM188 + NLGEOM,ON，施加与线性链 ``f_eq`` 同式的
  等效端弯矩 MZ(1)=−EIz·κ0、MZ(2)=+EIz·κ0。BEAM188 的端弯矩是
  全局恒向（dead）力矩，不是 FEM 的局部随动初弯矩；小转角下差异 O(θ²)，
  这里只作**小转角交叉核对**，不冒充大转动对拍；
* 大转动（κ0·L=0.5 rad）只认 FEM-Eigen 第 45 项的圆弧闭式锚点。

默认离线模式 ``--generate-only`` 只写 APDL；真跑需要 ANSYS 18.0 许可。
"""
from __future__ import annotations

import argparse
import math
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT))

from env_config import ENV  # noqa: E402
from ansys_bridge_beamnl import read_disp_csv  # noqa: E402

OUT = HERE / "CB3D26_curvature_cr"
BENCH = ENV.fem_eigen_dir / "tests" / "benchmark" / "curvature_cr_3d"
CASE = BENCH / "cases" / "ccr04_small_k0.dat"
PROBE = ENV.fem_eigen_dir / "build" / "curvature_cr_probe.exe"
STEM = "cb3d26_curvature_cr"

# 与 ccr04_small_k0.dat 一一对应
E, A, IY, IZ, J, G, L, K0 = 3.45e10, 1.0, 1.0, 1.0, 1.0, 1.0e10, 10.0, 0.001
M0 = E * IZ * K0


def num(v: float) -> str:
    return "{:.12g}".format(v)


def apdl(job: str) -> str:
    a: list[str] = []
    add = a.append
    add("/BATCH")
    add("/TITLE,CB3D26 kappa0 CR small-rotation crosscheck")
    add("/PREP7")
    add("ET,1,BEAM188")
    add("KEYOPT,1,1,0")
    add("KEYOPT,1,3,0")
    add("SECTYPE,1,BEAM,ASEC")
    add("SECDATA,{},{},0,{},0,{},0,0,0,0".format(num(A), num(IY), num(IZ), num(J)))
    add("SECNUM,1")
    add("MP,EX,1,{}".format(num(E)))
    add("MP,PRXY,1,0.3")
    add("MP,GXY,1,{}".format(num(G)))
    add("N,1,0,0,0")
    add("N,2,{},0,0".format(num(L)))
    add("TYPE,1")
    add("MAT,1")
    add("E,1,2")
    add("D,1,ALL,0")
    add("! equivalent nodal moments from kappa0 (same as FEM f_eq)")
    add("F,1,MZ,{}".format(num(-M0)))
    add("F,2,MZ,{}".format(num(M0)))
    add("FINISH")
    add("/SOLU")
    add("ANTYPE,STATIC")
    add("NLGEOM,ON")
    add("CNVTOL,F,{},0.005,2".format(num(M0)))
    add("NSUBST,20,100,5")
    add("NEQIT,200")
    add("OUTRES,ALL,LAST")
    add("SOLVE")
    add("FINISH")
    add("/POST1")
    add("SET,LAST")
    add("*DIM,ADSP,ARRAY,2,7")
    add("*DO,I,1,2")
    add(" ADSP(I,1)=I")
    for k, comp in enumerate(("X", "Y", "Z"), start=2):
        add(" *GET,TMP,NODE,I,U,{}".format(comp))
        add(" ADSP(I,{})=TMP".format(k))
    for k, comp in enumerate(("X", "Y", "Z"), start=5):
        add(" *GET,TMP,NODE,I,ROT,{}".format(comp))
        add(" ADSP(I,{})=TMP".format(k))
    add("*ENDDO")
    add("*CFOPEN,{}_disp,csv".format(job))
    add("*VWRITE," + ",".join("ADSP(1,{})".format(k) for k in range(1, 8)))
    add(" (1X,F8.0,6(1X,E18.10))")
    add("*CFCLOS")
    add("FINISH")
    add("/EXIT,NOSAVE")
    return "\n".join(a) + "\n"


def parse_probe(txt: str) -> dict[int, dict[int, float]]:
    out: dict[int, dict[int, float]] = {}
    sec = ""
    for line in txt.splitlines():
        s = line.strip()
        if s.startswith("[") and s.endswith("]"):
            sec = s
        elif sec == "[U]":
            p = s.split()
            if len(p) == 3:
                out.setdefault(int(p[0]), {})[int(p[1])] = float(p[2])
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", default=None,
                    help="算例名（run_all/recompute 统一传参；本算例只有 CB3D26）")
    ap.add_argument("--generate-only", action="store_true")
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    job = STEM + "_ansys"
    inp = OUT / f"{job}.inp"
    inp.write_text(apdl(job), encoding="ascii")
    print("写出", inp)
    if args.generate_only:
        return 0
    if ENV.ansys_exe is None:
        print("未配置 ANSYS 可执行文件", file=sys.stderr)
        return 2

    probe_out = OUT / f"{STEM}_probe.txt"
    cp = subprocess.run([str(PROBE), str(CASE), str(probe_out)],
                        capture_output=True, text=True, encoding="utf-8", errors="replace")
    if cp.returncode != 0:
        print("共转探针失败:", cp.stderr.strip(), file=sys.stderr)
        return 3
    fem = parse_probe(probe_out.read_text(encoding="utf-8"))

    cp = subprocess.run([str(ENV.ansys_exe), "-b", "-j", job,
                         "-i", inp.name, "-o", f"{job}.out"],
                        cwd=str(OUT), capture_output=True, text=True,
                        encoding="utf-8", errors="replace")
    disp = read_disp_csv(OUT / f"{job}_disp.csv")
    if 2 not in disp:
        print("ANSYS 位移文件缺少节点 2", file=sys.stderr)
        return 4

    fy, fz = fem.get(2, {}).get(2, 0.0), fem.get(2, {}).get(6, 0.0)
    ay, az = disp[2][1], disp[2][5]   # read_disp_csv: [UX,UY,UZ,ROTX,ROTY,ROTZ]
    tol = 2e-3
    ok_y = math.isclose(fy, ay, rel_tol=tol, abs_tol=1e-9)
    ok_z = math.isclose(fz, az, rel_tol=1e-6, abs_tol=1e-9)
    log = (OUT / f"{job}.out").read_text(encoding="utf-8", errors="replace")
    nerr = log.count("*** ERROR ***")
    nwarn = log.count("*** WARNING ***")
    lines = [
        "=" * 88,
        "CB3D26 共转列式无应力曲率 κ0：小转角 ANSYS NLGEOM 交叉核对",
        "=" * 88,
        "FEM: FEM-Eigen curvature_cr_probe.exe + ccr04_small_k0.dat（共转梁，κ0=0.001）",
        "ANSYS: BEAM188 + NLGEOM,ON + ASEC + 等效端弯矩 ±EIz·κ0（全局恒向力矩）",
        "口径: 小转角（κ0L=0.01 rad）交叉核对；大转动只认 FEM 圆弧闭式锚点，",
        "      不把 ANSYS 全局恒向力矩冒充 FEM 的局部随动初弯矩。",
        "判据: |FEM−ANSYS| <= scale*2e-3（UY）/ scale*1e-6（ROTZ）",
        "",
        "{:<24}{:>16}{:>16}{:>14}{:>8}".format("量", "FEM", "ANSYS", "相对差", "判定"),
    ]
    for name, f, a, rt in (("节点2 UY", fy, ay, tol), ("节点2 ROTZ", fz, az, 1e-6)):
        scale = max(abs(f), abs(a), 1e-30)
        lines.append("{:<24}{:>16.9g}{:>16.9g}{:>14.3e}{:>8}".format(
            name, f, a, abs(f - a) / scale, "PASS" if abs(f - a) <= scale * rt else "FAIL"))
    lines += [
        "",
        f"ANSYS 日志: errors={nerr} warnings={nwarn}",
        f"总判定: {'PASS' if ok_y and ok_z and nerr == 0 else 'FAIL'}",
        "=" * 88,
    ]
    report = "\n".join(lines) + "\n"
    (OUT / "compare_report.txt").write_text(report, encoding="utf-8")
    print(report)
    return 0 if ok_y and ok_z and nerr == 0 else 5


if __name__ == "__main__":
    raise SystemExit(main())
