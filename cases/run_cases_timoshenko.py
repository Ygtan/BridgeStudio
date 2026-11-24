#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CB3D32 — B3 3D Timoshenko 剪切变形梁：闭式 + ANSYS BEAM188 真对拍。

模型：2 m 悬臂，20 个 BEAM 单元，矩形截面 0.3×0.6 m，端部竖向力 1000 N。
Z 竖向弯曲用 IY=0.0054 m⁴，剪切面积 ASZ=κA=0.15 m²（κ=5/6）。

三层证据：
  1) 独立闭式 d = PL³/(3EIY) + PL/(κG·ASZ)；
  2) FEM-Eigen `SHEAR3D=1` 真跑命中闭式；
  3) ANSYS 18.0 BEAM188（ASEC，SHZ=5/6）同源网格真跑逐节点位移对拍。

默认口径另跑一份不带 SHEAR3D 的 EB 基线，命中 EB 闭式且不写剪切明细。
本算例证明 B3 opt-in 单元能力，**不把能力矩阵 P 升 Y**。
"""
from __future__ import annotations

import argparse
import math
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
    Element3D, Boundary3D, NodalLoad3D, validate_model_3d,
)
from ansys_bridge_3d import spec3d_to_apdl, parse_fem_report_3d, parse_ansys_csv_3d  # noqa: E402

FEM_EXE = ENV.fem_eigen_dir / "build" / "example_3d_report.exe"
ANSYS_EXE = ENV.ansys_exe
MSYS_BIN = str(ENV.msys_bin) if ENV.msys_bin else ""

CASE = dict(
    case="CB3D32_timoshenko",
    stem="cb3d32_timoshenko",
    code="CB3D32",
    title="CB3D32 3D Timoshenko cantilever vs closed form and ANSYS BEAM188",
    desc="2m 悬臂 20 单元，SHEAR3D=1 + ASZ=kappa*A：闭式 + BEAM188 逐节点对拍",
)

L = 2.0
N_ELEM = 20
B, H = 0.3, 0.6
A = B * H
IY = B * H ** 3 / 12.0   # 竖向弯曲（Z 向荷载）
IZ = H * B ** 3 / 12.0
E = 3.0e10
NU = 0.2
G = E / (2.0 * (1.0 + NU))
KAPPA = 5.0 / 6.0
ASZ = KAPPA * A
P = 1000.0


def build_model(*, shear3d: bool) -> ModelSpec3D:
    nodes = [Node3D(id=i + 1, x=L * i / N_ELEM, y=0.0, z=0.0)
             for i in range(N_ELEM + 1)]
    elems = [Element3D(id=i + 1, etype=1, n1=i + 1, n2=i + 2)
             for i in range(N_ELEM)]
    real = RealConst3D(
        id=1, A=A, IY=IY, IZ=IZ, J=1e-5, G=G,
        WT=IY / (H / 2.0), WB=IY / (H / 2.0),
        WY=IZ / (B / 2.0), WTORS=1e-4,
        # 只给 K，FEM 侧折算 As=K·A；若同时给 ASY/ASZ 会被内核显式拒绝。
        KY=KAPPA, KZ=KAPPA,
    )
    m = ModelSpec3D(
        title=CASE["title"] + (" [SHEAR3D]" if shear3d else " [EB]"),
        nodes=nodes,
        materials=[Material3D(id=1, E=E)],
        reals=[real],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=elems,
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
        loads=[NodalLoad3D(node=N_ELEM + 1, dof=3, value=-P)],
        shear3d=shear3d,
    )
    errs, _ = validate_model_3d(m)
    if errs:
        raise ValueError("ModelSpec3D 校验未通过: " + "; ".join(errs))
    return m


def theory() -> dict:
    eb = P * L ** 3 / (3.0 * E * IY)
    # ASZ 已是有效剪切面积 kappa*A，不能再乘一次 kappa。
    sh = P * L / (G * ASZ)
    le = L / N_ELEM
    return dict(eb=eb, shear=sh, timo=eb + sh,
                phi_y=12.0 * E * IY / (G * ASZ * le * le))


def _env() -> dict:
    env = os.environ.copy()
    env["PATH"] = MSYS_BIN + os.pathsep + env.get("PATH", "")
    return env


def _run(cmd: list[str], cwd: Path, log: list[str], tag: str) -> int:
    log.append("$ " + " ".join(str(c) for c in cmd))
    p = subprocess.run([str(c) for c in cmd], cwd=str(cwd), env=_env(),
                       capture_output=True, text=True, encoding="utf-8",
                       errors="replace", timeout=900)
    out = (p.stdout or "") + (p.stderr or "")
    log.append("[{}] exit={}".format(tag, p.returncode))
    if out.strip():
        log.extend("    " + s for s in out.strip().splitlines()[-12:])
    return p.returncode


def _ansys_errors(path: Path, log: list[str]) -> tuple[int, int]:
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


def _shear_detail(path: Path) -> dict:
    out: dict[str, float] = {}
    for tok in path.read_text(encoding="utf-8", errors="replace").split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            try:
                out[k] = float(v)
            except ValueError:
                pass
    return out


def _close(a: float, b: float, rtol: float, atol: float = 1e-12) -> bool:
    return math.isclose(a, b, rel_tol=rtol, abs_tol=atol)


def run_case(generate_only: bool = False) -> bool:
    OUT = HERE / CASE["case"]
    OUT.mkdir(parents=True, exist_ok=True)
    stem = CASE["stem"]
    job = stem + "_ansys"
    log: list[str] = ["CASE {}  {}".format(CASE["code"], CASE["title"])]
    th = theory()

    m = build_model(shear3d=True)
    (OUT / (stem + ".model.json")).write_text(
        m.model_dump_json(indent=2), encoding="utf-8")
    (OUT / (stem + ".dat")).write_text(m.to_dat(compact=False), encoding="utf-8")

    eb = build_model(shear3d=False)
    (OUT / (stem + "_eb.dat")).write_text(eb.to_dat(compact=False), encoding="utf-8")

    apdl = spec3d_to_apdl(m, jobname=job, element="BEAM188",
                          title=CASE["title"], orient_nodes=True,
                          section_form="RECT")
    (OUT / (stem + ".inp")).write_text(apdl, encoding="ascii")
    log.append("[GEN ] SHEAR3D dat + EB baseline dat + BEAM188 SHZ=kappa inp")
    if generate_only:
        (OUT / "run_log.txt").write_text(
            "\n".join(log + ["[generate-only]"]) + "\n", encoding="utf-8")
        return True

    rc_eb = _run([FEM_EXE, stem + "_eb.dat", "--shear3d-detail"],
                 OUT, log, "FEM-EB")
    rc_fem = _run([FEM_EXE, stem + ".dat", "--shear3d-detail"],
                  OUT, log, "FEM-TIMO")
    rc_ans = _run([ANSYS_EXE, "-b", "-j", job, "-i", stem + ".inp",
                   "-o", job + ".out"], OUT, log, "ANSYS")
    if rc_eb or rc_fem or rc_ans:
        (OUT / "run_log.txt").write_text("\n".join(log) + "\n", encoding="utf-8")
        print("[FAIL] FEM-EB={} FEM-TIMO={} ANSYS={}".format(
            rc_eb, rc_fem, rc_ans))
        return False

    fem_eb = parse_fem_report_3d(OUT / (stem + "_eb.report.txt"))
    fem = parse_fem_report_3d(OUT / (stem + ".report.txt"))
    disp = parse_ansys_csv_3d(OUT / (stem + "_ansys_disp.csv"))
    nerr, nwarn = _ansys_errors(OUT / (stem + "_ansys.out"), log)
    detail = _shear_detail(OUT / (stem + ".shear3d.txt"))
    detail_eb = _shear_detail(OUT / (stem + "_eb.shear3d.txt"))

    tip = N_ELEM + 1
    u_eb = abs(fem_eb["disp"][tip][2])
    u_fem = abs(fem["disp"][tip][2])
    u_ans = abs(disp[tip][2]) if tip in disp else float("nan")

    rows: list[tuple[str, float, float, float]] = [
        ("EB 默认端挠度 vs 闭式", u_eb, th["eb"], 1e-6),
        ("Timoshenko 端挠度 vs 闭式", u_fem, th["timo"], 1e-5),
        ("Timoshenko 端挠度 vs BEAM188", u_fem, u_ans, 5e-3),
        ("PHIY", float(detail.get("PHIY", 0.0)), th["phi_y"], 1e-8),
        ("NELEM 明细", float(detail.get("NELEM", 0.0)), float(N_ELEM), 0.0),
        ("剪切增量占 EB 比", (u_fem - u_eb) / u_eb,
         th["shear"] / th["eb"], 1e-5),
    ]
    # 逐节点竖向位移与转角：20 单元已越过 BEAM188 剪切锁定区。
    for nid in sorted(fem["disp"]):
        rows.append(("节点{} UZ vs BEAM188".format(nid),
                     float(fem["disp"][nid][2]),
                     float(disp.get(nid, [0] * 6)[2]), 5e-3))
        rows.append(("节点{} ROTY vs BEAM188".format(nid),
                     float(fem["disp"][nid][4]),
                     float(disp.get(nid, [0] * 6)[4]), 5e-3))

    fails = [(lab, a, b) for lab, a, b, rt in rows
             if not _close(a, b, rt, 1e-8)]
    ok = (not fails and nerr == 0 and nwarn == 0
          and "ERROR" not in detail_eb)

    rep = [
        "=" * 88,
        "CB3D32 3D Timoshenko 悬臂：独立闭式 + ANSYS BEAM188 真对拍",
        "=" * 88,
        "确定性报告（无墙上时钟）",
        "模型: " + CASE["desc"],
        "截面: A={:.6g} m2, IY={:.8g} m4, G={:.8g} Pa, kappa={:.8g}".format(
            A, IY, G, KAPPA),
        "闭式: EB={:.10g} m, 剪切项={:.10g} m, Timoshenko={:.10g} m".format(
            th["eb"], th["shear"], th["timo"]),
        "",
        "【1】逐值锚点",
    ]
    worst = 0.0
    for lab, a, b, rt in rows:
        d = abs(a - b) / max(1e-12, abs(b))
        worst = max(worst, d)
        rep.append("  {:<34s} FEM {:>14.8g}  ref/ANSYS {:>14.8g}  rel={:.2e} {}".format(
            lab, a, b, d, "PASS" if d <= rt or abs(a - b) <= 1e-8 else "FAIL"))
    rep += [
        "",
        "【2】口径声明（能力矩阵不升 Y）",
        "  本算例为 20 单元悬臂的单元级验证；不覆盖全桥、施工阶段、",
        "  dφ-κ0 耦合或 3D 高级组合。BEAM188 SHZ=5/6 与 FEM ASZ=kappa*A",
        "  同源，但商业单元离散误差按 5e-3 量化带登记，不冒充严格逐位。",
        "",
        "【3】ANSYS 日志与链路",
        "  errors={} warnings={}；FEM-EB={} FEM-TIMO={} ANSYS={}".format(
            nerr, nwarn, rc_eb, rc_fem, rc_ans),
        "  最大相对差 {:.2e}；逐值 {} 项".format(worst, len(rows)),
        "",
        "总判定: {} —— {} 项逐值对拍".format("PASS" if ok else "FAIL", len(rows)),
        "=" * 88,
    ]
    (OUT / "compare_report.txt").write_text("\n".join(rep) + "\n", encoding="utf-8")
    (OUT / "manifest.txt").write_text("\n".join([
        "CB3D32 B3 3D Timoshenko ANSYS BEAM188 对拍归档",
        "复现: " + sys.executable + " " + str(Path(__file__).resolve()),
        "档位: A（独立闭式解 + ANSYS BEAM188 真跑；仅单元级能力，不升能力矩阵）",
        "开关: SHEAR3D=1 + ASY/ASZ/KY/KZ；默认 EB 基线逐位保留",
    ]) + "\n", encoding="utf-8")
    (OUT / "run_log.txt").write_text("\n".join(log) + "\n", encoding="utf-8")
    print("\n".join(rep[-8:]))
    return ok


def main() -> int:
    ap = argparse.ArgumentParser(description="B3 3D Timoshenko ANSYS 对拍")
    ap.add_argument("--case", default="all", choices=["all", "CB3D32"])
    ap.add_argument("--generate-only", action="store_true")
    args = ap.parse_args()
    ok = run_case(generate_only=args.generate_only)
    print("  CB3D32 : {}".format("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
