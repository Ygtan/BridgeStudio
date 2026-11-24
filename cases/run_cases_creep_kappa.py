#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CB3D31 — B2c dφ-κ0 龄期松弛耦合：前处理 → FEM 真跑 → 两步闭式对拍。

模型：10 m 悬臂单 BEAM，K0Z=0.01 1/m，tκ=7 d；阶段 1 在 t=7 d 施加端弯矩
M=22222.222... N·m，阶段 2 到 t=28 d 无新增荷载。φ0=1、βH=7、power=0.3、
χ=0.8，K0COUPLE=1。

耦合口径（与 FEM 第 48 项 CTest 同源）：
    φκ(t)=φ0·((t−tκ)/(βH+t−tκ))^power
    Eeff(t)=E/(1+χ·φκ(t))
    θ(t)=κ0·L + M·L/(E·I)·[1+χ·φκ(t)]
旧 DPHI 等效荷载在耦合下关闭，避免 χφ 与 Δφ 双计；另跑一份不带 K0COUPLE
的默认口径，证明 opt-in 边界与旧行为仍可复现。

本算例为独立两步闭式 + FEM 真跑，无商业软件对拍，按 C 档保守登记；能力矩阵仍 P 不升 Y。
"""
from __future__ import annotations

import argparse
import json
import math
import os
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
    Element3D, Boundary3D, Stage3D, NodalLoad3D, validate_model_3d,
)

FEM_PROBE = ENV.fem_eigen_dir / "build" / "creep_kappa_probe.exe"
OUT = HERE / "CB3D31_creep_kappa"

CASE = dict(case="CB3D31_creep_kappa", stem="cb3d31_creep_kappa", code="CB3D31")
L = 10.0
E = 2.0e6
I = 1.0
M = 22222.2222222222
K0Z = 0.01
CHI = 0.8
PHI0 = 1.0
BETA_H = 7.0
POWER = 0.3
T0 = T_K0 = 7.0
T1, T2 = 7.0, 28.0


def phi_kappa(t: float) -> float:
    dt = max(0.0, t - T_K0)
    if dt <= 0.0:
        return 0.0
    return PHI0 * (dt / (BETA_H + dt)) ** POWER


def build_model(*, coupled: bool) -> ModelSpec3D:
    m = ModelSpec3D(
        title=CASE["title"] if "title" in CASE else
              "CB3D31 dphi-kappa0 age coupling",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=L, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=E)],
        reals=[RealConst3D(id=1, A=1.0, IY=I, IZ=I, J=1.0, G=1.0e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2,
                            k0z=K0Z, k0_age=T_K0)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
        stages=[
            Stage3D(id=1, activate=[1],
                    loads=[NodalLoad3D(node=2, dof=6, value=M)], time=T1),
            Stage3D(id=2, activate=[1], time=T2),
        ],
        creep_phi0=PHI0, creep_t0=T0, creep_beta_h=BETA_H,
        creep_power=POWER, creep_chi=CHI,
        k0_creep_couple=coupled, k0_creep_t=T_K0,
    )
    errs, _ = validate_model_3d(m)
    if errs:
        raise ValueError("ModelSpec3D 校验未通过: " + "; ".join(errs))
    return m


def parse_probe(text: str) -> dict:
    out: dict = {"u": {}, "eeff": {}, "conv": False, "nstages": 0}
    section = ""
    for line in text.splitlines():
        if line == "[STAGE]":
            section = "stage"
            continue
        if line == "[U]":
            section = "u"
            continue
        if line == "[EEFF]":
            section = "eeff"
            continue
        if line == "[END]":
            section = ""
            continue
        if line.startswith("CONVERGED="):
            head = line.split()
            out["conv"] = head[0].split("=")[1] == "1"
            out["nstages"] = int(head[1].split("=")[1])
            continue
        tok = line.split()
        if section == "u":
            out["u"][(int(tok[0]), int(tok[1]), int(tok[2]))] = float(tok[3])
        elif section == "eeff":
            kv = {p.split("=")[0]: float(p.split("=")[1])
                  for p in tok[2:] if "=" in p}
            out["eeff"][(int(tok[0]), int(tok[1]))] = kv
    return out


def run_probe(dat: Path, out: Path, log: list[str]) -> dict:
    if not FEM_PROBE.exists():
        raise FileNotFoundError("FEM 探针不存在: " + str(FEM_PROBE))
    cmd = [str(FEM_PROBE), str(dat), str(out)]
    log.append("$ " + " ".join(cmd))
    cp = subprocess.run(cmd, cwd=str(HERE), capture_output=True, text=True,
                        encoding="utf-8", errors="replace", timeout=300)
    log.append("exit={} {}".format(cp.returncode, (cp.stderr or "").strip()[:100]))
    if cp.returncode != 0:
        raise RuntimeError("FEM 探针失败: " + (cp.stderr or cp.stdout))
    return parse_probe(out.read_text(encoding="utf-8"))


def rel(a: float, b: float) -> float:
    return abs(a - b) / max(abs(b), 1e-12)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", default="all")
    ap.add_argument("--generate-only", action="store_true")
    args = ap.parse_args()
    if args.case not in ("all", CASE["case"]):
        return 0
    OUT.mkdir(parents=True, exist_ok=True)
    log: list[str] = []

    stem = CASE["stem"]
    coupled = build_model(coupled=True)
    legacy = build_model(coupled=False)
    dat_c = OUT / f"{stem}.dat"
    dat_o = OUT / f"{stem}_off.dat"
    dat_c.write_text(coupled.to_dat(compact=False), encoding="utf-8")
    dat_o.write_text(legacy.to_dat(compact=False), encoding="utf-8")
    (OUT / f"{stem}.model.json").write_text(
        json.dumps(json.loads(coupled.model_dump_json()), ensure_ascii=False,
                   indent=2) + "\n", encoding="utf-8")

    rows: list[tuple[str, float, float, float]] = []
    checks: list[bool] = []
    if not args.generate_only:
        pc = run_probe(dat_c, OUT / f"{stem}.probe.txt", log)
        po = run_probe(dat_o, OUT / f"{stem}_off.probe.txt", log)

        p2 = phi_kappa(T2)
        theta_m1 = M * L / (E * I)
        theta1_ref = K0Z * L + theta_m1
        theta2_ref = K0Z * L + theta_m1 * (1.0 + CHI * p2)
        theta2_off_ref = K0Z * L + theta_m1 * (1.0 + p2)
        eeff2_ref = E / (1.0 + CHI * p2)

        def anchor(name: str, got: float, ref: float, tol: float) -> None:
            ok = rel(got, ref) <= tol
            rows.append((name, got, ref, rel(got, ref)))
            checks.append(ok)

        anchor("耦合阶段1端转角 θ=κ0L+ML/EI",
               pc["u"].get((1, 2, 6), 0.0), theta1_ref, 1e-9)
        anchor("耦合阶段2端转角（两步解析解）",
               pc["u"].get((2, 2, 6), 0.0), theta2_ref, 1e-9)
        anchor("阶段2 φκ 龄期闭式",
               pc["eeff"].get((2, 1), {}).get("PHI", 0.0), p2, 1e-9)
        anchor("阶段2 Eeff=E/(1+χφκ)",
               pc["eeff"].get((2, 1), {}).get("EEFF", 0.0), eeff2_ref, 1e-9)
        anchor("仅 κ0 自平衡：Eeff 变而 θ 不漂",
               pc["u"].get((2, 2, 6), 0.0) - theta_m1 * (1.0 + CHI * p2),
               K0Z * L, 1e-9)
        anchor("默认口径阶段2仍走旧 Δφ",
               po["u"].get((2, 2, 6), 0.0), theta2_off_ref, 1e-9)
        anchor("默认口径 Eeff 未随龄期改写",
               po["eeff"].get((2, 1), {}).get("EEFF", 0.0), E, 1e-12)
        checks.append(bool(pc["conv"] and po["conv"]
                           and pc["nstages"] == 2 and po["nstages"] == 2))
        rows.append(("两工况两阶段均收敛", float(pc["conv"] and po["conv"]), 1.0, 0.0))

    ok = bool(checks) and all(checks)
    rep: list[str] = [
        "=" * 88,
        "CB3D31 B2c dφ-κ0 龄期松弛耦合：前处理 → FEM 真跑 → 两步解析解",
        "=" * 88,
        "确定性报告（无墙上时钟）",
        "模型: 10m 悬臂单 BEAM，K0Z=0.01，tκ=7d；t=7d 端弯矩 M，t=28d 无新增荷载",
        "闭式: φκ(28)={:.12g}；Eeff(28)={:.12g} Pa".format(
            phi_kappa(T2), E / (1.0 + CHI * phi_kappa(T2))),
        "口径: K0COUPLE=1 只走 Eeff(φκ)，旧 DPHI 荷载关闭；默认口径另跑作 opt-in 边界",
        "",
        "【1】逐值锚点",
    ]
    for name, got, ref, rr in rows:
        rep.append("  {:<38s} FEM {:>14.8g}  ref {:>14.8g}  rel={:.2e} {}".format(
            name, got, ref, rr, "PASS" if rr <= 1e-9 else "FAIL"))
    rep += [
        "",
        "【2】口径边界（能力矩阵不升 Y）",
        "  本算例是龄期耦合的两步解析锚点，不覆盖全桥/索/非线性大转动；",
        "  K0COUPLE 默认关时 .dat 不写开关，旧 Δφ 结果逐值复现。",
        "",
        "【3】链路",
        "  FEM 探针 exit=0；两工况各 2 阶段；{} 项逐值".format(len(rows)),
        "",
        "总判定: {} —— {} 项逐值对拍".format("PASS" if ok else "FAIL", len(rows)),
        "=" * 88,
    ]
    (OUT / "compare_report.txt").write_text("\n".join(rep) + "\n", encoding="utf-8")
    (OUT / "compare_report_calcbook.html").write_text(
        "<html><body><h3>CB3D31 B2c dφ-κ0 龄期耦合对拍</h3><table border='1'>"
        + "".join("<tr><td>{}</td><td>{:.8g}</td><td>{:.8g}</td><td>{:.2e}</td></tr>".format(n, g, r, rr)
                  for n, g, r, rr in rows)
        + "</table><p>总判定: " + ("PASS" if ok else "FAIL") + "</p></body></html>\n",
        encoding="utf-8")
    (OUT / "manifest.txt").write_text(
        "CB3D31 B2c dφ-κ0 龄期耦合归档\n"
        "复现: {} {}\n".format(sys.executable, Path(__file__).name)
        + "档位: C（独立两步闭式解 + FEM 真跑，无商业软件；保守登记不升能力矩阵）\n"
        + "开关: K0COUPLE=1 + K0T=7；默认口径 off 基线逐位保留\n",
        encoding="utf-8")
    log.append("总判定: " + ("PASS" if ok else "FAIL"))
    (OUT / "run_log.txt").write_text("\n".join(log) + "\n", encoding="utf-8")
    print("\n".join(rep[-6:]))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
