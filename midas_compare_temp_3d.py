#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""3D 温度荷载 FEM↔解析专项对拍（补齐 3D 温度内核入口，对标 Midas ETMP/GTMP）。

背景：2D 均匀/梯度温度已与 Midas `/db/ETMP` `/db/GTMP` 对拍（报告 §3.4/§25），
但 FEM-Eigen 3D 此前没有热膨胀系数 α 入口。本轮在内核加 opt-in 温度通道
（`*TEMPERATURE` / `*ELEMENT_TEMPERATURE` + `*R ALPHA=/H=`），本脚本做
bridge-spec 层真跑 + 闭式锚点验证。

四个工程场景（10 m 梁，E=2e11、A=0.01、Iy=1e-4、h=1 m、α=1.2e-5/℃、ΔT=20℃）：
- 简支梁均匀升温：自由伸长 ux(L)=αΔT·L，轴力 N=0（无约束不生轴力）；
- 两端固结均匀升温：轴力 N=−EAαΔT（压）；
- 两端固结梯度升温：端弯矩 My=−EIyαΔT/h；
- 单元温度 UNIFORM 与全局 *TEMPERATURE 等价。

3D 弯矩项符号与数学梁公式反号（与 κ0y / §27/§29 同口径），故 My 期望为负。
Midas 本体 `/db/ETMP` `/db/GTMP` 3D 真跑为可选证据（--with-midas），本机 API
通道当前不可用（client does not exist）时 SKIP，不虚报 Midas 逐值一致。
离线守卫见 `cases/verify_midas_temp_3d.py`。
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CASES = ROOT / "cases"
for p in (CASES, ROOT):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from beam7_results import report_exe  # noqa: E402
from model_spec_3d import (Boundary3D, Element3D, ElementTemp3D,
                           ElemTypeDef3D, Material3D, ModelSpec3D,
                           Node3D, RealConst3D)  # noqa: E402

E = 2.0e11
A = 0.01
IY = 1.0e-4
IZ = 1.0e-4
JJ = 2.0e-4
H = 1.0
AL = 1.2e-5
DT = 20.0
L = 10.0
ATOL = 1e-8
RTOL = 1e-6
CASE = "TEMP_3D"
MSYS_BIN = os.environ.get("MSYS_BIN", r"C:\msys64\mingw64\bin")


def fixed_boundaries() -> list[Boundary3D]:
    return [Boundary3D(node=1, dofs=(1, 6), value=0.0),
            Boundary3D(node=3, dofs=(1, 6), value=0.0)]


def simple_boundaries() -> list[Boundary3D]:
    # 简支：约束 3 个平动 + 扭转，弯曲转角自由，允许自由热伸长。
    return [Boundary3D(node=1, dofs=(1, 3), value=0.0),
            Boundary3D(node=1, dofs=(4, 4), value=0.0),
            Boundary3D(node=3, dofs=(2, 3), value=0.0),
            Boundary3D(node=3, dofs=(4, 4), value=0.0)]


def make_model(boundaries: list[Boundary3D], *, uniform: float | None = None,
               elem_temps: list[ElementTemp3D] | None = None) -> ModelSpec3D:
    kw: dict = {}
    if uniform is not None:
        kw["uniform_temperature"] = uniform
    if elem_temps:
        kw["element_temperatures"] = elem_temps
    return ModelSpec3D(
        title="temp3d",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=L / 2, y=0.0, z=0.0),
               Node3D(id=3, x=L, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=E, dens=0.0)],
        reals=[RealConst3D(id=1, A=A, IY=IY, IZ=IZ, J=JJ,
                           G=E / 2.6, ALPHA=AL, H=H)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=1, n1=2, n2=3)],
        boundaries=boundaries,
        **kw,
    )


def parse_report(text: str) -> tuple[dict[int, list[float]], dict[int, dict]]:
    disp: dict[int, list[float]] = {}
    elem: dict[int, dict] = {}
    section = ""
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("节点位移"):
            section = "disp"; continue
        if line.startswith("单元内力"):
            section = "elem"; continue
        parts = line.split()
        if section == "disp" and len(parts) >= 7:
            try:
                disp[int(parts[0])] = [float(x) for x in parts[1:7]]
            except ValueError:
                pass
        elif section == "elem" and len(parts) >= 2:
            kv = {}
            for tok in parts[2:]:
                if "=" in tok:
                    k, v = tok.split("=", 1)
                    try:
                        kv[k] = float(v)
                    except ValueError:
                        pass
            try:
                elem[int(parts[0])] = kv
            except ValueError:
                pass
    return disp, elem


def run_case(out: Path, name: str, model: ModelSpec3D, exe: Path) -> dict:
    dat = (out / f"{name}.dat").resolve()
    dat.write_text(model.to_dat(), encoding="utf-8")
    env = os.environ.copy()
    env["PATH"] = MSYS_BIN + os.pathsep + env.get("PATH", "")
    proc = subprocess.run([str(exe), dat.name], cwd=str(out), env=env,
                          capture_output=True, text=True, encoding="utf-8",
                          errors="replace", timeout=120)
    if proc.returncode != 0:
        raise RuntimeError(f"{name} 求解失败: {proc.stderr[-300:]}")
    rp = dat.with_suffix(".report.txt")
    disp, elem = parse_report(rp.read_text(encoding="utf-8", errors="replace"))
    n3 = disp.get(3, [0.0] * 6)
    e1 = elem.get(1, {})
    return {
        "ux_free": n3[0] if len(n3) > 0 else 0.0,
        "uz_free": n3[2] if len(n3) > 2 else 0.0,
        "roty_free": n3[4] if len(n3) > 4 else 0.0,
        "N_i": float(e1.get("N", 0.0)),
        "My_i": float(e1.get("My", 0.0)),
        "dat": str(dat),
    }


def close(a: float, b: float) -> bool:
    return math.isclose(float(a), float(b), rel_tol=RTOL, abs_tol=ATOL)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "out" / "midas_temp_3d_result.json"))
    ap.add_argument("--with-midas", action="store_true",
                    help="尝试 Midas 3D 温度真跑（当前 API 不可用则 SKIP）")
    args = ap.parse_args()

    exe = report_exe()
    out = Path(ROOT / "out" / "temp3d_guard")
    out.mkdir(parents=True, exist_ok=True)

    th = {
        "free_axial_N": AL * DT * L,
        "fixed_axial_N": -E * A * AL * DT,
        "fixed_grad_My": -E * IY * AL * DT / H,
    }

    simple_u = run_case(out, "simple_uniform",
                        make_model(simple_boundaries(), uniform=DT), exe)
    fixed_u = run_case(out, "fixed_uniform",
                       make_model(fixed_boundaries(), uniform=DT), exe)
    fixed_g = run_case(out, "fixed_grad",
                       make_model(fixed_boundaries(),
                                  elem_temps=[ElementTemp3D(
                                      elements="1-2", kind="GRADIENT", dT=DT)]), exe)
    elem_u = run_case(out, "elem_uniform",
                      make_model(fixed_boundaries(),
                                 elem_temps=[ElementTemp3D(
                                     elements="1-2", kind="UNIFORM", dT=DT)]), exe)

    checks = [
        ("简支均匀升温自由伸长=解析", close(simple_u["ux_free"], th["free_axial_N"])),
        ("简支均匀升温不生轴力", abs(simple_u["N_i"]) <= ATOL),
        ("固结均匀升温轴力=解析", close(fixed_u["N_i"], th["fixed_axial_N"])),
        ("固结均匀升温无位移", abs(fixed_u["ux_free"]) <= ATOL),
        ("固结梯度升温端弯矩=解析", close(fixed_g["My_i"], th["fixed_grad_My"])),
        ("固结梯度升温无竖向位移", abs(fixed_g["uz_free"]) <= ATOL),
        ("固结梯度升温无转角", abs(fixed_g["roty_free"]) <= ATOL),
        ("单元UNIFORM=全局温度轴力", close(elem_u["N_i"], th["fixed_axial_N"])),
    ]

    midas = {"status": "SKIP", "reason": "Midas API 未接通（client does not exist）"}
    if args.with_midas:
        try:
            from midas_api_client import MidasAPI  # noqa: E402
            api = MidasAPI()
            probe = api.get("ETMP")
            if probe.get("status") == 200:
                midas = {"status": "AVAILABLE", "note": "端点可用，需另建 3D 温度工况真跑"}
            else:
                midas = {"status": "SKIP", "reason": str(probe.get("data"))[:120]}
        except Exception as exc:  # noqa: BLE001
            midas = {"status": "SKIP", "reason": str(exc)[:120]}

    pairs = [
        (simple_u["ux_free"], th["free_axial_N"]),
        (fixed_u["N_i"], th["fixed_axial_N"]),
        (fixed_g["My_i"], th["fixed_grad_My"]),
        (elem_u["N_i"], th["fixed_axial_N"]),
    ]
    worst = max((abs(a - b) / max(abs(a), abs(b), 1.0) for a, b in pairs), default=0.0)
    result = {
        "case": CASE,
        "ok": all(ok for _, ok in checks),
        "checks": len(checks),
        "bad": sum(1 for _, ok in checks if not ok),
        "theory": th,
        "fem": {
            "simple_uniform": simple_u,
            "fixed_uniform": fixed_u,
            "fixed_grad": fixed_g,
            "elem_uniform": elem_u,
        },
        "midas": midas,
        "mapping": {"uniform": "ETMP", "gradient": "GTMP",
                    "My_sign": "FEM 弯矩项与数学梁公式反号，期望为负"},
        "worst_rel": worst,
        "detail": {name: ok for name, ok in checks},
    }
    dest = Path(args.out)
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n",
                    encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
