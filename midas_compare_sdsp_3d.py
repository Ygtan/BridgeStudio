#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""3D 支座指定位移（沉降）FEM↔Midas 专项对拍（G03 空白补齐，3D 半侧）。

FEM 侧：`ModelSpec3D.Boundary3D.value` 走 `*BOUNDARY <node> <dof> <value>`，
`example_3d_report.exe` 真跑；Midas 侧：`/db/SDSP` 指定支座位移真跑。

解析锚点（两端固结梁，右端竖向位移 Δ，沿全局 Z）：
- 跨中 |UZ| = Δ/2，跨中 |ROTY| = 1.5·Δ/L；
- 端竖向剪力 |Vz| = 12·E·I·Δ/L³，端弯矩 |My| = 6·E·I·Δ/L²。

3D 坐标映射（实测，与 2D §26 不同）：全局量同号
`DZ_midas = UZ_fem`、`RY_midas = ROTY_fem`；单元内力按既有 3D 口径反号
`Shear-z_midas = −Vz_fem`、`Moment-y_midas = −My_fem`。

结果表请求名 `SETTLE(ST)`，表内 `Load` 字段显示 `SETTLE`。
本脚本调用本机 Midas Civil NX 云端 API，CI 不跑；离线守卫见
`cases/verify_midas_sdsp_3d.py`。
"""
from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CASES = ROOT / "cases"
for p in (CASES, ROOT):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from beam7_results import report_exe  # noqa: E402
from midas_batch_compare import MidasAPI  # noqa: E402
from model_spec_3d import (Boundary3D, Element3D, ElemTypeDef3D, Material3D,
                           ModelSpec3D, Node3D, RealConst3D)  # noqa: E402

E = 2.0e11
A = 0.01
I = 1.0e-4
JJ = 2.0e-4
L = 10.0
D = 0.01
LC = "SETTLE"
ATOL = 1e-8
RTOL = 1e-6
CASE = "SDSP_SETTLEMENT_3D"


def theory() -> dict[str, float]:
    return {
        "delta_m": D,
        "uz_mid_m": D / 2.0,
        "rot_mid_rad": 1.5 * D / L,
        "shear_N": 12.0 * E * I * D / (L ** 3),
        "moment_Nm": 6.0 * E * I * D / (L ** 2),
    }


def fem_model() -> ModelSpec3D:
    return ModelSpec3D(
        title="sdsp3d_settlement",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=L / 2, y=0.0, z=0.0),
               Node3D(id=3, x=L, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=E, dens=0.0)],
        reals=[RealConst3D(id=1, A=A, IY=I, IZ=I, J=JJ, G=E / 2.6)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=1, n1=2, n2=3)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6), value=0.0),
                    Boundary3D(node=3, dofs=(1, 2), value=0.0),
                    Boundary3D(node=3, dofs=(3, 3), value=D),
                    Boundary3D(node=3, dofs=(4, 6), value=0.0)],
    )


def _parse_report(path: Path) -> tuple[dict[int, list[float]], dict[int, dict]]:
    """示例报告器同时兼容 BEAM / BEAM7 的 i 端内力行。"""
    nodes: dict[int, list[float]] = {}
    elems: dict[int, dict] = {}
    section = ""
    kv = re.compile(r"([A-Za-z][A-Za-z0-9_]*)=(\S+)")
    for raw in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = raw.strip()
        if line.startswith("节点位移"):
            section = "disp"
            continue
        if line.startswith("单元内力"):
            section = "elem"
            continue
        if line.startswith("#") or not line:
            continue
        if section == "disp":
            parts = line.split()
            if len(parts) >= 7:
                try:
                    nodes[int(parts[0])] = [float(x) for x in parts[1:7]]
                except ValueError:
                    continue
        elif section == "elem":
            parts = line.split(None, 2)
            if len(parts) < 3 or parts[1] not in ("BEAM", "BEAM7"):
                continue
            elems[int(parts[0])] = {k: float(v) for k, v in kv.findall(parts[2])
                                    if re.fullmatch(r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?", v)}
    return nodes, elems


def fem_reference() -> dict:
    out = ROOT / "out" / "sdsp3d_guard"
    out.mkdir(parents=True, exist_ok=True)
    dat = out / "sdsp3d_settlement.dat"
    dat.write_text(fem_model().to_dat(), encoding="utf-8")
    proc = subprocess.run([str(report_exe()), str(dat)], capture_output=True,
                          text=True, cwd=str(out), timeout=120)
    if proc.returncode != 0:
        raise RuntimeError(f"FEM 3D 求解失败: {proc.stdout}\n{proc.stderr}")
    nodes, elems = _parse_report(dat.with_suffix(".report.txt"))
    return {
        "uz": {str(n): nodes[n][2] for n in (1, 2, 3)},
        "rot": {str(n): nodes[n][4] for n in (1, 2, 3)},
        "shear_i": elems[1].get("Vz", 0.0),
        "moment_i": elems[1].get("My", 0.0),
        "axial_i": elems[1].get("N", 0.0),
        "torsion_i": elems[1].get("T", 0.0),
        "dat": str(dat),
    }


def table(api: MidasAPI, ttype: str, comps: list[str] | None = None) -> list[dict]:
    arg = {
        "TABLE_NAME": "cmp", "TABLE_TYPE": ttype,
        "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
        "LOAD_CASE_NAMES": [LC + "(ST)"], "COMPONENTS": comps or [],
    }
    r = api._req("POST", "/post/table", {"Argument": arg}, timeout=90)
    d = r["data"]
    if not r["ok"] or "error" in d:
        raise RuntimeError(f"{ttype}: {str(d)[:300]}")
    for v in d.values() if isinstance(d, dict) else []:
        if isinstance(v, dict) and "HEAD" in v and "DATA" in v:
            return [dict(zip(v["HEAD"], row)) for row in v["DATA"]]
    raise RuntimeError(f"{ttype}: no table: {str(d)[:300]}")


def build_and_run(api: MidasAPI) -> dict:
    api.post("/doc/saveas", {"Argument": str(ROOT / "out" / "sdsp3d_prev.mcb")})
    api.post("/doc/new", {})
    api.post("/db/MATL", {"Assign": {"1": {
        "TYPE": "USER", "NAME": "SDSP3D_MAT", "PARAM": [{
            "P_TYPE": 2, "ELAST": E, "POISN": 0.3,
            "THERMAL": 0.0, "DEN": 0.0, "MASS": 0.0}]}}})
    api.post("/db/SECT", {"Assign": {"1": {
        "SECTTYPE": "VALUE", "SECT_NAME": "SDSP3D_SEC", "CALC_OPT": False,
        "SECT_BEFORE": {"OFFSET_PT": "CC", "SHAPE": "SB",
            "USE_SHEAR_DEFORM": False, "USE_WARPING_EFFECT": False,
            "SECT_I": {"vSIZE": [1, 1, 0, 0, 0, 0, 0, 0], "BUILT_FLAG": 0,
                       "STIFF": {"AREA": A, "RXX": JJ, "RYY": I, "RZZ": I}}}}}})
    api.post("/db/NODE", {"Assign": {
        "1": {"X": 0, "Y": 0, "Z": 0},
        "2": {"X": L / 2, "Y": 0, "Z": 0},
        "3": {"X": L, "Y": 0, "Z": 0}}})
    api.post("/db/ELEM", {"Assign": {
        "1": {"TYPE": "BEAM", "MATL": 1, "SECT": 1, "NODE": [1, 2], "ANGLE": 0},
        "2": {"TYPE": "BEAM", "MATL": 1, "SECT": 1, "NODE": [2, 3], "ANGLE": 0}}})
    api.post("/db/CONS", {"Assign": {
        str(n): {"ITEMS": [{"ID": 1, "CONSTRAINT": "1111110"}]}
        for n in (1, 3)}})
    api.post("/db/STLD", {"Assign": {"1": {
        "NAME": LC, "TYPE": "D", "DESC": "3D specified displacement"}}})
    vals = [{"OPT_FLAG": k == 2, "DISPLACEMENT": D if k == 2 else 0.0}
            for k in range(6)]
    api.post("/db/SDSP", {"Assign": {"3": {"ITEMS": [{
        "ID": 1, "LCNAME": LC, "GROUP_NAME": "", "VALUES": vals}]}}})
    mcb = ROOT / "out" / "midas_sdsp3d.mcb"
    mcb.parent.mkdir(parents=True, exist_ok=True)
    api.post("/doc/saveas", {"Argument": str(mcb)})
    st, data = api.post("/doc/anal", {}, timeout=240)
    if "error" in data:
        raise RuntimeError(f"anal: {str(data['error'])[:300]}")
    disp = {str(int(float(r["Node"]))): r
            for r in table(api, "DISPLACEMENTG",
                           ["Node", "Load", "DX", "DY", "DZ", "RX", "RY", "RZ"])}
    force = {str(int(float(r["Elem"]))): r for r in table(api, "BEAMFORCE")
             if str(r.get("Part", "")).startswith("I[")}
    return {"mcb": str(mcb), "disp": disp, "force": force,
            "sdsp_db": api.get("SDSP")["data"]}


def close(a: float, b: float) -> bool:
    return abs(a - b) <= ATOL + RTOL * max(abs(a), abs(b))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "out" / "midas_sdsp3d_result.json"))
    args = ap.parse_args()

    th = theory()
    fem = fem_reference()
    api = MidasAPI()
    md = build_and_run(api)
    m_uz = {n: float(r["DZ"]) for n, r in md["disp"].items()}
    m_rot = {n: float(r["RY"]) for n, r in md["disp"].items()}
    m_shear = float(md["force"]["1"]["Shear-z"])
    m_moment = float(md["force"]["1"]["Moment-y"])
    m_axial = float(md["force"]["1"]["Axial"])

    pairs = [
        (m_uz["2"], fem["uz"]["2"]),
        (m_rot["2"], fem["rot"]["2"]),
        (m_shear, -fem["shear_i"]),
        (m_moment, -fem["moment_i"]),
    ]
    checks = [
        ("FEM 跨中位移=解析", close(fem["uz"]["2"], th["uz_mid_m"])),
        ("Midas 跨中位移=解析", close(m_uz["2"], th["uz_mid_m"])),
        ("Midas 跨中位移=FEM", close(m_uz["2"], fem["uz"]["2"])),
        ("FEM 跨中转角=解析", close(abs(fem["rot"]["2"]), th["rot_mid_rad"])),
        ("Midas 跨中转角=解析", close(abs(m_rot["2"]), th["rot_mid_rad"])),
        ("Midas 跨中转角=FEM", close(m_rot["2"], fem["rot"]["2"])),
        ("FEM I 端剪力=解析", close(abs(fem["shear_i"]), th["shear_N"])),
        ("Midas I 端剪力=解析", close(abs(m_shear), th["shear_N"])),
        ("Midas I 端剪力=-FEM", close(m_shear, -fem["shear_i"])),
        ("FEM I 端弯矩=解析", close(abs(fem["moment_i"]), th["moment_Nm"])),
        ("Midas I 端弯矩=解析", close(abs(m_moment), th["moment_Nm"])),
        ("Midas I 端弯矩=-FEM", close(m_moment, -fem["moment_i"])),
        ("指定位移节点实测=给定", close(m_uz["3"], D) and close(m_uz["1"], 0.0)),
        ("沉降不产生轴力", abs(fem["axial_i"]) <= ATOL and abs(m_axial) <= ATOL),
        ("Midas SDSP 段写入", bool(md["sdsp_db"])
         and "DISPLACEMENT" in str(md["sdsp_db"])),
    ]
    worst = max((abs(a - b) / max(abs(a), abs(b), 1.0)
                 for a, b in pairs), default=0.0)
    result = {
        "case": CASE,
        "ok": all(ok for _, ok in checks),
        "checks": len(checks),
        "bad": sum(1 for _, ok in checks if not ok),
        "theory": th,
        "fem": fem,
        "midas": {"DZ": m_uz, "RY": m_rot,
                  "Shear_z_I": m_shear, "Moment_y_I": m_moment, "Axial_I": m_axial,
                  "mcb": md["mcb"]},
        "mapping": {"DZ_midas": "UZ_fem", "RY_midas": "ROTY_fem",
                    "Shear-z_midas": "-Vz_fem", "Moment-y_midas": "-My_fem",
                    "load_case_in_request": LC + "(ST)"},
        "worst_rel": worst,
        "detail": {name: ok for name, ok in checks},
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n",
                   encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
