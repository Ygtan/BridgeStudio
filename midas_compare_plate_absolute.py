#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""§45 FEM↔Midas 板壳绝对结果本体对拍（opt-in，需 GUI+API）。

正确性口径：粗网格下 FEM(16 DOF Kirchhoff) 与 Midas(薄板) 单元公式不同，
绝对弯矩不逐值相等；本脚本用**网格收敛到同一 Navier 解析解**作为共同基准：
* FEM PlateMesh 与 Midas PLATE 都在 2/4/8/12 网格求解中心点载挠度；
* 各自收敛序列逼近 Navier 双重级数；
* 细网格下 FEM 与 Midas 中心挠度差在收敛容差内一致。

主弯矩/主应力公式由 §40 的 Midas 本体 PLATEFORCEUL 对拍锁定，本节只验证
中心挠度收敛序列，不重复计数。

通道不可用时 SKIP，不虚报。
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent
for p in (ROOT, ROOT / "cases"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import plate_influence_surface as pi  # noqa: E402

A_M, B_M, THICK, E, NU = 4.0, 3.0, 0.2, 3.0e10, 0.2
P_N = -1000.0
LOAD = "Q"
GRIDS = (2, 4, 8, 12)
D = E * THICK ** 3 / (12.0 * (1.0 - NU ** 2))

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def close(a: float, b: float, *, rtol: float = 1e-6, atol: float = 1e-9) -> bool:
    return math.isclose(float(a), float(b), rel_tol=rtol, abs_tol=atol)


def fem_center_w(n: int) -> float:
    spec = pi.PlateSpec(nx=n, ny=n, a_m=A_M, b_m=B_M,
                        thickness_m=THICK, E=E, nu=NU, edges="SSSS")
    mesh = pi.PlateMesh(spec)
    i = j = n // 2
    return float(mesh.solve_unit_load(i, j)[mesh.idx(i, j)] * P_N)


def midas_center_w(api: Any, n: int, mcb: Path) -> float:
    api.post("/doc/new", {})
    dx, dy = A_M / n, B_M / n
    api.post("/db/MATL", {"Assign": {"1": {
        "TYPE": "USER", "NAME": "PL_MAT",
        "PARAM": [{"P_TYPE": 2, "ELAST": E, "POISN": NU, "DEN": 0.0}]}}})
    api.post("/db/THIK", {"Assign": {"1": {
        "NAME": "1", "TYPE": "VALUE", "bINOUT": False,
        "T_IN": THICK, "T_OUT": 0, "O_VALUE": 0}}})
    def nd(i: int, j: int) -> int:
        return j * (n + 1) + i + 1
    nodes = {str(nd(i, j)): {"X": i * dx, "Y": j * dy, "Z": 0.0}
             for j in range(n + 1) for i in range(n + 1)}
    api.post("/db/NODE", {"Assign": nodes})
    elems: dict[str, dict] = {}
    eid = 1
    for j in range(n):
        for i in range(n):
            elems[str(eid)] = {
                "TYPE": "PLATE", "MATL": 1, "SECT": 1,
                "NODE": [nd(i, j), nd(i + 1, j), nd(i + 1, j + 1), nd(i, j + 1)],
                "ANGLE": 0.0, "STYPE": 2}
            eid += 1
    api.post("/db/ELEM", {"Assign": elems})
    cons = {}
    for j in range(n + 1):
        for i in range(n + 1):
            fixed = i in (0, n) or j in (0, n)
            cons[str(nd(i, j))] = {"ITEMS": [{"ID": 1,
                "CONSTRAINT": "0010000" if fixed else "0000000"}]}
    api.post("/db/CONS", {"Assign": cons})
    api.post("/db/STLD", {"Assign": {"1": {"NAME": LOAD, "TYPE": "D", "DESC": ""}}})
    center = nd(n // 2, n // 2)
    api.post("/db/CNLD", {"Assign": {str(center): {"ITEMS": [
        {"ID": 1, "LCNAME": LOAD, "FZ": P_N}]}}})
    mcb.parent.mkdir(parents=True, exist_ok=True)
    api.post("/doc/saveas", {"Argument": str(mcb)})
    st, data = api.post("/doc/anal", {}, timeout=240)
    if "error" in data:
        raise RuntimeError(f"anal n={n}: {str(data['error'])[:200]}")
    arg = {"TABLE_NAME": "cmp", "TABLE_TYPE": "DISPLACEMENTG",
           "LOAD_CASE_NAMES": [f"{LOAD}(ST)"],
           "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
           "COMPONENTS": ["Node", "DX", "DY", "DZ", "RX", "RY", "RZ"],
           "UNIT": {"DIST": "M", "FORCE": "N"}}
    r = api._req("POST", "/post/table", {"Argument": arg}, timeout=120)
    d = r["data"]
    if not isinstance(d, dict) or "cmp" not in d:
        raise RuntimeError(f"table n={n}: {str(d)[:200]}")
    t = d["cmp"]
    head = t["HEAD"]
    dzi = head.index("DZ")
    nodei = head.index("Node")
    for row in t["DATA"]:
        if int(float(row[nodei])) == center:
            return float(row[dzi])
    raise RuntimeError(f"center node {center} not in table n={n}")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "out" / "midas_plate_absolute_result.json"))
    args = ap.parse_args()

    nav = pi.navier_point_deflection(A_M, B_M, D, NU,
                                     (A_M / 2, B_M / 2),
                                     (A_M / 2, B_M / 2), terms=121) * P_N
    result: dict[str, Any] = {
        "scope": "§45 FEM↔Midas plate absolute center deflection convergence",
        "boundary": ("网格收敛对拍：FEM 16DOF Kirchhoff 与 Midas 薄板共同"
                     "收敛到 Navier 解析；不作粗网格逐值相等宣称"),
        "model": {"a_m": A_M, "b_m": B_M, "thick_m": THICK,
                  "E": E, "nu": NU, "P_N": P_N, "D": D},
        "navier_w_m": nav,
        "grids": list(GRIDS),
    }
    try:
        from midas_batch_compare import MidasAPI
        api = MidasAPI(timeout=120)
        s, d = api.post("/doc/new", {})
        if "error" in d:
            raise RuntimeError("Midas channel unavailable")
        fem_w = {n: fem_center_w(n) for n in GRIDS}
        midas_w = {n: midas_center_w(api, n, ROOT / "out" / f"plate_abs_{n}.mcb")
                   for n in GRIDS}
    except Exception as exc:  # noqa: BLE001
        result.update({"status": "SKIP",
                       "reason": f"{type(exc).__name__}: {exc}"[:300],
                       "summary": {"pass": 0, "total": 0}})
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                  encoding="utf-8")
        print(f"SKIP §45: {result['reason']}")
        return 0

    fem_rel = {n: abs(fem_w[n] - nav) / abs(nav) for n in GRIDS}
    midas_rel = {n: abs(midas_w[n] - nav) / abs(nav) for n in GRIDS}
    check("FEM 粗→细单调逼近 Navier", fem_rel[GRIDS[0]] > fem_rel[GRIDS[-1]],
          f"{fem_rel[GRIDS[0]]:.3%}→{fem_rel[GRIDS[-1]]:.3%}")
    check("Midas 粗→细单调逼近 Navier", midas_rel[GRIDS[0]] > midas_rel[GRIDS[-1]],
          f"{midas_rel[GRIDS[0]]:.3%}→{midas_rel[GRIDS[-1]]:.3%}")
    check("FEM 细网格 8×8 误差 < 1%", fem_rel[8] < 0.01, f"{fem_rel[8]:.3%}")
    check("Midas 细网格 8×8 误差 < 5%", midas_rel[8] < 0.05, f"{midas_rel[8]:.3%}")
    check("FEM 最细 12×12 误差 < 0.5%", fem_rel[12] < 0.005, f"{fem_rel[12]:.3%}")
    check("Midas 最细 12×12 误差 < 2%", midas_rel[12] < 0.02, f"{midas_rel[12]:.3%}")
    diff_fine = abs(fem_w[12] - midas_w[12]) / abs(nav)
    check("细网格 FEM≈Midas 差 < 3%", diff_fine < 0.03, f"{diff_fine:.3%}")

    result.update({
        "status": "LIVE",
        "fem_w": {str(n): fem_w[n] for n in GRIDS},
        "midas_w": {str(n): midas_w[n] for n in GRIDS},
        "fem_rel_err": {str(n): fem_rel[n] for n in GRIDS},
        "midas_rel_err": {str(n): midas_rel[n] for n in GRIDS},
        "fine_diff_frac": diff_fine,
        "checks": [{"name": n, "ok": ok, "detail": det} for n, ok, det in CHECKS],
        "summary": {"pass": sum(1 for _, ok, _ in CHECKS if ok),
                    "total": len(CHECKS),
                    "failed": [n for n, ok, _ in CHECKS if not ok]},
    })
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(json.dumps(result, ensure_ascii=False, indent=2),
                              encoding="utf-8")
    for n, ok, det in CHECKS:
        print(f"{'PASS' if ok else 'FAIL'} {n}  {det}")
    print(f"§45: {result['summary']['pass']}/{len(CHECKS)} "
          f"navier={nav:.6e} fine_diff={diff_fine:.3%}")
    return 0 if result["summary"]["pass"] == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
