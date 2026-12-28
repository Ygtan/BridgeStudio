#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""2D 均匀温度荷载 Midas 对拍（P0-1）。

Midas 侧用官方 `/db/ETMP` 施加单元温度；FEM 侧用 BridgeSpec 写
`*TEMPERATURE` 后由 FEM-Eigen 2D 求解。参考量：
- 解析 N = E·A·α·ΔT；
- FEM `.result` 支座反力。

该脚本只做“均匀温度 + 两端固结”的 MVP，不扩大到梯度温度或 3D。
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CASES = ROOT / "cases"
if str(CASES) not in sys.path:
    sys.path.insert(0, str(CASES))
    sys.path.insert(0, str(ROOT / "scripts" / "verify"))  # verify_* 已迁入

from ansys_bridge import parse_fem_result  # noqa: E402
from midas_batch_compare import MidasAPI  # noqa: E402
from verify_temperature_load import DT, N_THEORY, bridge_spec  # noqa: E402
from solve_2d import solve_2d  # noqa: E402

E, A, ALPX, L = 2.0e11, 0.01, 1.2e-5, 10.0
ATOL, RTOL = 1e-2, 1e-4


def table(api: MidasAPI, ttype: str, comps: list[str], load: str):
    arg = {
        "TABLE_NAME": "cmp",
        "TABLE_TYPE": ttype,
        "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
        "LOAD_CASE_NAMES": [load],
        "COMPONENTS": comps,
    }
    r = api._req("POST", "/post/table", {"Argument": arg}, timeout=90)
    d = r["data"]
    if not r["ok"] or "error" in d:
        raise RuntimeError(f"{ttype}: {str(d)[:300]}")
    for v in d.values() if isinstance(d, dict) else []:
        if isinstance(v, dict) and "HEAD" in v and "DATA" in v:
            return [dict(zip(v["HEAD"], row)) for row in v["DATA"]]
    raise RuntimeError(f"{ttype}: no table: {str(d)[:300]}")


def build_midas(api: MidasAPI) -> Path:
    api.post("/doc/new", {})
    api.post("/db/MATL", {"Assign": {"1": {
        "TYPE": "USER", "NAME": "TEMP_MAT", "HE_SPEC": 0, "HE_COND": 0,
        "THMAL_UNIT": "C", "PLMT": 0, "P_NAME": "", "bMASS_DENS": False,
        "DAMP_RAT": 0,
        "PARAM": [{"P_TYPE": 2, "ELAST": E, "POISN": 0.3,
                   "THERMAL": ALPX, "DEN": 0.0, "MASS": 0.0}],
    }}})
    api.post("/db/SECT", {"Assign": {"1": {
        "SECTTYPE": "VALUE", "SECT_NAME": "TEMP_SEC", "CALC_OPT": False,
        "SECT_BEFORE": {
            "OFFSET_PT": "CC", "SHAPE": "SB", "USE_SHEAR_DEFORM": False,
            "USE_WARPING_EFFECT": False,
            "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0], "BUILT_FLAG": 0,
                       "STIFF": {"AREA": A, "RXX": 2e-4, "RYY": 1e-4, "RZZ": 1e-4}},
        },
    }}})
    api.post("/db/NODE", {"Assign": {
        "1": {"X": 0.0, "Y": 0.0, "Z": 0.0},
        "2": {"X": L, "Y": 0.0, "Z": 0.0},
    }})
    api.post("/db/ELEM", {"Assign": {"1": {
        "TYPE": "BEAM", "MATL": 1, "SECT": 1, "NODE": [1, 2], "ANGLE": 0.0,
    }}})
    api.post("/db/CONS", {"Assign": {
        "1": {"ITEMS": [{"ID": 1, "CONSTRAINT": "1111111"}]},
        "2": {"ITEMS": [{"ID": 1, "CONSTRAINT": "1111111"}]},
    }})
    api.post("/db/STLD", {"Assign": {"1": {
        "NAME": "TEMP", "TYPE": "D", "DESC": "uniform temperature",
    }}})
    api.post("/db/ETMP", {"Assign": {"1": {"ITEMS": [{
        "ID": 1, "LCNAME": "TEMP", "GROUP_NAME": "", "TEMP": DT,
    }]}}})
    mcb = ROOT / "out" / "midas_temperature.mcb"
    mcb.parent.mkdir(parents=True, exist_ok=True)
    api.post("/doc/saveas", {"Argument": str(mcb)})
    st, data = api.post("/doc/anal", {}, timeout=180)
    if "error" in data:
        raise RuntimeError(f"anal: {str(data['error'])[:300]}")
    return mcb


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "out" / "midas_temperature_result.json"))
    args = ap.parse_args()

    # FEM 参考：与 verify_temperature_load.py 同一模型。
    work = ROOT / "out" / "temperature_guard"
    res = solve_2d(bridge_spec(uniform=DT), out_dir=work,
                   dat_name="temp_uniform.dat", timeout=60)
    fem = parse_fem_result(Path(res.dat_path).with_suffix(".result"))
    fem_rx = sorted(abs(v) for (nid, dof), v in fem["reaction"].items() if dof == 1)

    api = MidasAPI()
    mcb = build_midas(api)
    # Midas 静力工况在结果表里的名字是 "<NAME>(ST)"，不是 DB 里的 NAME。
    rows = table(api, "REACTIONG", ["Node", "Load", "FX", "FY", "MZ"], "TEMP(ST)")
    midas_rx = sorted(abs(float(r["FX"])) for r in rows
                      if float(r["FX"]) != 0.0)

    checks = []
    checks.append(("FEM 两项反力", len(fem_rx) == 2))
    checks.append(("Midas 两项反力", len(midas_rx) == 2))
    checks.append(("FEM=解析", bool(fem_rx)
                   and all(abs(v - N_THEORY) <= ATOL + RTOL * N_THEORY
                           for v in fem_rx)))
    checks.append(("Midas=解析", bool(midas_rx)
                   and all(abs(v - N_THEORY) <= ATOL + RTOL * N_THEORY
                           for v in midas_rx)))
    checks.append(("Midas=FEM", bool(midas_rx and fem_rx)
                   and all(abs(a - b) <= ATOL + RTOL * max(abs(a), abs(b))
                           for a, b in zip(midas_rx, fem_rx))))

    worst = max((abs(a - b) / max(abs(a), abs(b), 1.0)
                 for a, b in zip(midas_rx or [0.0], fem_rx or [0.0])), default=0.0)
    result = {
        "case": "TEMP_UNIFORM_2D",
        "ok": all(ok for _, ok in checks),
        "checks": len(checks),
        "bad": sum(1 for _, ok in checks if not ok),
        "theory_N": N_THEORY,
        "fem_rx": fem_rx,
        "midas_rx": midas_rx,
        "worst_rel": worst,
        "mcb": str(mcb),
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
