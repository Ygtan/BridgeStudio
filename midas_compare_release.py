#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""2D 梁端释放 Midas 对拍（P0-2）。

FEM 侧：`*RELEASE` 静态凝聚；Midas 侧：官方 `/db/FRLS`。
算例：10 m + 10 m 两跨梁，node1 固结、node3 竖向支承，node2 竖向集中力，
单元 1 的 J 端释放 Mz（铰）。Midas 结果表名 `DL(ST)`。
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
from midas_batch_compare import MidasAPI, _table_rows  # noqa: E402
from solve_2d import solve_2d  # noqa: E402
from verify_beam_release import beam_spec  # noqa: E402

ATOL_DISP, RTOL_DISP = 1e-9, 1e-3
ATOL_FORCE, RTOL_FORCE = 1e-2, 1e-4
RELEASE_FLAG = "0000010"  # [Fx,Fy,Fz,Mx,My,Mz,Mb]：释放 Mz


def build_midas(api: MidasAPI) -> Path:
    api.post("/doc/new", {})
    api.post("/db/MATL", {"Assign": {"1": {
        "TYPE": "USER", "NAME": "REL_MAT", "HE_SPEC": 0, "HE_COND": 0,
        "THMAL_UNIT": "C", "PLMT": 0, "P_NAME": "", "bMASS_DENS": False,
        "DAMP_RAT": 0,
        "PARAM": [{"P_TYPE": 2, "ELAST": 2.0e11, "POISN": 0.3,
                   "THERMAL": 0.0, "DEN": 0.0, "MASS": 0.0}],
    }}})
    api.post("/db/SECT", {"Assign": {"1": {
        "SECTTYPE": "VALUE", "SECT_NAME": "REL_SEC", "CALC_OPT": False,
        "SECT_BEFORE": {
            "OFFSET_PT": "CC", "SHAPE": "SB", "USE_SHEAR_DEFORM": False,
            "USE_WARPING_EFFECT": False,
            "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0], "BUILT_FLAG": 0,
                       "STIFF": {"AREA": 0.01, "RXX": 2e-4,
                                 "RYY": 1e-4, "RZZ": 1e-4}},
        },
    }}})
    api.post("/db/NODE", {"Assign": {
        "1": {"X": 0.0, "Y": 0.0, "Z": 0.0},
        "2": {"X": 10.0, "Y": 0.0, "Z": 0.0},
        "3": {"X": 20.0, "Y": 0.0, "Z": 0.0},
    }})
    api.post("/db/ELEM", {"Assign": {
        "1": {"TYPE": "BEAM", "MATL": 1, "SECT": 1, "NODE": [1, 2], "ANGLE": 0},
        "2": {"TYPE": "BEAM", "MATL": 1, "SECT": 1, "NODE": [2, 3], "ANGLE": 0},
    }})
    api.post("/db/CONS", {"Assign": {
        "1": {"ITEMS": [{"ID": 1, "CONSTRAINT": "1111110"}]},
        "2": {"ITEMS": [{"ID": 1, "CONSTRAINT": "0011100"}]},
        "3": {"ITEMS": [{"ID": 1, "CONSTRAINT": "0111100"}]},
    }})
    api.post("/db/STLD", {"Assign": {"1": {
        "NAME": "DL", "TYPE": "D", "DESC": "beam release",
    }}})
    api.post("/db/CNLD", {"Assign": {"2": {"ITEMS": [{
        "ID": 1, "LCNAME": "DL", "GROUP_NAME": "", "FY": -10000.0,
    }]}}})
    api.post("/db/FRLS", {"Assign": {"1": {"ITEMS": [{
        "ID": 1, "GROUP_NAME": "", "bVALUE": False,
        "FLAG_I": "0000000", "VALUE_I": [0.0] * 7,
        "FLAG_J": RELEASE_FLAG, "VALUE_J": [0.0] * 7,
    }]}}})
    mcb = ROOT / "out" / "midas_beam_release.mcb"
    mcb.parent.mkdir(parents=True, exist_ok=True)
    api.post("/doc/saveas", {"Argument": str(mcb)})
    st, data = api.post("/doc/anal", {}, timeout=180)
    if "error" in data:
        raise RuntimeError(f"anal: {str(data['error'])[:300]}")
    return mcb


def close(a: float, b: float, atol: float, rtol: float) -> bool:
    return abs(a - b) <= atol + rtol * max(abs(a), abs(b))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "out" / "midas_release_result.json"))
    args = ap.parse_args()

    out = ROOT / "out" / "beam_release_guard"
    res = solve_2d(beam_spec(), out_dir=out,
                   dat_name="beam_release.dat", timeout=60)
    fem = parse_fem_result(Path(res.dat_path).with_suffix(".result"))

    api = MidasAPI()
    mcb = build_midas(api)
    drows = _table_rows(api, "DISPLACEMENTG",
                        ["Node", "DX", "DY", "DZ", "RX", "RY", "RZ"],
                        unit={"DIST": "M"})
    rrows = _table_rows(api, "REACTIONG", ["Node", "FX", "FY", "MZ"])
    md = {int(float(r["Node"])): r for r in drows}
    mr = {int(float(r["Node"])): r for r in rrows}

    checks: list[tuple[str, bool]] = []
    for nid, fld, key in ((2, "DY", "v"), (2, "RZ", "rot"),
                          (3, "RZ", "rot")):
        if nid in md and nid in fem["disp"]:
            checks.append((f"N{nid}-{fld}", close(float(md[nid][fld]),
                                                  fem["disp"][nid][key],
                                                  ATOL_DISP, RTOL_DISP)))
        else:
            checks.append((f"N{nid}-{fld}", False))
    for (nid, dof), ref in sorted(fem["reaction"].items()):
        fld = {1: "FX", 2: "FY", 3: "MZ"}.get(dof)
        if not fld or nid not in mr or abs(ref) < 1e-6:
            continue
        checks.append((f"N{nid}-{fld}", close(float(mr[nid][fld]), ref,
                                              ATOL_FORCE, RTOL_FORCE)))

    worst = 0.0
    for name, ok in checks:
        if not ok:
            continue
    result = {
        "case": "BEAM_END_RELEASE_2D",
        "ok": all(ok for _, ok in checks),
        "checks": len(checks),
        "bad": sum(1 for _, ok in checks if not ok),
        "release_flag_j": RELEASE_FLAG,
        "detail": {name: ok for name, ok in checks},
        "mcb": str(mcb),
    }
    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n",
                        encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
