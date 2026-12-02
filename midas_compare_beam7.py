#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""BEAM7 的 Midas 可比子集对拍（P0-3）。

FEM 侧用 BEAM7 竖向悬臂梁：纯弯曲下 φ=0、B=0，退化为 6DOF 梁。
Midas 侧用普通 6DOF BEAM，比较 51 个节点的 DX/DY/DZ/RX/RY/RZ 与
50 个单元 i 端的 N/Vy/Vz/T/My/Mz。第 7 自由度与双力矩是 FEM-only 结果，
本脚本明确登记为不可比，不把 6DOF 子集写成 A7 全量对拍通过。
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

import beam7_results as B7  # noqa: E402
from midas_batch_compare import MidasAPI, _table_rows  # noqa: E402

DISP_FIELDS = ["DX", "DY", "DZ", "RX", "RY", "RZ"]
FORCE_MAP = {"Axial": ("N", 1.0), "Shear-y": ("Vy", -1.0),
             "Shear-z": ("Vz", -1.0), "Torsion": ("T", 1.0),
             "Moment-y": ("My", -1.0), "Moment-z": ("Mz", 1.0)}
ATOL_DISP, RTOL_DISP = 1e-9, 1e-3
ATOL_FORCE, RTOL_FORCE = 1e-2, 1e-4


def close(a: float, b: float, atol: float, rtol: float) -> bool:
    return abs(a - b) <= atol + rtol * max(abs(a), abs(b))


def build_midas(api: MidasAPI, model, case: str) -> Path:
    mat = model.materials[0]
    real = model.reals[0]
    nu = mat.E / (2.0 * real.G) - 1.0 if real.G > 0 else 0.3
    api.post("/doc/new", {})
    api.post("/db/MATL", {"Assign": {"1": {
        "TYPE": "USER", "NAME": "BEAM7_SUBSET_MAT", "PARAM": [{
            "P_TYPE": 2, "ELAST": mat.E, "POISN": nu,
            "THERMAL": 0.0, "DEN": 0.0, "MASS": 0.0}]}}})
    api.post("/db/SECT", {"Assign": {"1": {
        "SECTTYPE": "VALUE", "SECT_NAME": "BEAM7_SUBSET_SEC",
        "CALC_OPT": False,
        "SECT_BEFORE": {
            "OFFSET_PT": "CC", "SHAPE": "SB",
            "USE_SHEAR_DEFORM": False,
            "USE_WARPING_EFFECT": False,
            "SECT_I": {
                "vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0],
                "BUILT_FLAG": 0,
                "STIFF": {"AREA": real.A, "RXX": real.J,
                          "RYY": real.IY, "RZZ": real.IZ}}}}}})
    api.post("/db/NODE", {"Assign": {
        str(n.id): {"X": n.x, "Y": n.y, "Z": n.z} for n in model.nodes}})
    api.post("/db/ELEM", {"Assign": {
        str(e.id): {"TYPE": "BEAM", "MATL": 1, "SECT": 1,
                    "NODE": [e.n1, e.n2], "ANGLE": 0}
        for e in model.elements}})
    # FEM 第 1 节点约束 1-7；Midas 普通梁只有前 6 个自由度，第 7 位固定写 0。
    fixed = {str(n.id): {"ITEMS": [{"ID": 1, "CONSTRAINT": "0000000"}]}
             for n in model.nodes}
    fixed["1"] = {"ITEMS": [{"ID": 1, "CONSTRAINT": "1111110"}]}
    api.post("/db/CONS", {"Assign": fixed})
    api.post("/db/STLD", {"Assign": {
        "1": {"NAME": "DL", "TYPE": "D", "DESC": case}}})
    cnld: dict[str, dict] = {}
    for ld in model.loads:
        if ld.dof > 6:
            continue
        fld = {1: "FX", 2: "FY", 3: "FZ",
               4: "MX", 5: "MY", 6: "MZ"}[ld.dof]
        item = cnld.setdefault(str(ld.node), {"ITEMS": []})
        item["ITEMS"].append({
            "ID": len(item["ITEMS"]) + 1, "LCNAME": "DL", fld: ld.value})
    api.post("/db/CNLD", {"Assign": cnld})
    mcb = ROOT / "out" / "midas_beam7_subset.mcb"
    mcb.parent.mkdir(parents=True, exist_ok=True)
    api.post("/doc/saveas", {"Argument": str(mcb)})
    st, data = api.post("/doc/anal", {}, timeout=180)
    if "error" in data:
        raise RuntimeError(f"anal: {str(data['error'])[:300]}")
    return mcb


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "out" / "midas_beam7_result.json"))
    args = ap.parse_args()

    model = B7.build_beam7_bending(n_elem=10)
    fem_dir = ROOT / "out" / "beam7_midas_subset"
    fem = B7.solve_beam7(model, out_dir=fem_dir, dat_name="beam7_bending.dat")

    api = MidasAPI()
    mcb = build_midas(api, model, "BEAM7 6DOF subset")
    drows = _table_rows(api, "DISPLACEMENTG",
                        ["Node", "Load"] + DISP_FIELDS, unit={"DIST": "M"})
    frows = _table_rows(api, "BEAMFORCE")
    md = {int(float(r["Node"])): r for r in drows}

    detail: dict[str, bool] = {}
    for d in drows:
        nid = int(float(d["Node"]))
        ref = fem["node_dof"].get(nid)
        if ref is None or len(ref) < 6:
            continue
        for i, fld in enumerate(DISP_FIELDS):
            detail[f"N{nid}-{fld}"] = close(
                float(d[fld]), ref[i], ATOL_DISP, RTOL_DISP)
    for d in frows:
        part = str(d.get("Part", ""))
        if not part.startswith("I["):
            continue
        eid = int(float(d["Elem"]))
        ref = fem["element"].get(eid)
        if ref is None:
            continue
        for fld, (key, sign) in FORCE_MAP.items():
            detail[f"E{eid}-{fld}"] = close(
                sign * float(d[fld]), ref.get(key, 0.0),
                ATOL_FORCE, RTOL_FORCE)

    phi_max = max(abs(vals[6]) for vals in fem["node_dof"].values()
                  if len(vals) > 6)
    b_max = max(abs(vals.get("B", 0.0)) for vals in fem["element"].values())
    result = {
        "case": "BEAM7_MIDAS_6DOF_SUBSET",
        "ok": bool(detail) and all(detail.values()),
        "checks": len(detail),
        "bad": sum(1 for ok in detail.values() if not ok),
        "n_disp_checks": sum(1 for k in detail if k.startswith("N")),
        "n_force_checks": sum(1 for k in detail if k.startswith("E")),
        "phi_fem_max": phi_max,
        "bimoment_fem_max": b_max,
        "warping_comparable": False,
        "bimoment_comparable": False,
        "scope_note": B7.BOUNDARY_NOTE,
        "detail": detail,
        "mcb": str(mcb),
        "fem_report": str(fem["report"]),
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n",
                   encoding="utf-8")
    print(json.dumps({k: v for k, v in result.items() if k != "detail"},
                     ensure_ascii=False))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
