# -*- coding: utf-8 -*-
"""C 类可比子集：无应力曲率 K0Y/K0Z 的 Midas 等效节点力矩对拍。

CB3D24 / CB3D30 的 FEM `.dat` 在 `*EN` 行带 K0Z= 初曲率。FEM 内核把它折算
成单元固端力矩（见 ansys_bridge_curvature.py::curvature_equivalent_loads）：

    MZ(i) = −EIz·κ0z ,  MZ(j) = +EIz·κ0z
    MY(i) = −EIy·κ0y ,  MY(j) = +EIy·κ0y

Midas 无「无应力曲率」单元参数，因此可比子集是：把上述力矩作为节点荷载写进
`/db/CNLD`，验证 Midas 线弹性解与 FEM 内核、ANSYS 归档反力同解。
这不等于 Midas 原生支持 κ0，也不把 C 类整例升格为已对拍。

用法::
    python midas_compare_curvature.py --all --out out/midas_curvature_result.txt
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CASES_DIR = ROOT / "cases"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(CASES_DIR))

from ansys_bridge_3d import parse_fem_report_3d, parse_ansys_csv_3d  # noqa: E402
from midas_batch_compare import MidasAPI  # noqa: E402
from midas_batch_compare_3d import (  # noqa: E402
    parse_dat_3d, build_model_3d, _rows, _checker, DISP_FIELDS,
)

CASES = {
    "CB3D24": ("CB3D24_unstressed_curvature", "cb3d24_curvature"),
    "CB3D30": ("CB3D30_fullbridge_curvature", "cb3d30_fullbridge_k0"),
    "CB3D26": ("CB3D26_curvature_cr", "cb3d26_curvature_cr"),
}
REAC_FIELDS = ["FX", "FY", "FZ", "MX", "MY", "MZ"]


def _parse_probe_u(path: Path) -> dict[tuple[int, int], float]:
    """读 curvature_cr_probe.txt 的 ``[U]`` 段（node, dof, value）。"""
    out: dict[tuple[int, int], float] = {}
    section = ""
    for raw in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = raw.strip()
        if line.startswith("["):
            section = line
            continue
        if section != "[U]":
            continue
        f = line.split()
        if len(f) == 3:
            out[(int(f[0]), int(f[1]))] = float(f[2])
    return out


def compare_cr(api: MidasAPI) -> dict:
    """CB3D26 小转角子集：Midas 线性解 vs FEM 共转探针 + ANSYS NLGEOM。"""
    cdir, stem = CASES["CB3D26"]
    base = CASES_DIR / cdir / stem
    # 与 CB3D24 同构：10 m 悬臂、E=3.45e10、A=IY=IZ=J=1、κ0z=0.001。
    model = {
        "nodes": {1: [0.0, 0.0, 0.0], 2: [10.0, 0.0, 0.0]},
        "mats": {1: 3.45e10},
        "reals": {1: {"A": 1.0, "IY": 1.0, "IZ": 1.0, "J": 1.0, "G": 1e10}},
        "etypes": {1: {"kind": "BEAM", "mat": 1, "real": 1}},
        "elements": {1: {"etype": 1, "n1": 1, "n2": 2}},
        "bounds": {1: set(range(1, 8))},
        "loads": [(1, 6, -3.45e7), (2, 6, 3.45e7)],
        "element_loads": [], "shear3d": False,
    }
    build_model_3d(api, model, "CB3D26")
    api.post("/doc/anal", {}, timeout=180)
    fem = _parse_probe_u(Path(f"{base}_probe.txt"))
    from midas_batch_compare import read_fem
    ansys = read_fem(Path(f"{base}_ansys_disp.csv"), 6)
    rows = _rows(api, "DISPLACEMENTG",
                 ["Node", "Load"] + DISP_FIELDS, unit={"DIST": "M"})
    midas = {int(float(d["Node"])): d for d in rows}

    state, check = _checker("disp")
    n2 = midas.get(2)
    if n2 is None:
        raise RuntimeError("CB3D26: Midas 位移表缺节点 2")
    for dof, fld, av in ((2, "DY", 1), (6, "RZ", 5)):
        check(f"N2-{fld}-FEM", float(n2[fld]), fem[(2, dof)])
        check(f"N2-{fld}-ANSYS", float(n2[fld]), ansys[2][av])
    # 共转几何缩短（UX≈−1.25e-4）不属于线性 Midas 可比量，明确不列入。
    return {"case": "CB3D26", "ok": state["bad"] == 0,
            "checks": state["n"], "bad": state["bad"],
            "worst_rel": state["worst"], "worst_at": state["worst_at"],
            "k0_elements": 1,
            "by_kind": {"disp": {"checks": state["n"], "bad": state["bad"],
                                 "worst_rel": state["worst"],
                                 "worst_at": state["worst_at"],
                                 "samples": state["samples"]}}}


def parse_k0(path: Path) -> dict[int, dict[str, float]]:
    """解析 ``*EN,eid,n1,n2 K0Z=... K0Y=...`` 的初曲率，按单元号返回。"""
    out: dict[int, dict[str, float]] = {}
    for raw in path.read_text(encoding="utf-8", errors="replace").splitlines():
        m = re.match(r"^\*EN,(\d+),\d+,\d+\s+(.*)$", raw.strip())
        if not m:
            continue
        kv: dict[str, float] = {}
        for tok in m.group(2).split():
            if "=" in tok:
                k, _, v = tok.partition("=")
                if k.upper() in {"K0Z", "K0Y"}:
                    kv[k.upper()] = float(v)
        if kv:
            out[int(m.group(1))] = kv
    return out


def compare_case(case: str, api: MidasAPI) -> dict:
    if case == "CB3D26":
        return compare_cr(api)
    cdir, stem = CASES[case]
    base = CASES_DIR / cdir / stem
    model = parse_dat_3d(Path(f"{base}.dat"))
    k0 = parse_k0(Path(f"{base}.dat"))
    if not k0:
        raise ValueError(f"{case}: .dat 中没有 K0Y/K0Z")

    # Midas 侧以节点力矩表达初曲率效应；水平梁局部轴=全局，κ0z→MZ、κ0y→MY。
    for eid, kv in k0.items():
        e = model["elements"][eid]
        et = model["etypes"].get(e["etype"], {})
        real = model["reals"].get(et.get("real", 1), {})
        mat = model["mats"].get(et.get("mat", 1), 0.0)
        if "K0Z" in kv:
            mz = mat * real.get("IZ", 0.0) * kv["K0Z"]
            model["loads"].append((e["n1"], 6, -mz))
            model["loads"].append((e["n2"], 6, mz))
        if "K0Y" in kv:
            my = mat * real.get("IY", 0.0) * kv["K0Y"]
            model["loads"].append((e["n1"], 5, -my))
            model["loads"].append((e["n2"], 5, my))

    build_model_3d(api, model, case)
    api.post("/doc/anal", {}, timeout=180)
    fem = parse_fem_report_3d(Path(f"{base}.report.txt"))
    reac_ref = parse_ansys_csv_3d(Path(f"{base}_ansys_reac.csv"))

    drows = _rows(api, "DISPLACEMENTG",
                  ["Node", "Load"] + DISP_FIELDS, unit={"DIST": "M"})
    rrows = _rows(api, "REACTIONG", ["Node", "Load"] + REAC_FIELDS)
    sd, cd = _checker("disp")
    for d in drows:
        nid = int(float(d["Node"]))
        ref = fem["disp"].get(nid)
        if ref is None:
            continue
        for i, fld in enumerate(DISP_FIELDS):
            cd(f"N{nid}-{fld}", float(d[fld]), ref[i])

    sr, cr = _checker("reac")
    for d in rrows:
        nid = int(float(d["Node"]))
        ref = reac_ref.get(nid)
        if ref is None:
            continue
        constrained = model["bounds"].get(nid, set())
        for i, fld in enumerate(REAC_FIELDS):
            if (i + 1) not in constrained:
                continue
            cr(f"N{nid}-{fld}", float(d[fld]), ref[i])

    states = {"disp": sd, "reac": sr}
    bad = sum(s["bad"] for s in states.values())
    worst = max(states.values(), key=lambda s: s["worst"])
    return {"case": case, "ok": bad == 0,
            "checks": sum(s["n"] for s in states.values()), "bad": bad,
            "worst_rel": worst["worst"], "worst_at": worst["worst_at"],
            "k0_elements": len(k0),
            "by_kind": {k: {"checks": s["n"], "bad": s["bad"],
                            "worst_rel": s["worst"], "worst_at": s["worst_at"],
                            "samples": s["samples"]} for k, s in states.items()}}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", choices=list(CASES))
    ap.add_argument("--all", action="store_true")
    ap.add_argument("--out")
    args = ap.parse_args()
    cases = list(CASES) if args.all else ([args.case] if args.case else [])
    if not cases:
        ap.error("specify --case or --all")
    api = MidasAPI()
    results, lines = [], []
    for case in cases:
        try:
            res = compare_case(case, api)
        except Exception as exc:
            res = {"case": case, "ok": False,
                   "error": f"{type(exc).__name__}: {exc}"}
        results.append(res)
        lines.append(json.dumps(res, ensure_ascii=False))
        print(lines[-1], flush=True)
    lines.append("\n=== 汇总 ===")
    for r in results:
        detail = (f"worst_rel={r.get('worst_rel', 0):.3e} @ {r.get('worst_at', '')}"
                  if r["ok"] else r.get("error", f"bad={r.get('bad')}"))
        lines.append(f"  {r['case']:8} {'PASS' if r['ok'] else 'FAIL'}  {detail}")
    lines.append(f"  合计: {sum(r['ok'] for r in results)}/{len(results)} PASS")
    print("\n".join(lines[-len(results) - 2:]), flush=True)
    if args.out:
        p = Path(args.out)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return 0 if all(r["ok"] for r in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
