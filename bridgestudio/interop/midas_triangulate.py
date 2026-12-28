# -*- coding: utf-8 -*-
"""三方一致性验证：同一组 FEM 值，同时与 ANSYS 和 Midas 逐值比对。

回答的问题是「FEM 是否同时与 ANSYS 和 Midas 相同」。做法：以 FEM-Eigen
``.result`` / ``.report.txt`` 为**唯一参考**，各取一份同一物理量：

* ANSYS 侧：读归档 ``*_disp.csv``（3D 用与 FEM 节点化荷载同口径的
  ``*_b4_disp.csv``），与 FEM 位移逐值比。
* Midas 侧：云端 API 建模求解后读 ``DISPLACEMENTG`` / ``REACTIONG``。

因此每个量都有 (FEM, ANSYS, Midas) 三列，能同时回答：
  1. FEM vs ANSYS  （自研内核 vs 商业软件 A）
  2. FEM vs Midas  （自研内核 vs 商业软件 B）
  3. ANSYS vs Midas（两个商业软件互相印证）

当前覆盖 10 个 2D 算例（FEM .result 全量位移/反力）与 CB3D01/CB3D02
（3D，FEM report 全量位移）。3D 的 FEM report 无反力段，故 3D 反力组以
ANSYS b4 反力为共同
参考，比较 ANSYS vs Midas，不冒充 FEM 反力。内力因 Midas 走一致节点荷载、
与真实分布荷载端口径不同，单独用 nodalized FEM 参考，见 2D/3D 对拍器，
不在此三方位移/反力表内。

用法::
    python midas_triangulate.py [--case CB01|...|CB3D02|--all]
                                [--out out/midas_triangulate_result.txt]
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_BS_ROOT = _Path(__file__).resolve().parents[2]
if str(_BS_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_BS_ROOT))
del _sys, _Path, _BS_ROOT
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CASES_DIR = ROOT / "cases"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(CASES_DIR))

from ansys_bridge import parse_fem_result  # noqa: E402
from ansys_bridge_3d import parse_fem_report_3d, parse_ansys_csv_3d  # noqa: E402
from ansys_bridge_truss import parse_fem_report_truss  # noqa: E402
from midas_batch_compare import (  # noqa: E402
    MidasAPI, build_model, _table_rows, read_fem,
)
from midas_batch_compare_3d import (  # noqa: E402
    parse_dat_3d, build_model_3d, DISP_FIELDS,
)
from export_2d_formats import read_mct_2d_text  # noqa: E402
from midas_compare_curvature import parse_k0  # noqa: E402

MCT_DIR = ROOT / "out" / "midas_cases"
CASES_2D = {
    "CB01": ("CB01_two_span_continuous_beam", "cb01_2span"),
    "CB02": ("CB02_three_span_continuous_beam", "cb02_3span"),
    "CB03": ("CB03_selfweight", "cb03_selfweight"),
    "CB04": ("CB04_point_loads", "cb04_point_loads"),
    "CB05": ("CB05_elastic_support", "cb05_elastic_support"),
    "NL01": ("NL01_nl_driven_two_span", "nl01_2span"),
    "NL03": ("NL03_nl_multi_point_loads", "nl03_multi_point"),
    "NL04": ("NL04_nl_mixed_supports", "nl04_mixed_support"),
    "NL05": ("NL05_nl_unequal_supports", "nl05_unequal"),
    "NL06": ("NL06_nl_partial_udl", "nl06_partial_udl"),
}
CASES_3D = {
    "CB3D01": ("CB3D01_three_span_box_beam_3d", "cb3d01_3span"),
    "CB3D02": ("CB3D02_space_effects", "cb3d02_space"),
    "CB3D03": ("CB3D03_cable_stayed_3d", "cb3d03_cable_stayed"),
    "CB3D04": ("CB3D04_arch_bridge_3d", "cb3d04_arch_bridge"),
    "CB3D06": ("CB3D06_distributed_udl", "cb3d06_udl"),
    "CB3D07": ("CB3D07_distributed_selfweight", "cb3d07_selfweight"),
    "CB3D08": ("CB3D08_trapezoidal_loads", "cb3d08_trapezoid"),
    "CB3D09": ("CB3D09_real_tower_3d", "cb3d09_real_tower"),
    "CB3D18": ("CB3D18_truss_3d", "cb3d18_truss"),
    "CB3D24": ("CB3D24_unstressed_curvature", "cb3d24_curvature"),
    "CB3D30": ("CB3D30_fullbridge_curvature", "cb3d30_fullbridge_k0"),
}
# CB3D32 的 ANSYS 普通 disp 与 FEM report 有 19 项 8.6e-03 偏差（Timoshenko
# 剪切口径不同），且归档无 b4 口径位移，不能按同荷载口径做三方，不列入。
TRUSS_CASES = {"CB3D18"}
CASES = {**CASES_2D, **CASES_3D}
ATOL, RTOL = 1e-9, 1e-3


def _cmp(name: str, fem: float, other: float) -> dict:
    diff = abs(fem - other)
    scale = max(abs(fem), abs(other))
    return {"name": name, "fem": fem, "other": other, "diff": diff,
            "rel": diff / scale if scale > 1e-9 else 0.0,
            "ok": diff <= ATOL + RTOL * scale}


def _cross(name: str, a: float, m: float, *, atol: float = ATOL,
           rtol: float = RTOL) -> dict:
    diff = abs(a - m)
    scale = max(abs(a), abs(m))
    return {"name": name, "a": a, "m": m, "diff": diff,
            "rel": diff / scale if scale > 1e-9 else 0.0,
            "ok": diff <= atol + rtol * scale}


def _summarize(case: str, groups: dict) -> dict:
    summary = {}
    for k, items in groups.items():
        bad = sum(1 for x in items if not x["ok"])
        # 与 3D 对拍器一致：反力低于 1e-2 N 的近零残差不统计 worst_rel。
        if k.startswith("reac"):
            def mag(x: dict) -> float:
                if "a" in x:
                    return max(abs(x["a"]), abs(x["m"]))
                return max(abs(x["fem"]), abs(x["other"]))

            sig = (x for x in items if mag(x) > 1e-2)
        else:
            sig = iter(items)
        worst = max((x["rel"] for x in sig), default=0.0)
        summary[k] = {"checks": len(items), "bad": bad, "worst_rel": worst}
    return {"case": case, "summary": summary,
            "ok": all(s["bad"] == 0 for s in summary.values())
                   and all(s["checks"] > 0 for s in summary.values())}


def case_2d(case: str, api: MidasAPI) -> dict:
    cdir, stem = CASES_2D[case]
    res = parse_fem_result(CASES_DIR / cdir / f"{stem}.result")
    fem_disp = res["disp"]                      # {node: {u,v,rot}}
    fem_reac = res["reaction"]                  # {(node,dof): val}
    ansys_disp = read_fem(CASES_DIR / cdir / f"{stem}_disp.csv", 3)

    # Midas 侧：同构算例 MCT 建模求解
    mct = sorted((MCT_DIR / case).glob("*.mct"))[0]
    r = read_mct_2d_text(mct.read_text(encoding="utf-8"))
    build_model(api, r.spec, case)
    api.post("/doc/anal", {}, timeout=180)
    drows = _table_rows(api, "DISPLACEMENTG",
                        ["Node", "Load", "DX", "DY", "DZ", "RX", "RY", "RZ"],
                        unit={"DIST": "M"})
    rrows = _table_rows(api, "REACTIONG", ["Node", "Load", "FX", "FY", "MZ"])
    midas_disp = {int(float(d["Node"])): d for d in drows}
    midas_reac = {int(float(d["Node"])): d for d in rrows}

    groups = {"disp_ansys": [], "disp_midas": [], "reac_midas": [],
              "ansys_vs_midas_disp": []}
    for nid in sorted(fem_disp):
        f = fem_disp[nid]
        a = ansys_disp.get(nid)
        m = midas_disp.get(nid)
        for key, fld in (("u", "DX"), ("v", "DY"), ("rot", "RZ")):
            fv = f[key]
            av = {"u": a[0], "v": a[1], "rot": a[2]}[key] if a else None
            mv = float(m[fld]) if m else None
            if av is None or mv is None:
                continue
            groups["disp_ansys"].append(_cmp(f"N{nid}-{key}", fv, av))
            groups["disp_midas"].append(_cmp(f"N{nid}-{key}", fv, mv))
            groups["ansys_vs_midas_disp"].append(_cross(f"N{nid}-{key}", av, mv))
    fld = {1: "FX", 2: "FY", 3: "MZ"}
    for (nid, dof), fv in sorted(fem_reac.items()):
        m = midas_reac.get(nid)
        if m is None or dof not in fld:
            continue
        groups["reac_midas"].append(_cmp(f"N{nid}-{fld[dof]}", fv,
                                          float(m[fld[dof]])))
    return _summarize(case, groups)


def case_3d(case: str, api: MidasAPI) -> dict:
    """3D：FEM report vs ANSYS 位移/反力 vs Midas。

    优先用 b4（FEM 节点化荷载）口径归档；无 b4 时用普通 ANSYS CSV
    （已逐例验证与 FEM report 同荷载口径，worst ≤4.7e-08）。
    反力组均为「ANSYS vs Midas」，因 3D FEM report 无反力段。
    """
    cdir, stem = CASES_3D[case]
    base = CASES_DIR / cdir / stem
    dat = Path(f"{base}.dat")
    model = parse_dat_3d(dat)
    # 无应力曲率：K0Z/K0Y 折算为 Midas 节点力矩，与曲率对拍器同口径。
    for eid, kv in parse_k0(dat).items():
        e = model["elements"][eid]
        et = model["etypes"].get(e["etype"], {})
        real = model["reals"].get(et.get("real", 1), {})
        mat_e = model["mats"].get(et.get("mat", 1), 0.0)
        if "K0Z" in kv:
            mz = mat_e * real.get("IZ", 0.0) * kv["K0Z"]
            model["loads"].append((e["n1"], 6, -mz))
            model["loads"].append((e["n2"], 6, mz))
        if "K0Y" in kv:
            my = mat_e * real.get("IY", 0.0) * kv["K0Y"]
            model["loads"].append((e["n1"], 5, -my))
            model["loads"].append((e["n2"], 5, my))
    build_model_3d(api, model, case)
    api.post("/doc/anal", {}, timeout=180)

    report = Path(f"{base}.report.txt")
    all_truss = case in TRUSS_CASES
    parser = parse_fem_report_truss if all_truss else parse_fem_report_3d
    fem_disp = parser(report)["disp"]
    if all_truss:
        fem_disp = {n: list(v) + [0.0] * (6 - len(v))
                    for n, v in fem_disp.items()}

    def pick(suffixes: tuple[str, ...]) -> Path:
        p = next((Path(f"{base}{s}") for s in suffixes
                  if Path(f"{base}{s}").exists()), None)
        if p is None:
            raise FileNotFoundError(f"{case}: none of {suffixes} in {base.parent}")
        return p

    ansys_disp = parse_ansys_csv_3d(pick(
        ("_b4_disp.csv", "_disp.csv", "_ansys_disp.csv")))
    ansys_reac = parse_ansys_csv_3d(pick(
        ("_b4_reac.csv", "_reac.csv", "_ansys_reac.csv")))

    drows = _table_rows(api, "DISPLACEMENTG",
                        ["Node", "Load"] + DISP_FIELDS, unit={"DIST": "M"})
    rrows = _table_rows(api, "REACTIONG",
                        ["Node", "Load", "FX", "FY", "FZ", "MX", "MY", "MZ"])
    midas_disp = {int(float(d["Node"])): d for d in drows}
    midas_reac = {int(float(d["Node"])): d for d in rrows}

    groups = {"disp_ansys": [], "disp_midas": [], "reac_ansys": [],
              "ansys_vs_midas_disp": []}
    disp_fields = DISP_FIELDS[:3] if all_truss else DISP_FIELDS
    for nid in sorted(fem_disp):
        f = fem_disp[nid]
        a = ansys_disp.get(nid)
        m = midas_disp.get(nid)
        if a is None or m is None:
            continue
        for i, fld in enumerate(disp_fields):
            av, mv = a[i], float(m[fld])
            groups["disp_ansys"].append(_cmp(f"N{nid}-{fld}", f[i], av))
            groups["disp_midas"].append(_cmp(f"N{nid}-{fld}", f[i], mv))
            groups["ansys_vs_midas_disp"].append(_cross(f"N{nid}-{fld}", av, mv))

    rfields = ["FX", "FY", "FZ", "MX", "MY", "MZ"]
    for nid, ref in sorted(ansys_reac.items()):
        m = midas_reac.get(nid)
        constrained = model["bounds"].get(nid, set())
        if m is None:
            continue
        for i, fld in enumerate(rfields):
            # 与 3D 对拍器同口径：ANSYS 在无约束自由度写的是荷载残差，
            # 只比较实际约束自由度上的反力。
            if (i + 1) not in constrained:
                continue
            # 反力用 3D 对拍器的力容差（1e-2 N 绝对底噪），避免近零残差
            # 被位移的 1e-9 绝对容差误判。
            groups["reac_ansys"].append(_cross(f"N{nid}-{fld}", ref[i],
                                                float(m[fld]),
                                                atol=1e-2, rtol=1e-4))
    return _summarize(case, groups)


from functools import partial  # noqa: E402

RUNNERS = {name: partial(case_2d, name) for name in CASES_2D}
RUNNERS.update({name: partial(case_3d, name) for name in CASES_3D})


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", choices=list(CASES))
    ap.add_argument("--all", action="store_true")
    ap.add_argument("--out")
    args = ap.parse_args()
    cases = list(CASES) if args.all else ([args.case] if args.case else ["CB01"])
    api = MidasAPI()
    results, lines = [], []
    for case in cases:
        try:
            res = RUNNERS[case](api)
        except Exception as exc:
            res = {"case": case, "ok": False,
                   "error": f"{type(exc).__name__}: {exc}"}
        results.append(res)
        lines.append(json.dumps(res, ensure_ascii=False))
        print(lines[-1], flush=True)
    lines.append("\n=== 汇总 ===")
    for r in results:
        if not r["ok"]:
            detail = r.get("error", "bad=" + str(
                sum(s["bad"] for s in r.get("summary", {}).values())))
        else:
            detail = ", ".join(
                f"{k}={s['checks']}/{s['bad']} worst={s['worst_rel']:.2e}"
                for k, s in r["summary"].items())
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
