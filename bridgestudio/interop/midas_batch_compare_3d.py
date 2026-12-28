# -*- coding: utf-8 -*-
"""Midas API 3D 静力算例对拍器（B 类）。

与 2D 对拍器正交：3D FEM-Eigen 不产出 .result，参考来自
``<stem>.report.txt``（位移 + 单元 i 端内力）和 ANSYS ``*_reac.csv``。

建模直接读 FEM ``.dat``，避免 model.json 与归档 .dat 不一致的风险；
荷载口径与 FEM/ANSYS 同源（CLOAD 已节点化），不依赖 API 分布荷载端点。

当前覆盖：CB3D01 / CB3D02（3D BEAM + 节点荷载）、
CB3D09（BEAM 主梁/塔柱 + CABLE 斜拉索，塔柱局部轴与索轴力单独映射）。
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
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CASES_DIR = ROOT / "cases"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(CASES_DIR))

from ansys_bridge_3d import parse_fem_report_3d, parse_ansys_csv_3d  # noqa: E402
from ansys_bridge_truss import parse_fem_report_truss  # noqa: E402
from midas_batch_compare import MidasAPI  # noqa: E402

CASES = {
    "CB3D01": ("CB3D01_three_span_box_beam_3d", "cb3d01_3span"),
    "CB3D02": ("CB3D02_space_effects", "cb3d02_space"),
    "CB3D03": ("CB3D03_cable_stayed_3d", "cb3d03_cable_stayed"),
    "CB3D04": ("CB3D04_arch_bridge_3d", "cb3d04_arch_bridge"),
    "CB3D06": ("CB3D06_distributed_udl", "cb3d06_udl"),
    "CB3D07": ("CB3D07_distributed_selfweight", "cb3d07_selfweight"),
    "CB3D08": ("CB3D08_trapezoidal_loads", "cb3d08_trapezoid"),
    "CB3D09": ("CB3D09_real_tower_3d", "cb3d09_real_tower"),
    "CB3D18": ("CB3D18_truss_3d", "cb3d18_truss"),
    "CB3D32": ("CB3D32_timoshenko", "cb3d32_timoshenko"),
}

ATOL_DISP, RTOL_DISP = 1e-9, 1e-3
ATOL_FORCE, RTOL_FORCE = 1e-2, 1e-4
DISP_FIELDS = ["DX", "DY", "DZ", "RX", "RY", "RZ"]
# Midas 与 FEM 3D 梁单元局部轴约定不同，按单元主轴分类做分量映射
# （Midas 字段 -> (FEM 键, 符号)），均经 CB3D01/02/09 实测校准：
# - 水平梁（主梁，沿 X）：Shear-y/z、Moment-y 反号，其余同号。
# - 竖向梁（塔柱，沿 Z）：FEM 局部 y 指向全局 X、局部 z 指向全局 Y；
#   Midas 局部 y 指向全局 Y、局部 z 指向全局 X，故 Vy<->Shear-z、Mz<->Moment-y。
FORCE_MAP_H = {"Axial": ("N", 1.0), "Shear-y": ("Vy", -1.0),
               "Shear-z": ("Vz", -1.0), "Torsion": ("T", 1.0),
               "Moment-y": ("My", -1.0), "Moment-z": ("Mz", 1.0)}
FORCE_MAP_V = {"Axial": ("N", 1.0), "Shear-y": ("Vz", -1.0),
               "Shear-z": ("Vy", -1.0), "Torsion": ("T", 1.0),
               "Moment-y": ("Mz", 1.0), "Moment-z": ("My", -1.0)}
VERTICAL_COS = 0.9  # |az| >= 0.9 视为竖向单元


def _section(text: str, name: str) -> list[str]:
    m = re.search(rf"^\*{name}\b[^\n]*\n(.*?)(?=^\*|\Z)", text, re.M | re.S)
    if not m:
        return []
    return [ln for ln in m.group(1).splitlines() if not ln.strip().startswith("#")]


def parse_dat_3d(path: Path) -> dict:
    """解析 FEM-Eigen 3D .dat 中 3D 静力对拍所需字段。"""
    text = path.read_text(encoding="utf-8", errors="replace")
    nodes: dict[int, list[float]] = {}
    for ln in _section(text, "NODE"):
        f = ln.split()
        if len(f) >= 4:
            nodes[int(f[0])] = [float(x) for x in f[1:4]]

    mats: dict[int, float] = {}
    dens: dict[int, float] = {}
    for ln in _section(text, "MP"):
        f = ln.split()
        if len(f) < 2:
            continue
        for tok in f[1:]:
            if tok.startswith("E="):
                mats[int(f[0])] = float(tok[2:])
            elif tok.startswith("DENS="):
                dens[int(f[0])] = float(tok[5:])

    reals: dict[int, dict[str, float]] = {}
    for ln in _section(text, "R"):
        f = ln.split()
        if len(f) < 2:
            continue
        kv = {}
        for tok in f[1:]:
            if "=" in tok:
                k, _, v = tok.partition("=")
                try:
                    kv[k] = float(v)
                except ValueError:
                    pass
        if kv:
            reals[int(f[0])] = kv

    etypes: dict[int, dict] = {}
    for ln in _section(text, "ET"):
        f = ln.split()
        if len(f) >= 2:
            etypes[int(f[0])] = {"kind": f[1].upper(), "mat": 1, "real": 1}
    # *TYPE,*MAT,*REAL 是“当前单元类型”的属性写法；*EN,eid,n1,n2 不带 etype。
    current = 1
    elems: dict[int, dict] = {}
    for raw in text.splitlines():
        ln = raw.strip()
        if ln.startswith("*TYPE,"):
            current = int(ln.split(",")[1])
        elif ln.startswith("*MAT,"):
            etypes.setdefault(current, {})["mat"] = int(ln.split(",")[1])
        elif ln.startswith("*REAL,"):
            etypes.setdefault(current, {})["real"] = int(ln.split(",")[1])
        elif ln.startswith("*EN,"):
            f = [x.strip() for x in ln.split(",")]
            if len(f) >= 4:
                # *EN,eid,n1,n2 后可带 K0Y=/K0Z= 等附加项，节点号取首段。
                elems[int(f[1])] = {"etype": current,
                                    "n1": int(f[2].split()[0]),
                                    "n2": int(f[3].split()[0])}

    bounds: dict[int, set[int]] = {}
    for ln in _section(text, "BOUNDARY"):
        f = ln.split()
        if len(f) < 2:
            continue
        ds: set[int] = set()
        for part in f[1:]:
            if "-" in part:
                a, b = part.split("-", 1)
                ds.update(range(int(a), int(b) + 1))
            else:
                ds.add(int(part))
        bounds[int(f[0])] = ds

    loads: list[tuple[int, int, float]] = []
    for ln in _section(text, "CLOAD"):
        f = ln.split()
        if len(f) >= 3:
            loads.append((int(f[0]), int(f[1]), float(f[2])))

    # 单元分布荷载：如 "1-30 GZ -20000 -20000"（全局 Z，I/J 端荷载密度）。
    shear3d = False
    for ln in _section(text, "SHEAR3D"):
        parts = ln.replace("=", " ").split()
        if len(parts) >= 2 and parts[0].upper() == "ENABLE":
            shear3d = float(parts[1]) > 0.0

    element_loads: list[tuple[int, str, float, float]] = []
    for ln in _section(text, "ELEMENT_LOAD"):
        f = ln.split()
        if len(f) < 4:
            continue
        ids: set[int] = set()
        for part in f[0].split(","):
            if "-" in part:
                a, b = part.split("-", 1)
                ids.update(range(int(a), int(b) + 1))
            else:
                ids.add(int(part))
        for eid in sorted(ids):
            element_loads.append((eid, f[1].upper(), float(f[2]), float(f[3])))

    # 自重：*GRAVITY + *SELF_WEIGHT 展开成逐单元分布荷载，口径与内核
    # fem_3d.hpp::elementEquivalentLoad3D 一致（MASS 规则 = 线质量 kg/m）。
    gravity = (0.0, 0.0, 0.0)
    for ln in _section(text, "GRAVITY"):
        f = ln.split()
        if len(f) >= 3:
            gravity = (float(f[0]), float(f[1]), float(f[2]))
            break
    gmag = math.sqrt(sum(x * x for x in gravity))
    self_weights: list[tuple[str, str, float]] = []
    for ln in _section(text, "SELF_WEIGHT"):
        f = ln.split()
        if len(f) >= 3:
            self_weights.append((f[0].upper(), f[1].upper(), float(f[2])))
    if gmag > 0.0:
        for eid, e in elems.items():
            et = etypes.get(e["etype"], {})
            real = reals.get(et.get("real", 1), {})
            area = real.get("A", 0.0)
            # 内核自动自重：w = (DENS*A + ADDMASS) * |g|，与 *SELF_WEIGHT 叠加。
            rho = dens.get(et.get("mat", 1), 0.0)
            wi = (rho * area + real.get("ADDMASS", 0.0)) * gmag
            for scope, rule, value in self_weights:
                if scope in {"ALL", str(eid)}:
                    if rule == "MASS":
                        wi += value * gmag
                    elif rule == "RHO":
                        wi += value * gmag * area
            for axis, tag in enumerate(("GX", "GY", "GZ")):
                q = wi * gravity[axis] / gmag
                if q != 0.0:
                    element_loads.append((eid, tag, q, q))
    return {"nodes": nodes, "mats": mats, "reals": reals, "etypes": etypes,
            "elements": elems, "bounds": bounds, "loads": loads,
            "element_loads": element_loads, "shear3d": shear3d}


def build_model_3d(api: MidasAPI, model: dict, case: str) -> None:
    api.post("/doc/new", {})
    # 3D 扭转位移对 G 敏感：FEM 3D 的 G 来自 *R，Midas 由 E/(2(1+ν)) 反推。
    mat_g: dict[int, float] = {}
    for et in model["etypes"].values():
        r = model["reals"].get(et.get("real"), {})
        g = float(r.get("G", 0.0) or 0.0)
        if g > 0.0:
            mat_g.setdefault(int(et.get("mat", 1)), g)
    api.post("/db/MATL", {"Assign": {
        str(mid): {"TYPE": "USER", "NAME": f"MAT{mid}",
                   "PARAM": [{"P_TYPE": 2, "ELAST": E,
                              "POISN": (E / (2.0 * mat_g[mid]) - 1.0)
                              if mid in mat_g else 0.3,
                              "THERMAL": 0, "DEN": 0, "MASS": 0}]}
        for mid, E in model["mats"].items()}})
    # Timoshenko：Midas 用剪切面积 ASY/ASZ 而非修正系数，
    # ASY = KY*A / ASZ = KZ*A 与 FEM 内核 1/(K*G*A) 的剪切柔度等价。
    sects: dict[str, dict] = {}
    for rid, r in model["reals"].items():
        stiff = {"AREA": r.get("A", 0.0), "RXX": r.get("J", 0.0),
                 "RYY": r.get("IY", 0.0), "RZZ": r.get("IZ", 0.0)}
        if model["shear3d"]:
            area = r.get("A", 0.0)
            stiff["ASY"] = area * r.get("KY", 1.0)
            stiff["ASZ"] = area * r.get("KZ", 1.0)
        sects[str(rid)] = {
            "SECTTYPE": "VALUE", "SECT_NAME": f"SEC{rid}",
            "CALC_OPT": False,
            "SECT_BEFORE": {
                "OFFSET_PT": "CC", "SHAPE": "SB",
                "USE_SHEAR_DEFORM": model["shear3d"],
                "USE_WARPING_EFFECT": False,
                "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0],
                           "BUILT_FLAG": 0, "STIFF": stiff}}}
    api.post("/db/SECT", {"Assign": sects})
    api.post("/db/NODE", {"Assign": {
        str(nid): {"X": xyz[0], "Y": xyz[1], "Z": xyz[2]}
        for nid, xyz in model["nodes"].items()}})

    elems = {}
    for eid, e in model["elements"].items():
        et = model["etypes"].get(e["etype"], {})
        kind = ("TRUSS" if str(et.get("kind", "")).upper()
                in {"TRUSS", "CABLE", "STRUT"} else "BEAM")
        elems[str(eid)] = {"TYPE": kind, "MATL": et.get("mat", 1),
                           "SECT": et.get("real", 1),
                           "NODE": [e["n1"], e["n2"]], "ANGLE": 0}
    api.post("/db/ELEM", {"Assign": elems})

    cons = {str(nid): {"ITEMS": [{"ID": 1, "CONSTRAINT": "0000000"}]}
            for nid in model["nodes"]}
    for nid, ds in model["bounds"].items():
        code = "".join("1" if d in ds else "0" for d in range(1, 8))
        cons[str(nid)] = {"ITEMS": [{"ID": 1, "CONSTRAINT": code}]}
    api.post("/db/CONS", {"Assign": cons})

    api.post("/db/STLD", {"Assign": {
        "1": {"NAME": "DL", "TYPE": "D", "DESC": case}}})
    fld = {1: "FX", 2: "FY", 3: "FZ", 4: "MX", 5: "MY", 6: "MZ"}
    cnld: dict[str, dict] = {}

    def add_nodal(nid: int, dof: int, value: float) -> None:
        item = cnld.setdefault(str(nid), {"ITEMS": []})
        item["ITEMS"].append({"ID": len(item["ITEMS"]) + 1, "LCNAME": "DL",
                              fld[dof]: value})

    for nid, dof, value in model["loads"]:
        add_nodal(nid, dof, value)
    # GZ 单元分布荷载折算成一致节点荷载（FZ + MY），与 FEM 装配同口径。
    # Euler-Bernoulli 两节点 Hermite 形函数积分，w(x)=w1+(w2-w1)x/L。
    # 弯矩符号踩坑：FEM 内核 local-z 弯曲（fem_3d.hpp::distributedLoadEquivalent3D）
    # 取 fl(4)=-L^2(3w1+2w2)/60、fl(10)=+L^2(2w1+3w2)/60，
    # 与 local-y 弯曲相反，不能照搬通用教科书公式。
    #   f_n1=L(7w1+3w2)/20, m_n1=-L^2(3w1+2w2)/60
    #   f_n2=L(3w1+7w2)/20, m_n2=+L^2(2w1+3w2)/60
    for eid, direction, w1, w2 in model["element_loads"]:
        if direction != "GZ":
            continue
        e = model["elements"][eid]
        a, b = model["nodes"][e["n1"]], model["nodes"][e["n2"]]
        length = math.sqrt(sum((b[i] - a[i]) ** 2 for i in range(3)))
        if length <= 0:
            continue
        add_nodal(e["n1"], 3, length * (7 * w1 + 3 * w2) / 20.0)
        add_nodal(e["n1"], 5, -length ** 2 * (3 * w1 + 2 * w2) / 60.0)
        add_nodal(e["n2"], 3, length * (3 * w1 + 7 * w2) / 20.0)
        add_nodal(e["n2"], 5, length ** 2 * (2 * w1 + 3 * w2) / 60.0)
    api.post("/db/CNLD", {"Assign": cnld})

    mcb = ROOT / "out" / f"midas_{case.lower()}.mcb"
    mcb.parent.mkdir(parents=True, exist_ok=True)
    api.post("/doc/saveas", {"Argument": str(mcb)})


def elem_axis(model: dict, eid: int) -> tuple[float, float, float]:
    """单元由 n1 指向 n2 的单位轴向向量。"""
    e = model["elements"][eid]
    a, b = model["nodes"][e["n1"]], model["nodes"][e["n2"]]
    d = [b[i] - a[i] for i in range(3)]
    n = math.sqrt(sum(x * x for x in d)) or 1.0
    return (d[0] / n, d[1] / n, d[2] / n)


def force_map(model: dict, eid: int) -> dict:
    """按单元主轴返回 Midas 梁内力分量到 FEM 分量的映射。"""
    return FORCE_MAP_V if abs(elem_axis(model, eid)[2]) >= VERTICAL_COS else FORCE_MAP_H


def element_eq_load_i(model: dict, eid: int) -> tuple[float, float]:
    """单元 i 端 GZ 分布荷载的一致节点荷载 (FZ, MY)。

    Midas 侧荷载已节点化，BEAMFORCE 输出的是 K·u；FEM report 输出的
    是截面内力 K·u − f_eq（见 fem_3d.hpp::elementEquivalentLoad3D）。
    因此对拍时需把 Midas 映射值修正回截面内力口径。
    实测校准：Vz 减去 eq_FZ，My 加上 eq_MY。
    """
    a, b = model["nodes"][model["elements"][eid]["n1"]], \
           model["nodes"][model["elements"][eid]["n2"]]
    length = math.sqrt(sum((b[i] - a[i]) ** 2 for i in range(3)))
    fz = my = 0.0
    for leid, direction, w1, w2 in model["element_loads"]:
        if leid == eid and direction == "GZ":
            fz += length * (7 * w1 + 3 * w2) / 20.0
            my += -length ** 2 * (3 * w1 + 2 * w2) / 60.0
    return fz, my


def _rows(api: MidasAPI, ttype: str, comps=None, unit=None) -> list[dict]:
    head, data = api.table(ttype, comps=comps, unit=unit)
    return [dict(zip(head, r)) for r in data]


def _checker(kind: str):
    atol, rtol = (ATOL_DISP, RTOL_DISP) if kind == "disp" else (ATOL_FORCE, RTOL_FORCE)
    # 与 2D 对拍器一致：低于该绝对量的参考值是数值噪声，不计入 worst_rel。
    significant = 1e-9 if kind == "disp" else 1e-6
    state = {"n": 0, "bad": 0, "worst": 0.0, "worst_at": "", "samples": []}

    def check(name: str, a: float, b: float) -> None:
        diff = abs(a - b)
        state["n"] += 1
        if diff > atol + rtol * max(abs(a), abs(b)):
            state["bad"] += 1
        if abs(b) > significant:
            rel = diff / abs(b)
            if rel > state["worst"]:
                state["worst"], state["worst_at"] = rel, name
        if len(state["samples"]) < 2:
            state["samples"].append(f"{name}: {a:.6e} vs {b:.6e}")

    return state, check


def compare_case(case: str, api: MidasAPI) -> dict:
    cdir, stem = CASES[case]
    model = parse_dat_3d(CASES_DIR / cdir / f"{stem}.dat")
    build_model_3d(api, model, case)
    api.post("/doc/anal", {}, timeout=180)
    report = CASES_DIR / cdir / f"{stem}.report.txt"
    all_truss = all(str(et.get("kind", "")).upper() in {"TRUSS", "CABLE", "STRUT"}
                    for et in model["etypes"].values())
    # 纯桁架 report 的位移段只有 3 个平动分量，需用专用解析器补零。
    fem = (parse_fem_report_truss(report) if all_truss
           else parse_fem_report_3d(report))

    drows = _rows(api, "DISPLACEMENTG",
                  ["Node", "Load"] + DISP_FIELDS, unit={"DIST": "M"})
    rrows = _rows(api, "REACTIONG",
                  ["Node", "Load", "FX", "FY", "FZ", "MX", "MY", "MZ"])
    # 纯桁架在 Midas 中无梁内力表；空响应按无数据处理。
    try:
        frows = _rows(api, "BEAMFORCE")
    except RuntimeError:
        frows = []

    sd, cd = _checker("disp")
    disp_fields = DISP_FIELDS[:3] if all_truss else DISP_FIELDS
    for d in drows:
        nid = int(float(d["Node"]))
        ref = fem["disp"].get(nid)
        if ref is None:
            continue
        for i, fld in enumerate(disp_fields):
            cd(f"N{nid}-{fld}", float(d[fld]), ref[i])

    sr, cr = _checker("reac")
    # b4_reac.csv 是 FEM 节点化荷载口径，优先；其余算例用归档 reac.csv，
    # 纯桁架（CB3D18）归档文件名带 _ansys_ 前缀。
    reac_candidates = [CASES_DIR / cdir / f"{stem}_b4_reac.csv",
                       CASES_DIR / cdir / f"{stem}_reac.csv",
                       CASES_DIR / cdir / f"{stem}_ansys_reac.csv"]
    reac_path = next((p for p in reac_candidates if p.exists()), None)
    if reac_path is None:
        raise FileNotFoundError(f"{case}: no reac csv in {CASES_DIR / cdir}")
    ref_reac = parse_ansys_csv_3d(reac_path)
    for d in rrows:
        nid = int(float(d["Node"]))
        ref = ref_reac.get(nid)
        if ref is None:
            continue
        constrained = model["bounds"].get(nid, set())
        for i, fld in enumerate(["FX", "FY", "FZ", "MX", "MY", "MZ"]):
            # ANSYS CSV 在无约束自由度上写的是节点荷载残差（会重复），
            # 只取 FEM 实际约束的自由度为反力，其余按 0 处理。
            want = ref[i] if (i + 1) in constrained else 0.0
            cr(f"N{nid}-{fld}", float(d[fld]), want)

    sf, cf = _checker("force")
    for d in frows:
        part = str(d.get("Part", ""))
        if not part.startswith("I["):
            continue
        eid = int(float(d["Elem"]))
        ref = fem["force"].get(eid)
        if ref is None:
            continue
        eq_fz, eq_my = element_eq_load_i(model, eid)
        for fld, (key, sign) in force_map(model, eid).items():
            val = sign * float(d[fld])
            if key == "Vz":
                val -= eq_fz
            elif key == "My":
                val += eq_my
            cf(f"E{eid}-{fld}", val, ref[key])

    # CABLE/TRUSS 在 Midas 中是桁架单元，轴力走 TRUSSFORCE（BEAMFORCE 不含它们）。
    # 无桁架算例时该表返回空响应，按无数据处理。
    try:
        trows = _rows(api, "TRUSSFORCE")
    except RuntimeError:
        trows = []
    for d in trows:
        eid = int(float(d["Elem"]))
        ref = fem["force"].get(eid)
        if ref is None:
            continue
        cf(f"E{eid}-Axial(truss)", float(d["Force-I"]), ref["N"])

    states = {"disp": sd, "reac": sr, "force": sf}
    bad = sum(s["bad"] for s in states.values())
    worst = max(states.values(), key=lambda s: s["worst"])
    return {"case": case, "ok": bad == 0,
            "checks": sum(s["n"] for s in states.values()), "bad": bad,
            "worst_rel": worst["worst"], "worst_at": worst["worst_at"],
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
    results = []
    lines = []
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
