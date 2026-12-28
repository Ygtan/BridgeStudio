# -*- coding: utf-8 -*-
"""Midas API 批量对拍：MCT 2D 模型 -> Midas 求解 -> 与 FEM 参考逐值比对。

覆盖 out/midas_cases/ 下 10 个 2D 算例（CB01-05, NL01/03/04/05/06）。
复用 export_2d_formats.read_mct_2d_text 解析 BridgeSpec，
弹性支承从原始 model.json 单独注入（2D 平行 MCT 契约不携带 Support.k），
经 Midas 云端 API（/db/*）建模，/doc/anal 求解，/post/table 读结果。

对拍三类量（口径均经实测校准）：
1. 位移 DISPLACEMENTG：UNIT={"DIST":"M"}；DX->UX, DY->UY, RZ->ROTZ；
   参考为归档 *_disp.csv。
2. 反力 REACTIONG：不传 UNIT（传 FORCE=N 会被 Midas 放大 1000 倍）；
   FX/FY 直接对归档 *_reac.csv。
3. 梁内力 BEAMFORCE：不传 UNIT；默认字段 Axial/Shear-y/Moment-z。
   因 MCT 使用一致节点荷载，参考不能用原模型 *_elem.csv，而要用
   cases/midas_case_export.nodalize() 真跑出的节点化 FEM 端力；
   且 Midas 的 J[...] 端行在该荷载下与 FEM 节点化端值口径不同
   （少一个端弯矩修正），因此只对 I[...]/1/4/2/4/3/4 四个截面逐值比对。
   映射：Axial->N，Shear-y->-V，Moment-z->M。

关键踩坑记录：
- API 请求前 Midas 不得有模态弹窗，否则 ReadTimeout。
- 未保存项目时 /doc/anal 会弹「另存为」阻塞，故建模后先 /doc/saveas。
- CONS 不能带 GROUP_NAME（否则 Unknown Error）；约束码 7 位 DX DY DZ RX RY RZ RW。
- 2D 平面刚架按 3D 梁建模，所有节点约束平面外 DZ/RX/RY，保留 UX/UY/ROTZ。
- 工况名必须带 (ST) 后缀，如 "DL(ST)"。
- 接地弹簧不能写进 CONS；官方 /db/CONS 只有 CONSTRAINT。
  必须用 /db/NSPR，LINEAR + SDR=[0,K,0,0,0,0]（DY 为第二位），
  且弹簧自由度的 CONS 位必须保持 0，否则会变成刚性支座。
- NSPR 的节点键用 "ITEMS"（不是旧文档里的 "SPRING"）。

用法::
    python midas_batch_compare.py --case CB01
    python midas_batch_compare.py --all --out out/midas_batch_result.txt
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
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CASES_DIR = ROOT / "cases"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(CASES_DIR))

from midas_api_client import MidasAPI as _MidasClient  # noqa: E402
from export_2d_formats import read_mct_2d_text  # noqa: E402
from ansys_bridge import parse_fem_result  # noqa: E402

MCT_DIR = ROOT / "out" / "midas_cases"

# 算例 -> (归档目录名, 文件 stem)
CASES = {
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
    # C 类可比子集：车道荷载按等效静力节点荷载送 Midas，
    # 不等于在 Midas 里跑 JTG D60 移动荷载包络。
    "NL02": ("NL02_jtg_d60_lane", "nl02_lane"),
    "NL07": ("NL07_pk_main_span", "nl07_pk_main"),
}

ATOL_DISP, RTOL_DISP = 1e-9, 1e-3
ATOL_FORCE, RTOL_FORCE = 1e-2, 1e-4
SIGNIFICANT = {"disp": 1e-9, "reac": 1e-6, "beam": 1e-6}


def _dof_nums(dofs) -> list[int]:
    """把 '1' / '1,2' / '1-2' 统一解析成 2D 自由度号。"""
    out: set[int] = set()
    for part in re.split(r"[,\s]+", str(dofs or "").strip()):
        if not part:
            continue
        if "-" in part:
            a, b = part.split("-", 1)
            try:
                out.update(range(int(a), int(b) + 1))
            except ValueError:
                continue
        else:
            try:
                out.add(int(part))
            except ValueError:
                continue
    return sorted(out)


class MidasAPI(_MidasClient):
    """在薄封装上补批量对拍需要的 post/table 便捷方法。"""

    def post(self, path: str, body, timeout: int = 60):
        r = self._req("POST", path, body, timeout=timeout)
        return r["status"], r["data"]

    def get_raw(self, path: str, timeout: int = 30):
        r = self._req("GET", path, timeout=timeout)
        return r["status"], r["data"]

    def table(self, ttype: str, comps=None, keys=None, unit=None, timeout: int = 90):
        arg = {
            "TABLE_NAME": "cmp",
            "TABLE_TYPE": ttype,
            "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
            "LOAD_CASE_NAMES": ["DL(ST)"],
        }
        if comps is not None:
            arg["COMPONENTS"] = comps
        if unit is not None:
            arg["UNIT"] = unit
        if keys is not None:
            arg["NODE_ELEMS"] = {"KEYS": keys}
        r = self._req("POST", "/post/table", {"Argument": arg}, timeout=timeout)
        d = r["data"]
        if not r["ok"] or "error" in d:
            raise RuntimeError(f"{ttype}: {str(d)[:200]}")
        for v in d.values() if isinstance(d, dict) else []:
            if isinstance(v, dict) and "DATA" in v and "HEAD" in v:
                return v["HEAD"], v["DATA"]
        raise RuntimeError(f"{ttype}: no table in response: {str(d)[:200]}")


def build_model(api: MidasAPI, spec, case: str):
    """把 BridgeSpec（2D）映射到 Midas API 端点。"""
    api.post("/doc/new", {})
    mat = {"Assign": {}}
    for m in spec.materials:
        mat["Assign"][str(m.id)] = {
            "TYPE": "USER", "NAME": m.name or f"MAT{m.id}",
            "HE_SPEC": 0, "HE_COND": 0, "THMAL_UNIT": "C", "PLMT": 0,
            "P_NAME": "", "bMASS_DENS": False, "DAMP_RAT": 0,
            "PARAM": [{"P_TYPE": 2, "ELAST": m.E, "POISN": 0.3,
                       "THERMAL": m.alpx or 0, "DEN": m.dens or 0, "MASS": 0}],
        }
    api.post("/db/MATL", mat)

    sect = {"Assign": {}}
    for et in spec.elem_types:
        sect["Assign"][str(et.id)] = {
            "SECTTYPE": "VALUE", "SECT_NAME": f"SEC{et.id}", "CALC_OPT": False,
            "SECT_BEFORE": {
                "OFFSET_PT": "CC", "SHAPE": "SB",
                "USE_SHEAR_DEFORM": False, "USE_WARPING_EFFECT": False,
                "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0], "BUILT_FLAG": 0,
                           "STIFF": {"AREA": et.A or 0.0, "RXX": 2 * (et.I or 0.0),
                                     "RYY": et.I or 0.0, "RZZ": et.I or 0.0}},
            },
        }
    api.post("/db/SECT", sect)

    nodes = {str(n.id): {"X": n.x, "Y": n.y, "Z": 0.0} for n in spec.nodes}
    api.post("/db/NODE", {"Assign": nodes})

    elems = {"Assign": {}}
    for e in spec.elements:
        et = next((x for x in spec.elem_types if x.id == e.type_id), None)
        kind = str(getattr(et, "kind", "") or "")
        etype = "TRUSS" if kind.startswith("TRUSS") else "BEAM"
        elems["Assign"][str(e.id)] = {
            "TYPE": etype, "MATL": et.mat if et else 1,
            "SECT": e.type_id, "NODE": [e.n1, e.n2], "ANGLE": 0,
        }
    api.post("/db/ELEM", elems)

    # 全部节点先约束平面外 DZ/RX/RY，再叠加 2D 支座 DX(1)/DY(2)/ROTZ(3)。
    # 弹性支承自由度不进 CONS，改由 /db/NSPR 提供刚度；否则会变成刚性支座。
    spring: dict[tuple[int, int], float] = {}
    for b in spec.boundaries:
        k = float(getattr(b, "k", 0.0) or 0.0)
        if k > 0.0:
            for d in _dof_nums(b.dofs):
                spring[(int(b.node), d)] = spring.get((int(b.node), d), 0.0) + k
    base = "0011100"
    cons = {"Assign": {str(n.id): {"ITEMS": [{"ID": 1, "CONSTRAINT": base}]}
                       for n in spec.nodes}}
    for b in spec.boundaries:
        code = list(base)
        for d in _dof_nums(b.dofs):
            if (int(b.node), d) in spring:
                continue
            if d == 1:
                code[0] = "1"
            elif d == 2:
                code[1] = "1"
            elif d == 3:
                code[5] = "1"
        cur = cons["Assign"].get(str(b.node), {"ITEMS": [{"ID": 1, "CONSTRAINT": base}]})
        cur["ITEMS"][0]["CONSTRAINT"] = "".join(code)
        cons["Assign"][str(b.node)] = cur
    api.post("/db/CONS", cons)

    # /db/NSPR LINEAR：SDR=[SDx, SDy, SDz, SRx, SRy, SRz]；2D 用 1/2/3 → 0/1/5。
    if spring:
        nspr: dict[str, dict] = {"Assign": {}}
        for (nid, dof), kval in sorted(spring.items()):
            slots = {1: 0, 2: 1, 3: 5}
            if dof not in slots:
                raise ValueError(f"CB05 类弹性支承暂不支持 2D 自由度 {dof}")
            item = nspr["Assign"].setdefault(str(nid), {"ITEMS": []})
            sdr = [0.0] * 6
            sdr[slots[dof]] = kval
            item["ITEMS"].append({
                "ID": len(item["ITEMS"]) + 1,
                "TYPE": "LINEAR",
                "F_S": [False] * 6,
                "SDR": sdr,
                "DAMPING": False,
                "Cr": [0.0] * 6,
            })
        api.post("/db/NSPR", nspr)

    api.post("/db/STLD", {"Assign": {"1": {"NAME": "DL", "TYPE": "D", "DESC": case}}})

    cnld = {"Assign": {}}
    for ld in spec.nodal_loads:
        item = cnld["Assign"].setdefault(str(ld.node), {"ITEMS": []})
        fld = {1: "FX", 2: "FY", 3: "MZ"}.get(ld.dof)
        if not fld:
            continue
        target = None
        for it in item["ITEMS"]:
            if it.get("LCNAME") == "DL":
                target = it
                break
        if target is None:
            target = {"ID": len(item["ITEMS"]) + 1, "LCNAME": "DL", "GROUP_NAME": ""}
            item["ITEMS"].append(target)
        target[fld] = ld.value
    api.post("/db/CNLD", cnld)

    mcb = ROOT / "out" / f"midas_{case.lower()}.mcb"
    mcb.parent.mkdir(parents=True, exist_ok=True)
    api.post("/doc/saveas", {"Argument": str(mcb)})
    return mcb


def _table_rows(api: MidasAPI, ttype: str, comps=None, unit=None):
    head, rows = api.table(ttype, comps=comps, unit=unit)
    return [dict(zip(head, r)) for r in rows]


def read_fem(path: Path, ncol: int):
    out = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        v = line.split()
        if len(v) < ncol + 1:
            continue
        try:
            out[int(float(v[0]))] = [float(x) for x in v[1:ncol + 1]]
        except ValueError:
            continue
    return out


def nodalized_force_ref(case: str) -> dict:
    """用 cases/midas_case_export.nodalize() 真跑节点化 FEM，取端力参考。"""
    from bridge_spec import BridgeSpec
    import midas_case_export as mce

    cdir, stem = CASES[case]
    model_json = CASES_DIR / cdir / f"{stem}.model.json"
    spec = BridgeSpec.model_validate_json(model_json.read_text(encoding="utf-8"))
    nodal, _ = mce.nodalize(spec)
    work = ROOT / "out" / "midas_cases" / case / "_nodref"
    res = mce._run_fem(nodal, work, f"{case.lower()}_nod")
    return res["force"]


def _checker(kind: str):
    atol, rtol = (ATOL_DISP, RTOL_DISP) if kind == "disp" else (ATOL_FORCE, RTOL_FORCE)
    state = {"n": 0, "bad": 0, "worst": 0.0, "worst_at": "", "samples": []}

    def check(name: str, a: float, b: float) -> None:
        diff = abs(a - b)
        ok = diff <= atol + rtol * max(abs(a), abs(b))
        state["n"] += 1
        if not ok:
            state["bad"] += 1
        if abs(b) >= SIGNIFICANT[kind]:
            rel = diff / abs(b)
            if rel > state["worst"]:
                state["worst"], state["worst_at"] = rel, name
        if len(state["samples"]) < 2:
            state["samples"].append(f"{name}: {a:.6e} vs {b:.6e}")

    return state, check


def compare_disp(api: MidasAPI, case: str, cdir: str, stem: str):
    rows = _table_rows(api, "DISPLACEMENTG",
                       ["Node", "Load", "DX", "DY", "DZ", "RX", "RY", "RZ"],
                       unit={"DIST": "M"})
    disp_csv = CASES_DIR / cdir / f"{stem}_disp.csv"
    if disp_csv.exists():
        fem = read_fem(disp_csv, 3)
    else:
        # NL02/NL07 归档未写 ANSYS 位移 CSV，直接用 FEM .result 作权威参考。
        from ansys_bridge import parse_fem_result
        fem = {int(n): [v["u"], v["v"], v["rot"]]
               for n, v in parse_fem_result(
                   CASES_DIR / cdir / f"{stem}.result")["disp"].items()}
    state, check = _checker("disp")
    for d in rows:
        n = int(float(d["Node"]))
        if n not in fem:
            continue
        check(f"N{n}-UX", float(d["DX"]), fem[n][0])
        check(f"N{n}-UY", float(d["DY"]), fem[n][1])
        check(f"N{n}-ROTZ", float(d["RZ"]), fem[n][2])
    return state


def compare_reac(api: MidasAPI, case: str, cdir: str, stem: str):
    """反力参考取 FEM-Eigen .result，而非归档 *_reac.csv。

    归档 *_reac.csv 由 APDL *VWRITE 生成，第二列在这些 2D 算例里是
    APDL 数组写出口径（呈累计量），不能当作 FX 与 Midas 逐值对齐；
    .result 的 reaction[(node, dof)] 才是 FEM 支座反力权威值。
    """
    rows = _table_rows(api, "REACTIONG", ["Node", "Load", "FX", "FY", "MZ"])
    fem = parse_fem_result(CASES_DIR / cdir / f"{stem}.result")["reaction"]
    midas = {int(float(d["Node"])): d for d in rows}
    state, check = _checker("reac")
    fld = {1: "FX", 2: "FY", 3: "MZ"}
    for (n, dof), ref in sorted(fem.items()):
        d = midas.get(n)
        if d is None or dof not in fld:
            continue
        check(f"N{n}-{fld[dof]}", float(d[fld[dof]]), ref)
    return state


def compare_spring(api: MidasAPI, case: str, cdir: str, stem: str, spec):
    """接地弹簧：Midas 位移反算 F=-K*UY，对齐 FEM 与 ANSYS 归档。

    FEM-Eigen 把弹性支承当自由自由度，.result 反力段不列出；
    ANSYS *_spring.csv 写的是 COMBIN14 SMISC1（与向上为正反号），故取 -值。
    """
    state, check = _checker("reac")
    springs = [(int(b.node), float(b.k), tuple(_dof_nums(b.dofs)))
               for b in spec.boundaries if float(getattr(b, "k", 0.0) or 0.0) > 0.0]
    if not springs:
        return state
    rows = _table_rows(api, "DISPLACEMENTG",
                       ["Node", "Load", "DX", "DY", "DZ", "RX", "RY", "RZ"],
                       unit={"DIST": "M"})
    midas = {int(float(d["Node"])): d for d in rows}
    fem = read_fem(CASES_DIR / cdir / f"{stem}_disp.csv", 3)
    spring_csv = CASES_DIR / cdir / f"{stem}_spring.csv"
    archived: dict[int, float] = {}
    if spring_csv.exists():
        for line in spring_csv.read_text(encoding="utf-8").splitlines():
            v = line.split()
            if len(v) >= 2:
                try:
                    archived[int(float(v[0]))] = float(v[1])
                except ValueError:
                    continue
    for nid, kval, dofs in springs:
        if dofs != (2,):
            state["bad"] += 1
            continue
        d = midas.get(nid)
        f = fem.get(nid)
        if d is None or f is None:
            state["bad"] += 1
            continue
        fm = -kval * float(d["DY"])
        ff = -kval * f[1]
        check(f"N{nid}-NSPR(Midas-FEM)", fm, ff)
        if nid in archived:
            check(f"N{nid}-NSPR(Midas-ANSYS)", fm, -archived[nid])
    return state


def compare_beam(api: MidasAPI, case: str, cdir: str, stem: str):
    rows = _table_rows(api, "BEAMFORCE")
    ref = nodalized_force_ref(case)
    state, check = _checker("beam")
    part_t = {"1/4": 0.25, "2/4": 0.5, "3/4": 0.75}
    for d in rows:
        part = str(d["Part"])
        if part.startswith("I["):
            t = 0.0
        elif part in part_t:
            t = part_t[part]
        else:
            continue  # J[...] 端在一致节点荷载下口径不同，单独说明，不列入逐值对拍
        eid = int(float(d["Elem"]))
        f = ref.get(eid)
        if f is None:
            continue
        m_t = f["M1"] + t * (f["M2"] - f["M1"])
        check(f"E{eid}:{part}-N", float(d["Axial"]), f["N1"])
        check(f"E{eid}:{part}-V", -float(d["Shear-y"]), f["V1"])
        check(f"E{eid}:{part}-M", float(d["Moment-z"]), m_t)
    return state


def compare_case(case: str, api: MidasAPI):
    cdir, stem = CASES[case]
    mcts = sorted((MCT_DIR / case).glob("*.mct"))
    if not mcts:
        return {"case": case, "ok": False, "error": "no MCT"}
    r = read_mct_2d_text(mcts[0].read_text(encoding="utf-8"))
    if r.errors:
        return {"case": case, "ok": False, "error": f"MCT parse: {r.errors[:2]}"}
    build_model(api, r.spec, case)
    st, d = api.post("/doc/anal", {}, timeout=180)
    if "error" in d:
        return {"case": case, "ok": False, "error": f"anal: {d['error']}"}

    states = {
        "disp": compare_disp(api, case, cdir, stem),
        "reac": compare_reac(api, case, cdir, stem),
        "beam": compare_beam(api, case, cdir, stem),
        "spring": compare_spring(api, case, cdir, stem, r.spec),
    }
    bad = sum(s["bad"] for s in states.values())
    worst = max(states.values(), key=lambda s: s["worst"])
    return {
        "case": case,
        "ok": bad == 0,
        "checks": sum(s["n"] for s in states.values()),
        "bad": bad,
        "worst_rel": worst["worst"],
        "worst_at": worst["worst_at"],
        "by_kind": {k: {"checks": s["n"], "bad": s["bad"],
                        "worst_rel": s["worst"], "worst_at": s["worst_at"],
                        "samples": s["samples"]} for k, s in states.items()},
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", help="single case, e.g. CB01")
    ap.add_argument("--all", action="store_true")
    ap.add_argument("--out", help="write JSON lines + summary to this file")
    args = ap.parse_args()
    cases = list(CASES) if args.all else ([args.case] if args.case else [])
    if not cases:
        ap.error("specify --case or --all")

    lines = []

    def emit(line: str = "") -> None:
        print(line, flush=True)
        lines.append(line)

    api = MidasAPI()
    results = []
    for case in cases:
        try:
            res = compare_case(case, api)
        except Exception as e:
            res = {"case": case, "ok": False, "error": f"{type(e).__name__}: {e}"}
        results.append(res)
        emit(json.dumps(res, ensure_ascii=False))
    emit("\n=== 汇总 ===")
    for res in results:
        status = "PASS" if res["ok"] else "FAIL"
        if res["ok"]:
            detail = f"worst_rel={res.get('worst_rel', 0):.3e} @ {res.get('worst_at', '')}"
        else:
            detail = res.get("error", f"bad={res.get('bad')}")
        emit(f"  {res['case']:6} {status}  {detail}")
    emit(f"  合计: {sum(r['ok'] for r in results)}/{len(results)} PASS")
    if args.out:
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return 0 if all(r["ok"] for r in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
