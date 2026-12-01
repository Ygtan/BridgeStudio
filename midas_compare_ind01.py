# -*- coding: utf-8 -*-
"""IND01 独立手写 APDL 的 Midas 第三方数值对拍。

IND01 与 CB01 同构（21 节点 / 20 单元 / 2 m×20 = 40 m 两跨连续梁，
E=2.06e11、A=0.72、I=0.0864、q=20000 N/m、支座 1/11/21），但
``ind01_cb01.inp`` 是独立手写（参数化 *DO + 独立 ETABLE），不是
``spec_to_apdl`` 的产物。本脚本用同构 CB01 的 MCT 在 Midas 建模求解，
把 Midas 结果与 IND01 自己的 ANSYS CSV 逐值对拍，验证“第三方 Midas”
与“独立手写 APDL”一致。

口径：
1. 位移：Midas ``DISPLACEMENTG``（UNIT DIST=M）vs IND01 ``*_disp.csv``
   的 UX/UY/ROTZ，21 节点 × 3 = 63 项。
2. 反力：Midas ``REACTIONG`` vs CB01 ``.result``（同构，已与闭式解锚定）。
   IND01 ``*_reac.csv`` 是 APDL 数组写出口径（非支座节点呈累计量），
   不能逐值比对；其支座节点 1/11/21 值与 CB01 .result 一致。
3. 梁内力：Midas ``BEAMFORCE`` vs nodalized FEM 端力（Axial→N，−Shear-y→V，
   Moment-z→M，I[...] 与 1/4、2/4、3/4 截面）。MCT 用一致节点荷载，
   IND01 原始 ``*_elem.csv`` 是真实分布荷载端力、I 端口径不同，故与 2D
   对拍器 CB01 同口径取 nodalize() 真跑参考；J 端不列入。

用法::
    python midas_compare_ind01.py [--out out/midas_ind01_result.txt]
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CASES_DIR = ROOT / "cases"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(CASES_DIR))

from export_2d_formats import read_mct_2d_text  # noqa: E402
from midas_batch_compare import (  # noqa: E402
    MidasAPI, build_model, _table_rows, read_fem, _checker,
    nodalized_force_ref,
)
from ansys_bridge import parse_fem_result  # noqa: E402

IND = CASES_DIR / "IND01_independent_apdl" / "ind01_cb01"
CB_DIR = CASES_DIR / "CB01_two_span_continuous_beam"
CB_STEM = "cb01_2span"
CB_MCT = ROOT / "out" / "midas_cases" / "CB01" / "cb01_2span.mct"


def compare(api: MidasAPI) -> dict:
    r = read_mct_2d_text(CB_MCT.read_text(encoding="utf-8"))
    if r.errors:
        return {"case": "IND01", "ok": False, "error": f"MCT parse: {r.errors[:2]}"}
    build_model(api, r.spec, "IND01")
    st, d = api.post("/doc/anal", {}, timeout=180)
    if "error" in d:
        return {"case": "IND01", "ok": False, "error": f"anal: {d['error']}"}

    # 1) 位移：Midas vs IND01 独立 APDL 的 disp.csv
    drows = _table_rows(api, "DISPLACEMENTG",
                        ["Node", "Load", "DX", "DY", "DZ", "RX", "RY", "RZ"],
                        unit={"DIST": "M"})
    ind_disp = read_fem(Path(str(IND) + "_disp.csv"), 3)
    sd, cd = _checker("disp")
    for d in drows:
        n = int(float(d["Node"]))
        if n not in ind_disp:
            continue
        cd(f"N{n}-UX", float(d["DX"]), ind_disp[n][0])
        cd(f"N{n}-UY", float(d["DY"]), ind_disp[n][1])
        cd(f"N{n}-ROTZ", float(d["RZ"]), ind_disp[n][2])

    # 2) 反力：Midas vs 同构 CB01 的 FEM .result（闭式解已锚定）
    rrows = _table_rows(api, "REACTIONG", ["Node", "Load", "FX", "FY", "MZ"])
    ref_reac = parse_fem_result(CB_DIR / f"{CB_STEM}.result")["reaction"]
    midas = {int(float(x["Node"])): x for x in rrows}
    sr, cr = _checker("reac")
    fld = {1: "FX", 2: "FY", 3: "MZ"}
    for (n, dof), ref in sorted(ref_reac.items()):
        row = midas.get(n)
        if row is None or dof not in fld:
            continue
        cr(f"N{n}-{fld[dof]}", float(row[fld[dof]]), ref)

    # 3) 梁内力：Midas BEAMFORCE vs nodalized FEM 端力参考。
    # MCT 用一致节点荷载，Midas 的 I[...] 端与真实分布荷载下的 IND01
    # elem.csv 端口径不同（2D 对拍器 CB01 同此）；参考取 nodalize() 真跑
    # 的节点化 FEM 端力，只比 I[...] 与 1/4、2/4、3/4 四个截面。
    frows = _table_rows(api, "BEAMFORCE")
    ref_force = nodalized_force_ref("CB01")
    sf, cf = _checker("beam")
    part_t = {"1/4": 0.25, "2/4": 0.5, "3/4": 0.75}
    for d in frows:
        part = str(d["Part"])
        if part.startswith("I["):
            t = 0.0
        elif part in part_t:
            t = part_t[part]
        else:
            continue  # J[...] 端在一致节点荷载下口径不同，不列入逐值对拍
        eid = int(float(d["Elem"]))
        f = ref_force.get(eid)
        if f is None:
            continue
        m_t = f["M1"] + t * (f["M2"] - f["M1"])
        cf(f"E{eid}:{part}-N", float(d["Axial"]), f["N1"])
        cf(f"E{eid}:{part}-V", -float(d["Shear-y"]), f["V1"])
        cf(f"E{eid}:{part}-M", float(d["Moment-z"]), m_t)

    states = {"disp": sd, "reac": sr, "beam": sf}
    bad = sum(s["bad"] for s in states.values())
    worst = max(states.values(), key=lambda s: s["worst"])
    return {
        "case": "IND01", "ok": bad == 0,
        "checks": sum(s["n"] for s in states.values()), "bad": bad,
        "worst_rel": worst["worst"], "worst_at": worst["worst_at"],
        "by_kind": {k: {"checks": s["n"], "bad": s["bad"],
                        "worst_rel": s["worst"], "worst_at": s["worst_at"],
                        "samples": s["samples"]} for k, s in states.items()},
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out")
    args = ap.parse_args()
    api = MidasAPI()
    try:
        res = compare(api)
    except Exception as exc:
        res = {"case": "IND01", "ok": False,
               "error": f"{type(exc).__name__}: {exc}"}
    line = json.dumps(res, ensure_ascii=False)
    print(line, flush=True)
    if args.out:
        p = Path(args.out)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(line + "\n", encoding="utf-8")
    return 0 if res["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
