#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""单位荷载响应 η（影响线/影响面的基元）与 Midas 静力工况逐位对拍。

为什么这么比
------------
内核 `compute3DInfluence`（以及影响面 `*INFLUENCE_3D`）的 η 定义是：
**单位荷载（1 N）** 作用在车道某节点上、响应自由度的增量，矩阵只分解一次、
逐位置回代（`scanLane3D`）。这与"把 1 kN 静力荷载依次放在每个节点、解 N 次"
是同一个线性方程组——只是单位差 1000 倍。

所以本脚本用 **Midas 的 N 个静力荷载工况**做第三方对拍：
- Midas：`FZ = −1 kN` 依次作用在节点 2..n，一个荷载工况一个位置；
- FEM：`solver_3d.solve()` 每次只放 `FZ = −1 N` 在同一个位置，解出响应；
- 比较 `FEM × 1000` 与 Midas，容差 1e-5（Midas 结果表 6 位有效数字）。

这验证的是**影响线/影响面的基元**（单位荷载响应），不是"车道荷载效应"那层
（q/P × 冲击 × 折减的换算由 `surface_load_3d` 负责，另算）。

可比性边界：FEM 用 6DOF 位移响应（BEAM7 的第 7 自由度 φ 在 Midas 普通 BEAM
里不存在）；本脚本因此只比 DX/DY/DZ/RX/RY/RZ，且只用竖向荷载工况。
"""
from __future__ import annotations

import argparse
import copy
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CASES = ROOT / "cases"
if str(CASES) not in sys.path:
    sys.path.insert(0, str(CASES))

import model_doc as md  # noqa: E402
import solver_3d  # noqa: E402
from midas_batch_compare import MidasAPI  # noqa: E402


def _rows_table(api: MidasAPI, ttype: str, names: list[str],
                comps: list[str], unit: dict | None = None) -> list[dict]:
    """按**指定荷载工况列表**读一张结果表。

    `midas_batch_compare.MidasAPI.table()` 把 `LOAD_CASE_NAMES` 写死成
    `["DL(ST)"]`（2D 对拍口径）；这里每个位置一个工况，必须显式传全量工况名，
    否则结果表为空（`no table in response`）。
    """
    arg: dict = {"TABLE_NAME": "cmp", "TABLE_TYPE": ttype,
                 "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
                 "LOAD_CASE_NAMES": names, "COMPONENTS": comps}
    if unit is not None:
        arg["UNIT"] = unit
    r = api._req("POST", "/post/table", {"Argument": arg}, timeout=300)
    d = r["data"]
    if not r["ok"] or "error" in d:
        raise RuntimeError(f"{ttype}: {str(d)[:200]}")
    for v in d.values() if isinstance(d, dict) else []:
        if isinstance(v, dict) and "DATA" in v and "HEAD" in v:
            return [dict(zip(v["HEAD"], row)) for row in v["DATA"]]
    raise RuntimeError(f"{ttype}: no table in response: {str(d)[:200]}")
from midas_compare_beam7 import DISP_FIELDS, close  # noqa: E402

# `/db/CNLD` 的力值按 **N** 解释（本机标定：FZ=−1 与 FEM 1 N 的响应逐位相同，
# 相差 <1e-12），**不要**按结果表表头显示的 FORCE=TONF 去换算——按 9806.65
# 折算会让位移小 4 个数量级，看着像"两侧算错"。
UNIT_KN = 1.0                      # FEM 与 Midas 都用 1 N 的单位荷载
ATOL, RTOL = 1e-9, 1e-5


def build_midas_cases(api: MidasAPI, model, nodes: list[int]) -> Path:
    mat = model.materials[0]
    real = model.reals[0]
    nu = mat.E / (2.0 * real.G) - 1.0 if real.G > 0 else 0.3
    api.post("/doc/new", {})
    api.post("/db/MATL", {"Assign": {"1": {
        "TYPE": "USER", "NAME": "ETA_MAT", "PARAM": [{
            "P_TYPE": 2, "ELAST": mat.E, "POISN": nu,
            "THERMAL": 0.0, "DEN": 0.0, "MASS": 0.0}]}}})
    api.post("/db/SECT", {"Assign": {"1": {
        "SECTTYPE": "VALUE", "SECT_NAME": "ETA_SEC",
        "CALC_OPT": False,
        "SECT_BEFORE": {
            "OFFSET_PT": "CC", "SHAPE": "SB", "USE_SHEAR_DEFORM": False,
            "USE_WARPING_EFFECT": False,
            "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0],
                       "BUILT_FLAG": 0,
                       "STIFF": {"AREA": real.A, "RXX": real.J,
                                 "RYY": real.IY, "RZZ": real.IZ}}}}}})
    api.post("/db/NODE", {"Assign": {
        str(n.id): {"X": n.x, "Y": n.y, "Z": n.z} for n in model.nodes}})
    api.post("/db/ELEM", {"Assign": {
        str(e.id): {"TYPE": "BEAM", "MATL": 1, "SECT": 1,
                    "NODE": [e.n1, e.n2], "ANGLE": 0}
        for e in model.elements}})
    fixed = {str(n.id): {"ITEMS": [{"ID": 1, "CONSTRAINT": "0000000"}]}
             for n in model.nodes}
    fixed["1"] = {"ITEMS": [{"ID": 1, "CONSTRAINT": "1111110"}]}
    api.post("/db/CONS", {"Assign": fixed})
    # 三个实测细节（少一个就静默失败）：
    # ① STLD 的 Assign 键必须是**数字 id**（"1","2",…；用 "P2" 当键整条不落库）；
    # ② NAME / LCNAME 写**不带后缀**的工况名（"P2"）——`(ST)` 是 Midas 内部
    #    类型后缀，写进 NAME 会变成 "P2(ST)"，结果表查询 "P2(ST)(ST)" 恒空；
    # ③ 结果表查询反过来**必须带** `(ST)`（`LOAD_CASE_NAMES=["P2(ST)"]`）。
    api.post("/db/STLD", {"Assign": {
        str(i): {"NAME": f"P{k}", "TYPE": "D", "DESC": f"unit load @{k}"}
        for i, k in enumerate(nodes, 1)}})
    fz = -UNIT_KN                  # −1 N（CNLD 按 N 解释）
    # 陷阱：`/db/CNLD` 每条 ITEMS 的 6 个分量要么"只给需要的那一个"、要么
    # 全给；同一节点拆成多条 ITEMS 才会静默失败（每条只填一个分量）。
    st, data = api.post("/db/CNLD", {"Assign": {
        str(k): {"ITEMS": [{"ID": 1, "LCNAME": f"P{k}", "FZ": fz}]}
        for k in nodes}})
    if "error" in data:
        raise RuntimeError(f"CNLD: {str(data['error'])[:300]}")
    mcb = ROOT / "out" / "midas_eta_cases.mcb"
    mcb.parent.mkdir(parents=True, exist_ok=True)
    api.post("/doc/saveas", {"Argument": str(mcb)})
    st, data = api.post("/doc/anal", {}, timeout=300)
    if "error" in data:
        raise RuntimeError(f"anal: {str(data['error'])[:300]}")
    return mcb


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "out" / "midas_eta_result.json"))
    args = ap.parse_args()

    doc = md.ModelDoc("beam7", {"case": "bending"}, dimension="3d")
    model = doc.model
    tip = max(n.id for n in model.nodes)
    nodes = [n.id for n in sorted(model.nodes, key=lambda x: x.x)][1:]  # 除固端

    # FEM：逐位置各解一次（1 N），×1000 折成 kN 与 Midas 同量级
    out_dir = ROOT / "out" / "eta_cases"
    out_dir.mkdir(parents=True, exist_ok=True)
    fem_tip: dict[int, dict[int, float]] = {}
    for k in nodes:
        sub = copy.deepcopy(model)
        sub.loads = [type(model.loads[0])(node=k, dof=3, value=-1.0)]
        sub.stages[0].loads = list(sub.loads)
        r = solver_3d.solve(sub, None, out_dir, f"eta_{k}.dat")
        fd = {(int(n), int(d)): float(v)
              for (n, d), v in (r.final_disp or {}).items()}
        fem_tip[k] = {d: fd.get((tip, d), 0.0) * UNIT_KN for d in range(1, 7)}

    api = MidasAPI()
    mcb = build_midas_cases(api, model, nodes)
    rows: list[dict] = []
    _batch = 10
    for _i in range(0, len(nodes), _batch):
        _names = [f"P{k}(ST)" for k in nodes[_i:_i + _batch]]
        rows.extend(_rows_table(api, "DISPLACEMENTG", _names,
                                ["Node", "Load"] + DISP_FIELDS,
                                unit={"DIST": "M"}))
    detail: dict[str, bool] = {}
    worst = (0.0, "")
    for row in rows:
        if int(float(row["Node"])) != tip:
            continue
        k = int(str(row["Load"]).split("(")[0].lstrip("P"))
        ref = fem_tip.get(k)
        if ref is None:
            continue
        for i, fld in enumerate(DISP_FIELDS, 1):
            got = float(row[fld])
            ok = close(got, ref[i], ATOL, RTOL)
            detail[f"P{k}-{fld}"] = ok
            # 相对偏差只在**参考量本身有意义**时统计：φ/转角在荷载靠近
            # 约束处会掉到 1e-12 量级，除它得到的"相对偏差 1.0"是噪声，
            # 会盖掉真正需要看的量。
            rel = (abs(got - ref[i]) / abs(ref[i])
                   if abs(ref[i]) > 1e-10 else 0.0)
            if rel > worst[0]:
                worst = (rel, f"P{k}-{fld}")

    result = {
        "case": "ETA_UNIT_LOAD_VS_MIDAS_STATIC",
        "ok": bool(detail) and all(detail.values()),
        "checks": len(detail),
        "bad": sum(1 for ok in detail.values() if not ok),
        "n_positions": len(fem_tip),
        "worst_rel": worst[0],
        "worst_key": worst[1],
        "unit_note": ("两侧都用 1 N 单位荷载（`/db/CNLD` 按 N 解释，"
                      "不按结果表头的 TONF 折算）"),
        "scope_note": ("比的是影响线/影响面的**基元**（单位荷载响应 η 的 6DOF "
                       "位移分量）；φ 与双力矩不在内，车道荷载效应换算不在内。"),
        "mcb": str(mcb),
        "detail": detail,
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
